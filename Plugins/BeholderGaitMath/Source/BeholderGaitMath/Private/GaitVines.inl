// Последовательные перехваты под горизонтальным потолком. Вход и выход
// на четырёх захватах, между ними сквозная скорость и смена диагонали.
namespace Vines
{
using namespace GaitDynamics;

static bool Grip(const FAnchor& A)
{
    if (!A.Tripod || A.SplitGrip() || A.Grip<=0. || A.Normal.Z>-.9999) return false;
    for (const auto& Tip:A.Claws)
        if (!Tip.Component.IsValid() || Tip.Grip<=0. || Tip.Normal.Z>-.9999) return false;
    return true;
}

static double Speed(double T) { return 30.*FMath::Square(T*(1.-T)); }
static double Dip(double T) { return 64.*FMath::Cube(T*(1.-T)); }
static double Slope(double T) { return 192.*FMath::Square(T*(1.-T))*(1.-2.*T); }

// Вращение на двух захватах не задаётся. На каждом полушаге равные
// реакции в двух гнёздах, сила тяжести и движение шести свободных кистей
// определяют угловой импульс. Уточняем плечи и скорости четырёх кистей
// в гнёздах при получившемся повороте. Исполнитель независимо воспроизводит
// оба полушага, в том числе на интервале первого касания новой пары.
static bool SwingTurn(const FPlan& P,const FSample& A,FSample& B,FSpeed V0,FSpeed& V1,
    const FHands& In,FHands& Out)
{
    const FVector Center=P.Center(B);
    const double H=B.Seconds*.5;
    FState From{P.Center(A),V0.Linear,V0.Angular,A.Body.GetRotation()};
    V1.Angular=V0.Angular;
    for (int Pass=0;Pass<20;++Pass)
    {
        FVector Mean=FVector::ZeroVector;
        int Held=0;
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*B.Body;
            if (K<4)
                Out.Velocity[K]=V1.Linear+(V1.Angular^(Frame.GetLocation()-Center));
            else
            {
                B.Points[I].Last()=Frame.InverseTransformPosition(B.Foot(K).Head());
                if (!A.Loaded(K) || !B.Loaded(K)) continue;
                Mean+=(Frame.GetLocation()-Center)*.005;
                ++Held;
            }
        }
        if (Held!=2) return false;
        auto State=From;
        const auto Mid=Midpoint(State,Center,B.Body.GetRotation(),V1,B.Seconds);
        for (int Half=0;Half<2;++Half)
        {
            auto Drive=Demand(State,Half ? V1 : Mid,H);
            const auto Hands=HandHalf(P,A,B,In,Out,B.Seconds,Half);
            const auto Load=WristLoad(P,A,B,Drive,Hands);
            Drive.Torque=(Mean^(Drive.Force+Load.Force))-Load.Torque;
            State.Advance(Drive,H);
        }
        const double Error=(State.Omega-V1.Angular).Size();
        V1.Angular=State.Omega;
        P.Orient(B,State.Orientation,Center);
        if (Error<1.e-9 && Pass>=3) return true;
        if (Pass==19) UE_LOG(LogTemp,Verbose,TEXT("Vine turn residual %.12f, held %d"),Error,Held);
    }
    return false;
}

struct FPlanner
{
    FPlan& P;
    Edge::FPlanner Shape;
    const FVector Start,Axis,Up=FVector::UpVector;
    FQuat Level;
    const double Step,Period,Depth;
    FHands Hands;
    FPlanner(FPlan& Plan,double Pitch,double Time,double Drop):
        P(Plan),Shape(P),Start(P.Dynamics.Center),Axis(P.VineAxis),Level(P.Dynamics.Orientation),
        Step(Pitch),Period(Time),Depth(Drop),Hands(P.Effort.Hands)
    {
        Shape.Inside=true;
    }

    bool Append(FSample& B,FSpeed Exit,FHands Out,bool Free)
    {
        auto& A=P.Route.Last();
        Out.Coupled=true;
        if (Free && !SwingTurn(P,A,B,P.RatesOfBody.Last(),Exit,Hands,Out)) return false;
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            if (K<4)
            {
                const auto Frame=P.Roots[I]*B.Body;
                B.Foot(K).Point=Frame.GetLocation();
                B.Foot(K).Rotation=Frame.GetRotation()*B.Last[I];
                Out.Velocity[K]=Exit.Linear+(Exit.Angular^(Frame.GetLocation()-P.Center(B)));
            }
            else if (!Shape.Shape(B,K,Shape.Initial,Shape.Initial.Partner>=0 ? 1. :
                Smooth(P.Route.Num()*B.Seconds/.5)))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Vine span refused %d at %s"),I,*P.Center(B).ToString());
                return false;
            }
        }
        A.TailHands=MakeShared<FHands>(Out);
        B.TailHands.Reset();
        Hands=Out;
        B.ExitVelocity=Exit.Linear;
        P.Route.Add(MoveTemp(B));
        P.RatesOfBody.Add(Exit);
        return true;
    }

    // В момент посадки у новой пары ещё нет реакции. Момент веса её
    // наверший теперь передаётся в гнёздах. Если сразу потребовать нулевое
    // угловое ускорение, прежняя пара получит скачок усилия.
    FVector CatchAcceleration(const FSample& A,FVector Omega,const FSample& Before) const
    {
        FVector Pivot=FVector::ZeroVector;
        for (int K=4;K<8;++K)
            if (Before.Loaded(K)) Pivot+=((P.Roots[FSample::Slot(K)]*A.Body).GetLocation()-P.Center(A))*.005;
        FVector Alpha=FVector::ZeroVector;
        for (int Pass=0;Pass<10;++Pass)
        {
            FHands Seated;
            for (int K=0;K<4;++K)
            {
                const auto R=((P.Roots[FSample::Slot(K)]*A.Body).GetLocation()-P.Center(A))*.01;
                Seated.Inertial[K]=((Alpha^R)+(Omega^(Omega^R)))*HeadMass;
            }
            const FWrench Rest{Up*Weight};
            const auto Load=WristLoad(P,A,A,Rest,Seated);
            Alpha=((Pivot^(Rest.Force+Load.Force))-Load.Torque)/Inertia;
        }
        return Alpha;
    }

    // На четырёх захватах гасим полученное вращение и передаём вес.
    // Начальная и конечная половины разгона вместе занимают один пролёт
    // передачи. Между перехватами скорость вдоль потолка не обнуляется.
    bool Relay(uint8 Release,bool First,bool Last,double T,double V,
        FVector Offset=FVector::ZeroVector,const FVector* InitialAlpha=nullptr)
    {
        const auto A=P.Route.Last();
        const auto Origin=P.Center(A);
        const auto Omega=P.RatesOfBody.Last().Angular;
        const auto Alpha=InitialAlpha ? *InitialAlpha : First ? FVector::ZeroVector :
            CatchAcceleration(A,Omega,P.Route.Last(1));
        const auto Angle=Turn(A.Body.GetRotation(),Level);
        const int N=FMath::CeilToInt(T*100.);
        const double Dt=T/N;
        const double Blend=T-2.*Dt;
        for (int J=1;J<=N;++J)
        {
            auto B=A;
            const double Time=Dt*J,U=FMath::Min(1.,Time/Blend);
            const double Accum=FMath::Cube(U)*U*(2.5-3.*U+U*U)*Blend+FMath::Max(0.,Time-Blend);
            const double D=First ? Accum : Last ? Time-Accum : Time;
            const double SpeedFactor=First ? Smooth(U) : Last ? 1.-Smooth(U) : 1.;
            // Кватернионный переход с заданной входной угловой скоростью.
            const double R=1.-U;
            const double H=U*FMath::Cube(R)*(1.+3.*U);
            const double DH=FMath::Square(R)*(1.+2.*U-15.*U*U);
            const auto Catch=FQuat::MakeFromRotationVector(Alpha*(.5*FMath::Square(U*Blend)*FMath::Cube(R)));
            const auto TurnBack=Catch*FQuat::MakeFromRotationVector(Omega*(Blend*H));
            const auto Rotation=TurnBack*FQuat::MakeFromRotationVector(Angle*(1.-Smooth(U)))*Level;
            P.Orient(B,Rotation,Origin+Axis*(V*D)+Offset*Smooth(U));
            B.Seconds=Dt;
            B.RelayPair=Release;
            B.RelayLeft=N-J;
            B.Transfer=.12*(First ? 1.-U : Last ? U : .45*Dip(U));
            const auto Spin=Alpha*(U*Blend*R*R*(1.-2.5*U))+Catch.RotateVector(Omega)*DH-
                TurnBack.RotateVector(Angle)*(Speed(U)/Blend);
            if (!Append(B,{Axis*(V*SpeedFactor)+Offset*(Speed(U)/Blend),Spin},{},false)) return false;
        }
        return true;
    }

    // В конце каждой передачи гнёзда опять горизонтальны. Поэтому все
    // лучи известны до интегрирования дуг. Учесть два последних интервала
    // постоянной скорости в начальном разгоне (см. Relay).
    bool Sites(int K,int L,int Count)
    {
        auto A=P.Route[0];
        const double RelayTime=Period-.62*Period;
        const double V=.22*Step/RelayTime;
        const double Extra=V*RelayTime/FMath::CeilToInt(RelayTime*100.);
        for (int J=1;J<=Count;++J)
        {
            if (!A.CanPair(K,L,true)) return false;
            const bool Last=J==Count;
            const auto Aim=Start+Axis*(Step*J+Extra+(Last ? 0. : .5*(Step-V*RelayTime)));
            for (int Index:{K,L})
            {
                auto& Old=A.Foot(Index);
                const auto Delta=(P.Roots[FSample::Slot(Index)]*A.Body).GetLocation()-Start;
                const auto Ray=Aim+Delta.GetSafeNormal2D()*(Last ? 92. : 76.);
                FAnchor Hit;
                if (!P.Probe(Ray,Ray+Up*205.,Hit,true) || !P.FitClaws(Old,Hit) || !Grip(Hit) ||
                    P.Revisit(Hit) || ((Hit.Point-Old.Point)|Axis)<5.) return false;
                Hit.LandingIndex=P.Landings.Num();
                P.Landings.Add(Hit);
                Old=Hit;
            }
            A.LastLanding=K;
            A.LastPartner=L;
            K=K==4 ? 5 : 4;
            L=11-K;
        }
        return true;
    }

    bool Swing(int K,int L,const FAnchor* Target,double T,double V)
    {
        const auto A=P.Route.Last();
        const auto Origin=P.Center(A);
        const double Span=Step-V*(Period-T);
        const int N=2*FMath::CeilToInt(T*50.);
        for (int J=1;J<=N;++J)
        {
            auto B=A;
            const double U=double(J)/N;
            B.Seconds=T/N;
            B.RelayLeft=-1;
            B.RelayPair=0;
            B.Transfer=0.;
            if (J<N) { B.Swing=K; B.Partner=L; }
            else { B.LastLanding=K; B.LastPartner=L; }
            B.MidSwing=2*J==N;
            B.InCurl=U>.32 && U<.58;
            B.OpenBeforeLoad=J==FMath::CeilToInt(.84*N);
            const double Extra=Span-V*T;
            const auto Center=Origin+Axis*(V*T*U+Extra*Smooth(U))-Up*(Depth*Dip(U));
            P.Orient(B,P.Route.Last().Body.GetRotation(),Center);
            FSpeed Exit{Axis*(V+Extra*Speed(U)/T)-Up*(Depth*Slope(U)/T)};
            FHands Out;
            for (int M=0;M<2;++M)
            {
                const int Index=M ? L : K;
                auto& Foot=B.Foot(Index);
                const auto& From=A.Foot(Index);
                const auto& To=Target[M];
                if (J==N) { Foot=To; continue; }
                const double W=FMath::Clamp((U-.15)/.7,0.,1.);
                const double Lift=26.*Dip(U);
                Foot=FAnchor{};
                Foot.Normal=-Up;
                Foot.Point=FMath::Lerp(From.Head(),To.Head(),Smooth(W))-Up*Lift;
                Foot.Rotation=FQuat::Slerp(From.Rotation,To.Rotation,Smooth(W));
                Foot.Angles=FMath::Lerp(From.Angles,To.Angles,Smooth(W));
                GaitClaws::Curl(Foot.Angles,W,Lift,P.LidScale,0.);
                if (W==0. || W==1.)
                {
                    Foot.Grip=W==0. ? From.Grip : To.Grip;
                    Foot.Offset=Up*.8;
                }
                Out.Velocity[Index]=((To.Head()-From.Head())*(Speed(W)/.7)-Up*(26.*Slope(U)))/T;
            }
            if (!Append(B,Exit,Out,true)) return false;
        }
        return true;
    }

    bool Build(int K,int L,int Count)
    {
        if (P.Landings.Num()!=2*Count) return false;
        P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
        const double T=.62*Period,V=.22*Step/(Period-T);
        P.Route.Reserve(1+Count*2*FMath::CeilToInt(T*50.)+(Count+1)*FMath::CeilToInt((Period-T)*100.));
        for (int J=0;J<Count;++J)
        {
            if (!Relay((1<<K)|(1<<L),!J,false,Period-T,V) || !Swing(K,L,P.Landings.GetData()+2*J,T,V))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Vine geometry %d step %.1f pose %d"),J,Step,P.Route.Num());
                return false;
            }
            K=K==4 ? 5 : 4;
            L=11-K;
        }
        if (!Relay(0,false,true,Period-T,V)) return false;
        P.End=P.Route.Last().Body;
        return P.Center(P.Route.Last()).Equals(Start+Axis*(Count*Step),.001);
    }
};

// Новое желание во время дуги: не снимать ни одного зацепа. После
// ближайшего перехвата заменить подготовку отрыва торможением на четырёх.
// Входной импульс берётся из текущего полёта, а не из начала серии.
static bool Brake(const FPlan& Source,int Catch,FPlan& P)
{
    double Time=0.;
    for (int J=Catch+1;J<=Source.Checked && Source.Route[J].RelayLeft>=0;++J)
        Time+=Source.Route[J].Seconds;
    const auto Velocity=P.RatesOfBody.Last().Linear;
    const double Along=Velocity|Source.VineAxis;
    if (Time<.05 || Along<=0. || !Velocity.Equals(Source.VineAxis*Along,.001)) return false;
    P.VineAxis=Source.VineAxis;
    P.Prescribed=true;
    FPlanner Stop(P,0.,0.,0.);
    Stop.Level=Source.End.GetRotation();
    const int First=P.Route.Num();
    if (!Stop.Relay(0,false,true,Time,Along)) return false;
    FSweepBatch Batch;
    for (int J=First;J<P.Route.Num();++J)
        if (!P.Clear(P.Route[J-1],P.Route[J],Batch,true)) return false;
    return Balance(P.Route.Last(),P.Center(P.Route.Last()),-1);
}

// Изменять только свободную пару. У добавки к траектории кисти нулевые
// скорость и ускорение на обоих концах; отдачу и поворот считать заново.
static bool AimPair(const FPlan& Source,int Catch,FPlan& P,FVector Shift,double Seconds)
{
    const auto& Start=P.Route[0];
    const auto& Land=Source.Route[Catch];
    const int Pair[]={Start.Swing,Start.Partner};
    FAnchor Targets[2];
    FVector Delta[2];
    // Закончить поперечный ход до входа когтей в потолок. Иначе даже
    // доли миллиметра смещения на участке прокола боком портят посадку.
    double Move=Seconds;
    for (int J=Catch-1;J>Source.Cursor && Source.Route[J].Foot(Pair[0]).Grip>0.;--J)
        Move-=Source.Route[J].Seconds;
    if (Move<.45 || Shift.Size()<.5 || Start.Foot(Pair[0]).Grip>0.) return false;
    for (int M=0;M<2;++M)
    {
        const auto& Old=Land.Foot(Pair[M]);
        const auto From=Old.Point+Shift-FVector::UpVector*45.;
        auto& Hit=Targets[M];
        if (!P.Probe(From,From+FVector::UpVector*55.,Hit,true) || !P.FitClaws(Old,Hit) ||
            !Grip(Hit) || Source.Revisit(Hit) || !Hit.Rotation.Equals(Old.Rotation,.0001) ||
            !Hit.Angles.Equals(Old.Angles,.001))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Vine aim refused site %d angles %s old %s"),Pair[M],
                *Hit.Angles.ToString(),*Old.Angles.ToString());
            return false;
        }
        Delta[M]=Hit.Head()-Old.Head();
        if (FMath::Abs(Delta[M].Z)>.01) return false;
        Hit.LandingIndex=P.Landings.Num();
        P.Landings.Add(Hit);
    }
    FPlanner Bend(P,0.,0.,0.);
    double Time=0.;
    for (int J=Source.Cursor+1;J<=Catch;++J)
    {
        auto B=Source.Route[J];
        if (!Source.Route[J-1].TailHands) return false;
        auto Hands=*Source.Route[J-1].TailHands;
        Time+=B.Seconds;
        const double U=FMath::Min(Time/Move,1.);
        for (int M=0;M<2;++M)
        {
            auto& Site=B.Foot(Pair[M]);
            if (J==Catch) Site=Targets[M];
            else Site.Point+=Delta[M]*Smooth(U);
            Hands.Velocity[Pair[M]]+=Delta[M]*(Speed(U)/Move);
        }
        if (!Bend.Append(B,Source.RatesOfBody[J],Hands,true))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Vine aim shape refused at %d/%d"),J,Catch);
            return false;
        }
    }
    return true;
}

// Погасить скорость и вращение с поворотом ещё на передаче веса.
// Принять только весь путь до равновесия, без второй команды из покоя.
static bool Steer(const FPlan& Source,FPlan& P,const FBeholderMotionGoal& Goal,bool RedirectPair)
{
    const auto& A=Source.Route[Source.Cursor];
    const bool Touch=A.Swing<0 && Source.Cursor>0 && Source.Route[Source.Cursor-1].Partner>=0;
    if (!Source.Running || Source.VineAxis.IsZero() || A.Falling || A.Arrest || A.Count()!=8 ||
        A.Missing!=15 || P.Route[0].Missing!=15 || !Goal.Velocity.IsZero() || !Goal.AngularVelocity.IsZero() ||
        Source.SpanInProgress || Source.TimedForceRate!=LegForceRate.GetValueOnGameThread() ||
        Goal.Seconds>15. || (A.Swing<0 && (RedirectPair || (A.RelayLeft<0 && !Touch)))) return false;
    for (int K=4;K<8;++K)
        if (A.Loaded(K) && !P.Current(A.Foot(K))) return false;
    const int Last=FMath::Min(Source.Checked,Source.TimedThrough);
    int Catch=Source.Cursor;
    double Air=0.;
    while (Catch<Last && Source.Route[Catch].Swing>=0)
        Air+=Source.Route[++Catch].Seconds;
    const auto& Land=Source.Route[Catch];
    if (Land.Swing>=0 || (A.Swing>=0 && A.Partner<0)) return false;
    for (int K=4;K<8;++K)
        if (!Land.Loaded(K) || !Grip(Land.Foot(K))) return false;
    const FVector Change=Goal.Center-P.Center(Land);
    if (Change.Size()>65. || FMath::Abs(Change.Z)>24.) return false;
    P.FootDrive=Source.FootDrive;
    P.Prescribed=true;
    P.VineAxis=Source.VineAxis;
    P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
    if (RedirectPair)
    {
        if (!AimPair(Source,Catch,P,FVector::VectorPlaneProject(Change,Source.VineAxis).GetSafeNormal2D()*
            FMath::Min(20.,FVector::VectorPlaneProject(Change,Source.VineAxis).Size2D()),Air)) return false;
    }
    else
    {
        P.Route[0].TailHands=A.TailHands;
        for (int J=Source.Cursor+1;J<=Catch;++J)
        {
            P.Route.Add(Source.Route[J]);
            P.RatesOfBody.Add(Source.RatesOfBody[J]);
        }
        for (int K=4;K<8;++K) if (!P.Current(Land.Foot(K))) return false;
    }
    const int Count=P.Route.Num();
    const auto Entry=P.RatesOfBody.Last().Linear;
    const double V=Entry.Size();
    // В первом кадре четырёх захватов реакций у новой пары ещё нет.
    // Ускорение определяется прежней диагональю уже с новыми плечами.
    const auto Alpha=Touch ? FPlanner(P,0.,0.,0.).CatchAcceleration(A,P.Dynamics.Omega,
        Source.Route[Source.Cursor-1]) : Source.Effort.Total.Torque/Inertia;
    for (double T=FMath::Max(1.4,Goal.Seconds-Air);T<=FMath::Max(5.,Goal.Seconds);T*=1.35)
    {
        P.Route.SetNum(Count,EAllowShrinking::No);
        P.RatesOfBody.SetNum(Count,EAllowShrinking::No);
        P.Checked=P.TimedThrough=0;
        P.VineAxis=V>1.e-6 ? Entry/V : Source.VineAxis;
        FPlanner Stop(P,0.,0.,0.);
        Stop.Level=Goal.Orientation.Quaternion();
        const double Blend=T-2.*T/FMath::CeilToInt(T*100.);
        if (!Stop.Relay(0,false,true,T,V,Change-Entry*(.5*Blend),Air>0. ? nullptr : &Alpha) ||
            !P.Center(P.Route.Last()).Equals(Goal.Center,.001) || !Balance(P.Route.Last(),Goal.Center,-1)) continue;
        FSweepBatch Batch;
        const int End=P.Route.Num()-1;
        if (!P.PrepareDynamics(End,true)) continue;
        while (P.Checked<End && P.Clear(P.Route[P.Checked],P.Route[P.Checked+1],Batch,true)) ++P.Checked;
        if (P.Checked!=End)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Vine steer sweep pair %d at %d slot %d: %s"),RedirectPair,
                P.Checked,Batch.Slot,Batch.Obstruction ? Batch.Obstruction : TEXT("геометрия"));
            continue;
        }
        P.End=P.Route.Last().Body;
        UE_LOG(LogTemp,Display,TEXT("Vine turn redirect %d air %.4f transfer %.4f shift %s"),
            RedirectPair,Air,T,*Change.ToString());
        return true;
    }
    return false;
}

static double Crossing(const FPlan& P,FVector Direction,double Range,double Limit)
{
    const auto& S=P.Route[0];
    if (S.Missing!=15 || S.Count()!=8 || Limit<50. || Range<280. || P.MovingDeck ||
        !S.SupportNormal.IsZero() || !Direction.IsUnit() || FMath::Abs(Direction.Z)>.0001 ||
        !P.Dynamics.Velocity.IsNearlyZero(.001) || !P.Dynamics.Omega.IsNearlyZero(.0001) ||
        P.Target->ActorHasTag("BeholderReserve")) return 0.;
    for (int K=0;K<4;++K)
        if (!S.FreeSeat(2*K) || !S.Loaded(4+K) || !Grip(S.Foot(4+K))) return 0.;
    // Тормозим над первой парой доступных мест для нижних лап. Луч по
    // середине разрыва не гарантирует, что обе тройки поместятся на берегу.
    // Искать в той же сетке и в тех же полосах, что и следующий шаг.
    const double Stride=FMath::Min(Limit,60.);
    double Distance=0.;
    for (double X=Stride;X<=FMath::Min(1200.,Range-2.*Stride);X+=Stride)
    {
        const auto Next=P.Center(S)+Direction*X;
        Distance=X;
        int Ready=0;
        for (int K=0;K<4;++K)
        {
            const auto Lane=((P.Roots[2*K]*S.Body).GetLocation()-P.Center(S)).GetSafeNormal2D();
            if ((Lane|Direction)<=0.) continue;
            const auto Ray=Next+Lane*134.;
            FAnchor Hit;
            if (P.Probe(Ray,Ray-FVector::UpVector*200.,Hit) && Hit.Normal.Z>=.97 &&
                P.Plant(S.Foot(K),Hit,12.)) ++Ready;
        }
        FPatch Floor;
        if (Ready>=2 || P.Probe(Next,Next-FVector::UpVector*200.,Floor)) break;
    }
    return Distance>=150. && P.PrepareUpperRigs() ? Distance : 0.;
}

// Одна задача владеет только своими массивами. Слабые ссылки в отпечатках
// переносятся как метки; ни одного обращения к объектам из рабочего потока.
struct FTrial
{
    TFuture<TSharedPtr<FPlan>> Job;
    TSharedPtr<FPlan> Plan,Shore;
    TOptional<FWindowScore::FCursor> State;
    FWindowScore Score;
    TArray<double> Strength;
    FSupportSearch Search;
    bool Finished=false,Valid=false;
    double Inset=0.;

    void Start(const FPlan& Entry,FVector Axis,double Step,double Period,int Count,int K)
    {
        auto Work=Entry.Continuation(Entry.Route[0]);
        Work->Recent=Entry.Recent;
        Work->Pace=Entry.Pace;
        Work->VineAxis=Axis;
        Work->Assist=Work->ChangingFeet=Work->Prescribed=true;
        if (!FPlanner(*Work,Step,Period,20.).Sites(K,11-K,Count)) { Finished=true; return; }
        for (const auto& A:Work->Landings) Strength.Add(MaterialLoad(*Work,A));
        Job=Async(EAsyncExecution::ThreadPool,[Work,Step,Period,Count,K]() -> TSharedPtr<FPlan>
        {
            const double Begin=FPlatformTime::Seconds();
            if (!FPlanner(*Work,Step,Period,20.).Build(K,11-K,Count)) return nullptr;
            UE_LOG(LogTemp,Verbose,TEXT("Vine worker %d poses %.3f ms"),Work->Route.Num(),1000.*(FPlatformTime::Seconds()-Begin));
            return Work;
        });
    }

    bool Current() const
    {
        if (!Plan || !Plan->SupportsCurrent(&Plan->Route[0]) || Strength.Num()!=Plan->Landings.Num()) return false;
        for (int J=0;J<Strength.Num();++J)
            if (MaterialLoad(*Plan,Plan->Landings[J])!=Strength[J]) return false;
        return !Shore || Shore->SupportsCurrent(&Shore->Route[0]);
    }

    // Две половины каждого интервала проверяются ровно один раз при
    // планировании и независимо ещё раз при фактическом исполнении.
    bool Advance(double Until,double Rate,double Stride)
    {
        if (!Plan)
        {
            if (!Job.IsReady()) return true;
            Plan=Job.Get();
            Job={};
            if (!Current() || !Balance(Plan->Route.Last(),Plan->Center(Plan->Route.Last()),-1)) return false;
            State.Emplace(*Plan);
        }
        if (!Shore)
        {
            FSweepBatch Batch;
            while (Plan->Checked+1<Plan->Route.Num())
            {
                const int J=Plan->Checked+1;
                if (!Plan->Clear(Plan->Route[J-1],Plan->Route[J],Batch,true) ||
                    !Score.Step(*Plan,J,*State,Rate)) return false;
                Plan->Checked=J;
                if (FPlatformTime::Seconds()>=Until) return true;
            }
            Plan->TimedThrough=Plan->Checked;
            Plan->TimedForceRate=Rate;
            Shore=Plan->Continuation(Plan->Route.Last());
            Shore->Dynamics=State->State;
            Shore->Effort=State->Effort;
            Shore->Assist=true;
            Shore->Pace=Plan->Pace;
            Shore->Recent=Plan->Recent;
            Plan->RememberReleases(Plan->Checked,Shore->Recent);
            Inset=Plan->OnFeet() ? 26. : 0.;
            if (!Inset) Plan->BalanceField(Shore->Route[0],Shore->Effort);
            return true;
        }
        // До отрыва нужен хотя бы один проверенный выход. Остальные
        // варианты сравниваем во время дуг, начиная со следующей ветви.
        if (!Search.Start)
        {
            Search=FSupportSearch(*Shore,Plan->VineAxis*Stride);
            Search.Preview=true;
            Search.Option=Shore->OnFeet() && !Inset ? 1 : 0;
        }
        Search.FirstOnly=true;
        if (Shore->SelectSupports(Plan->VineAxis*Stride,false,Inset,&Search))
        {
            Valid=Current();
            return false;
        }
        if (Search.More) return true;
        if (Inset==0.) return false;
        Inset=0.;
        Search={};
        return true;
    }
};

#if WITH_DEV_AUTOMATION_TESTS
static TAutoConsoleVariable<int32> DelayFrames(TEXT("beholder.VineDelayFrames"),0,
    TEXT("Delay collection of the next ceiling forecast (diagnostics)."));
static TAutoConsoleVariable<int32> ReintegrateApproach(TEXT("beholder.TestVineReintegration"),0,
    TEXT("Reproduce ceiling entry drift by solving shortened intervals again (diagnostics)."));
#endif

struct FForecast
{
    TSharedPtr<FPlan> Entry;
    FTrial Trials[2];
    int Attempt[2]{},Selected=-1,Serial=0,Pace=0,Delay=0;
    bool Done=false,Compared=false;
    uint32 Revision=0;
    double IntervalCost=.00015,FrameSeconds=0.;
    double Rate=0.,Spin=0.,Distance=0.,Stride=0.,Begin=0.,WorldStart=0.,Remaining=0.,EntryTime=0.,AttackRange=0.;
    FVector Axis=FVector::ZeroVector;
    double Strength[4]{};

    bool Matches(const FPlan& P) const
    {
        const auto* Status=Conditions.Find(P.Host);
        return Status && Status->LoadRevision==Revision && P.Serial==Serial && P.Target.IsValid() && P.Owner.IsValid() &&
            P.Target==Entry->Target && P.Owner==Entry->Owner && P.Target->GetActorTransform().Equals(Entry->Intent,1.e-6) &&
            Scalar(P.Owner.Get(),"AttackRange")==AttackRange &&
            IndexOf(P.Owner.Get(),"Pace")==Pace && Scalar(P.Owner.Get(),"TravelLimit")==Stride &&
            Rate==LegForceRate.GetValueOnGameThread() && Spin==MaxAngularSpeed.GetValueOnGameThread() &&
            Entry->Tempo==GaitDrive::MovementRate(P.Host.Get(),P.Owner.Get());
    }

    void BeginAt(const FPlan& P)
    {
        Done=true;
        const auto& Final=P.Route.Last();
        Begin=FPlatformTime::Seconds();
        WorldStart=P.Host->GetWorld()->GetTimeSeconds();
        Entry=P.Continuation(Final);
        Entry->Dynamics=P.Dynamics;
        Entry->Assist=true;
        Entry->Pace=1;
        Entry->Recent=P.Recent;
        P.RememberReleases(P.Route.Num()-1,Entry->Recent);
        for (int J=P.Cursor+1;J<P.Route.Num();++J)
        {
            if (!P.Integrate(J,Entry->Dynamics,Entry->Effort)) return;
            Remaining+=P.Route[J].Seconds;
        }
        if (!Entry->OnFeet()) Entry->BalanceField(Final,Entry->Effort);
        Serial=P.Serial;
        EntryTime=P.Simulated+Remaining;
        Revision=Conditions.FindChecked(P.Host).LoadRevision;
        Pace=IndexOf(P.Owner.Get(),"Pace");
        Stride=Scalar(P.Owner.Get(),"TravelLimit");
        Rate=LegForceRate.GetValueOnGameThread();
        Spin=MaxAngularSpeed.GetValueOnGameThread();
        const auto Delta=(P.Intent.GetLocation()-Final.Body.GetLocation())*FVector(1.,1.,0.);
        Axis=Delta.GetSafeNormal();
        AttackRange=Scalar(P.Owner.Get(),"AttackRange");
        Distance=Crossing(*Entry,Axis,Delta.Size()-AttackRange,Stride);
        if (!Distance || !(Rate>0.) || !FMath::IsFinite(Rate)) return;
        for (int K=4;K<8;++K) Strength[K-4]=MaterialLoad(P,Final.Foot(K));
#if WITH_DEV_AUTOMATION_TESTS
        Delay=DelayFrames.GetValueOnGameThread();
#endif
        Done=false;
        UE_LOG(LogTemp,Display,TEXT("Vine forecast at %s world %.6f approach %.3f probe %.2f ms"),
            *P.Dynamics.Center.ToString(),WorldStart,Remaining,1000.*(FPlatformTime::Seconds()-Begin));
    }

    void Advance(const FPlan& P,double Dt)
    {
        if (Done) return;
        if (!Matches(P)) { Done=true; return; }
        const double Step=FMath::Min(Stride,60.);
        // Дедлайн — начало уже проверенной остановки. Оставляем кадры
        // для выхода, сравнения и переключения; на редких тиках проверяем
        // больше интервалов, но не ждём окончания фоновой задачи.
        int Pending=0;
        for (const auto& T:Trials)
            if (!T.Finished) Pending+=T.Plan ? T.Plan->Route.Num()-1-T.Plan->Checked :
                FMath::CeilToInt(Distance/Step)*362+138;
        // При переменной частоте короткий кадр не даёт права сократить
        // бюджет на всю оставшуюся серию. После дуг ещё проверяется берег.
        FrameSeconds=FMath::Max(Dt,FMath::Lerp(FrameSeconds,Dt,.12));
        const double Left=EntryTime-P.Simulated-P.Credit;
        const double Brake=P.BrakeReserve();
        const double Frames=FMath::Max(1.,.72*(Left-Brake)/FMath::Max(.001,FrameSeconds)-12.);
        const double Limit=Distance<=8.*Step ? .055 : .078;
        const double Until=FPlatformTime::Seconds()+FMath::Clamp(IntervalCost*Pending/Frames,.002,Limit);
        // Вторая длина нужна только при отказе обеих диагоналей.
        for (int I=0;I<2;++I)
        {
            auto& T=Trials[I];
            if (T.Finished && (T.Valid || Attempt[I]%2==0)) continue;
            if (!T.Plan && !T.Job.IsValid())
            {
                T=FTrial{};
                const int N=FMath::CeilToInt(Distance/(Attempt[I]>=2 ? 49. : Step));
                const double Period=Attempt[I]%2 ? 4.5 : 3.6;
                ++Attempt[I];
                T.Start(*Entry,Axis,Distance/N,Period,N,4+I);
                continue;
            }
            if (Delay>0) continue;
            const double Start=FPlatformTime::Seconds();
            const int Checked=T.Plan ? T.Plan->Checked : 0;
            const bool More=T.Advance(Until,Rate,Step);
            if (T.Plan && T.Plan->Checked>Checked)
            {
                const double Cost=(FPlatformTime::Seconds()-Start)/(T.Plan->Checked-Checked);
                IntervalCost=FMath::Lerp(IntervalCost,FMath::Clamp(Cost,.00004,.001),.15);
            }
            if (!More)
            {
                T.Finished=true;
                if (!T.Valid) T.Plan.Reset();
            }
            if (FPlatformTime::Seconds()>=Until) break;
        }
        if (Delay>0) { --Delay; return; }
        // Не ждать вторую диагональ за счёт уже подтверждённой серии.
        // На последнем кадре учитываем только варианты с проверенным берегом.
        const bool Last=Left<=FrameSeconds+Brake;
        bool PendingTrial=false;
        for (int I=0;I<2;++I)
            PendingTrial|=!Trials[I].Finished || (!Trials[I].Valid && Attempt[I]%2);
        if (PendingTrial && !Last) return;
        for (int I=0;I<2;++I)
            if (Trials[I].Valid && (Selected<0 || Trials[I].Score.Better(Trials[Selected].Score))) Selected=I;
        if (Selected<0)
        {
            if (PendingTrial) return;
            if (Attempt[0]<4) for (auto& Trial:Trials) Trial=FTrial{};
            else Done=true;
            return;
        }
        // В Prefer даже идеальный одиночный шаг длиной Step с нулём
        // внутренних остановок получает Windows-1 стыков. Если серия
        // строго лучше по первому критерию, остальные уже не влияют.
        // При равенстве построить и сравнить реальный шаг из живой позы.
        Compared=Trials[Selected].Score.Breaks+1.e-6<Distance/Step-1.;
        Done=true;
        UE_LOG(LogTemp,Display,TEXT("Vine ready world %.6f elapsed %.3f wall %.3f selected %d"),
            P.Host->GetWorld()->GetTimeSeconds(),P.Simulated,FPlatformTime::Seconds()-Begin,Selected);
    }

    bool SameEntry(const FPlan& P) const
    {
        const auto& A=P.Route[P.Cursor];
        const auto& B=Entry->Route[0];
        if (A.Count()!=8 || A.Missing!=B.Missing || A.LastLanding!=B.LastLanding || A.LastPartner!=B.LastPartner ||
            !A.Body.Equals(B.Body,1.e-6) || !P.Dynamics.Center.Equals(Entry->Dynamics.Center,1.e-6) ||
            !P.Dynamics.Orientation.Equals(Entry->Dynamics.Orientation,1.e-8) ||
            !P.Dynamics.Velocity.Equals(Entry->Dynamics.Velocity,1.e-6) || !P.Dynamics.Omega.Equals(Entry->Dynamics.Omega,1.e-7) ||
            !P.Effort.Field.Applied.Force.Equals(Entry->Effort.Field.Applied.Force,1.e-5) ||
            !P.Effort.Field.Applied.Torque.Equals(Entry->Effort.Field.Applied.Torque,1.e-5) ||
            !P.Effort.Hands.Coupled || !P.Effort.Impacts.IsEmpty())
        {
            UE_LOG(LogTemp,Display,TEXT("Vine entry delta body %.9g velocity %.9g spin %.9g field %.9g torque %.9g"),
                (P.Dynamics.Center-Entry->Dynamics.Center).Size(),(P.Dynamics.Velocity-Entry->Dynamics.Velocity).Size(),
                (P.Dynamics.Omega-Entry->Dynamics.Omega).Size(),(P.Effort.Field.Applied.Force-Entry->Effort.Field.Applied.Force).Size(),
                (P.Effort.Field.Applied.Torque-Entry->Effort.Field.Applied.Torque).Size());
            return false;
        }
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            if (A.Loaded(K)!=B.Loaded(K) || (B.Loaded(K) && (!A.Foot(K).SameSupport(B.Foot(K)) ||
                MaterialLoad(P,A.Foot(K))!=Strength[K-4])) || !A.Last[I].Equals(B.Last[I],1.e-6) ||
                !P.Roots[I].Equals(Entry->Roots[I],1.e-6) || P.Limits[I]!=Entry->Limits[I] ||
                P.Widths[I]!=Entry->Widths[I] || P.Bends[I]!=Entry->Bends[I] ||
                !P.Effort.Hands.Velocity[K].Equals(Entry->Effort.Hands.Velocity[K],1.e-6) ||
                !P.Effort.Drive(K).Equals(Entry->Effort.Drive(K),1.e-5) ||
                !P.Effort.Feet[K].Equals(Entry->Effort.Feet[K],1.e-5) ||
                A.Points[I].Num()!=B.Points[I].Num())
            {
                UE_LOG(LogTemp,Display,TEXT("Vine entry delta slot %d angle %.9g velocity %.9g drive %.9g reaction %.9g"),
                    I,A.Last[I].AngularDistance(B.Last[I]),(P.Effort.Hands.Velocity[K]-Entry->Effort.Hands.Velocity[K]).Size(),
                    (P.Effort.Drive(K)-Entry->Effort.Drive(K)).Size(),(P.Effort.Feet[K]-Entry->Effort.Feet[K]).Size());
                return false;
            }
            for (int J=0;J<A.Points[I].Num();++J) if (!A.Points[I][J].Equals(B.Points[I][J],1.e-6))
            {
                UE_LOG(LogTemp,Display,TEXT("Vine entry delta slot %d point %d distance %.9g"),I,J,
                    (A.Points[I][J]-B.Points[I][J]).Size());
                return false;
            }
        }
        return true;
    }
};

static void Prepare(FPlan& P,double Dt)
{
    if (!P.Assist || P.Spatial || P.Prescribed || P.MovingDeck || P.EdgePass || P.Directed ||
        P.Route.Num()<2 || P.TimedThrough+1!=P.Route.Num() || P.Route.Last().Missing!=15 ||
        P.Route.Last().Count()!=8 || !P.Target.IsValid() || !P.Owner.IsValid()) return;
    if (!P.VineForecast)
    {
        P.VineForecast=MakeShared<FForecast>();
        P.VineForecast->BeginAt(P);
    }
    P.VineForecast->Advance(P,Dt);
}

static bool Prefer(const FPlan& Swing,const FWindowScore& Score,const FPlan& Walk)
{
    FWindowScore B;
    const double Long=(Swing.Center(Swing.Route.Last())-Swing.Dynamics.Center)|Swing.VineAxis;
    const double Short=(Walk.Center(Walk.Route.Last())-Walk.Dynamics.Center)|Swing.VineAxis;
    if (Short<.01 || !ScoreSupports(Walk,B)) return true;
    if (Short<Long)
    {
        const double Windows=Long/Short;
        B.Breaks=B.Breaks*Windows+Windows-1.;
        B.Changes*=Windows;
        B.Time*=Windows;
    }
    return Score.Better(B);
}

static TSharedPtr<FPlan> Candidate(FPlan& Previous,const FPlan& Live,bool& Compared,TOptional<FWindowScore>& Score)
{
    const auto Forecast=MoveTemp(Previous.VineForecast);
    if (!Forecast || !Forecast->Distance) return nullptr;
    if (!Forecast->Done)
    {
        UE_LOG(LogTemp,Display,TEXT("Vine late checked %d/%d cost %.3f ms"),
            Forecast->Trials[0].Plan ? Forecast->Trials[0].Plan->Checked : 0,
            Forecast->Trials[1].Plan ? Forecast->Trials[1].Plan->Checked : 0,
            1000.*Forecast->IntervalCost);
        return nullptr;
    }
    if (Forecast->Selected<0) return nullptr;
    auto& T=Forecast->Trials[Forecast->Selected];
    const bool Command=Forecast->Matches(Previous) && Live.Owner==Previous.Owner && Live.Target==Previous.Target;
    const bool Same=Forecast->SameEntry(Live);
    const bool Current=T.Current();
    if (!Command || !Same || !Current || T.Plan->Intercept(0.,T.Score.Time))
    {
        UE_LOG(LogTemp,Display,TEXT("Vine forecast discarded at %s: command %d entry %d grips %d"),
            *Live.Dynamics.Center.ToString(),Command,Same,Current);
        return nullptr;
    }
    auto& Chosen=*T.Plan;
    Chosen.Dynamics=Live.Dynamics;
    Chosen.Effort=Live.Effort;
    Chosen.Impulse=Live.Impulse;
    Chosen.AngularImpulse=Live.AngularImpulse;
    Chosen.Simulated=Live.Simulated;
    if (T.Search.Ready)
    {
        Chosen.FirstBrace=MakeShared<FSupportSearch>(MoveTemp(T.Search));
        Chosen.FirstBrace->FirstOnly=false;
        Chosen.FirstBrace->Ready=false;
        Chosen.FirstBrace->More=true;
    }
    Score=T.Score;
    Compared=Forecast->Compared;
    return MoveTemp(T.Plan);
}
}
