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
    for (int Pass=0;Pass<12;++Pass)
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
            else if (!Shape.Shape(B,K,Shape.Initial,Smooth(P.Route.Num()*B.Seconds/.5))) return false;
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
    FVector CatchAcceleration(const FSample& A,FVector Omega) const
    {
        const auto& Before=P.Route[P.Route.Num()-2];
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
    bool Relay(uint8 Release,bool First,bool Last,double T,double V)
    {
        const auto A=P.Route.Last();
        const auto Origin=P.Center(A);
        const auto Omega=P.RatesOfBody.Last().Angular;
        const auto Alpha=First ? FVector::ZeroVector : CatchAcceleration(A,Omega);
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
            P.Orient(B,Rotation,Origin+Axis*(V*D));
            B.Seconds=Dt;
            B.RelayPair=Release;
            B.RelayLeft=N-J;
            B.Transfer=.12*(First ? 1.-U : Last ? U : .45*Dip(U));
            const auto Spin=Alpha*(U*Blend*R*R*(1.-2.5*U))+Catch.RotateVector(Omega)*DH-
                TurnBack.RotateVector(Angle)*(Speed(U)/Blend);
            if (!Append(B,{Axis*(V*SpeedFactor),Spin},{},false)) return false;
        }
        return true;
    }

    bool Swing(int K,int L,bool Last,double T,double V)
    {
        const auto A=P.Route.Last();
        if (!A.CanPair(K,L,true)) return false;
        const auto Origin=P.Center(A);
        const double Span=Step-V*(Period-T);
        const auto Aim=Origin+Axis*(Span+(Last ? .5*V*(Period-T) : Step*.5));
        FAnchor Target[2];
        for (int M=0;M<2;++M)
        {
            const int Index=M ? L : K;
            const auto& Old=A.Foot(Index);
            const auto Delta=(P.Roots[FSample::Slot(Index)]*A.Body).GetLocation()-Origin;
            const auto Lane=Delta.GetSafeNormal2D()* (Last ? 92. : 76.);
            const auto Ray=Aim+Lane;
            auto& Hit=Target[M];
            if (!P.Probe(Ray,Ray+Up*205.,Hit,true) || !P.FitClaws(Old,Hit) || !Grip(Hit) ||
                P.Revisit(Hit) || ((Hit.Point-Old.Point)|Axis)<5.) return false;
            Hit.LandingIndex=P.Landings.Add(Hit);
        }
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
        P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
        const double T=.62*Period,V=.22*Step/(Period-T);
        for (int J=0;J<Count;++J)
        {
            if (!Relay((1<<K)|(1<<L),!J,false,Period-T,V) || !Swing(K,L,J+1==Count,T,V))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Vine geometry %d step %.1f pose %d"),J,Step,P.Route.Num());
                return false;
            }
            K=K==4 ? 5 : 4;
            L=11-K;
        }
        if (!Relay(0,false,true,Period-T,V)) return false;
        P.End=P.Route.Last().Body;
        if (!P.Center(P.Route.Last()).Equals(Start+Axis*(Count*Step),.001) ||
            !Balance(P.Route.Last(),P.Center(P.Route.Last()),-1) ||
            !P.SupportsCurrent(&P.Route[0])) return false;
        FSweepBatch Batch;
        for (int J=1;J<P.Route.Num();++J)
            if (!P.Clear(P.Route[J-1],P.Route[J],Batch,true))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Vine clearance %d slot %d %s %d"),J,Batch.Slot,
                    Batch.Obstruction ? Batch.Obstruction : TEXT(""),Batch.Conflict);
                return false;
            }
        P.Checked=P.Route.Num()-1;
        return P.PrepareDynamics(P.Checked,true);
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

static TSharedPtr<FPlan> Candidate(const FPlan& P,FVector Direction,double Range,double Limit)
{
    const auto& S=P.Route[0];
    if (S.Missing!=15 || S.Count()!=8 || Limit<50. || Range<280. || P.MovingDeck ||
        !S.SupportNormal.IsZero() || !Direction.IsUnit() || FMath::Abs(Direction.Z)>.0001 ||
        !P.Dynamics.Velocity.IsNearlyZero(.001) || !P.Dynamics.Omega.IsNearlyZero(.0001) ||
        P.Target->ActorHasTag("BeholderReserve")) return nullptr;
    for (int K=0;K<4;++K)
        if (!S.FreeSeat(2*K) || !S.Loaded(4+K) || !Grip(S.Foot(4+K))) return nullptr;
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
    if (Distance<150. || !P.PrepareUpperRigs()) return nullptr;
    TSharedPtr<FPlan> Best;
    FWindowScore BestScore;
    for (double Pitch:{Stride,49.})
    {
        const int Count=FMath::CeilToInt(Distance/Pitch);
        const double Step=Distance/Count;
        if (Step>Limit) continue;
        for (int K:{4,5})
        {
            const int L=11-K;
            if (!S.CanPair(K,L,true)) continue;
            for (double Period:{3.6,4.5})
            {
                auto Trial=P.Continuation(S);
                Trial->Pace=P.Pace;
                Trial->VineAxis=Direction;
                Trial->Assist=Trial->ChangingFeet=Trial->Prescribed=true;
                FPlanner Planner(*Trial,Step,Period,20.);
                if (!Planner.Build(K,L,Count)) continue;
                FWindowScore Score;
                auto Exit=Trial->Continuation(Trial->Route.Last());
                if (!Score.Evaluate(*Trial,1.,&Exit->Dynamics,&Exit->Effort)) continue;
                // Четыре зацепа должны не только удержать шар, но и
                // допустить первый шаг с реальными остаточными усилиями.
                Exit->Assist=true;
                Exit->Pace=P.Pace;
                const double Inset=P.OnFeet() ? 26. : 0.;
                if (!Exit->SelectSupports(Direction*Stride,false,Inset) &&
                    (!Inset || !Exit->SelectSupports(Direction*Stride,false))) continue;
                if (!Best || Score.Better(BestScore)) { Best=Trial; BestScore=Score; }
                break;
            }
        }
        if (Best) break;
    }
    return Best;
}

static bool Prefer(const FPlan& Swing,const FPlan& Walk)
{
    FWindowScore A,B;
    const double Long=(Swing.Center(Swing.Route.Last())-Swing.Dynamics.Center)|Swing.VineAxis;
    const double Short=(Walk.Center(Walk.Route.Last())-Walk.Dynamics.Center)|Swing.VineAxis;
    if (Short<.01 || !ScoreSupports(Walk,B)) return true;
    if (!A.Evaluate(Swing)) return false;
    if (Short<Long)
    {
        const double Windows=Long/Short;
        B.Breaks=B.Breaks*Windows+Windows-1.;
        B.Changes*=Windows;
        B.Time*=Windows;
    }
    return A.Better(B);
}
}
