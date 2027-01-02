#include "GaitImpact.inl"
#include "GaitLanding.inl"
#include "GaitTether.inl"

// Уменьшаем остаточный изгиб относительно хорды ровно настолько, чтобы
// хватало каждой секции. У захвата сохраняем крайние звенья. Свободная
// лапа перед натяжением может распрямиться по всей длине, включая кисть.
static bool FitBow(TArray<FVector>& Chain,const TArray<FVector>& Seed,double Limit,bool FreeEnds)
{
    const int N=Chain.Num()-1;
    const int First=FreeEnds ? 0 : 1,Last=N-First;
    if (Last<=First) return false;
    const auto Line=(Chain[Last]-Chain[First])/(Last-First);
    const auto Old=(Seed[Last]-Seed[First])/(Last-First);
    const double Slack=FMath::Square(Limit)-Line.SizeSquared();
    if (Slack<0.) return false;
    // На натянутом тросе запас может быть порядка ошибки вычитания
    // соседних координат. Строим прямую, не округляя длину ни одного звена.
    double Scale=FreeEnds && Limit-Line.Size()<1.e-8 ? 0. : 1.;
    for (int J=First+1;J<=Last && Scale>0.;++J)
    {
        const auto D=Seed[J]-Seed[J-1]-Old;
        const double Dot=Line|D,Size=D.SizeSquared();
        if (Scale*(Scale*Size+2.*Dot)<=Slack || Size<1.e-20) continue;
        const double R=FMath::Sqrt(Dot*Dot+Size*Slack);
        Scale=.999999*(Dot>0. ? Slack/(Dot+R) : (R-Dot)/Size);
    }
    for (int J=First+1;J<Last;++J)
        Chain[J]=Chain[First]+Line*(J-First)+(Seed[J]-Seed[First]-Old*(J-First))*Scale;
    for (int J=1;J<=N;++J)
        if ((Chain[J]-Chain[J-1]).Size()>Limit) return false;
    return true;
}

// У неподвижной кисти задано направление последнего звена, но не его
// длина. Ближайшая к гнезду точка допустимого отрезка оставляет максимум
// места остальным секциям. Концевой запас нужен только для округления
// координат и сохранения оси ненулевого звена.
static double WristSpan(FVector Ray,FVector Axis,double Link)
{
    return FMath::Clamp(Ray|Axis,1.e-6,Link-1.e-8);
}

static bool ExtendGrip(TArray<FVector>& Chain,const TArray<FVector>& Seed,FVector Axis,double Limit)
{
    const int N=Chain.Num()-1;
    if (N<3) return false;
    const auto Tip=Chain[N];
    const auto Base=Tip-Axis*WristSpan(Tip,Axis,Limit);
    const auto Straight=Base/(N-1);
    if (Straight.Size()>Limit) return false;
    // Пока возможно, оставляем форму у гнезда. Ещё до исчерпания
    // внутренних секций начинаем выпрямлять первое звено вместе с ними.
    const double Room=(N-2)*Limit-(Chain[N-1]-Seed[1]).Size();
    const double Weight=FMath::Clamp(1.-Room/Limit,0.,1.);
    Chain[N-1]=FMath::Lerp(Chain[N-1],Base,Weight);
    Chain[1]=FMath::Lerp(Seed[1],Straight,Weight);
    if (FitBow(Chain,Seed,Limit)) return true;
    // У предельной хорды доля старого изгиба может быть меньше
    // точности вычитания соседних точек. Проверить и саму прямую
    // до основания кисти. Кисть и пределы длин остаются прежними.
    for (int J=1;J<N;++J) Chain[J]=Straight*J;
    for (int J=1;J<=N;++J)
        if ((Chain[J]-Chain[J-1]).Size()>Limit) return false;
    return true;
}

// После прямой интеграции положения обоих концов уже заданы. У короткой
// свободной лапы перенос прежнего изгиба может сложить секции в петлю.
// При конфликте двух лап сначала исправляем свободную. У закреплённой
// разрешено менять только внутренние звенья, сохраняя оба конца и касательные.
static bool ClearDrift(const FPlan& P,const FSample& A,FSample& B,FSweepBatch& Sweep,
    const GaitDynamics::FForces& Loads)
{
    const auto& Status=Conditions.FindChecked(P.Host);
    // Если преграду обнаружили при исполнении, не дожидаться касания
    // на тормозном пути. Сохраняем концы и касательные, а середину
    // оставляем на месте или отводим против набегающего движения.
    auto Flex=[&](int I,double Gain)
    {
        auto& Chain=B.Points[I];
        const auto Old=P.Roots[I]*A.Body,Frame=P.Roots[I]*B.Body;
        const int N=Chain.Num()-1;
        for (int J=2;J<N-1;++J)
        {
            const double W=Smooth(double(FMath::Min(J-1,N-1-J))/(.3*N));
            const auto Fixed=Frame.InverseTransformPosition(Old.TransformPosition(A.Points[I][J]));
            Chain[J]=FMath::Lerp(Chain[J],Fixed,Gain*W);
        }
    };
    if (P.AvoidSlot>=0)
    {
        const int I=P.AvoidSlot,K=I/2+4*(I%2);
        if (K<B.Count() && A.Loaded(K) && B.Loaded(K) && !((B.InterceptMask|B.Guided)&(1<<K)))
        {
            auto& Chain=B.Points[I];
            const auto Saved=Chain;
            const auto Drive=Loads.Drive(K);
            const auto Local=(P.Roots[I]*B.Body).GetRotation().UnrotateVector(Drive);
            Flex(I,1.5);
            if (FitBow(Chain,Chain,P.Limits[I]) && Drive.Size()<=Status.Health[I]*GaitDynamics::Capacity(
                Chain,(Chain.Num()-1)*P.Limits[I],Local)+1.e-6 && P.Clear(A,B,Sweep,true)) return true;
            Chain=Saved;
        }
    }
    if (P.Clear(A,B,Sweep,true)) return true;
    const FSample Original=B;
    int Fitted=0;
    auto Blocked=[&]() { return Sweep.Slot>=0 ? 1<<Sweep.Slot : Sweep.Conflict; };
    for (int Pass=0;Pass<B.Count();++Pass)
    {
        const int Candidates=Blocked()&~Fitted;
        if (!Candidates) break;
        bool Progress=false;
        for (int Held=0;Held<2 && !Progress;++Held)
        for (int K=0;K<B.Count() && !Progress;++K)
        {
            const int I=FSample::Slot(K);
            if (!(Candidates&(1<<I)) || B.Loaded(K)!=bool(Held) || ((B.InterceptMask|B.Guided)&(1<<K))) continue;
            auto& Points=B.Points[I];
            const auto& Seed=Original.Points[I];
            const int N=Seed.Num()-1;
            if (N<3 || Seed.Last().IsZero()) continue;
            const auto Frame=P.Roots[I]*B.Body;
            const auto Drive=Loads.Drive(K);
            const auto Local=Frame.GetRotation().UnrotateVector(Drive);
            auto Try=[&](bool Turn)
            {
                if (!FitBow(Points,Points,P.Limits[I],Turn)) return false;
                if (Turn)
                {
                    const auto Edge=Points.Last()-Points.Last(1);
                    if (!Edge.Size()) return false;
                    B.Last[I]=(FQuat::FindBetweenNormals(Original.Last[I].GetAxisZ(),Edge/Edge.Size())*Original.Last[I]).GetNormalized();
                    B.Foot(K).Rotation=Frame.GetRotation()*B.Last[I];
                }
                if (Drive.Size()>Status.Health[I]*GaitDynamics::Capacity(Points,N*P.Limits[I],Local)+1.e-6) return false;
                if (P.Clear(A,B,Sweep,true)) return true;
                // Первая цепь уже прошла проверку, но мешает ещё одна.
                const int Other=Blocked();
                Progress=Other && !(Other&((1<<I)|Fitted));
                return false;
            };
            // При боковом упоре даже малое изменение дуги целиком может
            // пересечь преграду. На время торможения оставить среднюю
            // часть в мире, распределяя ход гнезда у концов цепи.
            if (Held)
            {
                for (double Gain:{1.,1.25,1.5})
                {
                    Points=Seed;
                    Flex(I,Gain);
                    if (Try(false)) return true;
                    if (Progress) break;
                }
            }
            for (double Bow:{.99,.96,.8,.5,.2,0.})
            {
                if (Progress) break;
                Points=Seed;
                for (int J=2;J<N-1;++J)
                {
                    const auto Chord=FMath::Lerp(Seed[1],Seed[N-1],double(J-1)/(N-2));
                    Points[J]=FMath::Lerp(Chord,Seed[J],Bow);
                }
                if (Try(false)) return true;
                if (Progress) break;
            }
            // Уменьшение дуги может приблизить середину к преграде.
            // Пробуем и боковой прогиб от исходной формы. Смещение
            // ограничено долей длины, у обоих концов его производная нулевая.
            FVector U,V;
            Seed.Last().GetSafeNormal().FindBestAxisVectors(U,V);
            const double Span=FMath::Min(.1*Seed.Last().Size(),8./Frame.GetScale3D().X);
            for (double Scale:{.025,.15,.5,1.})
            {
                if (Progress) break;
                for (const auto Axis:{U,-U,V,-V})
                {
                    Points=Seed;
                    for (int J=2;J<N-1;++J)
                    {
                        const double T=double(J-1)/(N-2);
                        Points[J]+=Axis*(16.*Span*Scale*T*T*(1.-T)*(1.-T));
                    }
                    if (Try(false)) return true;
                    if (Progress) break;
                }
            }
            if (!Progress && !Held)
            {
                for (int J=1;J<N;++J) Points[J]=Seed.Last()*(double(J)/N);
                if (Try(true)) return true;
            }
            if (Progress) Fitted|=1<<I;
            else
            {
                Points=Seed;
                B.Last[I]=Original.Last[I];
                B.Foot(K)=Original.Foot(K);
            }
        }
        if (!Progress) break;
    }
    B=Original;
    return false;
}

// На паре с почти горизонтальной осью под центром можно подвести гнёзда
// под шар. Само положение гнёзд ещё ничего не говорит о наличии пола.
static bool LowerPivot(const FPlan& P,const FSample& S,FVector Center,FVector& Axis,FVector& Middle)
{
    FVector R[2];
    int N=0;
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K))
        {
            if (N==2) return false;
            R[N++]=((P.Roots[FSample::Slot(K)]*S.Body).GetLocation()-Center)*.01;
        }
    if (N!=2) return false;
    Axis=(R[1]-R[0]).GetSafeNormal();
    Middle=(R[0]+R[1])*.5;
    return Middle.Z<-.32 && !Axis.IsZero() && FMath::Abs(Axis.Z)<.1;
}

// Над краем кистям нужно следовать за гнёздами. Тормозить их в мире
// можно, если под шаром продолжается опорная грань, в том числе в
// расчётной точке падения. Проба не создаёт реакции: удар решает SolveImpacts.
static bool OverLanding(const FPlan& P,const FSample& S,const GaitDynamics::FState& State)
{
    double Floor=State.Center.Z;
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K))
        {
            const auto& Site=S.Foot(K);
            if (Site.Normal.Z<.999) return false;
            Floor=FMath::Min(Floor,Site.Point.Z);
        }
    const double Gap=State.Center.Z-Floor-P.Radius;
    if (Gap<-.1) return false;
    const double G=100.*GaitDynamics::Gravity;
    const double V=State.Velocity.Z;
    const double Time=(V+FMath::Sqrt(V*V+2.*G*FMath::Max(0.,Gap)))/G;
    auto Deck=[&](FVector At)
    {
        FPatch Hit;
        return P.Probe(At,FVector(At.X,At.Y,Floor-1.),Hit) &&
            Hit.Normal.Z>=.999 && FMath::Abs(Hit.Point.Z-Floor)<.1;
    };
    return Deck(State.Center) && Deck(State.Center+FVector(State.Velocity.X,State.Velocity.Y,0.)*Time);
}

// Исполнимый аварийный шаг без заданной конечной позы. Сначала интегрируем
// скорости девяти тел, затем восстанавливаем геометрию секций. Вторая
// интеграция при публикации проверяет результат из живого состояния.
static bool InertiaStep(const FPlan& P,const FSample& A,FSample& B,double Dt,
    GaitDynamics::FState& State,GaitDynamics::FForces& Loads,
    const GaitDynamics::FForces* Command=nullptr,uint8 InterceptMask=0,int* BlockedTether=nullptr,
    double* FreeTime=nullptr)
{
    using namespace GaitDynamics;
    if (!(Dt>0.) || !Loads.Hands.Coupled) return false;
    const auto& Status=Conditions.FindChecked(P.Host);
    const auto Start=State;
    const auto Down=-FVector::UpVector*Gravity;
    FBeholderInertialHand Hands[8];
    uint8 Seated=0;
    // При гашении на захватах Pull задаёт желаемые усилия. Поле должно
    // компенсировать фактическую отдачу после ограничения тяги, включая
    // свободные кисти. Иначе малый остаточный момент разгоняет раскачку.
    const bool Damping=Command && !P.Suspension.IsEmpty() && !InterceptMask && !P.BankCatch;
    const bool BalanceField=!Status.Suppressed && !Status.Neutralized() && !A.Falling &&
        ((P.BankCatch && !P.FootDrive) || P.Coasting || Damping);
    auto Field=Command ? Command->Field : Loads.Field;
    if (P.Coasting && !Status.Suppressed && !Status.Neutralized() && A.Falling)
    {
        // Поле вернулось, но расчёт посадки ещё может быть недоступен.
        // Тормозим центр масс, а не только шар. На последнем подшаге
        // запрашиваем лишь оставшийся импульс, чтобы не развернуть падение.
        auto Momentum=State.Velocity*BodyMass;
        for (const auto& V:Loads.Hands.Velocity) Momentum+=V*HeadMass;
        Field.Supply(FVector::UpVector*Weight-Momentum*(.01/Dt),-State.Omega*(Inertia/Dt),FieldLimit);
    }
    if (Field.Spent>(Status.Suppressed ? 0. : FieldLimit)) return false;
    FWrench W=BalanceField ? FWrench{} : Field.Applied;
    W.Force+=Down*BodyMass;
    const double Rate=LegForceRate.GetValueOnGameThread();
    const bool Swinging=P.SwingRecovery() && !A.Falling && !Status.Neutralized() &&
        !InterceptMask && A.Count()==8 && FMath::CountBits(uint32(A.Missing)&255u)>=6;
    FVector PivotAxis,PivotMiddle;
    const bool Supported=Swinging && Status.Suppressed && LowerPivot(P,A,State.Center,PivotAxis,PivotMiddle) &&
        OverLanding(P,A,State);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        const auto Root=P.Roots[I]*A.Body;
        auto& H=Hands[K];
        H.Socket=Root.GetLocation();
        H.Reach=P.Limits[I]*(A.Points[I].Num()-1)*Root.GetScale3D().X;
        H.Position=P.HandAt(A,K);
        H.Anchored=K<A.Count() && A.Loaded(K);
        H.Velocity=Loads.Hands.Velocity[K];
        const auto Prior=Loads.Drive(K);
        // До нового плана опорные лапы сохраняют тягу. Свободные гасят
        // относительную скорость; сорванный захват уже не даёт реакции.
        const bool Reach=(InterceptMask&(1<<K))!=0;
        const bool Seat=A.Points[I].Last().IsZero() && !H.Anchored && !Reach;
        if (Seat) Seated|=1<<K;
        // Резерв внутри допуска решателя троса на преобразование мировой
        // хорды в локальные отрезки. Длину каждого проверяем строго.
        if (!H.Anchored && !Seat && !Reach) H.Reach-=1.e-8;
        const auto Drift=(H.Velocity-State.Velocity-(State.Omega^(H.Position-State.Center)))*.01;
        auto Goal=P.BankCatch && !H.Anchored && !Seat ?
            (Down+(H.Velocity*.01+FVector::UpVector)*10.)*HeadMass :
            Command && (H.Anchored || Reach) ? Command->Drive(K) :
            H.Anchored ? Prior : Seat ? FVector::ZeroVector :
            Command && (!P.Emergency || (!A.Falling && !Status.Neutralized())) ?
                (Down+H.Velocity*.12)*HeadMass : Drift*(6.*HeadMass);
        if (Swinging && !H.Anchored && !Seat)
        {
            // Над обрывом остановка кисти в мире разгоняет её относительно
            // падающего гнезда. Гасить именно этот ход; по мере сближения
            // выносить кисть наружу по своей стороне вращающегося корпуса.
            const auto Arm=H.Socket-State.Center;
            const auto Rest=Arm.GetSafeNormal()*FMath::Min(.4*H.Reach,(H.Position-H.Socket).Size());
            // Drift уже вычитает вращение в самой точке кисти.
            // Перенести скорость в точку желаемого выноса ровно один раз.
            const auto Error=(H.Position-H.Socket-Rest)*.01;
            const auto Relative=Drift+(State.Omega^Error);
            // Если пара уже под шаром и вылета хватает для торможения,
            // поддержать вес кисти и гасить её скорость в мире. Пружина
            // к вращающемуся гнезду здесь продолжала разгонять маятник
            // даже после удара оболочки о пол.
            const auto Speed=H.Velocity-State.Velocity-(State.Omega^Arm);
            const double Slack=H.Reach-(H.Position-H.Socket).Size();
            if (Supported && Rate>0. && Slack>Speed.Size()*(1./12.+Prior.Size()/Rate))
                Goal=(Down+H.Velocity*.12)*HeadMass;
            else
                Goal=(Relative*12.+Error*36.)*HeadMass;
            // На предельном вылете поперечная скорость V поворачивает
            // хорду с частотой V/L. Оставить половину темпа на изменение
            // величины тяги, чтобы успевать поворачивать её вместе с хордой.
            // Используем полную скорость: до натяжения часть продольного
            // хода также может перейти в поперечный при ударе.
            if (Speed.Size()>0.) Goal=Goal.GetClampedToMaxSize(.5*Rate*H.Reach/Speed.Size());
            // При встречном ходе кисти и гнезда плечо может расти быстрее,
            // чем привод сбрасывает тягу. Повернуть её в сторону увеличения
            // запаса Fмакс(F)−|F|, не дожидаясь исчерпания усилия.
            if (Rate>0. && Prior.Size()>Rate*Dt && H.Reach>0.)
            {
                const auto Ray=H.Position-H.Socket;
                const double Lead=FMath::Max(Dt,.25*Prior.Size()/Rate);
                const auto Future=(Ray+Speed*Lead).GetClampedToMaxSize(H.Reach);
                const auto Unit=Prior.GetSafeNormal();
                const auto Side=FVector::VectorPlaneProject(Ray,Unit);
                const double Peak=FMath::Max(Side.Size(),(Future^Unit).Size());
                const double Full=LegLimit*Status.Health[I];
                if (Prior.Size()+Rate*Dt>Full*(1.-Peak/H.Reach))
                    Goal=Side.GetSafeNormal()*((Ray|Unit)*Full/H.Reach);
            }
        }
        if (P.Emergency && P.LowerStep && P.LowerStep->Foot==K && !H.Anchored && !Seat &&
            !A.Falling && !Status.Neutralized())
        {
            // Поднять кончики над уцелевшей кромкой, погасить боковой
            // ход, затем опустить до фактического контакта в LowerGrip.
            // Привод тянет корпус; на кисть действует обратная сила.
            const auto& Step=*P.LowerStep;
            auto Target=Step.Site.Head();
            Target.Z=FMath::Lerp(Target.Z-1.,Step.ClearanceZ,Smooth(((Target-H.Position).Size2D()-.5)/2.5));
            const auto Accel=((Target-H.Position)*100.-H.Velocity*20.).GetClampedToMaxSize(600.);
            Goal=(Down-Accel*.01)*HeadMass;
        }
        const bool OnShell=P.Coasting && A.Falling && Loads.Contact.Force.Z>0.;
        if (OnShell && !H.Anchored && !Seat && !Reach && !Status.Neutralized())
        {
            // Оболочка уже приняла удар. Сначала подхватить вес свободных
            // кистей, включая лежащие на полу, и погасить их остаточный ход.
            // Прижим к полу снимается самим решателем односторонних связей.
            Goal=(Down+H.Velocity*(.01*FMath::Min(12.,1./Dt)))*HeadMass;
        }
        else if (P.Coasting && A.Falling && !Status.Neutralized() && !H.Anchored && !Seat && !Reach)
        {
            // После срыва нагруженной диагонали кисти могут достичь полного
            // вылета раньше, чем привод снимет распор. Трос сам погасит
            // удаление, но не встречный взмах. В первую очередь направить
            // оставшуюся тягу вдоль лапы и затормозить поперечный ход.
            const auto Axis=(H.Position-H.Socket).GetSafeNormal();
            const double Push=FMath::Max(0.,-(Prior|Axis));
            if (Push>0. && (Goal|Axis)>-.9*Push) Goal-=Axis*(.9*Push+(Goal|Axis));
        }
        H.Drive=Prior+(Goal-Prior).GetClampedToMaxSize(Rate*Dt);
        auto CapacityAt=[&](FVector Drive)
        {
            return Status.Health[I]*GaitDynamics::Capacity(A.Points[I],P.Limits[I]*(A.Points[I].Num()-1),
                Root.GetRotation().UnrotateVector(Drive));
        };
        if (H.Drive.Size()>CapacityAt(H.Drive)+1.e-6 ||
            (P.BankCatch && H.Drive.Size()>.99*CapacityAt(H.Drive)))
        {
            H.Drive=Prior.GetClampedToMaxSize(FMath::Max(0.,Prior.Size()-Rate*Dt));
            if (H.Drive.Size()>CapacityAt(H.Drive)+1.e-6) return false;
        }
        W.Add(((H.Anchored ? H.Socket : H.Position)-State.Center)*.01,H.Drive);
        if (!H.Anchored) H.Velocity+=(Down-H.Drive/HeadMass)*(100.*Dt);
    }
    if (BalanceField)
    {
        // При потере опоры тяга ещё передаётся шару, но плечо теперь
        // до свободной кисти. Компенсировать фактический момент после
        // ограничения приводов, а не момент прежней опорной реакции.
        auto Predicted=W;
        for (int K=0;K<8;++K)
            if (Seated&(1<<K))
                Predicted.Add((Hands[K].Socket-State.Center)*.01,Down*HeadMass-Hands[K].Drive);
        const double Brake=FMath::Min(10.,1./Dt);
        Field.Supply(-Predicted.Force-State.Velocity*(.01*BodyMass*Brake),
            -Predicted.Torque-State.Omega*(Inertia*Brake),FieldLimit);
        W.Force+=Field.Applied.Force;
        W.Torque+=Field.Applied.Torque;
    }
    State.Velocity+=W.Force*(100.*Dt/BodyMass);
    State.Omega+=W.Torque*(Dt/Inertia);
    Tether::FGuides Guides;
    Tether::FSeatGuides Internal;
    FVector Wrist[8]{};
    if (Seated && (P.Coasting || !P.Suspension.IsEmpty()))
        Internal.Find(P,A,MakeArrayView(Hands),Seated);
    for (int K=0;K<A.Count();++K)
    {
        auto& H=Hands[K];
        if (!H.Anchored) continue;
        H.Reach-=1.e-8;
        const auto End=State.Center+State.Velocity*Dt+
            FQuat::MakeFromRotationVector(State.Omega*Dt).RotateVector(H.Socket-State.Center);
        if (P.SwingRecovery())
        {
            // И прямая, и обход заканчиваются у основания последней
            // секции. Сама секция не может отдать неиспользованную
            // длину предыдущим. Кисть неподвижна в мире.
            const int I=FSample::Slot(K);
            const double Link=P.Limits[I]*(P.Roots[I]*A.Body).GetScale3D().X;
            const auto Axis=A.Foot(K).Rotation.GetAxisZ();
            Wrist[K]=Axis*WristSpan(H.Position-End,Axis,Link);
            H.Position-=Wrist[K];
            H.Reach-=Link;
        }
        Guides.Find(P,A,K,H,End);
    }
    auto* Path=Guides.Mask ? Guides.Path : nullptr;
    auto* Applied=Path ? Guides.Applied : nullptr;
    ConstrainHands(MakeArrayView(Hands),State.Center,State.Velocity,State.Omega,Dt,Seated,Path,Applied);
    FForces Out;
    B=A;
    B.TailHands.Reset();
    for (int K=0;K<A.Count();++K)
    {
        auto& H=Hands[K];
        if (H.Anchored || (Seated&(1<<K))) continue;
        FAnchor Site;
        if ((P.BankCatch || (P.Emergency && !Status.Neutralized() && Status.Health[FSample::Slot(K)]>0.)) &&
            LowerGrip(P,A,K,Dt,H,Site,Out))
        {
            B.Missing&=~(1<<K);
            B.Foot(K)=Site;
            H.Anchored=true;
        }
    }
    if (!SolveImpacts(P,A,Dt,State,MakeArrayView(Hands),Seated,Out,FreeTime,Path,Applied,Internal.Mask)) return false;
    State.Center+=State.Velocity*Dt;
    State.Orientation=(FQuat::MakeFromRotationVector(State.Omega*Dt)*State.Orientation).GetNormalized();
    B.InterceptMask=InterceptMask;
    B.OpenBeforeLoad=B.MidSwing=B.Ballistic=false;
    B.VerticalThrust=0;
    B.Seconds=Dt;
    B.Swing=B.Partner=INDEX_NONE;
    B.Falling=true;
    P.Orient(B,State.Orientation,State.Center);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        auto& H=Hands[K];
        const auto Frame=P.Roots[I]*B.Body;
        H.Socket=Internal.Mask&(1<<K) ? Frame.TransformPosition(Internal.Local[K]) : Frame.GetLocation();
        if (H.Anchored) { B.Falling=false; continue; }
        H.Position=Seated&(1<<K) ? H.Socket : H.Position+H.Velocity*Dt;
        if ((H.Position-H.Socket).Size()>H.Reach+1.e-6)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Coast reach slot %d excess %.8f"),I,(H.Position-H.Socket).Size()-H.Reach);
            return false;
        }
        if (K>=B.Count()) continue;
        B.Missing|=1<<K;
        auto& Foot=B.Foot(K);
        Foot.Tripod=false;
        Foot.Point+=H.Position-Foot.Head();
        if (Seated&(1<<K)) Foot.Rotation=(P.Roots[I]*B.Body).GetRotation()*B.Last[I];
    }
    ConstrainHands(MakeArrayView(Hands),State.Center,State.Velocity,State.Omega,0.,Seated,Path);
    B.Guided=0;
    // MOV-04 остаётся для неподтверждённого огибания. Импульс по хорде
    // сквозь твёрдое тело применять нельзя.
    for (int K=0;K<A.Count();++K)
    {
        const auto& H=Hands[K];
        if (Internal.Mask&(1<<K))
        {
            if (!Tether::Shape(P,B,K,H,H.Socket)) return false;
            continue;
        }
        if (!A.Loaded(K)) continue;
        const int Slot=FSample::Slot(K);
        if (Guides.Mask&(1<<K))
        {
            FVector Point;
            if (Guides.Path[K].Path(H.Socket,H.Position,Point)>0.)
            {
                if (Guides.Fit(P,B,K,H,Dt,Out)) continue;
                if (BlockedTether) *BlockedTether=Slot;
                return false;
            }
            if (!Guides.Path[K].EdgeImpulse.IsNearlyZero(1.e-10) ||
                !Guides.Path[K].LowerImpulse.IsNearlyZero(1.e-10)) return false;
        }
        if (H.TensionImpulse<=0.) continue;
        const auto StartSocket=(P.Roots[Slot]*A.Body).GetLocation();
        auto* World=P.Host->GetWorld();
        // При выходе за касательную в начале подшага непрямая ветвь
        // уже проверена Find. Импульс по свободной хорде возможен только
        // после распрямления; импульс на ребре выше исключён отдельно.
        const bool Opened=(Guides.Mask&(1<<K)) &&
            Guides.Path[K].Unwrapped(StartSocket,H.Socket,H.Position);
        if ((!Opened && World->LineTraceTestByChannel(StartSocket,H.Position,ECC_Visibility,P.ContactQuery)) ||
            World->LineTraceTestByChannel(H.Socket,H.Position,ECC_Visibility,P.ContactQuery))
        {
            if (BlockedTether) *BlockedTether=Slot;
            return false;
        }
    }
    for (int K=0;K<A.Count();++K)
        if (!Wrist[K].IsZero()) Hands[K].Position=P.HandAt(A,K);
    const bool Fitted=Arrest::Fit(P,A,B,P.SwingRecovery());
    if (!Fitted || P.SwingRecovery())
    {
        // Изначальный изгиб мог исчерпать длину одной секции, хотя
        // запас общей длины ещё есть. Перераспределяем его между
        // внутренними звеньями, оставив последнюю касательную у кисти.
        for (int K=0;K<B.Count();++K)
        {
            if ((Seated|InterceptMask|B.Guided)&(1<<K)) continue;
            const int I=FSample::Slot(K);
            const auto Root=P.Roots[I]*B.Body;
            auto& Chain=B.Points[I];
            const auto& Seed=A.Points[I];
            const int N=Chain.Num()-1;
            if (Fitted && (Wrist[K].IsZero() || (Chain[N-1]-Seed[1]).Size()<=(N-3)*P.Limits[I])) continue;
            Chain[N]=Root.InverseTransformPosition(Hands[K].Position);
            B.Last[I]=(Root.GetRotation().Inverse()*B.Foot(K).Rotation).GetNormalized();
            Chain[N-1]=Chain[N]-B.Last[I].GetAxisZ()*(Seed[N]-Seed[N-1]).Size();
            if (!Wrist[K].IsZero() && ExtendGrip(Chain,Seed,B.Last[I].GetAxisZ(),P.Limits[I])) continue;
            if (FitBow(Chain,Seed,P.Limits[I])) continue;
            if (Hands[K].Anchored || !FitBow(Chain,Seed,P.Limits[I],true))
            {
                const auto Axis=B.Last[I].GetAxisZ();
                const auto Base=Chain[N]-Axis*WristSpan(Chain[N],Axis,P.Limits[I]);
                UE_LOG(LogTemp,Verbose,TEXT("Coast span slot %d reach %.10f of %.10f held %d room %.12g solved %.12g wrist %.9f impulse %.9f"),
                    I,Chain[N].Size(),N*P.Limits[I],Hands[K].Anchored,(N-1)*P.Limits[I]-Base.Size(),
                    Hands[K].Reach-(Hands[K].Position-Wrist[K]-Hands[K].Socket).Size(),Wrist[K].Size(),Hands[K].TensionImpulse);
                return false;
            }
            const auto Axis=(Chain[N]-Chain[N-1]).GetSafeNormal();
            if (Axis.IsZero()) return false;
            B.Last[I]=(FQuat::FindBetweenNormals(B.Last[I].GetAxisZ(),Axis)*B.Last[I]).GetNormalized();
            B.Foot(K).Rotation=Root.GetRotation()*B.Last[I];
        }
    }
    Out.Field=Field;
    Out.Hands.Coupled=true;
    Out.Total.Force=(State.Velocity-Start.Velocity)*(.01*Mass/Dt)-Down*Mass;
    Out.Total.Torque=(State.Omega-Start.Omega)*(Inertia/Dt);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        const auto Root=P.Roots[I]*B.Body;
        const auto& H=Hands[K];
        Out.Hands.Velocity[K]=H.Velocity;
        Out.Hands.Inertial[K]=(H.Velocity-Loads.Hands.Velocity[K])*(.01*HeadMass/Dt);
        Out.Hands.Tension[K]=H.TensionImpulse;
        if (H.Anchored && K<A.Count() && A.Loaded(K))
        {
            Out.Feet[K]=H.Drive-Down*HeadMass+H.SupportImpulse/Dt;
            if (Out.Feet[K].Size()>MaterialLoad(P,B.Foot(K))) return false;
        }
        // Выделяем импульс связи из полной передачи на гнездо.
        const auto Link=Out.Drive(K)-H.Drive;
        if (Seated&(1<<K)) Out.Hands.Seat[K]=Link;
        else Out.Hands.Passive[K]=Link;
        if (!(InterceptMask&(1<<K)) && H.Drive.Size()>Status.Health[I]*GaitDynamics::Capacity(B.Points[I],P.Limits[I]*(B.Points[I].Num()-1),
            Root.GetRotation().UnrotateVector(H.Drive))+1.e-6)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Coast cap slot %d drive %.4f %s root %s hand %s guided %d cap %.4f"),I,
                H.Drive.Size(),*H.Drive.ToString(),*H.Socket.ToString(),*H.Position.ToString(),B.Guided,
                Status.Health[I]*GaitDynamics::Capacity(B.Points[I],P.Limits[I]*(B.Points[I].Num()-1),
                    Root.GetRotation().UnrotateVector(H.Drive)));
            return false;
        }
    }
    Loads=Out;
    return true;
}

// При уточнении времени удара каждый раз заново рассчитываем тягу,
// импульсы связей и путь всех девяти тел. В маршрут идёт фактический dt;
// CommitChecked повторяет ровно этот подшаг без нового дробления.
static bool InertiaSlice(const FPlan& P,const FSample& A,FSample& B,double Dt,
    GaitDynamics::FState& State,GaitDynamics::FForces& Loads,
    const GaitDynamics::FForces* Command,int& BlockedTether)
{
    const auto Start=State;
    for (int Pass=0;Pass<12;++Pass)
    {
        double FreeTime=0.;
        State=Start;
        if (InertiaStep(P,A,B,Dt,State,Loads,Command,0,&BlockedTether,&FreeTime)) return true;
        if (!(FreeTime>0. && FreeTime<Dt)) break;
        Dt=FreeTime;
    }
    State=Start;
    return false;
}
