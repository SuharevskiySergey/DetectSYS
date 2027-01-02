// Последний исполнитель не требует ни конечного состояния, ни готового
// прогноза. Сначала ему передаётся фактическая поза, затем каждый тик
// интегрируется только уже наступившее физическое время.
#if WITH_DEV_AUTOMATION_TESTS
static TAutoConsoleVariable<int32> BypassForecast(TEXT("beholder.TestNoForecast"),0,
    TEXT("Automation: 1 deny both recovery forecasts, 2 also interrupt the current surface window."));
#endif

static bool EnterEmergency(AActor* Body,FPlan& Source)
{
    if (!Source.Effort.Hands.Coupled || Body->GetWorld()->bIsTearingDown ||
        IndexOf(Body,"GaitCommandSerial")!=Source.Serial ||
        !Body->GetActorTransform().Equals(Source.Route[Source.Cursor].Body,1.e-6) ||
        Flag(Body,"BodyShiftSaved")) return false;
    if (Source.Emergency && Source.Running && Source.Live(Body,false))
    {
        auto Order=Conditions.FindChecked(Body).Order;
        if (Order && Order->Method=="Physics")
        {
            Order->Reconsider=false;
            return true;
        }
    }
    auto P=From(Source);
    if (!P) return false;
    auto& S=P->Route[0];
    for (int K=0;K<S.Count();++K) if (!S.Loaded(K)) S.Missing|=1<<K;
    S.Falling=!Holds(S);
    P->Emergency=P->Coasting=P->Prescribed=true;
    P->End=S.Body;
    auto Order=MakeShared<FMotionOrder>();
    Order->Started=P->Simulated;
    Order->Method="Physics";
    Order->Recovering=true;
    Install(Body,P,Order);
    UE_LOG(LogTemp,Display,TEXT("Live physics at %s, grips %d"),*P->Dynamics.Center.ToString(),Holds(S));
    return true;
}

static bool ResumeBank(AActor* Body,FPlan& P)
{
    if (!P.Emergency || !P.Live(Body) || Holds(P.Route[P.Cursor])!=4) return false;
    auto& Status=Conditions.FindChecked(Body);
    auto* Nav=Status.Order ? Status.Order->Navigator.Get() : nullptr;
    auto* Goal=P.Target.Get();
    if (Status.Neutralized() || !Nav || !Goal || !Flag(Nav,"Active") || IndexOf(Nav,"Phase")!=0 ||
        ObjectField<AActor>(Nav,"CommandHost")!=Body || ObjectField<AActor>(Nav,"CommandGoal")!=Goal ||
        !Goal->GetActorTransform().Equals(P.Intent,.001) || !P.CatchBank(FVector::ZeroVector,Nav)) return false;
    const auto Interrupted=Status.Order->Interrupted;
    if (Interrupted)
    {
        Interrupted->GroundPreview.Reset();
        Interrupted->NextGround.Reset();
        Interrupted->Method="Walk";
    }
    Status.Order=Interrupted;
    UE_LOG(LogTemp,Display,TEXT("Live physics: returning four grips to navigator at %s"),*P.Dynamics.Center.ToString());
    return true;
}

// При потере одного кончика два других могут остаться над верхним
// настилом. Направляем свободную кисть в просвет со стороны срыва.
// Это лишь цель регулятора, не захват и не прогноз движения корпуса.
static void FindLowerStep(FPlan& P,const FSample& A)
{
    const auto& Status=Conditions.FindChecked(P.Host);
    if (A.Count()!=4 || Holds(A)!=3 || Status.Neutralized() || A.Up().Z<.98)
    {
        P.LowerStep.Reset();
        return;
    }
    int K=0;
    while (A.Loaded(K)) ++K;
    const auto& Wrist=A.Foot(K);
    if (P.LowerStep && P.LowerStep->Foot==K && Status.Health[FSample::Slot(K)]>0. &&
        P.Current(P.LowerStep->Site)) return;
    P.LowerStep.Reset();
    if (!Wrist.Tripod || Wrist.Grip>0. || Wrist.Contoured || Wrist.Rotation.GetAxisZ().Z>-.9999 ||
        Status.Health[FSample::Slot(K)]<=0.) return;
    FVector Gap=FVector::ZeroVector;
    int Lost=0;
    for (const auto& Tip:Wrist.Claws)
        if (!P.PatchCurrent(Tip)) { Gap+=Tip.Point-Wrist.Point; ++Lost; }
    if (!Lost || Lost==3 || Gap.IsNearlyZero()) return;
    const auto Up=FVector::UpVector;
    const auto Toward=Gap.GetSafeNormal2D();
    auto Lift=Wrist;
    Lift.Point+=Up*2.;
    if (!P.ClawsClear(Wrist,Lift)) return;
    for (double D:{4.,8.,12.,16.,20.,24.,32.,40.})
    for (const auto Dir:{Toward,FVector::ForwardVector,-FVector::ForwardVector,FVector::RightVector,-FVector::RightVector})
    {
        if ((Dir|Toward)<.25) continue;
        const auto X=Wrist.Point+Dir*D;
        FAnchor Hit;
        if (!P.Probe(X+Up*3.,X-Up*24.,Hit) || Hit.Normal.Z<.99999 || Hit.Point.Z>=Wrist.Point.Z-.1 ||
            !P.Plant(Wrist,Hit) || !Hit.Angles.Equals(Wrist.Angles,.001) || !P.Current(Hit)) continue;
        auto Over=Hit;
        Over.Point.Z+=Lift.Head().Z-Over.Head().Z;
        if (!P.ClawsClear(Lift,Over) || !P.ClawsClear(Over,Hit)) continue;
        P.LowerStep=FPlan::FLowerStep{Hit,K,Lift.Head().Z};
        UE_LOG(LogTemp,Display,TEXT("Live physics: lower tripod slot %d offset %s"),
            FSample::Slot(K),*(Hit.Head()-Wrist.Head()).ToString());
        return;
    }
}

static bool EmergencyBatch(AActor* Body,FPlan& P,FMotionOrder& Order)
{
    if (!P.Live(Body,false)) return false;
    // Если опора исчезла между двумя ударами, оставить полученный
    // импульс, но снять реакцию до расчёта следующего подшага.
    auto Start=P.Route[P.Cursor];
    for (int K=0;K<Start.Count();++K)
    {
        if (!Start.Loaded(K) || P.Current(Start.Foot(K))) continue;
        Start.Missing|=1<<K;
        const auto Arm=(P.Roots[FSample::Slot(K)]*Start.Body).GetLocation()-P.Dynamics.Center;
        P.Effort.LoseGrip(K,Arm*.01,(P.HandAt(Start,K)-P.Dynamics.Center)*.01);
    }
    Start.Falling=!Holds(Start);
    FindLowerStep(P,Start);
    P.Cursor=0;
    P.Route.Reset();
    P.Route.Add(MoveTemp(Start));
    Begin(P);
    P.Suspension.Reset();
    P.Suspension.Add(P.Effort);
    const auto& Status=Conditions.FindChecked(Body);
    FSweepBatch Sweep;
    auto State=P.Dynamics;
    auto Forces=P.Effort;
    double Spent=0.;
    int Tether=INDEX_NONE;
    // Не упираться в единственный квант 1/240 с. При тесном зазоре
    // уменьшить шаг и повторить из тех же скоростей, без проекции тела.
    while (P.Credit-Spent>1.e-8 && P.Route.Num()<=96)
    {
        const auto& A=P.Route.Last();
        auto Command=Forces;
        double Step=FMath::Min(1./240.,P.Credit-Spent);
        const int Count=Holds(A);
        if (Count && Count<=2 && !Status.Neutralized())
            Command=Suspension::Pull(P,A,State,Forces,Step);
        else if (Count && !Status.Neutralized())
        {
            // Управление задаёт только цель тяги. Гравитацию, скорость
            // набора, реальный отклик свободных кистей и связи решает InertiaStep.
            FForces Brake;
            const auto Force=FVector::UpVector*Weight-(State.Velocity*.01).GetClampedToMaxSize(2.)*Mass;
            const auto Torque=-State.Omega*Inertia;
            if (P.Coupled(A,A,{Force,Torque},{},Brake,0,&Forces))
            {
                Command=MoveTemp(Brake);
                Command.Field=Forces.Field;
            }
            else Command=Suspension::Pull(P,A,State,Forces,Step);
        }
        bool Accepted=false,Boundary=false;
        // Если тормозной вектор несовместим с новым плечом или нагрузкой
        // на захват, проверить также движение с прежней тягой и её плавным
        // снижением. Ни один из вариантов не снимает сам захват.
        const double FullStep=Step;
        const int Modes=Count && !Status.Neutralized() ? 3 : 1;
        for (int Mode=0;Mode<Modes && !Accepted;++Mode)
        {
            if (Mode==1) Command=Forces;
            if (Mode==2)
            {
                Command=FForces{};
                for (int K=0;K<A.Count();++K)
                    if (A.Loaded(K)) Command.Feet[K]=FVector::UpVector*HeadWeight;
            }
            Step=FullStep;
            for (int Split=0;Split<=8;++Split,Step*=.5)
            {
                auto Predicted=State;
                auto Loads=Forces;
                FSample B;
                // Буферы общие, но причину отказа берём только из
                // текущей пробы, в том числе если до Clear не дошли.
                Sweep.Obstruction=nullptr;
                Sweep.Slot=INDEX_NONE;
                Sweep.Conflict=0;
                Tether=INDEX_NONE;
                if (!InertiaSlice(P,A,B,Step,Predicted,Loads,&Command,Tether)) continue;
                if (!ClearDrift(P,A,B,Sweep,Loads))
                {
                    Edge::FPlanner Rig(P,true);
                    const bool Rim=Count && Suspension::Rim(Rig,A,Suspension::Pivot(A,State.Center));
                    if (!Suspension::Fit(P,A,B,Rim ? &Rig : nullptr) || !ClearDrift(P,A,B,Sweep,Loads)) continue;
                    bool Valid=true;
                    for (int K=0;K<B.Count();++K)
                    {
                        const int I=FSample::Slot(K);
                        const auto Arm=P.Roots[I]*B.Body;
                        const auto F=Loads.Drive(K);
                        Valid&=F.Size()<=Status.Health[I]*GaitDynamics::Capacity(B.Points[I],
                            P.Limits[I]*(B.Points[I].Num()-1),Arm.GetRotation().UnrotateVector(F))+1.e-6;
                    }
                    if (!Valid)
                    {
                        Sweep.Block(TEXT("превышено усилие после изменения изгиба"));
                        continue;
                    }
                }
                Boundary=!Loads.Impacts.IsEmpty() || A.Missing!=B.Missing;
                P.RatesOfBody.Add({Predicted.Velocity,Predicted.Omega});
                P.Suspension.Add(Command);
                Spent+=B.Seconds;
                P.Route.Add(MoveTemp(B));
                State=Predicted;
                Forces=MoveTemp(Loads);
                Accepted=true;
                break;
            }
        }
        if (!Accepted || Boundary) break;
    }
    if (Tether>=0 && Spent+1.e-8<P.Credit) Remind(Body,EMoveLimit::WrappedTether,
        TEXT("Прямой трос перекрыт. Нужен расчёт огибания"),Tether);
    if (Spent<=0.)
    {
        // Нулевой ход у границы допустим только с проверенными постоянными
        // реакциями. Свободное падение и удар этой веткой не обслуживаются.
        if (HoldBalance(P))
        {
            Order.Scheduled=P.Simulated-Order.Started;
            Order.Reconsider=true;
            return true;
        }
        UE_LOG(LogTemp,Warning,TEXT("Live physics constraint at %s slot %d pair 0x%02x: %s"),*P.Dynamics.Center.ToString(),
            Sweep.Slot,Sweep.Conflict,Sweep.Obstruction ? Sweep.Obstruction : TEXT("усилие или связь"));
        if (Sweep.Conflict || Sweep.Slot>=0)
        {
            const auto& Here=P.Route[0];
            for (int K=0;K<Here.Count();++K)
            {
                const int I=FSample::Slot(K);
                if (!(Sweep.Conflict&(1<<I)) && Sweep.Slot!=I) continue;
                const auto Frame=P.Roots[I]*Here.Body;
                UE_LOG(LogTemp,Verbose,TEXT("Drift peer %d held %d root %s eye %s velocity %s tension %.6f"),I,
                    Here.Loaded(K),*Frame.GetLocation().ToString(),*P.HandAt(Here,K).ToString(),
                    *P.Effort.Hands.Velocity[K].ToString(),P.Effort.Hands.Tension[K]);
                for (int J=0;J<Here.Points[I].Num();++J)
                    UE_LOG(LogTemp,Verbose,TEXT("Peer point %d.%d %s radius %.6f"),I,J,
                        *Frame.TransformPosition(Here.Points[I][J]).ToString(),J==40 ? P.Eyes[I] :
                        Frame.GetScale3D().X*GaitFilm::ShaftRadius(P.Widths[I],Here.Points[I][J].Size()));
            }
        }
        P.Obstructed=Sweep.Slot;
        return false;
    }
    P.End=P.Route.Last().Body;
    P.Checked=P.TimedThrough=P.Route.Num()-1;
    P.TimedForceRate=LegForceRate.GetValueOnGameThread();
    P.Credit-=Spent;
    const double Before=P.Simulated;
    if (!P.CommitChecked(Body,P.Checked))
    {
        P.Credit+=Spent-(P.Simulated-Before);
        return false;
    }
    Order.Scheduled=P.Simulated-Order.Started;
    Order.Reconsider=true;
    return true;
}

static bool AdvanceEmergency(AActor* Body,FPlan& P,FMotionOrder& Order,double Dt)
{
    P.Credit+=Dt;
    for (int Batch=0;Batch<96 && P.Credit>1.e-8;++Batch)
    {
        const double Before=P.Simulated;
        if (!EmergencyBatch(Body,P,Order)) return false;
        if (P.Simulated==Before || Plans.FindRef(Body).Get()!=&P) break;
    }
    return true;
}
