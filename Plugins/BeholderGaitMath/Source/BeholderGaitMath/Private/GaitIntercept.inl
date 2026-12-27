// Нижняя оценка времени по вылету и доступному рывку. Реальный путь
// вдоль дуги проверяем с учётом вращения, усилия и скорости каждой кисти.
static double CatchTime(const FPlan& P,int Catch,const FHook* Hooks)
{
    double Seconds=0.;
    const double Rate=LegForceRate.GetValueOnGameThread();
    for (int K=0;K<8;++K)
    {
        if (!(Catch&(1<<K))) continue;
        const auto Ray=Hooks[K].Site.Head()-P.HandAt(P.Route[0],K);
        const auto Speed=P.Effort.Hands.Velocity[K];
        const auto Initial=P.Effort.Drive(K)+FVector::UpVector*HeadWeight;
        const double Jerk=Rate/HeadMass;
        const double Brake=FMath::Sqrt(2.*Speed.Size()*.01/Jerk);
        const double T=FMath::Pow(32.*Ray.Size()*.01/Jerk,1./3.);
        Seconds=FMath::Max3(Seconds,T,Brake+Initial.Size()/Rate);
    }
    return Seconds;
}

// Для перехвата проверяем силу, которая приведёт реальное навершие
// к следующей точке дуги за один шаг. Изменение тяги ограничивается
// в InertiaStep. Если кисть отстаёт, пробуем более долгий перелёт.
static bool Intercept(FPlan& P,Edge::FPlanner& Rig,const FSample& Base,const FHook* Hooks,
    int Catch,int J,int Contact,double Dt,FState& State,FForces& Loads,FForces& Command,FSample& S)
{
    const auto& A=P.Route.Last();
    auto End=State;
    End.Advance(Command.Total,Dt);
    const double U=FMath::Min(1.,double(J)/(Contact-1));
    for (int Pass=0;Pass<6;++Pass)
    {
        auto Target=A;
        P.Orient(Target,End.Orientation,End.Center);
        for (int K=0;K<A.Count();++K)
        {
            if (!(Catch&(1<<K))) continue;
            if (!Hooks[K].Reach(Rig,Base,Target,K,U)) return false;
            const auto Speed=(P.HandAt(Target,K)-P.HandAt(A,K))/Dt;
            Command.Feet[K]=(Loads.Hands.Velocity[K]-Speed)*(.01*HeadMass/Dt);
        }
        End=State;
        auto Trial=Loads;
        if (!InertiaStep(P,A,S,Dt,End,Trial,&Command,Catch)) return false;
        bool Ready=true;
        for (int K=0;K<S.Count();++K)
        {
            if (!(Catch&(1<<K))) continue;
            const auto Where=S.Foot(K).Head();
            if (!Hooks[K].Reach(Rig,Base,S,K,U)) return false;
            if (!Where.Equals(S.Foot(K).Head(),1.e-8)) Ready=false;
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*S.Body;
            const auto Drive=Trial.Drive(K);
            if (Drive.Size()>Conditions.FindChecked(P.Host).Health[I]*
                GaitDynamics::Capacity(S.Points[I],P.Limits[I]*(S.Points[I].Num()-1),
                    Frame.GetRotation().UnrotateVector(Drive))+1.e-6) return false;
            if (J<Contact) { S.Missing|=1<<K; S.Foot(K).Tripod=false; }
            else if (!Trial.Hands.Velocity[K].IsNearlyZero(1.e-5)) return false;
        }
        if (!Ready) continue;
        S.OpenBeforeLoad=J==Contact-1;
        S.InterceptMask=Catch;
        State=End;
        Loads=Trial;
        return true;
    }
    return false;
}

static bool PredictSwing(FPlan& P,Edge::FPlanner& Rig,const FHook* Hooks,int Catch,
    bool Sheet,int Count,double Time)
{
    Begin(P);
    P.Suspension.Reset();
    FState State=P.Dynamics;
    FForces Loads=P.Effort;
    P.Suspension.Add(Loads);
    const int Contact=Catch ? FMath::Max(3,1+FMath::CeilToInt(Time*240.)) : 0;
    const int Horizon=!Catch && Count<=2 && Sheet ? 32 : 48;
    FSweepBatch Batch;
    int BlockedTether=INDEX_NONE;
    for (int J=1;J<=Contact+Horizon;++J)
    {
        const double Dt=J<=Contact ? Time/(Contact-1) : 1./240.;
        const auto& A=P.Route.Last();
        auto Command=Pull(P,A,State,Loads,Dt);
        FSample S;
        bool Fits=J<=Contact ? Intercept(P,Rig,P.Route[0],Hooks,Catch,J,Contact,Dt,State,Loads,Command,S)
            : InertiaSlice(P,A,S,Dt,State,Loads,&Command,BlockedTether);
        if (Fits)
        {
            S.Arrest=true;
            S.ExitVelocity=State.Velocity;
            if (!ClearDrift(P,A,S,Batch,Loads))
            {
                Fits=Fit(P,A,S,Sheet ? &Rig : nullptr) && P.Clear(A,S,Batch,true);
                for (int K=0;Fits && K<S.Count();++K)
                {
                    const int I=FSample::Slot(K);
                    const auto Frame=P.Roots[I]*S.Body;
                    const auto Drive=Loads.Drive(K);
                    Fits=Drive.Size()<=Conditions.FindChecked(P.Host).Health[I]*
                        GaitDynamics::Capacity(S.Points[I],P.Limits[I]*(S.Points[I].Num()-1),
                            Frame.GetRotation().UnrotateVector(Drive))+1.e-6;
                }
            }
        }
        if (!Fits)
        {
            if (!Catch) UE_LOG(LogTemp,Verbose,TEXT("Suspension blocked step %d/%d catch %d slot %d %s"),
                J,Contact,Catch,Batch.Slot,Batch.Obstruction ? Batch.Obstruction : TEXT("dynamics"));
            if (J<=Contact) return false;
            break;
        }
        P.RatesOfBody.Add({State.Velocity,State.Omega});
        P.Route.Add(MoveTemp(S));
        // При повторной интеграции команда — достигнутая тяга приводов.
        // Для проверки покоя нужен полный результат, включая отдачу кистей.
        P.Suspension.Add(Loads);
    }
    if (P.Route.Num()<2) return false;
    // До перехвата отбрасывается вся проба. После него укороченный
    // проверенный участок принимается и требует нового прогноза.
    if (BlockedTether>=0)
        Remind(P.Host.Get(),EMoveLimit::WrappedTether,
            TEXT("прямой трос перекрыт. Прогноз раскачки сокращён до препятствия"),BlockedTether);
    P.TimedThrough=P.Checked=P.Route.Num()-1;
    P.TimedForceRate=LegForceRate.GetValueOnGameThread();
    P.End=P.Route.Last().Body;
    return true;
}

static bool Swing(FPlan& P,ECatch Mode)
{
    const auto& Base=P.Route[0];
    const int Count=Holds(Base);
    if (!Count || !P.Effort.Hands.Coupled || !(LegForceRate.GetValueOnGameThread()>0.)) return false;
    const auto At=Pivot(Base,P.Dynamics.Center);
    Edge::FPlanner Rig(P,true);
    int Anchor=0;
    while (!Base.Loaded(Anchor)) ++Anchor;
    const bool Sheet=Rim(Rig,Base,Count>2 ? Base.Foot(Anchor).Point : At);
    FHook Hooks[8];
    if (Mode==ECatch::None) return PredictSwing(P,Rig,Hooks,0,Sheet,Count,0.);
    if (!Sheet || Count>4) return false;
    int Catch=0;
    for (int K=0;K<Base.Count();++K)
        if (!Base.Loaded(K) && Hooks[K].Find(Rig,Base,K,Mode!=ECatch::Outer,Mode!=ECatch::Inner,
            Mode==ECatch::Lateral)) Catch|=1<<K;
    if (!Catch) return false;
    const double Earliest=CatchTime(P,Catch,Hooks);
    if (!(Earliest>0.) || !FMath::IsFinite(Earliest)) return false;
    for (double Scale:{1.,1.4,2.,3.})
    {
        if (Scale*Earliest>2.) break;
        if (PredictSwing(P,Rig,Hooks,Catch,Sheet,Count,Scale*Earliest)) return true;
    }
    return false;
}
