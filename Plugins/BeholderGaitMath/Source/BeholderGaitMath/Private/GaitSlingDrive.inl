namespace Edge
{
static FVector EntryReaction(const FSling& Step,int K)
{
    for (int R=0;R<2;++R)
        for (int J=0;J<2;++J)
            if (Step.Rim->Keys[R][J]==K) return Step.Force(R,J,0)+FVector::UpVector*GaitDynamics::HeadWeight;
    return FVector::ZeroVector;
}

// Кисть удерживается тремя кончиками. Вес кисти действует в самой
// кисти, а сила, передаваемая шару, — в гнезде. Свободной пары сил нет.
static bool Reactions(const FPlan& P,const FSample& S,int K,const GaitDynamics::FForces& F,
    FStrideContact& Tips,const GaitDynamics::FForces* Begin=nullptr,double Width=0.)
{
    const auto& Foot=S.Foot(K);
    const auto Arm=(P.Roots[FSample::Slot(K)]*S.Body).GetLocation()-P.Center(S);
    const auto Mean=(Foot.Claws[0].Point+Foot.Claws[1].Point+Foot.Claws[2].Point)/3.;
    const auto Load=Begin ? (F.Feet[K]+Begin->Feet[K])*.5 : F.Feet[K];
    auto Moment=[&](FVector Socket,FVector Force)
    {
        return (((Socket-Mean)^Force)+((Foot.Head()-Socket)^(FVector::UpVector*GaitDynamics::HeadWeight)))*.01;
    };
    FVector Target=FVector::ZeroVector;
    if (!Load.IsNearlyZero(1.e-7))
    {
        if (Begin)
        {
            // Усреднять момент вместе с движением гнезда. Кисть, только
            // коснувшаяся грани в конце интервала, ещё не передала импульса.
            auto At=[&](double U)
            {
                const auto Ball=S.Sling->Body(S.SlingTime-Width*(1.-U));
                const auto Socket=Ball.Center+(Ball.Orientation*S.Body.GetRotation().Inverse()).RotateVector(Arm);
                return Moment(Socket,FMath::Lerp(Begin->Feet[K],F.Feet[K],U));
            };
            constexpr double D=.38729833462074169;
            Target=(At(.5-D)+At(.5+D))*(5./18.)+At(.5)*(4./9.);
        }
        else Target=Moment(P.Center(S)+Arm,Load);
    }
    return Tips.Distribute(Foot,Mean,Load,Target);
}
}

bool FPlan::AdvanceSling(int J,double Seconds,GaitDynamics::FState& State,GaitDynamics::FForces& EffortAt,
    GaitDynamics::FForces* First,FSample* Partial) const
{
    using namespace GaitDynamics;
    const auto& B=Route[J];
    const auto& A=Route[J-1];
    const auto& Step=*B.Sling;
    const double T0=B.SlingTime-B.Seconds,T=Partial ? T0+Seconds : B.SlingTime;
    if (Seconds<=0. || T>Step.Dt()+1.e-9 || T0< -1.e-9) return false;
    const auto Entry=Step.Body(T0);
    if (!Entry.Velocity.Equals(State.Velocity,.00001) || !Entry.Omega.Equals(State.Omega,1.e-7) ||
        !Entry.Center.Equals(State.Center,.00001) || !Entry.Orientation.Equals(State.Orientation,1.e-8)) return false;
    auto Next=State;
    Step.Advance(Next,T0,T);
    if (Partial)
    {
        *Partial=A;
        Partial->Sling=B.Sling;
        Partial->Seconds=Seconds;
        FSweepBatch Batch;
        if (!Step.Pose(*this,*Partial,T) || !Clear(A,*Partial,Batch,true) || !Clear(*Partial,B,Batch,true)) return false;
    }
    const auto& S=Partial ? *Partial : B;
    if (!Next.Center.Equals(Center(S),.00001) || !Next.Orientation.Equals(S.Body.GetRotation(),1.e-8) ||
        Next.Omega.Size()>SpinLimit() || (S.RimPivot && !Frozen && !RimContacts(S))) return false;
    const auto& Rim=*Step.Rim;
    auto Evaluate=[&](double Time,const FSample& Pose,const FState& Ball,FForces& Out)
    {
        Out={};
        Out.Hands.Coupled=true;
        const double U=Time/Step.Dt();
        const auto GravityLoad=FVector::UpVector*HeadWeight;
        const auto Net=Step.Net(Time);
        FWrench Result;
        for (int R=0;R<4;++R)
        for (int Pair=0;Pair<2;++Pair)
        {
            const int K=Rim.Keys[R][Pair],I=FSample::Slot(K);
            const auto Frame=Roots[I]*Pose.Body;
            const FVector Socket=Frame.GetLocation();
            const auto F=FMath::Lerp(Step.Force(R,Pair,0),Step.Force(R,Pair,1),U);
            const auto Brake=FMath::Lerp(Step.Shock(R,Pair,0),Step.Shock(R,Pair,1),U);
            const FVector At=HandAt(Pose,K);
            auto& Hands=Out.Hands;
            if (Step.Free(R))
            {
                FVector Point;
                Step.Wrist(R,Pair,Time,Point,Hands.Velocity[K]);
                if (!At.Equals(Point,.002)) return false;
                Hands.Inertial[K]=-GravityLoad-F;
                Result.Add((At-Ball.Center)*.01,F);
            }
            else if (Pose.Loaded(K))
            {
                Hands.Suspension[K]=Brake;
                const auto Speed=Ball.Velocity+(Ball.Omega^(Socket-Ball.Center));
                if ((Speed|Brake)>.01)
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Edge damper refused %d slot %d power %.6f"),Step.Index,I,(Speed|Brake)*.01);
                    return false;
                }
                Out.Feet[K]=F+Brake+GravityLoad;
                if (Out.Feet[K].IsNearlyZero(1.e-7)) Out.Feet[K]=FVector::ZeroVector;
                Result.Add((Socket-Ball.Center)*.01,F+Brake);
                FStrideContact Tips;
                if (Out.Feet[K].Size()>MaterialLoad(*this,Pose.Foot(K)) ||
                    !Edge::Reactions(*this,Pose,K,Out,Tips)) return false;
            }
            else
            {
                const auto Arm=(Socket-Ball.Center)*.01;
                Hands.Velocity[K]=Ball.Velocity+(Ball.Omega^Arm)*100.;
                Hands.Inertial[K]=(Net.Force/BodyMass+((Net.Torque/Inertia)^Arm)+
                    (Ball.Omega^(Ball.Omega^Arm)))*HeadMass;
                const auto Applied=-GravityLoad-Hands.Inertial[K];
                Hands.Seat[K]=Applied-F+FMath::Lerp(Rim.World(Step.L[0].Seat[R-1],Pair),Rim.World(Step.L[1].Seat[R-1],Pair),U);
                Result.Add(Arm,Applied);
            }
            const auto Drive=Out.Drive(K);
            const double Health=Frozen ? Frozen->Health[I] : Conditions.FindChecked(Host).Health[I];
            const double Cap=Health*GaitDynamics::Capacity(Pose.Points[I],40.*Limits[I],
                Frame.GetRotation().UnrotateVector(Drive));
            Out.Limits[K]=Cap;
            if (Drive.Size()>Cap+1.e-6)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Edge sling cap refused %d slot %d %.3f / %.3f"),Step.Index,I,Drive.Size(),Cap);
                return false;
            }
        }
        Out.Total={Result.Force*(Mass/BodyMass),Result.Torque};
        // На двух гнёздах нельзя «добавить» независимый момент вокруг
        // прямой между ними. Сверять реальные плечи и в разрезе кадра.
        if (!Result.Torque.Equals(Net.Torque,.001) ||
            !(Result.Force-FVector::UpVector*(Gravity*BodyMass)).Equals(Net.Force,.001))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Edge sling torque refused %d %.5f %s / %s"),Step.Index,Time,
                *Result.Torque.ToString(),*Net.Torque.ToString());
            return false;
        }
        return true;
    };
    FForces Start,Finish;
    if (!Evaluate(T0,A,State,Start) || !Evaluate(T,S,Next,Finish)) return false;
    for (int K=0;K<8;++K)
    {
        if (!Start.Drive(K).Equals(EffortAt.Drive(K),.0001) ||
            !Start.Hands.Velocity[K].Equals(EffortAt.Hands.Velocity[K],.002) ||
            (Finish.Drive(K)-EffortAt.Drive(K)).Size()>ForceRate()*Seconds+1.e-6)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Edge sling rate refused %d slot %d delta %.6f velocity %.6f rate %.4f"),
                Step.Index,FSample::Slot(K),(Start.Drive(K)-EffortAt.Drive(K)).Size(),
                (Start.Hands.Velocity[K]-EffortAt.Hands.Velocity[K]).Size(),(Finish.Drive(K)-EffortAt.Drive(K)).Size()/Seconds);
            return false;
        }
    }
    State=Next;
    if (First) *First=Start;
    EffortAt=Finish;
    return true;
}
