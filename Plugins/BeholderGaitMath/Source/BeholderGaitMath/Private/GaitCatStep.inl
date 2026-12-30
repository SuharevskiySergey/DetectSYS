// Внутри GaitSurface. Разрез кадра и целый интервал пользуются одной
// плотной интегральной кривой. Индекс следующей посадки не сдвигается.
bool FPlan::CatShape(FSample& S,const GaitPounce::FPose& Pose) const
{
    const auto& Path=*CatPath;
    const auto State=Path.State(Pose);
    Orient(S,State.Orientation,State.Center);
    S.ExitVelocity=State.Velocity;
    for (int K=0;K<S.Count();++K)
    {
        const int I=FSample::Slot(K);
        auto& Foot=S.Foot(K);
        const auto Frame=Roots[I]*S.Body;
        if (K>=4)
        {
            Foot.Point=Frame.GetLocation();
            Foot.Rotation=Frame.GetRotation()*S.Last[I];
            continue;
        }
        const auto Hand=Pose.Hand[K];
        const auto At=Path.World(Hand);
        if (!Foot.Tripod)
        {
            Foot.Point=At;
            Foot.Offset=FVector::ZeroVector;
            // При выносе над гнездом отвесная кисть загибается назад в
            // собственную лапу. В воздухе следовать за осью, на подходе к
            // плите снова направить когти вниз, без накопления поворота.
            const auto Axis=(At-Frame.GetLocation()).GetSafeNormal();
            const double Lift=FMath::SmoothStep(.24,.48,Hand.Z)*FMath::SmoothStep(-.48,-.06,Axis.Z);
            const auto Turn=FQuat::FindBetweenNormals(-FVector::UpVector,Axis);
            Foot.Rotation=(FQuat::Slerp(FQuat::Identity,Turn,Lift)*Path.Down[K]).GetNormalized();
        }
        else if (!Foot.Head().Equals(At,.0008)) return false;
        S.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
        const FVector Tip=Frame.InverseTransformPosition(Foot.Head());
        if (!CatChain(S.Points[I],Tip,S.Last[I].GetAxisZ(),Limits[I])) return false;
    }
    S.Falling=!S.Loaded(0) && !S.Loaded(1) && !S.Loaded(2) && !S.Loaded(3);
    return true;
}

bool FPlan::CatAdvance(int J,double Seconds,GaitDynamics::FState& State,GaitDynamics::FForces& Forces,
    GaitDynamics::FForces* First,FSample* Partial) const
{
    using namespace GaitDynamics;
    const auto& Path=*CatPath;
    const auto& A=Route[J-1];
    const auto& B=Route[J];
    const auto Slice=Path.Slices[J];
    const auto& Step=Path.Steps[Slice.Step];
    const double U=Slice.Until-B.Seconds/Step.Dt;
    const double V=Partial ? U+Seconds/Step.Dt : Slice.Until;
    const bool Kick=U<1.e-10 && !Step.Mask && Slice.Step>0 && Path.Steps[Slice.Step-1].Mask;
    if (Seconds<=0. || V>1.+1.e-9 || U< -1.e-9 || !OnFeet() || ForceRate()!=3500.) return false;
    const auto Base=Kick ? Path.Steps[Slice.Step-1].At(1.) : Step.At(U);
    const auto Entry=Path.State(Base);
    if (!State.Center.Equals(Entry.Center,.00001) || !State.Orientation.Equals(Entry.Orientation,1.e-8) ||
        !State.Velocity.Equals(Entry.Velocity,.00001) || !State.Omega.Equals(Entry.Omega,1.e-7)) return false;
    const auto ExitPose=Step.At(V);
    const auto Final=Path.State(ExitPose);
    if (Partial)
    {
        *Partial=A;
        Partial->Seconds=Seconds;
        Partial->OpenBeforeLoad=false;
        for (int K=0;K<4;++K)
            if (!Step.Held(K)) Partial->Feet[K].Tripod=false;
        FSweepBatch Batch;
        if (!CatShape(*Partial,ExitPose) || !Clear(A,*Partial,Batch,true) || !Clear(*Partial,B,Batch,true)) return false;
    }
    const auto& Pose=Partial ? *Partial : B;
    if (!Center(Pose).Equals(Final.Center,1.e-6) || !Pose.Body.GetRotation().Equals(Final.Orientation,1.e-8) ||
        Final.Omega.Size()>SpinLimit()) return false;
    const auto Up=FVector::UpVector;
    auto Load=[&](double T,const GaitPounce::FPose& Part,FForces& Out)
    {
        const auto Alpha=Step.Angular(Part,T),W=Part.Omega();
        auto Rotating=[&](FVector R){return (Alpha^R)+(W^(W^R));};
        const auto Acc=Step.Accel+Step.Jerk*T-Rotating(Part.Bias());
        Out.Hands.Coupled=true;
        for (int K=0;K<8;++K)
        {
            if (K>=4)
            {
                // Верхние глаза не участвуют в толчке. Удержание в гнезде
                // воспринимает только инерцию, привод продолжает нести вес.
                const auto Arm=Part.Q.RotateVector(GaitPounce::Arm(K));
                Out.Hands.Velocity[K]=Path.Frame.RotateVector(Part.Velocity()+(W^Arm))*100.;
                Out.Hands.Inertial[K]=Path.Frame.RotateVector(Acc+Rotating(Arm))*HeadMass;
                Out.Hands.Seat[K]=-Out.Hands.Inertial[K];
                continue;
            }
            const auto Drive=Path.Frame.RotateVector(Step.Drive[K]+Step.Change[K]*T);
            Out.Hands.Velocity[K]=Path.Frame.RotateVector(Part.Speed[K])*100.;
            if (Step.Held(K))
            {
                Out.Hands.Suspension[K]=Path.Frame.RotateVector(Step.Push[K]);
                Out.Feet[K]=Drive+Out.Hands.Suspension[K]+Up*HeadWeight;
            }
            else Out.Hands.Inertial[K]=-Drive-Up*HeadWeight;
            if (Kick) Out.Hands.Tension[K]=Step.Impulse[K];
        }
        Out.Total.Force=Path.Frame.RotateVector(Acc+Up*Gravity)*Mass;
        Out.Total.Torque=Path.Frame.RotateVector(Alpha)*Inertia;
    };
    FForces Mid,Last;
    Load(.5*(U+V),Step.At(.5*(U+V)),Mid);
    Load(V,ExitPose,Last);
    for (int K=0;K<4;++K)
    {
        if (!Forces.Hands.Velocity[K].Equals(Path.Frame.RotateVector(Base.Speed[K])*100.,.00001)) return false;
        if (!Step.Held(K)) continue;
        const auto StartLoad=Mid.Feet[K]*2.-Last.Feet[K];
        if (!A.Loaded(K) || !Pose.Loaded(K) || StartLoad.Z<-.0001 || Last.Feet[K].Z<-.0001 ||
            FMath::Max(StartLoad.Size(),Last.Feet[K].Size())>MaterialLoad(*this,Pose.Foot(K))) return false;
    }
    if (!LimitEffort(Pose,Forces,Mid,Seconds*.5,nullptr,J,0.,true) ||
        !LimitEffort(Pose,Mid,Last,Seconds*.5,nullptr,J,0.,true)) return false;
    State=Final;
    Forces=MoveTemp(Last);
    if (First) *First=MoveTemp(Mid);
    return true;
}
