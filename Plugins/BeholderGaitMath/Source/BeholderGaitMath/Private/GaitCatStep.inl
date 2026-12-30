// Внутри GaitSurface. Разрез кадра и целый интервал пользуются одной
// плотной интегральной кривой. Индекс следующей посадки не сдвигается.
bool FPlan::CatShape(FSample& S,const GaitCat::FBody& Pose) const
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
        const double Side=FMath::Sign((Frame.GetLocation()-State.Center)|Path.Face.GetAxisY());
        auto Hand=Pose.Hand[K/2];
        Hand.Y*=Side;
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
    S.Falling=!S.Loaded(0) && !S.Loaded(2);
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
    const bool Kick=Step.CatchImpulse>0. && U<1.e-10;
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
            if (!Step.Hold[K/2]) Partial->Feet[K].Tripod=false;
        FSweepBatch Batch;
        if (!CatShape(*Partial,ExitPose) || !Clear(A,*Partial,Batch,true) || !Clear(*Partial,B,Batch,true)) return false;
    }
    const auto& Pose=Partial ? *Partial : B;
    if (!Center(Pose).Equals(Final.Center,1.e-6) || !Pose.Body.GetRotation().Equals(Final.Orientation,1.e-8) ||
        Final.Omega.Size()>SpinLimit()) return false;
    const auto Up=FVector::UpVector;
    auto Load=[&](double T,const GaitCat::FBody& Part,FForces& Out)
    {
        const double Alpha=Step.Angular(T);
        const auto Offset=GaitCat::Bias(Part.Q);
        const auto Acc=Step.Accel+Step.Jerk*T-GaitCat::Perp(Offset)*Alpha+Offset*(Part.W*Part.W);
        Out.Hands.Coupled=true;
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            const int Pair=(K%4)/2;
            if (K>=4)
            {
                // Верхние глаза не участвуют в толчке. Удержание в гнезде
                // воспринимает только инерцию, привод продолжает нести вес.
                const auto Arm=GaitCat::Rotate(FVector(Pair ? GaitCat::R : -GaitCat::R,0.,GaitCat::R),Part.Q);
                Out.Hands.Velocity[K]=Path.Face.RotateVector(Part.Velocity()+GaitCat::Perp(Arm)*Part.W)*100.;
                Out.Hands.Inertial[K]=Path.Face.RotateVector(Acc+GaitCat::Perp(Arm)*Alpha-Arm*(Part.W*Part.W))*HeadMass;
                Out.Hands.Seat[K]=-Out.Hands.Inertial[K];
                continue;
            }
            const auto Drive=Path.Face.RotateVector(Step.Drive[Pair]+Step.Change[Pair]*T);
            Out.Hands.Velocity[K]=Path.Face.RotateVector(Part.Speed[Pair])*100.;
            if (Step.Hold[Pair])
            {
                auto Push=Step.Push[Pair];
                Push.Y*=FMath::Sign(((Roots[I]*Pose.Body).GetLocation()-Final.Center)|Path.Face.GetAxisY());
                Out.Hands.Suspension[K]=Path.Face.RotateVector(Push);
                Out.Feet[K]=Drive+Out.Hands.Suspension[K]+Up*HeadWeight;
            }
            else Out.Hands.Inertial[K]=-Drive-Up*HeadWeight;
            if (Kick && !Pair) Out.Hands.Tension[K]=Step.CatchImpulse;
        }
        Out.Total.Force=Path.Face.RotateVector(Acc+Up*Gravity)*Mass;
        Out.Total.Torque=Path.Face.GetAxisY()*(Inertia*Alpha);
    };
    FForces Mid,Last;
    Load(.5*(U+V),Step.At(.5*(U+V)),Mid);
    Load(V,ExitPose,Last);
    for (int K=0;K<4;++K)
    {
        const int Pair=K/2;
        if (!Forces.Hands.Velocity[K].Equals(Path.Face.RotateVector(Base.Speed[Pair])*100.,.00001)) return false;
        if (!Step.Hold[Pair]) continue;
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
