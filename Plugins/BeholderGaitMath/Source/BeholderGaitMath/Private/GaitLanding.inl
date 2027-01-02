// Плановый перехват нижней плоскости после провала опоры. До касания
// скорость задаётся только приводом и тяжестью. Удар гасит скорость
// навершия, а не шара, и передаётся через фактические три точки.
static bool LowerGrip(const FPlan& P,const FSample& A,int K,double Dt,
    FBeholderInertialHand& H,FAnchor& Site,GaitDynamics::FForces& Out)
{
    using namespace GaitDynamics;
    const auto& Wrist=A.Foot(K);
    if (Wrist.Grip>0. || H.Velocity.Z>=0. || Wrist.Rotation.GetAxisZ().Z>-.9999) return false;
    const auto Move=H.Velocity*Dt;
    const auto Up=FVector::UpVector;
    double T=1.;
    for (int Pass=0;Pass<2;++Pass)
    {
        const auto X=H.Position+Move*T;
        // У кисти на взмахе нет прежнего треугольника опоры. Искать
        // его под фактическим центром глаза без бокового сдвига кисти.
        const bool Free=Wrist.Offset.IsZero();
        const auto Ray=X+Wrist.Offset;
        const double Depth=Free ? 1.+77.*P.LidScale : 1.;
        if (!P.Probe(Ray+Up*(1.-Move.Z),Ray-Up*Depth,Site) || Site.Normal.Z<.99999 ||
            Site.Grip>0. || !P.FitClaws(Wrist,Site,0.,false,FVector::ZeroVector,Free)) return false;
        T=(Site.Head().Z-H.Position.Z)/Move.Z;
        if (T<-.00001 || T>1.) return false;
    }
    if (!Site.Head().Equals(H.Position+T*Move,.002) || !P.Current(Site) ||
        !P.ClawsClear(Wrist,Site)) return false;
    const auto Force=-H.Velocity*(.01*HeadMass/Dt);
    if (Force.Size()>MaterialLoad(P,Site)) return false;
    for (const auto& Tip:Site.Claws)
        Out.Impacts.Add({Tip.Component,Tip.Point,Force/3.});
    Out.Hands.Contact[K]=Force;
    H.Position=Site.Head();
    H.Velocity=FVector::ZeroVector;
    return true;
}
