// Один неупругий удар за подшаг. Нормальное ограничение действует только
// при сближении; касательная скорость сама по себе не порождает импульса.
// Здесь нет захвата: ударивший коготь может сразу отойти от поверхности.
static bool FreeContact(const FPlan& P,const FSample& A,int K,FVector X,double Dt,
    FVector& V,GaitDynamics::FForces& Out)
{
    using namespace GaitDynamics;
    auto* World=P.Host->GetWorld();
    const bool Ball=K==INDEX_NONE;
    const double MassHere=Ball ? BodyMass : HeadMass;
    const auto Delta=V*Dt;
    if (Delta.IsNearlyZero(1.e-9)) return true;
    const double Size=Ball ? P.Radius+.051 : P.LidScale*GaitClaws::LidRadius+GaitClaws::Clearance+.001;
    FHitResult Hit;
    if (Ball)
        World->SweepSingleByObjectType(Hit,X,X+Delta,FQuat::Identity,P.Filters[0],
            FCollisionShape::MakeSphere(Size),P.BoundsQuery);
    else
    {
        World->SweepSingleByChannel(Hit,X,X+Delta,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(Size),P.ContactQuery);
        const auto& Foot=A.Foot(K);
        for (int I=0;I<3;++I)
        {
            const auto Tip=X+Foot.Rotation.RotateVector(GaitClaws::Tip(I,Foot.Angles[I],P.LidScale))+
                Foot.Normal*(Foot.Grip>0. ? .81 : .01);
            FHitResult Other;
            if (World->LineTraceSingleByChannel(Other,Tip,Tip+Delta,ECC_Visibility,P.ContactQuery) &&
                Other.Time<Hit.Time) Hit=Other;
        }
    }
    if (!Hit.bBlockingHit) return true;
    const auto* Component=Hit.GetComponent();
    if (!Component) return false;
    const auto N=FVector(Hit.Normal);
    const double Approach=(Component->GetComponentVelocity()-V)|N;
    if (Approach<=0.) return true;
    FPatch Patch;
    Patch.Component=Hit.GetComponent();
    const auto Impulse=N*(.01*MassHere*Approach);
    if (Impulse.Size()>Dt*SurfaceStrength(P,Patch)) return false;
    auto& Impact=Out.Impacts.AddDefaulted_GetRef();
    Impact.Component=Hit.GetComponent();
    Impact.Point=Hit.ImpactPoint;
    Impact.Force=Impulse/Dt;
    if (Ball) Out.Contact.Force+=Impact.Force;
    else Out.Hands.Contact[K]+=Impact.Force;
    V+=N*Approach;
    return true;
}
