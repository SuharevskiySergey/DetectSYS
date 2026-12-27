// Included in GaitSurface. Yaw is part of the same four-foot transaction
// as translation. Only airborne tripods change their world orientation.
static double HeadingError(FVector Forward,FVector Desired)
{
    Forward=Forward.GetSafeNormal2D();
    Desired=Desired.GetSafeNormal2D();
    const double Side=(Forward^Desired).Z;
    const double Dot=Forward|Desired;
    // Pick one side deterministically for a target exactly behind us.
    return Dot<0. && FMath::Abs(Side)<1.e-8 ? UE_DOUBLE_PI : FMath::Atan2(Side,Dot);
}

static int TurnCount(double Angle,double Degrees)
{
    // Roundoff in a composed quaternion must not add a whole stance.
    // The tolerance is much smaller than the stop angle.
    return FMath::Max(1,FMath::CeilToInt(FMath::Abs(FMath::RadiansToDegrees(Angle))/Degrees-1.e-7));
}

bool FPlan::PivotStep(double Angle,int Mode)
{
    if (Assist || MovingDeck || LowPass() || !Route[0].Upper.IsEmpty() || Route[0].Missing) return false;
    Pivoting=true;
    RequestedPace=Mode;
    Pace=Mode ? Mode : 3;
    for (int K=0;K<4;++K) Goals[K]=Route[0].Feet[K];
    if (TurnStride(FVector::ZeroVector,CruiseSpeed(Pace),Angle)) return true;
    Pivoting=false;
    return false;
}

bool FPlan::FocusCurrent() const
{
    const auto* Request=FacingRequests.Find(Host);
    return !Request || Request->Mode!=EBeholderFacing::Combat ||
        (Request->Focus.IsValid() && (!FocusPoint.IsSet() ||
            Request->Focus->GetActorLocation().Equals(FocusPoint.GetValue(),3.)));
}

bool FPlan::Steer(FVector Travel,double Speed)
{
    const auto* Request=FacingRequests.Find(Host);
    if (!Request || Assist || MovingDeck || LowPass() || Travel.IsZero()) return false;
    FVector Desired=ExitTangent.IsZero() ? Travel : ExitTangent;
    if (Request->Mode==EBeholderFacing::Combat)
    {
        if (!Request->Focus.IsValid()) return false;
        FocusPoint=Request->Focus->GetActorLocation();
        Desired=FocusPoint.GetValue()-(Center(Route[0])+Travel);
    }
    if (Desired.Size2D()<.1) return false;
    const double Angle=HeadingError(Route[0].Body.GetRotation().GetAxisX(),Desired);
    if (FMath::Abs(Angle)<=.005) return false;
    const bool Last=Waypoints.IsEmpty() && Traffic && Traffic->Moving.IsEmpty() &&
        !Narrow && Remaining<=Travel.Size2D()+.01;
    if (TurnStride(Travel,Speed,Angle,Last)) return true;
    if (!Last) return false;
    // No subsequent stride can make up a partial turn. Reorient over
    // these supports first, leaving the final approach still to walk.
    // Keep the original translation available if the pivot cannot fit.
    auto Turn=Continuation(Route[0]);
    Turn->FocusPoint=FocusPoint;
    if (!Turn->PivotStep(Angle,RequestedPace)) return false;
    Turn->PivotInsteadOfStride=true;
    *this=MoveTemp(*Turn);
    return true;
}

bool FPlan::TurnStride(FVector Travel,double Speed,double Angle,bool Complete)
{
    if (Route.Num()!=1 || Route[0].Up().Z<.99999) return false;
    const FVector Up=FVector::UpVector, Exit=Center(Route[0])+Travel;
    FAnchor Original[4];
    for (int K=0;K<4;++K)
    {
        const auto& A=Route[0].Feet[K];
        if (!A.Tripod || A.Normal.Z<.99999 || Goals[K].Normal.Z<.99999 ||
            FMath::Abs(A.Point.Z-Goals[K].Point.Z)>.01) return false;
        Original[K]=Goals[K];
    }
    // Split large turns across stances. Avoid leaving a tiny final
    // correction that costs another four lifts on a stationary turn.
    const double Step=Angle/TurnCount(Angle,Pivoting ? 45. : 20.);
    if (Complete && Step!=Angle) return false;
    const auto Ignored=Ignore();
    for (double Fraction:{1.,.65,.35})
    {
        if (Complete && Fraction!=1.) break;
        const double Radians=Step*Fraction;
        const FQuat Rotation(Up,Radians);
        bool Found=true;
        for (int K=0;K<4;++K)
        {
            const auto& A=Route[0].Feet[K];
            const FVector To=Exit+Rotation.RotateVector(Original[K].Point-Exit);
            FAnchor Seed=Original[K],Site;
            Seed.Rotation=(Rotation*Seed.Rotation).GetNormalized();
            if (!Probe(To+Up*3.,To-Up*3.,Site) || Site.Normal.Z<.99999 ||
                FMath::Abs(Site.Point.Z-A.Point.Z)>.01 || !Plant(Seed,Site) ||
                !Math::WalkingEyeClear(Host.Get(),Site.Head(),Eyes[2*K],Ignored) ||
                Host->GetWorld()->SweepTestByChannel(A.Point+Up*2.,To+Up*2.,FQuat::Identity,
                    ECC_Visibility,FCollisionShape::MakeSphere(1.95f),ContactQuery))
            {
                Found=false;
                break;
            }
            Goals[K]=Site;
        }
        if (!Found) continue;
        // An inner pair can put the pressure point behind the moving
        // centre. Try the other support diagonal before reducing yaw.
        for (int Attempt=0;Attempt<(Pivoting ? 1 : 3);++Attempt)
        {
            if (Cycle(Travel,Speed,false,false,Radians,Attempt))
            {
                Flow=true;
                return true;
            }
            Route.SetNum(1,EAllowShrinking::No);
        }
    }
    for (int K=0;K<4;++K) Goals[K]=Original[K];
    return false;
}
