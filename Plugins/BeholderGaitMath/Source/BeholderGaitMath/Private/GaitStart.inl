// Included inside GaitSurface. Search in the socket frame, not along a
// particular track. Only consider the uppermost visible patch at each site.
bool FPlan::FindFoot(int K,FVector Ray,double Depth,FAnchor& Site,bool Initial) const
{
    const auto& S=Route[0];
    const auto& Seed=S.Feet[K];
    const FVector Up=FVector::UpVector;
    const FVector Out=((Roots[2*K]*S.Body).GetLocation()-Center(S)).GetSafeNormal2D();
    const FVector Across=Up^Out;
    auto Try=[&](FVector Origin)
    {
        FAnchor A;
        if (!Probe(Origin,Origin-Up*Depth,A) || A.Normal.Z<.85 || A.Grip>0.) return false;
        if (!Initial && FMath::Abs(A.Point.Z-Seed.Point.Z)>48.) return false;
        // A horizontal tangent may be the top of a narrow pipe or a
        // sphere. Sample the footprint before selecting the planar solver.
        bool Flat=A.Normal.Z>.99999;
        if (Flat) for (FVector Axis:{Out,-Out,Across,-Across})
        {
            FPatch Rim;
            const FVector P=A.Point+Axis*(56.*LidScale);
            if (!Probe(P+Up*3.,P-Up*3.,Rim) || Rim.Normal.Z<.99999 ||
                FMath::Abs(Rim.Point.Z-P.Z)>.05) { Flat=false; break; }
        }
        if (Flat ? !Plant(Seed,A) : !FitGround(Seed,A,K,true)) return false;
        if (GripRisk(A)>=1.) return false;
        Site=A;
        return true;
    };
    if (Try(Ray)) return true;
    // A missing corner often means a platform edge. Search both
    // tangents as well as inwards, retaining the socket's own quadrant.
    for (double R:{12.,28.,48.,72.,96.})
    {
        if (!Initial && R>48.) break;
        for (FVector Axis:{-Out,(-Out+Across)*.70710678118,(-Out-Across)*.70710678118,Across,-Across,Out})
            if (Try(Ray+Axis*R)) return true;
    }
    return false;
}

// One common time scale preserves geometric continuity and reduces all
// inertial terms by the same squared factor. Resolve the loads again at
// every sample, including the two sides of a contact change.
bool FPlan::SettleClock()
{
    double Scale=1./Tempo;
    for (;Scale<=6.;Scale*=1.35)
    {
        bool Safe=true;
        for (int J=1;J<Route.Num();++J)
        {
            auto& S=Route[J];
            const FVector C=Center(S);
            if (J+1<Route.Num())
                S.Acceleration=GaitDrive::Acceleration(Center(Route[J-1]),C,Center(Route[J+1]),
                    Scale*S.Seconds,Scale*Route[J+1].Seconds);
            if (S.Acceleration.Size()>StrideComfort-10. || !Balance(S,C,S.Swing) ||
                (S.Swing<0 && Route[J-1].Swing>=0 && !Balance(S,C,Route[J-1].Swing)))
            { Safe=false; break; }
        }
        if (!Safe) continue;
        for (int J=1;J<Route.Num();++J) Route[J].Seconds*=Scale;
        return true;
    }
    return false;
}

bool FPlan::LocalStep(FVector Travel,double Span)
{
    const FSample Start=Route[0];
    const FVector C=Center(Start),Up=FVector::UpVector;
    // A short recovery must not enter a slope from a level bank after
    // the long-window planner failed to find a verified exit.
    const bool Level=!Algo::AnyOf(Start.Feet,[&](const FAnchor& A)
    {
        return A.Contoured || A.Normal.Z<.99999 || FMath::Abs(A.Point.Z-Start.Feet[0].Point.Z)>.1;
    });
    double Floor=0.;
    for (int K=0;K<4;++K)
    {
        const FVector Radial=((Roots[2*K]*Start.Body).GetLocation()-C).GetSafeNormal2D();
        FVector Ray=C+Travel+Radial*(Span*FMath::Sqrt(2.));
        Ray.Z=Start.Feet[K].Point.Z+50.;
        auto& Site=Goals[K];
        if (!FindFoot(K,Ray,100.,Site,false) || Site.Component->ComponentHasTag("BeholderCarrier") ||
            (Site.Head()-Start.Feet[K].Head()).Size()>90.) return false;
        if (Level && (Site.Normal.Z<.99999 || FMath::Abs(Site.Point.Z-Start.Feet[K].Point.Z)>6.)) return false;
        Floor+=.25*Site.Point.Z;
        Uneven|=Site.Contoured || Site.Normal.Z<.99999 || (Site.Point-Ray).Size2D()>1. ||
            FMath::Abs(Site.Point.Z-Goals[0].Point.Z)>.1;
    }
    // При подходе к низкому проходу узкая стойка нужна и на следующем
    // шаге. Не запускать по одному лишь размаху возврат к широкой.
    Uneven|=Span<105. && !LowPass();
    End=Start.Body;
    End.AddToTranslation(Travel+Up*(Directed ? Floor-Start.Feet[0].Point.Z : Floor+105.-Start.Drop-C.Z));
    if (Host->GetWorld()->SweepTestByChannel(C,(Shell*End).GetLocation(),FQuat::Identity,
        ECC_Visibility,FCollisionShape::MakeSphere(Radius+.5),ContactQuery)) return false;
    CrossHeight=9.;
    Pace=1;
    RequestedPace=Directed ? Pace : IndexOf(Owner.Get(),"Pace");
    Flow=true;
    Route.Reserve(545);
    return Build(.72) && (Tempo>1. || SettleClock());
}

// Заменять только ещё не начатое окно. В равновесной стойке проверку
// можно разбить на кадры, при остаточном ускорении она нужна до замены.
bool FPlan::Reposition(bool VerifyNow)
{
    if (Cursor || Route.IsEmpty() || Assist || MovingDeck || Vault || Spatial || Opening || Aligning ||
        !Waypoints.IsEmpty() || !Target.IsValid() || !Owner.IsValid() || !Traffic || !Traffic->Moving.IsEmpty() ||
        Target->ActorHasTag("BeholderSurface") || Target->ActorHasTag("BeholderAutoSurface")) return false;
    const auto& S=Route[0];
    if (S.Swing>=0 || S.Missing || (S.Drop && !OnFeet()) || !S.Upper.IsEmpty() || S.Body.GetRotation().GetAxisZ().Z<.99999)
        return false;
    for (const auto& A:S.Feet) if (!A.Tripod || A.Grip>0. || !Current(A)) return false;
    const FVector Delta=Intent.GetLocation()-Center(S);
    const FVector Forward=Delta.GetSafeNormal2D(),Side=FVector::UpVector^Forward;
    const double Range=Delta.Size2D()-Scalar(Owner.Get(),"AttackRange");
    const double Limit=Scalar(Owner.Get(),"TravelLimit");
    if (Limit<=20. || Range<1.) return false;
    // First follow the terrain. Then shorten, sidestep in either direction
    // and contract the footprint. Every option must reduce goal distance.
    struct FChoice { double Length,Sideways,Span; };
    constexpr FChoice Choices[]={{32.,0.,105.},{18.,0.,105.},{16.,24.,91.},{16.,-24.,91.},
                                 {12.,0.,78.},{12.,0.,64.},{24.,0.,64.},{16.,-14.,64.},{16.,14.,64.}};
    for (int I=SearchPass;I<UE_ARRAY_COUNT(Choices);++I)
    {
        const auto& Option=Choices[I];
        const FVector Travel=(Forward*FMath::Min(Range,Option.Length)+Side*Option.Sideways).GetClampedToMaxSize(Limit);
        if ((Delta-Travel).Size2D()>=Delta.Size2D()-.5) continue;
        auto Next=Continuation(S);
        Next->Dynamics=Dynamics;
        Next->DesiredDrop=DesiredDrop;
        Next->SearchPass=I+1;
        if (!Next->LocalStep(Travel,LowPass() && OnFeet() ? FMath::Min(Option.Span,82.) : Option.Span)) continue;
        Next->Serial=Serial;
        Next->Running=Running;
        Next->LastTime=LastTime;
        Next->Credit=Credit;
        Next->Reactions=Reactions;
        if (VerifyNow)
        {
            FSweepBatch Sweeps;
            while (Next->Checked+1<Next->Route.Num() && Next->PreflightNext(Sweeps)) {}
            if (Next->Checked+1!=Next->Route.Num() || !Next->PrepareDynamics(Next->Checked,true)) continue;
            if (!Next->Live(Host.Get())) return false;
        }
        UE_LOG(LogTemp,Display,TEXT("Beholder local step %d from %s by %s"),I+1,*Center(S).ToString(),*Travel.ToString());
        *this=MoveTemp(*Next);
        return true;
    }
    return false;
}
