// Included inside GaitSurface: attacks share the walking pose transaction,
// contact checks, telescoping limits and command ownership.
constexpr double StrikeDistance=220.; // horizontal body centre to target, cm

bool FPlan::ApproachDummy(double Distance,int Speed)
{
    const FVector Here=Center(Route[0]);
    FVector Aim=Intent.GetLocation();
    Aim.Z=Here.Z;
    const FVector Near=(Here-Aim).GetSafeNormal2D();
    const FVector Up=FVector::UpVector;
    // The nearest point on the range circle may lie inside an obstacle.
    // Require a complete footprint and a clear attack lane at the exit.
    for (double Degrees:{0.,30.,-30.,60.,-60.,90.,-90.,120.,-120.,150.,-150.,180.})
    {
        const FVector Site=Aim+Near.RotateAngleAxis(Degrees,Up)*Distance;
        FHitResult Hit;
        if (Host->GetWorld()->LineTraceSingleByChannel(Hit,Site,Aim,ECC_Visibility,ContactQuery)
            && Hit.GetActor()!=Target.Get()) continue;
        if (!FindRoute(Site,Up,true)) continue;
        if (Follow(Scalar(Owner.Get(),"MaxStep"),Speed)) return true;
        Route.SetNum(1,EAllowShrinking::No);
    }
    return false;
}

bool FPlan::StrikeRoute()
{
    auto* Mesh=Target->FindComponentByClass<USkeletalMeshComponent>();
    if (!Mesh || !Host->HasAuthority() || !Balance(Route[0],Center(Route[0]),-1)) return false;
    const FVector Aim=Mesh->GetSocketLocation("spine_03");
    TArray<int> Slots={1,3,5,7};
    auto Distance=[&](int I){return FVector::DistSquared(Route[0].Upper[I/2].Head(),Aim);};
    Slots.Sort([&](int I,int J){return Distance(I)<Distance(J);});
    for (int I:Slots)
    {
        const auto& Socket=Route[0].Upper[I/2];
        const FVector Axis=(Aim-Socket.Head()).GetSafeNormal();
        if (!Socket.Angles.IsZero() || (Axis|Socket.Rotation.GetAxisZ())<.15 ||
            Flag(Drivers[I].Get(),"Leg7ZContactLatched")) continue;
        FHitResult Hit;
        auto Query=ContactQuery;
        Query.bTraceComplex=false;
        if (!Host->GetWorld()->LineTraceSingleByChannel(Hit,Socket.Head(),Aim,ECC_Visibility,Query) ||
            Hit.GetComponent()!=Mesh || Hit.bStartPenetrating)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Melee: slot %d occluded by %s"),I,*GetNameSafe(Hit.GetActor()));
            continue;
        }
        StrikeSlot=I;
        if (StrikeWindow(I,Hit.ImpactPoint)) return true;
        UE_LOG(LogTemp,Verbose,TEXT("Melee: slot %d rejected at pose %d"),I,Route.Num()-1);
        Route.SetNum(1,EAllowShrinking::No);
    }
    return false;
}

bool FPlan::StrikeWindow(int Slot,FVector Contact)
{
    constexpr int Count=80;
    Route.Reserve(2*Count+1);
    const auto Start=Route[0];
    const auto Frame=Roots[Slot]*Start.Body;
    const auto& Mount=Start.Upper[Slot/2];
    const FVector Out=Mount.Rotation.GetAxisZ();
    const FVector Axis=(Contact-Mount.Head()).GetSafeNormal();
    const FQuat Facing=(FQuat::FindBetweenNormals(Out,Axis)*Mount.Rotation).GetNormalized();
    // Stop just outside the surface. A 4 mm swept tip, not the eye or
    // shaft, must actually contact the selected mesh on the last slice.
    const double Reach=(Contact-Mount.Head()).Size()-GaitClaws::Tip(0,0.,LidScale).Z-.25;
    if (Reach<32. || Reach>40.*Limits[Slot]*Frame.GetScale3D().X) return false;
    ImpactPose=Count;
    double Period=1.15/Count;
    for (int J=1;J<=Count;++J)
    {
        const double T=double(J)/Count;
        const double Turn=Smooth((T-.15)/.49);
        // Accelerate into contact: easing out here would place the prior
        // sample inside the tip's contact radius before the hit window.
        const double Thrust=FMath::Max(0.,(T-.68)/.32);
        const double Length=Reach*(.48*Smooth(T/.60)+.52*Thrust*Thrust);
        auto& B=Route.Add_GetRef(Start);
        auto& Head=B.Upper[Slot/2];
        Head.Normal=-Axis;
        Head.Contoured=true;
        Head.Rotation=FQuat::Slerp(Mount.Rotation,Facing,Turn);
        // Keep the tip, terminal section and shaft collinear. The socket
        // stays fixed; finish turning before accelerating along the ray.
        Head.Point=Mount.Head()+Head.Rotation.GetAxisZ()*Length;
        B.Last[Slot]=(Frame.GetRotation().Inverse()*Head.Rotation).GetNormalized();
        auto& Points=B.Points[Slot];
        const FVector EndPoint=Frame.InverseTransformPosition(Head.Point);
        if (EndPoint.Size()>40.*Limits[Slot]) return false;
        for (int M=1;M<=40;++M) Points[M]=EndPoint*(M/40.);
        const auto& Prev=Route[J-1];
        const double Roll=FMath::RadiansToDegrees(Prev.Last[Slot].AngularDistance(B.Last[Slot]));
        Period=FMath::Max(Period,1.02*FMath::Max(Roll,PeakTurn(Prev.Points[Slot],Points))/Rates[Slot]);
    }
    FHitResult Hit;
    if (!TipHit(Hit)) return false;
    for (int J=Count-1;J>=0;--J) Route.Add(FSample(Route[J]));
    for (int J=1;J<Route.Num();++J) Route[J].Seconds=Period;
    // Publish the original terminal orientation before closing to zero.
    Route[Count].OpenBeforeLoad=true;
    Route[2*Count-1].OpenBeforeLoad=true;
    End=Start.Body;
    Pace=0;
    return true;
}

bool FPlan::TipHit(FHitResult& Hit) const
{
    const auto Tip=[&](int J)
    {
        const auto& Head=Route[J].Upper[StrikeSlot/2];
        return Head.Head()+Head.Rotation.RotateVector(GaitClaws::Tip(0,0.,LidScale));
    };
    FCollisionQueryParams Query=ContactQuery;
    Query.bTraceComplex=false;
    return Host->GetWorld()->SweepSingleByChannel(Hit,Tip(ImpactPose-1),Tip(ImpactPose),
        FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(.4f),Query) &&
        Hit.GetActor()==Target.Get() && !Hit.bStartPenetrating && !Hit.BoneName.IsNone();
}

int FPlan::AdvanceStrike(AActor* Body,UBeholderCombatDummy* Dummy,double Now)
{
    const double Dt=Now-LastTime;
    LastTime=Now;
    if (!Live(Body) || !Dummy) { Stop(Body,-1); return -1; }
    if (Checked+1<Route.Num())
    {
        FSweepBatch Sweeps;
        const double Until=FPlatformTime::Seconds()+.003;
        do
        {
            if (!PreflightNext(Sweeps))
            {
                Stop(Body,2);
                StrikeRetry=Now+.75;
                return 1;
            }
        } while (Checked+1<Route.Num() && FPlatformTime::Seconds()<Until);
        return 1;
    }
    Credit=FMath::Min(.25,Credit+Dt);
    int Next=Cursor;
    while (Next<Checked && Credit>=Route[Next+1].Seconds)
    {
        Credit-=Route[++Next].Seconds;
        if (Route[Next].OpenBeforeLoad) break;
    }
    if (Next==Cursor) return 1;
    const bool Outbound=Cursor<ImpactPose;
    FHitResult Hit;
    const bool Abort=Outbound && (Dummy->bFallen || Dummy->Health<=0.f ||
        !Target->GetActorTransform().Equals(Intent,.001) || (Next==ImpactPose && !TipHit(Hit)));
    if (Abort || !CommitChecked(Body,Next))
    {
        if (!Outbound || Cursor>=ImpactPose || !Live(Body)) { Stop(Body,-4); return -1; }
        // A new blocker invalidates the rest of the lunge. The mirror
        // sample is exactly the accepted pose; recheck each return sweep.
        Cursor=Checked-Cursor;
        Credit=0.;
    }
    else if (Cursor==ImpactPose && Body->HasAuthority())
    {
        const auto& Head=Route[Cursor].Upper[StrikeSlot/2];
        UGameplayStatics::ApplyPointDamage(Target.Get(),260.f,Head.Rotation.GetAxisZ(),Hit,
            Body->GetInstigatorController(),Body,nullptr);
    }
    if (Cursor==Checked)
    {
        Stop(Body,2);
        StrikeRetry=Now+.65;
    }
    return 1;
}
