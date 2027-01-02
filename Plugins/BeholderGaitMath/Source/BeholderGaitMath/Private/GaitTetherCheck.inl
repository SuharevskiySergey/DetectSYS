// Только изолированный хост: действующие треноги и коллизии, отдельная
// копия позы с поднятым корпусом. Ничего не передаётся актору или React.
namespace Tether
{
// Хорда в начале шага свободна, в конце уже режет угол. Вылета
// хватает ровно до касательной, дальше работает реакция ребра.
static bool CheckFirstWrap()
{
    FTetherGuide Guides[8];
    auto& G=Guides[0];
    G.Edge=FVector::ZeroVector;
    G.Near=FVector::UpVector;
    G.Far=FVector::ForwardVector;
    G.Axis=G.Near^G.Far;
    G.HalfSpan=80.;
    FBeholderInertialHand Hands[8];
    auto& H=Hands[0];
    H.Anchored=true;
    H.Position=FVector(30.,0.,-60.);
    H.Socket=FVector(-29.,0.,60.);
    FVector Before,After;
    const auto End=H.Socket-FVector(3.,0.,0.);
    H.Reach=(H.Position-End).Size()+.0005;
    if (G.Path(H.Socket,H.Position,Before) || G.Path(End,H.Position,After)<=H.Reach) return false;
    const auto Entry=FVector(-300.,0.,0.);
    FVector V=Entry,W=FVector::ZeroVector;
    ConstrainHands(MakeArrayView(Hands),H.Socket,V,W,.01,0,Guides);
    const auto Impulse=(V-Entry)*(.01*BodyMass);
    const auto Difference=Impulse-H.SupportImpulse-G.EdgeImpulse;
    UE_LOG(LogTemp,Display,TEXT("Guide first wrap tension %.9g edge %.9g error %.9g"),
        H.TensionImpulse,G.EdgeImpulse.Size(),Difference.Size());
    if (!(H.TensionImpulse>0. && (G.EdgeImpulse|G.Near)>0. && (G.EdgeImpulse|G.Far)>0. &&
        Difference.IsNearlyZero(1.e-8) && W.IsZero())) return false;

    // Обратный случай: в начале хорда перекрыта, но длины хватает.
    // При новом натяжении за касательной нагрузку несут только когти.
    H.Socket=FVector(-31.,0.,60.);
    const auto Free=FVector(-30.,0.,64.);
    H.Reach=(H.Position-Free).Size()-.01;
    const auto Via=G.Path(H.Socket,H.Position,Before);
    if (!(Via>0. && Via<H.Reach) || G.Path(Free,H.Position,After) ||
        !G.Unwrapped(H.Socket,Free,H.Position) ||
        G.Unwrapped(H.Socket,H.Socket+G.Axis*200.,H.Position)) return false;
    H.TensionImpulse=0.;
    H.SupportImpulse=G.EdgeImpulse=FVector::ZeroVector;
    const auto Away=(Free-H.Socket)*100.;
    V=Away;
    ConstrainHands(MakeArrayView(Hands),H.Socket,V,W,.01,0,Guides);
    const auto Error=(V-Away)*(.01*BodyMass)-H.SupportImpulse;
    UE_LOG(LogTemp,Display,TEXT("Guide unwrap tension %.9g edge %.9g error %.9g"),
        H.TensionImpulse,G.EdgeImpulse.Size(),Error.Size());
    return H.TensionImpulse>0. && G.EdgeImpulse.IsZero() && G.LowerImpulse.IsZero() &&
        Error.IsNearlyZero(1.e-8) && W.IsZero() && !G.Path(H.Socket+.01*V,H.Position,After) &&
        FMath::Abs((H.Position-H.Socket-.01*V).Size()-H.Reach)<1.e-7;
}

// До натяжения провести гнездо поперёк линии видимости ребра. Кисть
// остаётся на исходной треноге; в обоих направлениях проверить весь взмах.
static bool CheckEntry(const FPlan& P,const FSample& Pose,int K,FBeholderInertialHand H,FVector Outside)
{
    const int I=FSample::Slot(K);
    const auto Socket=H.Socket;
    const auto Tip=H.Position-Pose.Foot(K).Rotation.GetAxisZ()*(H.Reach/40.-1.e-9);
    const auto Side=Outside*12.+(Tip-Socket).GetSafeNormal()*1.;
    FSweepBatch Sweep;
    auto A=Pose;
    A.Guided=0;
    int Contacts=0;
    for (int J=0;J<=64;++J)
    {
        auto B=Pose;
        B.Guided=0;
        B.Body.AddToTranslation(Side*(1.-J/64.));
        for (int L=0;L<B.Count();++L)
            if (L!=K) B.Foot(L).Point=(P.Roots[FSample::Slot(L)]*B.Body).GetLocation();
        const auto Next=(P.Roots[I]*B.Body).GetLocation();
        if (!J) H.Socket=Next;
        FGuides Guides;
        Guides.Find(P,A,K,H,Next);
        H.Socket=Next;
        if (Guides.Mask)
        {
            if (!J) return false;
            FForces Free;
            if (!Guides.Fit(P,B,K,H,1./240.,Free) || !Free.Impacts.IsEmpty()) return false;
            ++Contacts;
        }
        else if (Contacts || !Shape(P,B,K,H,(Next+Tip)*.5)) return false;
        B.Guided=Guides.Mask;
        if (!P.Clear(J ? A : B,B,Sweep,true))
        {
            UE_LOG(LogTemp,Display,TEXT("Guide approach %d slot %d %s"),J,Sweep.Slot,Sweep.Obstruction);
            return false;
        }
        A=MoveTemp(B);
    }
    UE_LOG(LogTemp,Display,TEXT("Guide entry %d free %d contact %d"),I,65-Contacts,Contacts);
    return Contacts>0 && Contacts<65;
}

static bool CheckPair(const FPlan& Source,UWorld* World,TArray<AActor*>& Fixture,bool Plate)
{
    auto Trial=Source.Continuation(Source.Route[Source.Cursor]);
    auto& P=*Trial;
    P.Directed=P.Coasting=true;
    auto& S=P.Route[0];
    if (S.Count()!=4 || S.Missing) return false;
    const FVector Up=FVector::UpVector;
    int Opposite=1;
    for (int K=2;K<4;++K)
        if (FVector::DistSquared(S.Feet[0].Point,S.Feet[K].Point)>
            FVector::DistSquared(S.Feet[0].Point,S.Feet[Opposite].Point)) Opposite=K;
    const auto First=P.Roots[0]*S.Body;
    const double Reach=40.*P.Limits[0]*First.GetScale3D().X;
    const double Link=Reach/40.-1.e-9;
    const auto Delta=S.Feet[0].Head()-S.Feet[0].Rotation.GetAxisZ()*Link-First.GetLocation();
    const double Lift=Delta.Z+FMath::Sqrt(FMath::Square(Reach-Link-.16)-Delta.SizeSquared2D());
    P.Dynamics.Center+=Up*Lift;
    P.Orient(S,P.Dynamics.Orientation,P.Dynamics.Center);
    const auto Outward=FVector::VectorPlaneProject(Delta.GetSafeNormal2D(),(Delta-Up*Lift).GetSafeNormal()).GetSafeNormal();
    P.Dynamics.Velocity=Up*65.+(Up^Delta.GetSafeNormal2D())*12.+Outward*125.;
    auto& F=P.Effort;
    F={};
    F.Hands.Coupled=true;
    UBoxComponent* Walls[4]{};
    FVector At[4]{};
    FVector Outside=FVector::ZeroVector;
    const uint8 Pair=1|(1<<Opposite);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        const auto Frame=P.Roots[I]*S.Body;
        const FVector Socket=Frame.GetLocation();
        if (!(Pair&(1<<K)))
        {
            S.Points[I].Init(FVector::ZeroVector,41);
            if (K<S.Count())
            {
                S.Missing|=1<<K;
                S.Foot(K)={};
                S.Foot(K).Point=Socket;
                S.Foot(K).Rotation=Frame.GetRotation()*S.Last[I];
            }
            F.Hands.Velocity[K]=P.Dynamics.Velocity;
            continue;
        }
        const auto Head=S.Foot(K).Head(),Tip=Head-S.Foot(K).Rotation.GetAxisZ()*Link,Ray=Tip-Socket;
        const auto Side=Ray.GetSafeNormal2D(),Out=FVector::VectorPlaneProject(Side,Ray.GetSafeNormal()).GetSafeNormal();
        if (!K) Outside=Out;
        FActorSpawnParameters Params;
        Params.ObjectFlags|=RF_Transient;
        auto* Owner=World->SpawnActor<AActor>(Params);
        if (!Owner) return false;
        Fixture.Add(Owner);
        auto* C=NewObject<UBoxComponent>(Owner);
        Owner->SetRootComponent(C);
        C->SetBoxExtent(FVector(18.,26.,Plate ? 10. : 18.));
        C->SetCollisionProfileName(TEXT("BlockAll"));
        const double Pad=P.Widths[I]*Frame.GetScale3D().X+.35;
        At[K]=.5*(Tip+Socket)+Out*3.7;
        if (Plate)
            C->SetWorldLocationAndRotation(At[K]-Out*(18.+Pad),
                FRotationMatrix::MakeFromXZ(Out,Ray.GetSafeNormal()).Rotator());
        else C->SetWorldLocationAndRotation(At[K]-(Side+Up)*(18.+Pad),Side.Rotation());
        C->RegisterComponent();
        Walls[K]=C;
        FBeholderInertialHand H;
        H.Socket=Socket;
        H.Position=Head;
        H.Anchored=true;
        F.Feet[K]=Up*HeadWeight;
        UE_LOG(LogTemp,Display,TEXT("Guide fixture %d length %.7f of %.7f bend %.3f"),I,Ray.Size()+Link,Reach,P.Bends[I]);
        H.Reach=Reach;
        if (!P.Current(S.Foot(K))) return false;
        if (Plate)
        {
            FGuides Guides;
            Guides.Find(P,S,K,H,Socket);
            FVector A,B;
            if (!(Guides.Mask&(1<<K)) || !Guides.Path[K].Path(Socket,Head,A,&B) ||
                FVector::Dist(A,B)<20. || !Shape(P,S,K,H,A,&B)) return false;
        }
        else if (!Shape(P,S,K,H,At[K])) return false;
        FGuides Unsupported;
        C->ComponentTags.Add("BeholderCarrier");
        Unsupported.Find(P,S,K,H,Socket);
        C->ComponentTags.Remove("BeholderCarrier");
        if (Unsupported.Mask) return false;
    }
    S.Guided=0;
    FSweepBatch Batch;
    if (!P.Clear(S,S,Batch,true)) return false;
    if (!Plate)
    {
        FSample One=S;
        const int I=FSample::Slot(Opposite);
        const auto Frame=P.Roots[I]*One.Body;
        One.Missing|=1<<Opposite;
        One.Points[I].Init(FVector::ZeroVector,41);
        One.Foot(Opposite)={};
        One.Foot(Opposite).Point=Frame.GetLocation();
        One.Foot(Opposite).Rotation=Frame.GetRotation()*One.Last[I];
        FBeholderInertialHand H;
        H.Anchored=true;
        H.Reach=Reach;
        H.Position=One.Foot(0).Head();
        H.Socket=(P.Roots[0]*One.Body).GetLocation();
        if (!CheckEntry(P,One,0,H,Outside)) return false;
    }
    double Peak=0.,Slide=0.,Error=0.;
    int Loaded=0;
    constexpr double Dt=1./240.;
    bool Released=false;
    for (int Step=0;Step<(Plate ? 9 : 48);++Step)
    {
        auto State=P.Dynamics;
        auto Loads=F;
        FSample B;
        int Slot=-1;
        if (!InertiaStep(P,S,B,Dt,State,Loads,nullptr,0,&Slot) || !P.Clear(S,B,Batch,true))
        {
            UE_LOG(LogTemp,Display,TEXT("Guide refused step %d tether %d sweep %d %s"),Step,Slot,Batch.Slot,
                Batch.Obstruction ? Batch.Obstruction : TEXT("динамика"));
            return false;
        }
        FVector Change=(State.Velocity-P.Dynamics.Velocity)*(.01*BodyMass);
        FVector Impulse=-Up*(Weight*Dt);
        int Tight=0;
        for (int K=0;K<8;++K)
        {
            Change+=(Loads.Hands.Velocity[K]-F.Hands.Velocity[K])*(.01*HeadMass);
            Impulse+=Loads.Feet[K]*Dt;
            if (!(Pair&(1<<K))) continue;
            if (!P.HandAt(B,K).Equals(S.Foot(K).Head(),1.e-6) || !P.Current(B.Foot(K))) return false;
            const int I=FSample::Slot(K);
            const auto& Chain=B.Points[I];
            if (!(Chain.Last()-Chain.Last(1)).GetSafeNormal().Equals(B.Last[I].GetAxisZ(),1.e-6)) return false;
            double Length=0.;
            for (int J=1;J<Chain.Num();++J) Length+=(Chain[J]-Chain[J-1]).Size();
            if (Length>P.Limits[I]*(Chain.Num()-1)) return false;
            if (Loads.Hands.Tension[K]>1.e-7) ++Tight;
            if (Loads.Hands.Tension[K]<-1.e-7) return false;
        }
        for (const auto& Impact:Loads.Impacts)
        {
            Impulse+=Impact.Force*Dt;
            Peak=FMath::Max(Peak,Impact.Force.Size());
            for (int K:{0,Opposite}) if (Impact.Component==Walls[K])
                Slide=FMath::Max(Slide,FMath::Abs((Impact.Point-At[K])|Walls[K]->GetRightVector()));
        }
        Error=FMath::Max(Error,(Impulse-Change).Size());
        if (Tight==2 && Loads.Impacts.Num()==(Plate ? 4 : 2))
        {
            if (Plate) for (int K:{0,Opposite})
            {
                TArray<FVector,TInlineAllocator<2>> Hits;
                for (const auto& Hit:Loads.Impacts)
                    if (Hit.Component==Walls[K] && Hit.Force.Size()>0.) Hits.Add(Hit.Point);
                if (Hits.Num()!=2 || FVector::Dist(Hits[0],Hits[1])<20.) return false;
            }
            ++Loaded;
        }
        UE_LOG(LogTemp,Display,TEXT("Guide step %d mask %d taut %d edge %d error %.9g"),Step,B.Guided,Tight,Loads.Impacts.Num(),Error);
        if (Step==0 && (B.Guided!=Pair || Tight!=2)) return false;
        if (Step==9 && ((B.Guided&(1<<Opposite)) || Loads.Hands.Tension[Opposite]>1.e-7)) return false;
        if (Step==8) Walls[Opposite]->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (Step>0 && !(B.Guided&1) && !Loads.Hands.Tension[0] && Loads.Impacts.IsEmpty())
        {
            const auto Frame=P.Roots[0]*B.Body;
            const auto Tip=Frame.TransformPosition(B.Points[0].Last(1));
            Released=!World->SweepTestByChannel(Frame.GetLocation(),Tip,FQuat::Identity,ECC_Visibility,
                FCollisionShape::MakeSphere(P.Tubes[0]+.35),P.ContactQuery);
        }
        P.Dynamics=State;
        F=MoveTemp(Loads);
        S=MoveTemp(B);
    }
    UE_LOG(LogTemp,Display,TEXT("Guide result %d slide %.5f peak %.3f error %.9g plate %d"),Loaded,Slide,Peak,Error,Plate);
    return (Plate || Released) && Loaded && Slide>.001 && Peak>0. && Error<1.e-6;
}

static FAutoConsoleCommandWithWorld Check(TEXT("beholder.CheckTether"),TEXT("StrideParity: test two corner contacts on a copy"),
    FConsoleCommandWithWorldDelegate::CreateLambda([](UWorld* World)
    {
        if (!World || World->WorldType!=EWorldType::PIE || FCString::Stricmp(FApp::GetProjectName(),TEXT("StrideParity"))) return;
        for (const auto& It:Plans)
        {
            if (!It.Key.IsValid() || It.Key->GetWorld()!=World || It.Value->Running) continue;
            TArray<AActor*> Actors;
            bool Ok=CheckFirstWrap();
            for (bool Plate:{false,true})
            {
                if (!Ok) break;
                Ok=CheckPair(*It.Value,World,Actors,Plate);
                for (auto* Actor:Actors) Actor->Destroy();
                Actors.Reset();
                if (!Ok) break;
            }
            UE_LOG(LogTemp,Display,TEXT("Guide check %d"),Ok);
            GLog->Flush();
            return;
        }
    }));
}
