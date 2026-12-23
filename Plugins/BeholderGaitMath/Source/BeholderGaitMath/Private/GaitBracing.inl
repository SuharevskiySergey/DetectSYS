// Included in GaitSurface, after the four-foot planner. A braced window
// contains actual upper head poses and uses the same sweeps and commits.
bool FPlan::ClearBeat(int Base) const
{
    FSweepBatch Batch;
    for (int J=Base;J<Route.Num();++J)
        if (!Clear(Route[J-1],Route[J],Batch,true)) return false;
    return true;
}

bool FPlan::Brace()
{
    const auto Start=Route[0];
    FAnchor Sites[4];
    const auto Direction=(Intent.GetLocation()-Center(Start)).GetSafeNormal2D();
    int Available=0;
    for (int K=4;K<8;++K)
    {
        const int I=FSample::Slot(K);
        auto* Module=ObjectField<UChildActorComponent>(Legs[I].Get(),"HeadModule");
        auto* Head=Module ? Module->GetChildActor() : nullptr;
        auto* Rig=ObjectField<USceneComponent>(Head,"HeadRig");
        auto* Mesh=ObjectField<USceneComponent>(Head,"HeadMesh");
        if (!Rig || !Mesh) return false;
        Rig->SetTickGroup(TG_PostUpdateWork);
        Mesh->SetTickGroup(TG_PostUpdateWork);
        Mesh->AddTickPrerequisiteComponent(Rig);
        if (BraceSite(Start,K,FVector::ZeroVector,Direction,Sites[K-4],true)) ++Available;
    }
    if (!Available) return false;
    // On a short break use the opposing diagonal if it alone can
    // support a transfer of any lower foot. Long voids, multiple tiles
    // and explicit reserve requests keep every usable grip.
    if (Available==4 && !Target->ActorHasTag("BeholderAssist") && !Target->ActorHasTag("BeholderReserve") &&
        !Algo::AnyOf(Start.Feet,[&](const FAnchor& A){return A.Component!=Start.Feet[0].Component;}))
    {
        int Gap=0;
        for (const auto& Foot:Start.Feet)
        {
            if (((Foot.Point-Center(Start))|Direction)<0.) continue;
            int Miss=0;
            for (double X=12.;X<=240.;X+=12.)
            {
                FPatch Hit;
                const FVector P=Foot.Point+Direction*X;
                if (Probe(P+FVector::UpVector*12.,P-FVector::UpVector*12.,Hit)) Miss=0;
                else Gap=FMath::Max(Gap,++Miss);
            }
        }
        if (Gap>=4 && Gap<=5)
        {
            for (int K:{0,1})
            {
                auto Test=Start;
                Test.Upper[K]=Sites[K];
                Test.Upper[3-K]=Sites[3-K];
                bool Stable=true;
                for (int L=0;L<4;++L) Stable&=Balance(Test,Center(Test),L);
                if (!Stable) continue;
                Sites[1-K]=Sites[2+K]=FAnchor();
                break;
            }
        }
    }
    TArray<int,TInlineAllocator<4>> Deploy;
    for (int K=4;K<8;++K) if (Sites[K-4].Tripod) Deploy.Add(K);
    if (Deploy.Num()!=2 || !ChangePair(Deploy[0],Sites[Deploy[0]-4],Deploy[1],Sites[Deploy[1]-4]))
        for (int K:Deploy)
            if (!Transfer(K,Sites[K-4],FVector::ZeroVector)) return false;
    End=Start.Body;
    return true;
}

static TAutoConsoleVariable<float> HangAngle(TEXT("beholder.HangAngle"),15.f,TEXT("Maximum suspended lean in degrees"));
static TAutoConsoleVariable<float> HangDrop(TEXT("beholder.HangDrop"),20.f,TEXT("Maximum suspended drop in cm"));
static TAutoConsoleVariable<float> HangAttack(TEXT("beholder.HangAttack"),.25f,TEXT("Seconds to lean into an unsupported side"));
static TAutoConsoleVariable<float> HangRecovery(TEXT("beholder.HangRecovery"),.5f,TEXT("Seconds to level before touchdown"));

// Estimate suspension from the remaining sockets. Keep a geometric term:
// the resultant of a balanced set of reactions already passes through the COM.
struct FHang
{
    FVector Axis=FVector::ZeroVector;
    double Angle=0.,Drop=0.,Peak=.5;
    bool Active() const { return Angle>0. || Drop>0.; }
    void Prepare(const FPlan& P,const FSample& A,int K,int Count,double& Seconds)
    {
        if (K<0 || A.Upper.Num()!=4 || !A.Loaded(K)) return;
        TArray<FVector> Loads;
        if (!Balance(A,P.Center(A),K,&Loads)) return;
        FVector Support=FVector::ZeroVector,Reference=FVector::ZeroVector;
        int Contacts=0;
        double Weight=0.,Suspension=0.;
        for (int L=0;L<8;++L)
        {
            if (!A.Loaded(L)) continue;
            const auto Arm=((P.Roots[FSample::Slot(L)]*A.Body).GetLocation()-P.Center(A)).GetSafeNormal2D();
            Reference+=Arm;
            ++Contacts;
            if (L==K) continue;
            // Long alternating reaches can put one grip in tension and
            // another above body weight. Bound its influence on *lean*
            // so one corner cannot reverse the missing side. Balance
            // still uses the full forces, including negative reactions.
            const double W=.25+FMath::Clamp(Loads[L].Z,0.,.45);
            Suspension+=W*FMath::Clamp(1.-A.Foot(L).Normal.Z,0.,1.);
            Support+=Arm*W;
            Weight+=W;
        }
        if (Weight<=0.) return;
        // A wall's entire footprint is offset from the centre. Only the
        // change from the supported stance is a new unsupported moment.
        Support-=Reference*(Weight/Contacts);
        const double Amount=FMath::Min(1.,Support.Size()/Weight)*Suspension/Weight;
        Axis=Support.GetSafeNormal()^FVector::UpVector;
        if (!Axis.IsUnit()) return;
        Angle=FMath::DegreesToRadians(FMath::Clamp(HangAngle.GetValueOnGameThread(),0.f,30.f))*Amount;
        Drop=FMath::Clamp(HangDrop.GetValueOnGameThread(),0.f,30.f)*Amount;
        const double Rise=FMath::Clamp(double(HangAttack.GetValueOnGameThread()),.1,3.);
        const double Recovery=FMath::Clamp(double(HangRecovery.GetValueOnGameThread()),.1,3.);
        Peak=double(FMath::Clamp(FMath::RoundToInt(Count*Rise/(Rise+Recovery)),2,Count-2))/Count;
        const double Minimum=FMath::Sqrt(6.*Drop/120.);
        if (Active()) Seconds=FMath::Max3(Seconds,FMath::Max(Rise,Minimum)/Peak,
            FMath::Max(Recovery,Minimum)/(1.-Peak));
    }
    void Apply(const FPlan& P,FSample& B,double T) const
    {
        if (!Active() || T>=1.) return;
        // Land exactly on a sample at the reversal. Cubic easing keeps
        // zero velocity but avoids sub-resolution steps near the peak.
        const double U=T<Peak ? T/Peak : (1.-T)/(1.-Peak);
        const double W=U*U*(3.-2.*U);
        P.Orient(B,FQuat(Axis,Angle*W)*B.Body.GetRotation(),P.Center(B)-FVector::UpVector*(Drop*W));
    }
};

bool FPlan::Transfer(int K,const FAnchor& Goal,FVector Travel,int Partner,const FAnchor* Other)
{
    const auto A=Route.Last();
    if (A.Repeated(K) || A.Repeated(Partner) || (!Goal.Tripod && (K>=4 || A.Upper.IsEmpty()))) return false;
    const auto& Old=A.Foot(K);
    const int Slot=FSample::Slot(K);
    const bool Extend=A.Points[Slot].Last().IsZero();
    double Length=(Old.Head()-Goal.Head()).Size();
    if (Partner>=0)
    {
        if (Extend || !Other || !Goal.Tripod || !Other->Tripod || Partner==K ||
            !A.Loaded(K) || !A.Loaded(Partner) || Goal.SplitGrip() || Other->SplitGrip()) return false;
        Length=FMath::Max(Length,(A.Foot(Partner).Head()-Other->Head()).Size());
    }
    const int Count=Extend ? 96 : 72;
    double Time=Extend ? 1.65 : FMath::Max(.54,Length/128.);
    FHang Hang;
    if (Partner<0 && !Travel.IsZero() && (ChangingFeet || Spatial)) Hang.Prepare(*this,A,K,Count,Time);
    if (Spatial) Time=FMath::Max(Time,Travel.Size()/GaitDrive::Speeds[Pace]);
    const int Base=Route.Num();
    for (int J=1;J<=Count;++J)
    {
        auto& B=Route.Add_GetRef(A);
        const double T=double(J)/Count;
        B.Seconds=Time/(Count*Tempo);
        B.Body.AddToTranslation(Travel*Smooth(T));
        Hang.Apply(*this,B,T);
        B.Swing=K;
        B.Partner=Partner;
        B.MidSwing=J==(Hang.Active() ? FMath::RoundToInt(Hang.Peak*Count) : Count/2);
        B.OpenBeforeLoad=J==FMath::CeilToInt(.80*Count);
        B.InCurl=T>=.32 && T<=.55;
        const double Turn=Smooth((T-.24)/.5);
        auto LiftFoot=[&](int Index,const FAnchor& From,const FAnchor& To)
        {
            auto& P=B.Foot(Index);
            P=FAnchor();
            P.Rotation=FQuat::Slerp(From.Rotation,To.Rotation,Turn);
            P.Angles=FMath::Lerp(From.Angles,To.Angles,Turn);
            P.Normal=To.Normal;
            if (Extend)
            {
                const FVector Lift=To.Head()+To.Normal*16.;
                const FVector Straight=From.Head()+From.Rotation.GetAxisZ()*(Lift-From.Head()).Size();
                P.Point=FMath::Lerp(From.Head(),FMath::Lerp(Straight,Lift,Turn),Smooth(T/.8))-
                    To.Normal*(16.*Smooth((T-.8)/.2));
                if (Turn<.001) P.Angles=FVector::ZeroVector;
            }
            else
            {
                const double Height=14.*Smooth(FMath::Min(T,1.-T)/.2);
                P.Point=FMath::Lerp(From.Head(),To.Head(),Smooth((T-.2)/.6))+To.Normal*Height;
                GaitClaws::Curl(P.Angles,Turn,Height,LidScale,0.);
            }
            if (T<.2 || T>.8)
            {
                P.Grip=T<.2 ? From.Grip : To.Grip;
                if (P.Grip>0.) P.Offset=-P.Normal*.8;
            }
            if (J==Count)
            {
                P=To;
                if (To.Tripod) B.Missing&=~(1<<Index);
                else B.Missing|=1<<Index;
            }
        };
        LiftFoot(K,Old,Goal);
        if (Partner>=0) LiftFoot(Partner,A.Foot(Partner),*Other);
        if ((!Travel.IsZero() || J==1 || J==Count) && !Balance(B,Center(B),K))
        {
            if (Partner<0) UE_LOG(LogTemp,Display,TEXT("Brace support refused foot %d pose %d"),K,J);
            return false;
        }
        if (J==Count)
        {
            B.LastLanding=K;
            B.LastPartner=Partner;
            B.Swing=B.Partner=-1;
            if (!Balance(B,Center(B),-1)) return false;
        }
        for (int L=0;L<8;++L)
        {
            if (K!=L && L!=Partner && Travel.IsZero()) continue;
            const int I=FSample::Slot(L);
            const auto Frame=Roots[I]*B.Body;
            if (L!=K && L!=Partner && !A.Foot(L).Tripod && A.Points[I].Last().IsZero())
            {
                B.Foot(L).Point=Frame.GetLocation();
                B.Foot(L).Rotation=Frame.GetRotation()*B.Last[I];
                continue;
            }
            const auto& Foot=B.Foot(L);
            B.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
            const FVector Tip=Frame.InverseTransformPosition(Foot.Head());
            auto& Points=B.Points[I];
            if (Extend)
            {
                const double Size=Tip.Size()/40.;
                const FVector Axis=Frame.InverseTransformVectorNoScale(Old.Rotation.GetAxisZ());
                for (int M=1;M<=40;++M) Points[M]=Axis*(Size*M);
                if (!Turn) continue;
            }
            const auto Seed=Points;
            const FVector Out=FVector::VectorPlaneProject(Frame.GetLocation()-Center(B),Foot.Normal).GetSafeNormal();
            const FVector Bow=Frame.InverseTransformVectorNoScale(Foot.Normal+Out*.7);
            const auto Terminal=B.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
            if (!Arch(Seed,Seed.Last()-Tip,Terminal,Bow,Limits[I],Extend ? Turn : Smooth(T),0.,Points,true))
            {
                if (Partner<0) UE_LOG(LogTemp,Display,TEXT("Brace reach refused foot %d pose %d limb %d"),K,J,L);
                return false;
            }
        }
    }
    // Keep both per-slice limits and a uniform fallback for moving loads.
    double Period=FMath::Sqrt(6.*Travel.Size()/235.)/Count;
    for (int J=Base;J<Route.Num();++J)
    for (int I=0;I<8;++I)
    {
        if (Travel.IsZero() && I!=Slot && (Partner<0 || I!=FSample::Slot(Partner))) continue;
        auto& B=Route[J];
        const auto& Prev=Route[J-1];
        const double Roll=FMath::RadiansToDegrees(Prev.Last[I].AngularDistance(B.Last[I]));
        const double Turn=FMath::Max(Roll,PeakTurn(Prev.Points[I],B.Points[I]));
        const double Limit=1.01*Turn/Rates[I];
        B.Seconds=FMath::Max(B.Seconds,Limit);
        Period=FMath::Max(Period,Limit);
    }
    if (Travel.IsZero())
    {
        // No change in load, including during a mid-air repair.
        if (Tempo==1.)
            for (int J=Base;J<Route.Num();++J) Route[J].Seconds=FMath::Max(Period,Time/Count);
    }
    else if (!TimeBeat(Base,Time/Count,Period)) return false;
    if (Goal.Tripod) Route.Last().Foot(K).LandingIndex=Landings.Add(Goal);
    if (Other) Route.Last().Foot(Partner).LandingIndex=Landings.Add(*Other);
    return true;
}

bool FPlan::AssistStep(FVector Travel)
{
    const auto Start=Route[0];
    End=Start.Body;
    End.AddToTranslation(Travel);
    const auto Dir=Travel.GetSafeNormal();
    TArray<int> Order;
    TArray<int> Fold,Deploy;
    FAnchor Sites[8];
    for (int K=0;K<8;++K)
    {
        const auto& A=Start.Foot(K);
        if (K>=4)
        {
            if (!A.Tripod) continue;
            if (!BraceSite(Start,K,Travel,Dir,Sites[K],true)) return false;
            if ((Sites[K].Head()-A.Head()).Size()>5.) Order.Add(K);
            continue;
        }
        const int I=FSample::Slot(K);
        const FVector Socket=(Roots[I]*End).GetLocation();
        const FVector Out=(Socket-End.GetLocation()).GetSafeNormal2D();
        const FVector Rest=Center(Start)+Travel+Out*134.;
        const FVector Axis=FVector::DownVector;
        double Best=BIG_NUMBER;
        // Reach across a void only when the entire tripod fits. Otherwise
        // shorten towards its near edge and let the roof carry the weight.
        for (int N=0;N<=20;++N)
        {
            const double Offset=10.*((N+1)/2)*(N%2 ? 1. : -1.);
            const FVector Ray=Rest+Dir*Offset;
            FAnchor B;
            if (!Probe(Ray,Ray+Axis*200.,B) || (B.Normal|Axis)>-.99 ||
                (B.Point-Socket).Size()>198. || (B.Point-(Socket-Travel)).Size()>208. ||
                !Plant(A,B)) continue;
            const double Cost=FMath::Abs(Offset)-.16*Offset;
            if (Cost<Best) { Sites[K]=B; Best=Cost; }
            if (Best<=FMath::Abs(Offset)*.84) break;
        }
        if (Best==BIG_NUMBER)
        {
            if (Travel.Size()<1.) return false;
            if (!Start.Points[I].Last().IsZero()) Fold.Add(K);
            continue;
        }
        if (Start.Points[I].Last().IsZero()) { Deploy.Add(K); continue; }
        if ((Sites[K].Head()-A.Head()).Size()>5.) Order.Add(K);
    }
    // Withdraw before travelling; only extend after the receiving tripod
    // has been fitted, from the new body position.
    if (Fold.Num()==2 && ChangePair(Fold[0],FAnchor(),Fold[1],FAnchor())) Fold.Reset();
    while (!Fold.IsEmpty())
    {
        const int J=Fold.IndexOfByPredicate([&](int K){return !Route.Last().Repeated(K);});
        if (J<0 || !ChangeBrace(Fold[J],FAnchor())) return false;
        Fold.RemoveAt(J);
    }
    if (Order.IsEmpty()) return false;
    int Braces=0;
    for (int K=4;K<8;++K) Braces+=Start.Loaded(K);
    Order.Sort([&](int L,int R)
    {
        auto Score=[&](int K)
        {
            return (Route.Last().Repeated(K) ? -1000. : 0.)+(Braces==1 && K>=4 ? 500. : 0.)+
                ((Start.Foot(K).Point-Center(Start))|Dir)+(K<4 ? 16. : 0.);
        };
        return Score(L)>Score(R);
    });
    // A single brace can have been the previous landing. Leave another
    // beat between its new placement and the possible final withdrawal.
    if (Braces==1 && Order.Num()>=3 && Order.Last()>=4) Swap(Order[1],Order.Last());
    // Pair a lower step with an upper reach on the other side. A split
    // floor gets a one-foot beat first, leaving reserve for a tile loss.
    const bool Split=Algo::AnyOf(Start.Feet,[&](const FAnchor& A){return A.Component!=Start.Feet[0].Component;});
    const int Count=Order.Num();
    const FVector Beat=Travel/double(Count);
    while (!Order.IsEmpty())
    {
        const int K=Order[0];
        Order.RemoveAt(0);
        bool Paired=false;
        int Reserve=0;
        for (int I=0;I<8;++I) Reserve+=Route.Last().Loaded(I);
        if (Reserve>=6 && !(Split && Order.Num()==Count-1))
        {
            for (int J=Order.Num()-1;J>=0;--J)
            {
                const int L=Order[J];
                if ((L<4)==(K<4) || Route.Last().Repeated(L) || !Sites[L].Tripod) continue;
                if (Reserve==6 && !Route.Last().CanPair(K,L)) continue;
                const int Base=Route.Num();
                const int Marks=Landings.Num();
                if (Transfer(K,Sites[K],Beat*2.,L,&Sites[L]) && ClearBeat(Base))
                {
                    Paired=true;
                    Order.RemoveAt(J);
                    break;
                }
                Route.SetNum(Base,EAllowShrinking::No);
                Landings.SetNum(Marks,EAllowShrinking::No);
            }
        }
        if (!Paired && !Transfer(K,Sites[K],Beat)) return false;
    }
    if (Deploy.Num()!=2 || !ChangePair(Deploy[0],Sites[Deploy[0]],Deploy[1],Sites[Deploy[1]]))
        for (int K:Deploy) if (!ChangeBrace(K,Sites[K])) return false;
    return true;
}

bool FPlan::ReleaseBraces()
{
    // Release only over a self-supporting landing. Recover the folded
    // orientation along the socket's own axis before shortening to zero.
    auto Ground=Route.Last();
    if (Ground.Missing) return false;
    Ground.Upper.Reset();
    if (!Balance(Ground,Center(Ground),-1)) return false;
    TArray<int> Active;
    for (int K=4;K<8;++K) if (Route.Last().Loaded(K)) Active.Add(K);
    if (Active.Num()==2 && ChangePair(Active[0],FAnchor(),Active[1],FAnchor())) return true;
    while (!Active.IsEmpty())
    {
        const int Next=Active.IndexOfByPredicate([&](int I){return !Route.Last().Repeated(I);});
        if (Next<0) return false;
        const int K=Active[Next];
        Active.RemoveAt(Next);
        const auto A=Route.Last();
        const auto& Old=A.Foot(K);
        const int I=FSample::Slot(K);
        const auto Frame=Roots[I]*A.Body;
        const auto& Chain=A.Points[I];
        const FVector Axis=Chain[1].GetSafeNormal();
        const FQuat Fold=(FQuat::FindBetweenNormals(A.Last[I].GetAxisZ(),Axis)*A.Last[I]).GetNormalized();
        const FVector Lift=Frame.InverseTransformPosition(Old.Head()+Old.Normal*16.);
        constexpr int Count=96;
        const int Base=Route.Num();
        double Period=1.45/(Count*Tempo);
        for (int J=1;J<=Count;++J)
        {
            auto& B=Route.Add_GetRef(A);
            const double T=double(J)/Count;
            const double Turn=Smooth((T-.2)/.54);
            const double Shrink=1.-Smooth((T-.74)/.26);
            auto& P=B.Foot(K);
            P=FAnchor();
            P.Normal=Old.Normal;
            B.Last[I]=FQuat::Slerp(A.Last[I],Fold,Turn);
            P.Rotation=Frame.GetRotation()*B.Last[I];
            P.Angles=Turn>.999 ? FVector::ZeroVector : Old.Angles*(1.-Turn);
            if (T<.2) { P.Grip=Old.Grip; P.Offset=-P.Normal*.8; }
            const FVector Withdraw=FMath::Lerp(Chain.Last(),Lift,Smooth(T/.2));
            const FVector Tip=FMath::Lerp(Withdraw,Axis*Lift.Size(),Turn)*Shrink;
            P.Point=Frame.TransformPosition(Tip);
            auto& Points=B.Points[I];
            if (Turn==1.)
            {
                for (int M=1;M<=40;++M) Points[M]=Tip*(M/40.);
            }
            else
            {
                const double Size=FMath::Lerp((Chain[40]-Chain[39]).Size(),Lift.Size()/40.,Turn);
                const FVector Bow=Frame.InverseTransformVectorNoScale(P.Normal);
                if (!Arch(Chain,Chain.Last()-Tip,B.Last[I].GetAxisZ()*Size,Bow,Limits[I],
                    Smooth(T/.2),0.,Points,true)) return false;
                for (int M=1;M<39;++M)
                    Points[M]=FMath::Lerp(Points[M],Tip*(M/40.),Turn);
                for (int M=1;M<=40;++M) if ((Points[M]-Points[M-1]).Size()>Limits[I]) return false;
            }
            B.Swing=J<Count ? K : -1;
            if (J==Count) { B.LastLanding=K; B.LastPartner=-1; }
            if (!Balance(B,Center(B),-1)) return false;
            const auto& Prev=Route.Last(1);
            const double TurnBound=FMath::Max(PeakTurn(Prev.Points[I],Points),
                FMath::RadiansToDegrees(Prev.Last[I].AngularDistance(B.Last[I])));
            Period=FMath::Max(Period,1.01*TurnBound/Rates[I]);
        }
        for (int J=Base;J<Route.Num();++J) Route[J].Seconds=Period;
    }
    return true;
}

bool FPlan::Rescue()
{
    // A disappearing loaded support is never retained in the load solve.
    // Freeze the shell, finish the already airborne foot under reserve
    // support, then plant the displaced limb from the new stable base.
    auto Held=Route[Cursor];
    if (Held.Upper.Num()!=4) return false;
    for (int K=4;K<8;++K)
        if (K!=Held.Swing && K!=Held.Partner && !Held.Loaded(K) &&
            !Held.Points[FSample::Slot(K)].Last().IsZero()) return false;
    TArray<int> Lost;
    for (int K=0;K<8;++K)
        if (Held.Loaded(K) && !Current(Held.Foot(K)))
        {
            Lost.Add(K);
            Held.Missing|=1<<K;
        }
    if (Lost.IsEmpty() || Lost.Num()>4) return false;
    Held.Acceleration=FVector::ZeroVector;
    if (!Balance(Held,Center(Held),Held.Swing)) return false;
    auto Repair=Continuation(Held);
    Repair->Assist=true;
    if (Held.Swing>=0)
    {
        int J=Cursor+1;
        while (J<Route.Num() && Route[J].Swing>=0) ++J;
        if (Held.Partner>=0) Repair->Route[0].Missing|=1<<Held.Partner;
        if (J>=Route.Num()) return false;
        for (int K:{Held.Swing,Held.Partner})
        {
            if (K<0) continue;
            auto Destination=Route[J].Foot(K);
            if (Destination.Tripod && !Current(Destination))
            {
                if (K>=4) return false;
                Destination=FAnchor();
                Destination.Rotation=Held.Foot(K).Rotation;
                Destination.Angles=Held.Foot(K).Angles;
                Destination.Point=Held.Foot(K).Head()+FVector::UpVector*24.;
            }
            if (!Repair->Transfer(K,Destination,FVector::ZeroVector)) return false;
        }
    }
    // Try both orderings. A lifted claw is never counted towards its own
    // rescue; the other missing foot remains unloaded until its touchdown.
    int Trials=0;
    auto Restore=[&](auto&& Self,int Index)->bool
    {
        if (Index==Lost.Num()) return true;
        const int Base=Repair->Route.Num(),Count=Repair->Landings.Num(),K=Lost[Index];
        if (Repair->Route.Last().Repeated(K)) return false;
        const auto& A=Held.Foot(K);
        FVector U,V;
        A.Normal.FindBestAxisVectors(U,V);
        for (double D:{16.,28.,42.,56.,72.})
        for (auto Axis:{U,-U,V,-V})
        {
            const FVector Ray=A.Point+Axis*D;
            FAnchor Site;
            if (!Probe(Ray+A.Normal*10.,Ray-A.Normal*18.,Site) || (Site.Normal|A.Normal)<.99 ||
                !Plant(A,Site)) continue;
            if (++Trials>12) return false;
            if (Repair->Transfer(K,Site,FVector::ZeroVector))
            {
                FSweepBatch Sweeps;
                int J=Index ? Base : 1;
                for (;J<Repair->Route.Num();++J)
                    if (!Clear(Repair->Route[J-1],Repair->Route[J],Sweeps,true)) break;
                if (J==Repair->Route.Num() && Self(Self,Index+1)) return true;
            }
            Repair->Route.SetNum(Base,EAllowShrinking::No);
            Repair->Landings.SetNum(Count);
        }
        return false;
    };
    if (!Restore(Restore,0))
    {
        bool Found=false;
        if (Lost.Num()==2)
        {
            Swap(Lost[0],Lost[1]);
            Trials=0;
            Found=Restore(Restore,0);
        }
        if (!Found)
        {
            // No replacement within reach: catch on the remaining
            // tripods, withdraw the failed feet, and let the next
            // suspended stride search for a new bank.
            if (Lost.ContainsByPredicate([](int K){return K>=4;})) return false;
            if (Lost.Num()>1 && Repair->Route.Last().Repeated(Lost[0])) Swap(Lost[0],Lost.Last());
            for (int K:Lost)
            {
                auto& Foot=Repair->Route.Last().Foot(K);
                FAnchor Withdraw;
                Withdraw.Point=Foot.Head()+FVector::UpVector*28.;
                Withdraw.Rotation=Foot.Rotation;
                Withdraw.Angles=Foot.Angles;
                if (!Repair->Transfer(K,Withdraw,FVector::ZeroVector)) return false;
            }
            FSweepBatch Batch;
            for (int J=1;J<Repair->Route.Num();++J)
                if (!Clear(Repair->Route[J-1],Repair->Route[J],Batch,true)) return false;
        }
    }
    Route=MoveTemp(Repair->Route);
    Landings=MoveTemp(Repair->Landings);
    End=Held.Body;
    Cursor=0;
    Checked=Route.Num()-1;
    Credit=0.;
    LastTime=Host->GetWorld()->GetTimeSeconds();
    UE_LOG(LogTemp,Display,TEXT("Beholder rescue: %d lost, first slot %d, airborne %d"),
        Lost.Num(),FSample::Slot(Lost[0]),Held.Swing<0 ? -1 : FSample::Slot(Held.Swing));
    return Stance(Host.Get());
}
