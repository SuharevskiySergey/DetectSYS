// Compare sockets in the proposed stance, not by index. Charge another
// deployment only when the current contact cannot be retained in this lane.
static double SupportCost(const FPlan& P,const FSample& Start,const FSample& Pose,int K,const FAnchor& Site)
{
    const int I=FSample::Slot(K);
    const auto Frame=P.Roots[I]*Pose.Body;
    const FVector Root=Frame.GetLocation(),Arm=Site.Head()-Root;
    const double Reach=40.*P.Limits[I]*Frame.GetScale3D().X;
    if (Reach<=0. || Arm.Size()>Reach) return BIG_NUMBER;
    const double Bend=1.-((Root-P.Center(Pose)).GetSafeNormal()|Arm.GetSafeNormal());
    const bool Retain=Start.Loaded(K) && (Start.Foot(K).Normal|Site.Normal)>.97;
    const double Grip=Site.Grip>0. ? 4./FMath::Max(.05,Site.Grip) : 0.;
    return 24.*Arm.Size()/Reach+16.*Bend+Grip+(Retain ? 0. : 6.)+(P.Revisit(Site) ? 90. : 0.);
}

// Inside corners. Each support belongs to its physical socket throughout
// the transfer. Only the working set and the navigation frame change.
namespace FaceStride
{
struct FPlanner : Edge::FPlanner
{
    explicit FPlanner(FPlan& Plan) : Edge::FPlanner(Plan) { Inside=true; }

    FReach Reach(int K,const FAnchor& Site) const
    {
        if (Site.Tripod) return {K,Site};
        const auto& A=P.Route.Last();
        const auto Frame=P.Roots[FSample::Slot(K)]*A.Body;
        const auto Q=A.Foot(K).Rotation;
        FAnchor Seat;
        Seat.Point=Frame.GetLocation();
        Seat.Rotation=(FQuat::FindBetweenNormals(Q.GetAxisZ(),Frame.GetRotation().GetAxisX())*Q).GetNormalized();
        return {K,Seat};
    }

    // Reversing at a corner may call for both wrists we just folded.
    // Step one retained foot along the old face first; do not erase the
    // preceding contact event or count a body shift as another footfall.
    bool OpenLane(const int (&Selected)[4])
    {
        if (Algo::AnyOf(Selected,[&](int K){return !Initial.Loaded(K) && !Initial.Repeated(K);})) return true;
        const FVector Along=FVector::VectorPlaneProject(-M,N).GetSafeNormal();
        const int Base=P.Route.Num(),Marks=P.Landings.Num();
        for (int K:Selected)
        {
            if (!Initial.Loaded(K) || Initial.Repeated(K)) continue;
            const auto& Old=Initial.Foot(K);
            FAnchor Step;
            if (!FindSite(K,Old.Point+Along*22.,N,Old.Grip>0.,Step) ||
                (Step.Point-Old.Point).Size()<15.) continue;
            const FVector Shift=FVector::VectorPlaneProject(From-Old.Point,N).GetSafeNormal()*12.;
            const bool ShiftWeight=!Balance(Initial,From,K);
            const auto Q=Initial.Body.GetRotation();
            if ((!ShiftWeight || Beat(-1,{},From+Shift,Q)) && Beat(K,Step,{},FQuat::Identity) &&
                (!ShiftWeight || Beat(-1,{},From,Q)) && P.ClearBeat(Base)) return true;
            P.Route.SetNum(Base,EAllowShrinking::No);
            P.Landings.SetNum(Marks,EAllowShrinking::No);
        }
        return false;
    }

    // Four original holds -> six -> four old/new holds while the middle
    // pair crosses -> six -> four. Fit the same clock as an outside turn.
    bool PairStroke(const int (&Selected)[4],const FAnchor (&Sites)[4][8])
    {
        TArray<FReach,TInlineAllocator<2>> Add,Keep,Remove;
        for (int J=0;J<4;++J)
        {
            const int K=Selected[J];
            if (!Initial.Loaded(K)) Add.Add({K,Sites[J][K]});
            else if (!Initial.Foot(K).SameSupport(Sites[J][K])) Keep.Add({K,Sites[J][K]});
        }
        for (int K=0;K<8;++K)
            if (Initial.Loaded(K) && !Algo::AnyOf(Selected,[K](int L){return L==K;})) Remove.Add(Reach(K,{}));
        if (Add.Num()!=2 || Keep.Num()!=2 || Remove.Num()!=2) return false;

        const FVector Delta=To-From;
        D=FVector::VectorPlaneProject(-M,N).GetSafeNormal();
        Side=N^D;
        if (!D.IsUnit()) return false;
        Guides.Add({P.Route.Num()-1,From,0.});
        if (!Move(From) || !TryPair(Add[0],Add[1])) return false;
        // Even an in-place change of face has a small compression and pull.
        const bool Pivot=Delta.Size()<10.;
        Guide(From+Delta*.25-(Pivot ? N*4. : FVector::ZeroVector));
        if (!TryPair(Keep[0],Keep[1])) return false;
        Guide(From+Delta*.75-(Pivot ? M*4. : FVector::ZeroVector));
        if (!TryPair(Remove[0],Remove[1])) return false;
        Guide(To);
        return CarryThrough() && P.ClearBeat(Guides[0].Index+1);
    }

    bool PlanStep(FVector Travel,FVector Normal,bool Exchange)
    {
        From=P.Center(Initial);
        To=From+Travel;
        N=Initial.Up();
        M=Normal;
        FAnchor Surface;
        if (!P.Probe(To,To-M*155.,Surface) || (Surface.Normal|M)<.995 ||
            ((To-Surface.Point)|M)<65.) return false;
        M=Surface.Normal;
        const FQuat Facing=Exchange ? Initial.Body.GetRotation() :
            (FQuat::FindBetweenNormals(N,M)*Initial.Body.GetRotation()).GetNormalized();
        FSample EndPose=Initial;
        P.Orient(EndPose,Facing,To);

        // Choose a tangent frame anchored to the shell, not to the world
        // or to the order in which the wall was discovered.
        const auto X=Facing.GetAxisX(),Y=Facing.GetAxisY();
        Side=FVector::VectorPlaneProject(FMath::Abs(M|X)<FMath::Abs(M|Y) ? X : Y,M).GetSafeNormal();
        const FVector Along=Side^M;
        const bool Home=(Facing.GetAxisZ()|M)>.99999;
        const double Span=Home ? 96. : 70.;
        FPatch Origin;
        if (Exchange && (!P.Probe(From,From-N*155.,Origin) || (Origin.Normal|N)<.995)) return false;
        const FVector Away=FVector::VectorPlaneProject(N,M);
        FAnchor Sites[4][8];
        double Costs[4][8];
        for (int J=0;J<4;++J)
        {
            FVector Offset=Side*(J&1 ? Span : -Span)+Along*(J&2 ? Span : -Span);
            if (Exchange && Away.SizeSquared()>.001)
            {
                // In a slanted corner the low row can be behind the old
                // face. Slide it up the new plane, leaving room for the
                // spread digits and the normal approach of the eye.
                const double Gap=(Surface.Point+Offset-Origin.Point)|N;
                const double Margin=28.+24.*FMath::Max(0.,-(M|N));
                if (Gap<Margin) Offset+=Away*((Margin-Gap)/Away.SizeSquared());
            }
            for (int K=0;K<8;++K)
            {
                Costs[J][K]=BIG_NUMBER;
                if (!Exchange && !Initial.Loaded(K)) continue;
                const int I=FSample::Slot(K);
                const auto Frame=P.Roots[I]*EndPose.Body;
                const FVector Root=Frame.GetLocation(),Radial=(Root-To).GetSafeNormal();
                if ((Radial|Offset)<0. || (Radial|(Surface.Point+Offset-Root))<0.) continue;
                auto& A=Sites[J][K];
                if (!FindSite(K,Surface.Point+Offset,M,false,A)) continue;
                // Prefer near sockets. Break ties by extension reserve and
                // angular departure from the socket, keeping lanes distinct.
                Costs[J][K]=((Root-Surface.Point)|M)+SupportCost(P,Initial,EndPose,K,A);
            }
        }
        // Joint assignment avoids spending the only feasible socket for
        // a narrow landing on an earlier, unconstrained lane.
        int Selected[4]={},Candidate[4]={};
        double Best=BIG_NUMBER;
        auto Assign=[&](auto&& Self,int J,int Mask,double Cost)->void
        {
            if (J==4)
            {
                if (Exchange && !Algo::AnyOf(Candidate,[&](int K){return !Initial.Loaded(K);})) return;
                auto Test=EndPose;
                Test.Missing=uint8(~Mask);
                for (int L=0;L<4;++L) Test.Foot(Candidate[L])=Sites[L][Candidate[L]];
                if (!Balance(Test,To,-1)) return;
                Best=Cost;
                for (int L=0;L<4;++L) Selected[L]=Candidate[L];
                return;
            }
            for (int K=0;K<8;++K)
            {
                if ((Mask&(1<<K)) || Cost+Costs[J][K]>=Best) continue;
                Candidate[J]=K;
                Self(Self,J+1,Mask|(1<<K),Cost+Costs[J][K]);
            }
        };
        Assign(Assign,0,0,0.);
        if (Best==BIG_NUMBER) return false;

        if (Exchange)
        {
            if (!OpenLane(Selected)) return false;
            const int Base=P.Route.Num(),Marks=P.Landings.Num(),Pace=P.Pace;
            FPlanner Stroke(P);
            Stroke.From=From;
            Stroke.To=To;
            Stroke.N=N;
            Stroke.M=M;
            if (Stroke.PairStroke(Selected,Sites))
            {
                P.Route.Last().SupportNormal=Home ? FVector::ZeroVector : M;
                P.End=P.Route.Last().Body;
                return true;
            }
            P.Route.SetNum(Base,EAllowShrinking::No);
            P.Landings.SetNum(Marks,EAllowShrinking::No);
            P.Pace=Pace;
        }
        if (Initial.SupportNormal.IsZero() && !Beat(-1,FAnchor(),From,Initial.Body.GetRotation())) return false;
        // Land and load all newly deployed hooks first, then reposition
        // the retained feet. Only release the old feet over a stable set.
        for (bool Replant:{false,true})
        {
            // Pull against the new grips while the old feet still push.
            if (Exchange && Replant && !Travel.IsNearlyZero() && !Beat(-1,FAnchor(),To,Facing)) return false;
            TArray<int> Pending;
            for (int J=0;J<4;++J)
            {
                const int K=Selected[J];
                if (Initial.Loaded(K)!=Replant) continue;
                if (Replant && Initial.Foot(K).SameSupport(Sites[J][K])) continue;
                Pending.Add(J);
            }
            Pending.StableSort([&](int L,int R)
            {
                return ((Sites[L][Selected[L]].Point-Sites[R][Selected[R]].Point)|Travel)>0.;
            });
            if (Pending.Num()==2)
            {
                const int L=Pending[0],R=Pending[1];
                if (TryPair({Selected[L],Sites[L][Selected[L]]},{Selected[R],Sites[R][Selected[R]]})) continue;
            }
            while (!Pending.IsEmpty())
            {
                const int Index=Pending.IndexOfByPredicate([&](int J)
                {
                    const auto& A=P.Route.Last();
                    return !A.Repeated(Selected[J]) && Balance(A,P.Center(A),Selected[J]);
                });
                if (Index<0) return Fail(TEXT("transfer"),-1,0);
                const int J=Pending[Index],K=Selected[J];
                Pending.RemoveAt(Index);
                if (!Beat(K,Sites[J][K],{},FQuat::Identity)) return false;
            }
        }
        if (!Exchange && (!Travel.IsNearlyZero() || !Facing.Equals(Initial.Body.GetRotation())) &&
            !Beat(-1,FAnchor(),To,Facing)) return false;
        TArray<FReach,TInlineAllocator<4>> Release;
        for (int K=0;K<8;++K)
        {
            const auto& A=P.Route.Last();
            if (!A.Loaded(K) || Algo::AnyOf(Selected,[K](int L){return L==K;})) continue;
            Release.Add(Reach(K,FAnchor()));
        }
        if (Release.Num()!=2 || !TryPair(Release[0],Release[1]))
            for (const auto& R:Release)
                if (!Beat(R.K,R.Site,{},FQuat::Identity)) return false;
        auto& Held=P.Route.Last();
        Held.SupportNormal=Home && !Held.Upper.ContainsByPredicate([](const FAnchor& A){return A.Tripod;}) ?
            FVector::ZeroVector : M;
        P.End=Held.Body;
        return true;
    }
};
}

bool FPlan::ChangeBrace(int K,const FAnchor& Site,FVector Carry)
{
    FaceStride::FPlanner Planner(*this);
    const auto R=Planner.Reach(K,Site);
    if (!Planner.Beat(K,R.Site,{},FQuat::Identity,{},Carry)) return false;
    if (!Site.Tripod && K<4) Route.Last().Missing|=1<<K;
    return Balance(Route.Last(),Center(Route.Last()),-1);
}

bool FPlan::ChangePair(int K,const FAnchor& A,int L,const FAnchor& B,FVector Carry)
{
    FaceStride::FPlanner Planner(*this);
    if (!Planner.TryPair(Planner.Reach(K,A),Planner.Reach(L,B),Carry)) return false;
    if (!A.Tripod)
        for (int I:{K,L}) if (I<4) Route.Last().Missing|=1<<I;
    return true;
}

// A lift that succeeds locally may strand a later tripod. Roll back both
// sampled poses and landing guards when trying the next order.
bool FPlan::WalkTransfers(TConstArrayView<int> Order,const FSample& Pose,FVector Beat)
{
    int Budget=24;
    auto Walk=[&](auto&& Self,int Pending)->bool
    {
        if (!Pending) return true;
        for (int K:Order)
        {
            if (!(Pending&(1<<K))) continue;
            const int Base=Route.Num(),Marks=Landings.Num();
            const auto& Held=Route.Last();
            if (Held.Repeated(K) || !Balance(Held,Center(Held),K)) continue;
            if (--Budget<0) return false;
            for (int L:Order)
            {
                if (L<=K || !(Pending&(1<<L)) || !Route.Last().CanPair(K,L)) continue;
                if (Transfer(K,Pose.Foot(K),Beat*2.,L,&Pose.Foot(L)) && ClearBeat(Base) &&
                    Self(Self,Pending^(1<<K)^(1<<L))) return true;
                Route.SetNum(Base,EAllowShrinking::No);
                Landings.SetNum(Marks,EAllowShrinking::No);
            }
            if (Transfer(K,Pose.Foot(K),Beat) && Self(Self,Pending^(1<<K))) return true;
            Route.SetNum(Base,EAllowShrinking::No);
            Landings.SetNum(Marks,EAllowShrinking::No);
        }
        return false;
    };
    int Pending=0;
    for (int K:Order) Pending|=1<<K;
    return Walk(Walk,Pending);
}

bool FPlan::CarryStride(const int (&Order)[4],const FAnchor (&Sites)[4],FVector Travel)
{
    const auto Start=Route[0];
    const auto Next=Center(Start)+Travel;
    // Leave one row fixed where possible. Its next target includes the
    // unpaid travel, so repeated holds cannot gradually pull the feet back.
    const auto Tangent=FVector::VectorPlaneProject(Travel,Start.Up());
    int Front=0,Back=0;
    for (int K:Order)
    {
        const auto Arm=(Roots[FSample::Slot(K)]*Start.Body).GetLocation()-Center(Start);
        if ((Arm|Tangent)>0.) Front|=1<<K;
        else Back|=1<<K;
    }
    const int Holds[]={Front,Back,INDEX_NONE};
    for (int Hold:Holds)
    {
        if (Hold!=INDEX_NONE && FMath::CountBits(uint32(Hold))!=2) continue;
        FSample Pose=Start;
        Pose.Body.AddToTranslation(Travel);
        TArray<int,TInlineAllocator<4>> Lift;
        bool Fits=true;
        for (int J=0;J<4;++J)
        {
            const int K=Order[J];
            auto& Foot=Pose.Foot(K);
            if ((Hold!=INDEX_NONE && (Hold&(1<<K))) || (Foot.Head()-Sites[J].Head()).Size()<5.)
            {
                Foot.Lag+=Tangent;
                if (Foot.Lag.Size()>48. || SupportCost(*this,Start,Pose,K,Foot)>=BIG_NUMBER)
                    Fits=false;
            }
            else
            {
                Foot=Sites[J];
                Lift.Add(K);
            }
        }
        if (!Fits || !Balance(Pose,Next,-1)) continue;
        if (Lift.IsEmpty())
        {
            // Only the clearance changes, or a reversal has returned
            // the shell to the held footprint. No release is necessary.
            FaceStride::FPlanner Planner(*this);
            Fits=Planner.Beat(-1,FAnchor(),Next,Start.Body.GetRotation());
        }
        else Fits=WalkTransfers(Lift,Pose,Travel/double(Lift.Num()));
        FSweepBatch Batch;
        for (int J=1;Fits && J<Route.Num();++J) Fits=Clear(Route[J-1],Route[J],Batch,true);
        if (Fits)
        {
            for (int K:Order) Route.Last().Foot(K).Lag=Pose.Foot(K).Lag;
            End=Route.Last().Body;
            Flow=true;
            return true;
        }
        Route.SetNum(1,EAllowShrinking::No);
        Landings.Reset();
    }
    return false;
}

// Rank complete support sets, then try the actual load transfers. The
// projection of the sockets supplies the lanes, not a table of partner IDs.
bool FPlan::SelectSupports(FVector Travel,bool Finish)
{
    const auto Start=Route[0];
    if (Start.Count()!=8 || Travel.IsNearlyZero() || Target->ActorHasTag("BeholderReserve")) return false;
    const FVector Up=Start.Up(),Next=Center(Start)+Travel;
    const FVector Dir=FVector::VectorPlaneProject(Travel,Up).GetSafeNormal();
    if (!Dir.IsUnit()) return false;
    int NearMask=0;
    for (int K=0;K<8;++K)
    {
        const auto Socket=(Roots[FSample::Slot(K)]*Start.Body).GetLocation();
        if (((Socket-Center(Start))|Up)<0.) NearMask|=1<<K;
    }
    const int FarMask=255^NearMask;
    // Two banks along the direction of travel are ordinary terrain.
    // Independently failing tiles across a row require the rescue reserve.
    for (int K=0;K<8;++K) for (int L=0;L<K;++L)
    {
        if (!(NearMask&(1<<K)) || !(NearMask&(1<<L)) || !Start.Loaded(K) || !Start.Loaded(L)) continue;
        const auto& A=Start.Foot(K);
        const auto& B=Start.Foot(L);
        if (A.Component!=B.Component && (FMath::Abs((A.Point-B.Point)|Dir)<50. ||
            A.Component->ComponentHasTag("BeholderCarrier") || B.Component->ComponentHasTag("BeholderCarrier")))
            return false;
    }
    auto Pose=Start;
    Pose.Body.AddToTranslation(Travel);
    int Available=0,Active=0;
    double Cost[8]={};
    double Drift[8]={};
    FVector Lane[8];
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        if (Start.Loaded(K)) Active|=1<<K;
        else if (!Start.Points[I].Last().IsZero()) return false;
        const auto Frame=Roots[I]*Pose.Body;
        const auto Root=Frame.GetLocation();
        Lane[K]=FVector::VectorPlaneProject(Root-Next,Up).GetSafeNormal();
        FAnchor Site;
        auto Find=[&](double Offset,FAnchor& Hit)
        {
            if (FarMask&(1<<K)) return BraceSite(Start,K,Travel+Dir*Offset,Dir,Hit,true);
            const FVector At=Next+Lane[K]*134.+Dir*Offset;
            return Probe(At,At-Up*200.,Hit) && (Hit.Normal|Up)>=.97 &&
                Plant(Start.Foot(K),Hit,12.);
        };
        if (!Find(0.,Site)) continue;
        // Retention depends on the actual footprint. A shifted landing
        // chosen to avoid a recent grip must not force a lift by itself.
        Drift[K]=(Site.Head()-Start.Foot(K).Head()).Size();
        if (Revisit(Site))
        {
            for (double Offset:{18.,-18.})
            {
                FAnchor Alternative;
                if (!Find(Offset,Alternative) || Revisit(Alternative) ||
                    Alternative.Component!=Site.Component || (Alternative.Normal|Site.Normal)<.99 ||
                    (Alternative.Head()-Root+Travel).Size()>40.*Limits[I]*Frame.GetScale3D().X ||
                    SupportCost(*this,Start,Pose,K,Alternative)>=BIG_NUMBER) continue;
                Site=Alternative;
                break;
            }
        }
        const double Rank=SupportCost(*this,Start,Pose,K,Site);
        if (Rank>=BIG_NUMBER || (Site.Head()-Root+Travel).Size()>40.*Limits[I]*Frame.GetScale3D().X) continue;
        // Prefer compression to a piercing hold when both cover one lane.
        Cost[K]=Rank+(Site.Normal.Z>.97 ? 0. : 28.);
        Available|=1<<K;
        Pose.Foot(K)=Site;
    }
    // With incomplete overhead coverage a gap can require a long reach
    // along a bank. Keep the longitudinal search and its reserve through
    // the crossing rather than dropping a limb in an uncovered lane.
    if ((Available&FarMask)!=FarMask && !Start.Missing) return false;
    struct FSet { int Mask; double Score; };
    TArray<FSet> Sets;
    for (int Mask=Available;Mask;Mask=(Mask-1)&Available)
    {
        const int Count=FMath::CountBits(uint32(Mask));
        if (Count<3 || (Finish && Mask!=NearMask)) continue;
        double Score=Count==4 ? 0. : Count==3 ? 220. : 300.*(Count-4);
        for (int K=0;K<8;++K) if (Mask&(1<<K))
        {
            Score+=Cost[K];
            for (int L=0;L<K;++L) if (Mask&(1<<L))
                Score+=200.*FMath::Max(0.,(Lane[K]|Lane[L])-.5);
        }
        Pose.Missing=uint8(~Mask);
        TArray<FVector> Loads;
        if (!Balance(Pose,Next,-1,&Loads)) continue;
        for (auto Load:Loads) Score+=12.*Load.SizeSquared();
        Sets.Add({Mask,Score});
    }
    Sets.Sort([](const FSet& A,const FSet& B){return A.Score<B.Score;});
    if (Sets.IsEmpty() || !PrepareUpperRigs()) return false;
    // A temporary hook is wasted if the next stride removes the last
    // bank anyway. In that case try the lasting handoff before a reserve.
    bool BeyondBank=!Finish && (Active&NearMask) && (Active&FarMask) && (Available&NearMask)!=NearMask;
    if (BeyondBank)
    for (int K=0;K<8;++K)
    {
        if (!(NearMask&(1<<K))) continue;
        const FVector At=Next+Travel+Lane[K]*134.;
        FAnchor Floor;
        if (Probe(At,At-Up*200.,Floor) && (Floor.Normal|Up)>=.97 &&
            Plant(Start.Foot(K),Floor,12.)) { BeyondBank=false; break; }
    }
    const auto OriginalEnd=End;
    ChangingFeet=true;
    auto Try=[&](int Mask,bool Late,int Reserve,int Hold,double Carry)
    {
        TArray<int> Add,Keep,Remove;
        for (int K=0;K<8;++K)
        {
            if (Mask&(1<<K))
            {
                if (!Start.Loaded(K)) Add.Add(K);
                else
                {
                    const double Span=(Pose.Foot(K).Head()-Start.Foot(K).Head()).Size();
                    // Keep a stride in reserve for the next handoff.
                    if (Hold&(1<<K))
                    {
                        if (Drift[K]>65.) return false;
                    }
                    else if (Span>5.) Keep.Add(K);
                }
            }
            else if (Start.Loaded(K)) Remove.Add(K);
        }
        auto Lead=[&](int L,int R){return ((Lane[L]-Lane[R])|Dir)>0.;};
        Add.StableSort(Lead);
        Keep.StableSort(Lead);
        const int Changes=Add.Num()+Remove.Num();
        const FVector Advance=Carry>0. ? Travel*Carry/double(Changes+Keep.Num()) : FVector::ZeroVector;
        auto Exchange=[&](TArray<int>& List,bool Land)
        {
            if (List.Num()==2 && Reserve<0)
            {
                const int K=List[0],L=List[1];
                if (ChangePair(K,Land ? Pose.Foot(K) : FAnchor(),L,Land ? Pose.Foot(L) : FAnchor(),
                    Advance*2.)) return true;
            }
            while (!List.IsEmpty())
            {
                const auto& Held=Route.Last();
                const int J=List.IndexOfByPredicate([&](int K)
                    {return !Held.Repeated(K) && (Land || Balance(Held,Center(Held),K));});
                if (J<0 || !ChangeBrace(List[J],Land ? Pose.Foot(List[J]) : FAnchor(),Advance)) return false;
                List.RemoveAt(J);
            }
            return true;
        };
        if (!Exchange(Add,true)) return false;
        if (Reserve>=0)
        {
            FAnchor Hook;
            if (!BraceSite(Start,Reserve,FVector::ZeroVector,Dir,Hook,true) ||
                !ChangeBrace(Reserve,Hook)) return false;
            Remove.Add(Reserve);
        }
        if (!Late && !Exchange(Remove,false)) return false;
        // When the new contacts are already at their destinations only
        // the shell has to move. Otherwise distribute travel over the lifts.
        if (Keep.IsEmpty() && Carry<1.)
        {
            FaceStride::FPlanner Planner(*this);
            if (!Planner.Beat(-1,FAnchor(),Next,Start.Body.GetRotation())) return false;
        }
        else if (!Keep.IsEmpty())
        {
            const FVector Beat=(Travel-Advance*Changes)/double(Keep.Num());
            if (!WalkTransfers(Keep,Pose,Beat)) return false;
        }
        if (Late && !Exchange(Remove,false)) return false;
        if (!Center(Route.Last()).Equals(Next,.001)) return false;
        if (Mask==15)
        {
            auto Ground=Route.Last();
            Ground.Upper.Reset();
            if (!Balance(Ground,Next,-1)) return false;
        }
        FSweepBatch Batch;
        for (int J=1;J<Route.Num();++J)
            if (!Clear(Route[J-1],Route[J],Batch,true)) return false;
        End=Route.Last().Body;
        return true;
    };
    // Try to leave half the footprint fixed. On one face these are
    // the leading/trailing rows in the current travel frame.
    int Front=0;
    for (int K=0;K<8;++K) if ((Lane[K]|Dir)>0.) Front|=1<<K;
    int Attempts=0;
    for (const auto& Set:Sets)
    {
        if (++Attempts>12) break;
        // In mixed stances keep the bank or hooks planted for another
        // beat when reach, end load and swept path all allow it.
        const int Common=Active&Set.Mask;
        const bool Opposite=(Set.Mask&NearMask)==0;
        for (int Bank:{Opposite ? Front : NearMask,Opposite ? (255^Front) : FarMask,0})
        for (double Carry:{1.,.4,0.})
        for (bool Late:{false,true})
        {
            const int Hold=Common&Bank;
            if (Bank && (Set.Mask==NearMask || Set.Mask!=Active || !Hold || Hold==Set.Mask)) continue;
            // Reserve recovery can begin with more contacts than an
            // ordinary handoff and a previously displaced leg.
            if (Carry>0. && (Set.Mask==Active || FMath::CountBits(uint32(Active))>4)) continue;
            if (Carry==.4 && Common==0) continue;
            if (Late && !(Active&~Set.Mask)) continue;
            if (Try(Set.Mask,Late,-1,Hold,Carry)) return true;
            Route.SetNum(1,EAllowShrinking::No);
            Landings.Reset();
        }
        // A four-foot pose can balance while one of its swing triangles
        // cannot. Try one fixed safety hold, never walk it in parallel.
        if (BeyondBank && Set.Mask==Active && Sets.ContainsByPredicate([&](const FSet& S){return S.Mask==FarMask;}))
        {
            for (bool Late:{false,true})
            {
                if (Try(FarMask,Late,-1,0,1.)) return true;
                Route.SetNum(1,EAllowShrinking::No);
                Landings.Reset();
            }
        }
        if (FMath::CountBits(uint32(Set.Mask))==4)
        for (bool Repeat:{false,true})
        for (int K=0;K<8;++K)
        {
            if (!((FarMask&Available&~Active&~Set.Mask)&(1<<K))) continue;
            FAnchor Hook;
            if (!BraceSite(Start,K,FVector::ZeroVector,Dir,Hook,true) || Revisit(Hook)!=Repeat) continue;
            if (Try(Set.Mask,true,K,0,0.)) return true;
            Route.SetNum(1,EAllowShrinking::No);
            Landings.Reset();
        }
    }
    End=OriginalEnd;
    ChangingFeet=false;
    return false;
}

bool FPlan::FaceStride(FVector Travel,FVector Normal,bool Exchange)
{
    // A rejected candidate must not leave partial swings or near-face
    // landings in the plan when SelectFace tries the next plane.
    FPlan Trial;
    Trial.Owner=Owner;
    Trial.Target=Target;
    Trial.Intent=Intent;
    Trial.Traffic=Traffic;
    Trial.Recent=Recent;
    Trial.Assist=Trial.EdgePass=Trial.Spatial=true;
    Trial.ChangingFeet=Exchange;
    const int Mode=IndexOf(Owner.Get(),"Pace");
    Trial.Pace=Mode ? Mode : 1;
    Trial.RequestedPace=Mode;
    if (!Trial.Init(Host.Get(),&Route[0]) || !Trial.PrepareUpperRigs()) return false;
    if (Exchange || (Route[0].Up()|Normal)<.999999 ||
        !Trial.Cruise(Travel.GetSafeNormal(),Travel.Size(),Scalar(Owner.Get(),"TravelLimit"),Mode))
    {
        FaceStride::FPlanner Planner(Trial);
        if (!Planner.PlanStep(Travel.GetClampedToMaxSize(Scalar(Owner.Get(),"MaxStep")),Normal,Exchange)) return false;
    }
    Trial.Waypoints=MoveTemp(Waypoints);
    *this=MoveTemp(Trial);
    return true;
}
