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

    // Last resort if a direct cross-face step cannot balance on three
    // hooks. A body shift does not count as another footfall.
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

    struct FStance
    {
        int Selected[4];
        FAnchor Sites[4];
        FQuat Facing;
        bool Home;
    };

    struct FHoldWindow
    {
        FVector Start,Finish;
        bool Split;
    };

    bool BeginStroke()
    {
        D=FVector::VectorPlaneProject(-M,N).GetSafeNormal();
        Side=N^D;
        if (!D.IsUnit()) return false;
        Guides.Add({P.Route.Num()-1,From,0.});
        return Move(From);
    }

    // The local assignment supplies the wrists. The clock may span more
    // than one exchange; only fit the body after the last one succeeds.
    bool AppendExchange(const FStance& Stance,FPlanner& Clock,FVector Start,FVector Finish,bool Mirror=false)
    {
        TArray<FReach,TInlineAllocator<2>> Add,Keep,Remove;
        for (int J=0;J<4;++J)
        {
            const int K=Stance.Selected[J];
            const auto& Site=Stance.Sites[J];
            if (!Initial.Loaded(K)) Add.Add({K,Site});
            else if (!Initial.Foot(K).SameSupport(Site)) Keep.Add({K,Site});
        }
        for (int K=0;K<8;++K)
            if (Initial.Loaded(K) && !Algo::AnyOf(Stance.Selected,[K](int L){return L==K;}))
                Remove.Add(Reach(K,{}));
        if (Add.Num()!=2 || Keep.Num()!=2 || Remove.Num()!=2) return false;

        const FVector Delta=Finish-Start;
        const bool Pivot=Delta.Size()<10.;
        if (Initial.Repeated(Add[0].K) || Initial.Repeated(Add[1].K))
        {
            // On reversal the new pair may have just folded. Instead of
            // shuffling on the old face, take one of the two necessary
            // cross-face steps early. Only three hooks remain for this lift.
            const auto& A=Keep[Mirror ? 1 : 0];
            const auto& B=Keep[Mirror ? 0 : 1];
            if (!Balance(Initial,From,A.K) || !Clock.Beat(A.K,A.Site,{},FQuat::Identity)) return false;
            Clock.Guide(Start+Delta*.2-(Pivot ? N*4. : FVector::ZeroVector));
            if (!Clock.TryPair(Add[0],Add[1])) return false;
            Clock.Guide(Start+Delta*.45-(Pivot ? (N+M)*3. : FVector::ZeroVector));
            if (!Clock.Beat(B.K,B.Site,{},FQuat::Identity)) return false;
        }
        else
        {
            if (!Clock.TryPair(Add[0],Add[1])) return false;
            // Pull only after the new hooks have actually seated.
            Clock.Guide(Start+(Delta*.25).GetClampedToMaxSize(5.)-(Pivot ? N*4. : FVector::ZeroVector));
            if (!Clock.TryPair(Keep[0],Keep[1])) return false;
        }
        Clock.Guide(Start+Delta*.75-(Pivot ? M*4. : FVector::ZeroVector));
        if (!Clock.TryPair(Remove[0],Remove[1])) return false;
        Clock.Guide(Finish);
        P.Route.Last().SupportNormal=Stance.Home ? FVector::ZeroVector : M;
        return true;
    }

    bool FindStance(FVector Travel,FVector Normal,bool Exchange,FStance& Stance,const FHoldWindow* Hold=nullptr)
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
                double Cost=SupportCost(P,Initial,EndPose,K,A);
                if (Hold)
                {
                    // A grip cheap to reach at mid-stroke may run out of
                    // extension before the next face can take the load.
                    if (A.SplitGrip()) continue;
                    auto Preview=EndPose;
                    for (FVector At:{Hold->Start,Hold->Finish})
                    {
                        P.Orient(Preview,Facing,At);
                        Cost=FMath::Max(Cost,SupportCost(P,Initial,Preview,K,A));
                    }
                }
                Costs[J][K]=((Root-Surface.Point)|M)+Cost;
            }
        }
        // Joint assignment avoids spending the only feasible socket for
        // a narrow landing on an earlier, unconstrained lane.
        int Candidate[4]={};
        double Best=BIG_NUMBER;
        auto Assign=[&](auto&& Self,int J,int Mask,double Cost)->void
        {
            if (J==4)
            {
                if (Exchange && !Algo::AnyOf(Candidate,[&](int K){return !Initial.Loaded(K);})) return;
                if (Hold && Algo::CountIf(Candidate,[&](int K){return Initial.Loaded(K);})!=2) return;
                auto Test=EndPose;
                Test.Missing=uint8(~Mask);
                for (int L=0;L<4;++L) Test.Foot(Candidate[L])=Sites[L][Candidate[L]];
                if (!Balance(Test,To,-1)) return;
                if (Hold && (!Balance(Test,Hold->Start,-1) || !Balance(Test,Hold->Finish,-1))) return;
                Best=Cost;
                for (int L=0;L<4;++L) Stance.Selected[L]=Candidate[L];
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
        for (int J=0;J<4;++J) Stance.Sites[J]=Sites[J][Stance.Selected[J]];
        Stance.Facing=Facing;
        Stance.Home=Home;
        return true;
    }

    // Stake out a single footprint between two corners. The contact
    // changes and four-foot pull share velocity and acceleration at every
    // guide. The centre crosses the middle station without a second setup.
    bool Link(FVector Middle,FVector Normal,const FHoldWindow& Hold,const FWaypoint& Exit,bool Mirror)
    {
        FStance Entry,Leave;
        if (!FindStance(Middle-P.Center(Initial),Normal,true,Entry,&Hold) || !BeginStroke() ||
            !AppendExchange(Entry,*this,From,Hold.Start,Mirror) || !Move(Middle)) return false;
        if (Hold.Split)
        {
            // Keep all four contacts. A long pull needs two travel windows,
            // not a release and regrip at the boundary. Aim the exit wrists
            // from the far station, once the sockets have caught up.
            Guide((Hold.Start+Hold.Finish)*.5);
            if (!Move(Hold.Finish)) return false;
        }
        Guide(Hold.Finish);
        FPlanner Next(P);
        if (!Next.FindStance(Exit.Point-P.Center(Next.Initial),Exit.Normal,true,Leave) ||
            !Next.AppendExchange(Leave,*this,Hold.Finish,Exit.Point) || !CarryThrough()) return false;
        P.End=P.Route.Last().Body;
        return true;
    }

    bool PlanStep(FVector Travel,FVector Normal,bool Exchange)
    {
        FStance Stance;
        if (!FindStance(Travel,Normal,Exchange,Stance)) return false;
        const auto& Selected=Stance.Selected;
        const auto& Sites=Stance.Sites;
        const auto& Facing=Stance.Facing;

        if (Exchange)
        {
            auto TryStroke=[&](bool Mirror)
            {
                const int Base=P.Route.Num(),Marks=P.Landings.Num(),Pace=P.Pace;
                FPlanner Stroke(P);
                Stroke.From=From;
                Stroke.N=N;
                Stroke.M=M;
                if (Stroke.BeginStroke() && Stroke.AppendExchange(Stance,Stroke,From,To,Mirror) &&
                    Stroke.CarryThrough() && P.ClearBeat(Base))
                {
                    P.End=P.Route.Last().Body;
                    return true;
                }
                P.Route.SetNum(Base,EAllowShrinking::No);
                P.Landings.SetNum(Marks,EAllowShrinking::No);
                P.Pace=Pace;
                return false;
            };
            if (TryStroke(false)) return true;
            if (Algo::AnyOf(Selected,[&](int K){return !Initial.Loaded(K) && Initial.Repeated(K);}) &&
                TryStroke(true)) return true;
            const int Before=P.Route.Num();
            if (!OpenLane(Selected)) return false;
            if (P.Route.Num()>Before && TryStroke(false)) return true;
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
                if (Replant && Initial.Foot(K).SameSupport(Sites[J])) continue;
                Pending.Add(J);
            }
            Pending.StableSort([&](int L,int R)
            {
                return ((Sites[L].Point-Sites[R].Point)|Travel)>0.;
            });
            if (Pending.Num()==2)
            {
                const int L=Pending[0],R=Pending[1];
                if (TryPair({Selected[L],Sites[L]},{Selected[R],Sites[R]})) continue;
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
                if (!Beat(K,Sites[J],{},FQuat::Identity)) return false;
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
        Held.SupportNormal=Stance.Home && !Held.Upper.ContainsByPredicate([](const FAnchor& A){return A.Tripod;}) ?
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

static double MaterialLoad(const FPlan& P,const FAnchor& A);

// На трёх верхних углах горизонтального квадрата две кисти принимают
// примерно по половине веса ещё до выноса четвёртой. При малом запасе
// прочности сначала наклонить верх шара к снимаемой лапе: вертикаль
// центра попадёт внутрь треугольника оставшихся гнёзд. Возвращать шар
// в исходное положение только на четырёх захватах.
static bool LeanOverhead(FPlan& P,int K,const FAnchor& Site,FVector Beat)
{
    using namespace GaitDynamics;
    const auto& S=P.Route.Last();
    if (!P.OnFeet() || S.Count()!=8 || S.Missing!=15 || K<4 || !Site.Tripod ||
        Site.Normal.Z>-.999 || S.Up().Z<.999 || !S.SupportNormal.IsZero()) return false;
    double Weakest=BIG_NUMBER;
    for (int L=4;L<8;++L)
    {
        if (!S.Loaded(L) || S.Foot(L).Normal.Z>-.999) return false;
        if (L!=K) Weakest=FMath::Min(Weakest,MaterialLoad(P,S.Foot(L)));
    }
    if (Weakest>.5*Weight+2.*HeadWeight) return false;
    const auto Origin=P.Center(S);
    const auto Level=S.Body.GetRotation();
    const auto Out=((P.Roots[FSample::Slot(K)]*S.Body).GetLocation()-Origin).GetSafeNormal2D();
    const auto Tilt=FMath::Clamp(double(HangAngle.GetValueOnGameThread()),0.,10.);
    if (!Out.IsUnit() || !Tilt) return false;
    const auto Lean=FQuat(FVector::UpVector^Out,FMath::DegreesToRadians(Tilt))*Level;
    const int First=P.Route.Num();
    Edge::FPlanner Shape(P);
    if (!Shape.Beat(-1,{},Origin,Lean)) return false;
    const int Lift=P.Route.Num();
    if (!Shape.Beat(K,Site,{},FQuat::Identity,{},Beat)) return false;
    const int Caught=P.Route.Num();
    if (!Shape.Beat(-1,{},Origin+Beat,Level)) return false;
    for (int J=First;J<P.Route.Num();++J)
    {
        auto& B=P.Route[J];
        if (J<Lift)
        {
            B.RelayLeft=Lift-1-J;
            B.Unload=K;
            B.Transfer=double(J+1-First)/(Lift-First);
        }
        // Начальное приближение для часов; проверяются обе половины
        // каждого интервала, включая снятие и возврат нагрузки.
        B.Seconds=FMath::Max(B.Seconds,J<Lift || J>=Caught ? .035 : .04);
    }
    return true;
}

// A lift that succeeds locally may strand a later tripod. Roll back both
// sampled poses and landing guards when trying the next order.
bool FPlan::WalkTransfers(TConstArrayView<int> Order,const FSample& Pose,FVector Beat,TFunctionRef<bool()> Accept)
{
    int Budget=24;
    auto Walk=[&](auto&& Self,int Pending)->bool
    {
        if (!Pending) return Accept();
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
            if (LeanOverhead(*this,K,Pose.Foot(K),Beat) && Self(Self,Pending^(1<<K))) return true;
            Route.SetNum(Base,EAllowShrinking::No);
            Landings.SetNum(Marks,EAllowShrinking::No);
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
    const bool Unassisted=IsTelekinesisSuppressed(Host.Get());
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
        auto Complete=[&]()
        {
            // Для подвеса вдоль грани геометрия и обе половины усилий
            // будут проверены порциями до первой публикации этого шага.
            if (FaceTrial) return ++FaceTrial->Visited>FaceTrial->Skip;
            return !Unassisted || (TrialDynamics() && ClearBeat(1));
        };
        if (Lift.IsEmpty())
        {
            // Only the clearance changes, or a reversal has returned
            // the shell to the held footprint. No release is necessary.
            FaceStride::FPlanner Planner(*this);
            Fits=Planner.Beat(-1,FAnchor(),Next,Start.Body.GetRotation()) && Complete();
        }
        else Fits=WalkTransfers(Lift,Pose,Travel/double(Lift.Num()),Complete);
        if (Fits && !Unassisted) Fits=ClearBeat(1);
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

bool FPlan::RetryFace()
{
    if (!FaceTrial || !FaceTrial->Visited || Cursor || BetweenSamples || !OnFeet()) return false;
    auto Next=Continuation(Route[0]);
    Next->Dynamics=Dynamics;
    Next->Recent=Recent;
    Next->Assist=Next->Spatial=Next->EdgePass=true;
    Next->FaceTrial=FaceTrial;
    Next->FaceTrial->Skip=FaceTrial->Visited;
    const auto& A=*FaceTrial;
    if (!Next->Cruise(A.Direction,A.Range,A.Limit,A.Mode)) return false;
    Route=MoveTemp(Next->Route);
    Landings=MoveTemp(Next->Landings);
    End=Next->End;
    Pace=Next->Pace;
    FaceTrial=Next->FaceTrial;
    ClockTask.Reset();
    FinalSpeed.Reset();
    RatesOfBody.Reset();
    ReleaseTimes.Reset();
    Checked=TimedThrough=0;
    Ahead.Reset();
    Previewed=false;
    return true;
}

// Индексы относятся к упорядоченному обходу расстановок. Through и Skipped
// задают место продолжения поиска, а не число принятых результатов.
struct FSupportSearch
{
    struct FOption
    {
        TSharedPtr<FPlan> Plan;
        int Branch,Order;
    };
    static constexpr int MaxLoadTrials=8,MaxChoices=4;
    int Through=0,Compared=0,Rejected=0,Skipped=0,Option=0,HookGroups=0;
    bool More=false,FirstOnly=false,Preview=false,Ready=false;
    FWindowScore Best;
    TSharedPtr<FPlan> Start,Winner,FinishSquare;
    TArray<FOption> Queue;
    FVector Step=FVector::ZeroVector;
    double Rate=0.,Spin=0.,Limit=0.,Acceptance=0.,Attack=0.;
    bool Bare=false;
    uint32 Revision=0;

    FSupportSearch()=default;
    FSupportSearch(const FPlan& P,FVector Travel):Start(P.Continuation(P.Route[0])),Step(Travel),
        Rate(P.ForceRate()),Spin(P.SpinLimit()),Revision(Conditions.FindChecked(P.Host).LoadRevision)
    {
        Start->Dynamics=P.Dynamics;
        Start->Assist=true;
        Start->Pace=P.Pace;
        Start->Recent=P.Recent;
        Start->RequestedPace=IndexOf(P.Owner.Get(),"Pace");
        Start->Serial=IndexOf(P.Host.Get(),"GaitCommandSerial");
        Limit=Scalar(P.Owner.Get(),"TravelLimit");
        Acceptance=Scalar(P.Owner.Get(),"Acceptance");
        Attack=Scalar(P.Owner.Get(),"AttackRange");
        Bare=P.OnFeet();
    }
    bool Command(const FPlan& P) const
    {
        return Start && P.Host==Start->Host && P.Owner==Start->Owner && P.Target==Start->Target &&
            P.Owner.IsValid() && P.Target.IsValid() && P.Target->GetActorTransform().Equals(Start->Intent,1.e-6) &&
            Revision==Conditions.FindChecked(P.Host).LoadRevision && Bare==P.OnFeet() &&
            Start->Serial==IndexOf(P.Host.Get(),"GaitCommandSerial") &&
            Start->RequestedPace==IndexOf(P.Owner.Get(),"Pace") && Rate==P.ForceRate() && Spin==P.SpinLimit() &&
            Limit==Scalar(P.Owner.Get(),"TravelLimit") && Acceptance==Scalar(P.Owner.Get(),"Acceptance") &&
            Attack==Scalar(P.Owner.Get(),"AttackRange") && Start->Tempo==GaitDrive::MovementRate(P.Host.Get(),P.Owner.Get());
    }

    bool Matches(const FPlan& P,FVector Travel) const
    {
        if (!Command(P) || !Step.Equals(Travel,1.e-6) || !P.Intent.Equals(Start->Intent,1.e-6) ||
            P.Tempo!=Start->Tempo || Start->LidScale!=P.LidScale || !Start->Shell.Equals(P.Shell,1.e-8)) return false;
        const auto& A=Start->Route[0];
        const auto& B=P.Route[P.Cursor];
        if (!B.Body.Equals(A.Body,1.e-6) || A.Count()!=B.Count() || A.Missing!=B.Missing ||
            A.LastLanding!=B.LastLanding || A.LastPartner!=B.LastPartner || A.SupportNormal!=B.SupportNormal ||
            A.Swing!=B.Swing || A.Partner!=B.Partner || A.Drop!=B.Drop) return false;
        if (Preview)
        {
            if ((!Ready && !More) || !P.Dynamics.Center.Equals(Start->Dynamics.Center,1.e-6) ||
                !P.Dynamics.Orientation.Equals(Start->Dynamics.Orientation,1.e-8) ||
                !P.Dynamics.Velocity.Equals(Start->Dynamics.Velocity,1.e-6) ||
                !P.Dynamics.Omega.Equals(Start->Dynamics.Omega,1.e-7) ||
                !P.Effort.Hands.Coupled || !P.Effort.Impacts.IsEmpty() ||
                !P.Effort.Field.Applied.Force.Equals(Start->Effort.Field.Applied.Force,1.e-5) ||
                !P.Effort.Field.Applied.Torque.Equals(Start->Effort.Field.Applied.Torque,1.e-5))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Grip forecast input ready %d field %.9g torque %.9g"),
                    Ready,(P.Effort.Field.Applied.Force-Start->Effort.Field.Applied.Force).Size(),
                    (P.Effort.Field.Applied.Torque-Start->Effort.Field.Applied.Torque).Size());
                return false;
            }
        }
        else if (!SameClockEntry(Start->Dynamics,Start->Effort,P)) return false;
        const auto& History=P.Recent;
        if (History.Num()!=Start->Recent.Num()) return false;
        for (int J=0;J<History.Num();++J)
            if (History[J].Surface!=Start->Recent[J].Surface || History[J].Local!=Start->Recent[J].Local) return false;
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            if ((K<B.Count() && (A.Loaded(K)!=B.Loaded(K) || (B.Loaded(K) && !A.Foot(K).SameSupport(B.Foot(K))))) ||
                A.Points[I]!=B.Points[I] || !A.Last[I].Equals(B.Last[I],1.e-7) || Start->Limits[I]!=P.Limits[I] ||
                !Start->Roots[I].Equals(P.Roots[I],1.e-8) || Start->Bends[I]!=P.Bends[I] || Start->Widths[I]!=P.Widths[I] ||
                Start->Drivers[I]!=P.Drivers[I] || Start->Legs[I]!=P.Legs[I] ||
                !Start->Effort.Hands.Velocity[K].Equals(P.Effort.Hands.Velocity[K],1.e-6) ||
                !Start->Effort.Drive(K).Equals(P.Effort.Drive(K),1.e-5) ||
                !Start->Effort.Feet[K].Equals(P.Effort.Feet[K],1.e-5))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Grip forecast delta slot %d angle %.9g points %d velocity %.9g drive %.9g reaction %.9g"),
                    I,A.Last[I].AngularDistance(B.Last[I]),A.Points[I]!=B.Points[I],
                    (P.Effort.Hands.Velocity[K]-Start->Effort.Hands.Velocity[K]).Size(),
                    (P.Effort.Drive(K)-Start->Effort.Drive(K)).Size(),(P.Effort.Feet[K]-Start->Effort.Feet[K]).Size());
                return false;
            }
        }
        if (FinishSquare && !FinishSquare->SupportsCurrent(&FinishSquare->Route[0])) return false;
        for (const auto& Item:Queue)
            if (Item.Plan && !Item.Plan->SupportsCurrent(&Item.Plan->Route[0])) return false;
        return !Winner || Winner->ClockTask->Current(*Winner);
    }

    bool Install(FPlan& P)
    {
        if ((Preview && !Ready) || !Winner || !Winner->ClockTask->Current(*Winner)) return false;
        auto& T=*Winner;
        if (Preview)
        {
            // Пересчитать обе половины из фактических усилий. Даже
            // совпадение с прогнозом в допуске не заменяет эту проверку.
            T.Dynamics=P.Dynamics;
            T.Effort=P.Effort;
            T.Route[0]=P.Route[0];
            FWindowScore Check;
            if (!Check.Evaluate(T)) return false;
        }
        P.Route=MoveTemp(T.Route);
        P.Landings=MoveTemp(T.Landings);
        P.FinalSpeed=T.FinalSpeed;
        P.TimedThrough=T.TimedThrough;
        P.TimedForceRate=T.TimedForceRate;
        P.RatesOfBody=MoveTemp(T.RatesOfBody);
        P.ReleaseTimes=MoveTemp(T.ReleaseTimes);
        P.End=P.Route.Last().Body;
        P.ChangingFeet=true;
        return true;
    }

    // До первого успеха состав ветвей зависит от результата (HookGroups).
    // После него на неподвижных опорах независимо считать следующие порядки
    // на копиях. В прогнозе время ожидания перекрывается текущим движением.
    bool Full() const
    {
        const int Depth=Compared && !Preview && !FirstOnly ? FMath::Min(3,MaxChoices-Compared) : 1;
        return Queue.Num()>=Depth || Rejected+Queue.Num()>=MaxLoadTrials;
    }

    bool Advance()
    {
        if (Queue.IsEmpty()) return false;
        const auto Item=Queue[0];
        if (!Item.Plan)
        {
            ++Rejected;
            Queue.RemoveAt(0);
            return false;
        }
        auto& T=*Item.Plan;
        // Обращения к миру остаются на игровом потоке. Один пакет не
        // переходит через границу кадра, включая кэш последней проверки.
        if (T.Checked+1<T.Route.Num())
        {
            const double Until=FPlatformTime::Seconds()+FMath::Clamp(.15*T.Traffic->FrameSeconds,.003,.015);
            FSweepBatch Batch;
            while (T.Checked+1<T.Route.Num())
            {
                if (!T.Clear(T.Route[T.Checked],T.Route[T.Checked+1],Batch,true))
                {
                    ++Rejected;
                    Queue.RemoveAt(0);
                    return false;
                }
                ++T.Checked;
                if (FPlatformTime::Seconds()>=Until) return true;
            }
        }
        if (T.ClockTask->Waiting()) return Full();
        Queue.RemoveAt(0);
        FWindowScore Score;
        if (T.ClockTask->Take(T,&Score))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Grip option at %s branch %d order %d breaks %.0f changes %.0f time %.3f"),
                *T.Dynamics.Center.ToString(),Item.Branch,Item.Order,Score.Breaks,Score.Changes,Score.Time);
            if (!Compared || Score.Better(Best))
            {
                Best=Score;
                Winner=Item.Plan;
            }
            ++Compared;
            // Для каждой расстановки участвует только первый прошедший
            // порядок. Время завершения остальных задач на выбор не влияет.
            while (!Queue.IsEmpty() && Queue[0].Branch==Item.Branch) Queue.RemoveAt(0);
            if (Through==Item.Branch)
            {
                ++Through;
                Skipped=0;
            }
            if (Compared>=(FirstOnly ? 1 : MaxChoices)) Queue.Reset();
        }
        else ++Rejected;
        return false;
    }
};

// Rank complete support sets, then try the actual load transfers. The
// projection of the sockets supplies the lanes, not a table of partner IDs.
bool FPlan::SelectSupports(FVector Travel,bool Finish,double Inset,FSupportSearch* Search)
{
    if (Search)
    {
        Search->More=Search->Advance() || (!Search->Queue.IsEmpty() && Search->Full());
        if (Search->More) return false;
    }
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
            if (FarMask&(1<<K)) return BraceSite(Start,K,Travel+Dir*Offset,Dir,Hit,true,Inset);
            const FVector At=Next+Lane[K]*(134.-Inset)+Dir*Offset;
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
    const bool Unassisted=IsTelekinesisSuppressed(Host.Get());
    int Rejected=0;
    constexpr int MaxLoadTrials=FSupportSearch::MaxLoadTrials;
    FWindowScore Best;
    TArray<FSample> BestRoute;
    TArray<FAnchor> BestLandings;
    int Compared=0;
    if (Search)
    {
        Compared=Search->Compared;
        Rejected=Search->Rejected;
        Best=Search->Best;
    }
    // На потолке удержание заднего ряда может оставить все четыре кисти
    // нагруженными, но лишить корпус возможности снять хотя бы одну из них.
    // Перед выходом из окна проверяем, что есть следующий отрыв из покоя.
    auto CanLeave=[&]()
    {
        auto Held=Route.Last();
        GaitDynamics::FForces Forces;
        const GaitDynamics::FWrench Weight{FVector::UpVector*GaitDynamics::Weight};
        for (int K=0;K<Held.Count();++K)
        {
            if (Held.Repeated(K) || !Held.Loaded(K)) continue;
            Held.Swing=K;
            if (Resolve(Held,nullptr,Weight,Forces)) return true;
            Held.Swing=INDEX_NONE;
        }
        return false;
    };
    int Visited=0;
    auto Try=[&](int Mask,bool Late,int Reserve,int Hold,double Carry)
    {
        if (Rejected>=MaxLoadTrials) return false;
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
        // На одном и том же наборе зацепов порядок переноса определяет,
        // какая лапа примет вес на предельном вылете. Проверяем весь такт
        // вместе со снятием страховки, пока ещё можно вернуться в поиск.
        auto Complete=[&]()
        {
            if (Rejected>=MaxLoadTrials) return false;
            auto Pending=Remove;
            if (Late && !Exchange(Pending,false)) return false;
            if (!Center(Route.Last()).Equals(Next,.001)) return false;
            if (Mask==15)
            {
                auto Ground=Route.Last();
                Ground.Upper.Reset();
                if (!Balance(Ground,Next,-1)) return false;
            }
            if (Unassisted && Mask==FarMask && !Finish && !CanLeave()) return false;
            // У одной расстановки бывает несколько порядков. Не тратить
            // весь кадр на повторные расчёты времени неудачных переносов.
            // Продолжить ту же ветвь с первой ещё не испытанной посадки.
            if (Search)
            {
                if (++Visited<=Search->Skipped) return false;
                auto Trial=SupportTrial(*this);
                // Геометрия и числовой расчёт читают независимые копии.
                // Отказ до запуска тоже учитываем в порядке обхода.
                if (Trial && FClockTask::Eligible(*Trial))
                    Trial->ClockTask=MakeShared<FClockTask>(*Trial,true);
                else Trial.Reset();
                Search->Queue.Add({MoveTemp(Trial),Search->Through-1,Visited});
                Search->More=true;
                return true;
            }
            FWindowScore Score;
            if (!ScoreSupports(*this,Score)) { ++Rejected; return false; }
            if (!Compared || Score.Better(Best))
            {
                Best=Score;
                BestRoute=Route;
                BestLandings=Landings;
            }
            ++Compared;
            return true;
        };
        if (!Keep.IsEmpty())
        {
            const FVector Beat=(Travel-Advance*Changes)/double(Keep.Num());
            return WalkTransfers(Keep,Pose,Beat,Complete);
        }
        return Complete();
    };
    // Try to leave half the footprint fixed. On one face these are
    // the leading/trailing rows in the current travel frame.
    int Front=0;
    for (int K=0;K<8;++K) if ((Lane[K]|Dir)>0.) Front|=1<<K;
    int Attempts=0,Branch=0;
    const int MaxChoices=Search && Search->FirstOnly ? 1 : FSupportSearch::MaxChoices;
    const int First=Search ? Search->Through : 0;
    // Промах без выхода на расчёт усилий не требует пустого кадра.
    // Сохраняем порядок ветвей и первый непроверенный порядок внутри
    // ветви. Одна дорогая проба по-прежнему завершает порцию.
    const double Until=Search ? FPlatformTime::Seconds()+FMath::Clamp(.1*Traffic->FrameSeconds,.001,.006) : 0.;
    // Сравнить удержание рядов и смену набора, прежде чем тратить
    // оставшиеся пробы на временный крюк. Каждая ветвь начинается с Start.
    auto Consider=[&](int Mask,bool Late,int Reserve,int Hold,double Carry)
    {
        if (Compared>=MaxChoices || Rejected>=MaxLoadTrials) return;
        if (Search)
        {
            if (Search->More || ++Branch<=First) return;
            if (Branch>First+1 && FPlatformTime::Seconds()>=Until) { Search->More=true; return; }
            Search->Through=Branch;
            Visited=0;
        }
        Try(Mask,Late,Reserve,Hold,Carry);
        if (Search)
        {
            if (Search->More)
            {
                --Search->Through;
                Search->Skipped=Visited;
            }
            else Search->Skipped=0;
        }
        Route.SetNum(1,EAllowShrinking::No);
        Landings.Reset();
    };
    for (const auto& Set:Sets)
    {
        if (++Attempts>12 || Compared>=MaxChoices || Rejected>=MaxLoadTrials || (Search && Search->More)) break;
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
            Consider(Set.Mask,Late,-1,Hold,Carry);
        }
        // A four-foot pose can balance while one of its swing triangles
        // cannot. Try one fixed safety hold, never walk it in parallel.
        if (BeyondBank && Set.Mask==Active && Sets.ContainsByPredicate([&](const FSet& S){return S.Mask==FarMask;}))
        {
            for (bool Late:{false,true})
            {
                Consider(FarMask,Late,-1,0,1.);
            }
        }
        // Состав ветвей фиксируется при первом входе в группу. После
        // первого удачного крюка добрать остальные варианты этой же
        // группы, но не добавлять крюки следующих групп при воспроизведении.
        if (Search && !Search->More && !Compared) Search->HookGroups|=1<<Attempts;
        if ((!Search ? !Compared : !Search->More && (Search->HookGroups&(1<<Attempts))) &&
            FMath::CountBits(uint32(Set.Mask))==4)
        for (bool Repeat:{false,true})
        for (int K=0;K<8;++K)
        {
            if (!((FarMask&Available&~Active&~Set.Mask)&(1<<K))) continue;
            FAnchor Hook;
            if (!BraceSite(Start,K,FVector::ZeroVector,Dir,Hook,true) || Revisit(Hook)!=Repeat) continue;
            Consider(Set.Mask,true,K,0,0.);
        }
    }
    if (Search)
    {
        Search->Best=Best;
        Search->Compared=Compared;
        Search->Rejected=Rejected;
        if (Search->More || !Search->Queue.IsEmpty())
        {
            Search->More=true;
            End=OriginalEnd;
            ChangingFeet=false;
            return false;
        }
    }
    if (Compared)
    {
        if (Search && Search->Preview)
        {
            Search->Ready=Search->Winner && Search->Winner->ClockTask->Current(*Search->Winner);
            ChangingFeet=false;
            End=OriginalEnd;
            return Search->Ready;
        }
        if (Search)
        {
            // Сетка уже включает разгрузку. Оставляем Checked=0 для
            // независимой проверки геометрии перед началом движения.
            if (!Search->Install(*this)) return false;
        }
        else
        {
            Route=MoveTemp(BestRoute);
            Landings=MoveTemp(BestLandings);
        }
        End=Route.Last().Body;
        UE_LOG(LogTemp,Display,TEXT("Grip choice at %s candidates %d rejected %d changes %.0f time %.3f"),
            *Center(Start).ToString(),Compared,Rejected,Best.Changes,Best.Time);
        return true;
    }
    End=OriginalEnd;
    ChangingFeet=false;
    if (Rejected)
        UE_LOG(LogTemp,Display,TEXT("Grip retry exhausted at %s refused %d active %02x span %.2f inset %.1f"),
            *Center(Start).ToString(),Rejected,Active,Travel.Size(),Inset);
    return false;
}

static bool BeginFaceTrial(const FPlan& Source,FPlan& Trial,int Mode,bool Exchange)
{
    Trial.Owner=Source.Owner;
    Trial.Target=Source.Target;
    Trial.Intent=Source.Intent;
    Trial.Traffic=Source.Traffic;
    Trial.Recent=Source.Recent;
    Trial.Assist=Trial.EdgePass=Trial.Spatial=true;
    Trial.ChangingFeet=Exchange;
    Trial.Pace=Mode ? Mode : 1;
    Trial.RequestedPace=Mode;
    return Trial.Init(Source.Host.Get(),&Source.Route[0]) && Trial.PrepareUpperRigs();
}

bool FPlan::LinkFaces(double Limit,int Speed)
{
    // Waypoints are stored in reverse. Only cross a short, straight
    // run between stationary exchanges. Keep the rest for the next plan.
    if (!(Limit>20. && Limit<=80.) || Route[0].Missing) return false;
    const FVector Normal=Waypoints.Last().Normal;
    int Exit=Waypoints.Num()-2;
    while (Exit>=0 && (Waypoints[Exit].Normal|Normal)>.999)
    {
        if (Waypoints.Num()-Exit>8) return false;
        --Exit;
    }
    if (Exit<0 || !NeedsExchange(Normal,Waypoints[Exit].Normal)) return false;
    const auto& Finish=Waypoints[Exit];
    const FVector From=Center(Route[0]),Delta=Finish.Point-From;
    const double Distance=Delta.Size();
    if (!Finish.Point.Equals(Waypoints[Exit+1].Point,.01) ||
        Distance<25. || FMath::Abs(Normal|Delta)>Limit*.5) return false;
    // Bound the lookahead in travel units as well as grid points. The two
    // exchanges get one window each, the fixed holds at most two.
    const FVector Advance=(Delta*.375).GetClampedToMaxSize(Limit);
    const double Pull=Distance-2.*Advance.Size();
    if (Pull>2.*Limit) return false;
    for (int I=Exit+1;I<Waypoints.Num()-1;++I)
        if (((Waypoints[I].Point-Waypoints[I+1].Point)|Delta)<=0. ||
            FMath::PointDistToSegment(Waypoints[I].Point,From,Finish.Point)>12.) return false;
    if (Host->GetWorld()->SweepTestByChannel(From,Finish.Point,FQuat::Identity,ECC_Visibility,
        FCollisionShape::MakeSphere(Radius+2.),ContactQuery)) return false;

    const FaceStride::FPlanner::FHoldWindow Hold{From+Advance,Finish.Point-Advance,Pull>Limit};
    FPlan Trial;
    if (!BeginFaceTrial(*this,Trial,Speed,true)) return false;
    const auto& Start=Trial.Route[0];
    const bool Reversing=Start.LastLanding>=0 && !Start.Loaded(Start.LastLanding);
    int Attempt=0;
    for (double Fraction:{.5,.375,.625})
    for (bool Mirror:{false,true})
    {
        if (Mirror && !Reversing) continue;
        if (Attempt++<LinkAttempt) continue;
        FaceStride::FPlanner Stroke(Trial);
        if (Stroke.Link(From+Delta*Fraction,Normal,Hold,Finish,Mirror) &&
            (LinkAttempt>=0 || Trial.ClearBeat(1)))
        {
            // В равновесии проверку всех интервалов выполнит PreflightNext
            // до отрыва. До принятия длительностей хранить исходный путь.
            if (LinkAttempt>=0)
            {
                Trial.LinkWaypoints=Waypoints;
                Trial.LinkAttempt=Attempt;
            }
            Trial.Waypoints.Append(Waypoints.GetData(),Exit);
            *this=MoveTemp(Trial);
            return true;
        }
        Trial.Route.SetNum(1,EAllowShrinking::No);
        Trial.Landings.Reset();
        Trial.Pace=Speed ? Speed : 1;
    }
    return false;
}

bool FPlan::RetryLink()
{
    if (LinkWaypoints.IsEmpty() || LinkAttempt<=0 || Cursor || BetweenSamples || !Owner.IsValid() ||
        !Target.IsValid() || !Target->GetActorTransform().Equals(Intent,.001) ||
        RequestedPace!=IndexOf(Owner.Get(),"Pace")) return false;
    // Восстанавливаем исходный граф, а не промежуточные захваты. После
    // последней доли и зеркальной пробы Follow попробует отдельный переход.
    auto Trial=Continuation(Route[0]);
    Trial->Dynamics=Dynamics;
    Trial->Recent=Recent;
    Trial->Waypoints=LinkWaypoints;
    Trial->LinkAttempt=LinkAttempt;
    if (!Trial->Follow(Scalar(Owner.Get(),"MaxStep"),RequestedPace)) return false;
    Trial->Running=Running;
    Trial->Serial=Serial;
    Trial->LastTime=LastTime;
    Trial->Credit=Credit;
    Trial->Reactions=Reactions;
    if (!Trial->Live(Host.Get())) return false;
    *this=MoveTemp(*Trial);
    return true;
}

bool FPlan::FaceStride(FVector Travel,FVector Normal,bool Exchange)
{
    // A rejected candidate must not leave partial swings or near-face
    // landings in the plan when SelectFace tries the next plane.
    FPlan Trial;
    const int Mode=IndexOf(Owner.Get(),"Pace");
    if (!BeginFaceTrial(*this,Trial,Mode,Exchange)) return false;
    if (Exchange || (Route[0].Up()|Normal)<.999999 ||
        !Trial.Cruise(Travel.GetSafeNormal(),Travel.Size(),Scalar(Owner.Get(),"TravelLimit"),Mode))
    {
        FaceStride::FPlanner Planner(Trial);
        if (!Planner.PlanStep(Travel.GetClampedToMaxSize(Scalar(Owner.Get(),"MaxStep")),Normal,Exchange)) return false;
    }
    if (!Trial.Flow) Trial.FaceTrial.Reset();
    Trial.Waypoints=MoveTemp(Waypoints);
    *this=MoveTemp(Trial);
    return true;
}
