// Только числовой прогноз от живой стойки. Не устанавливает план и не
// меняет роли глаз, контакты, сведения о прочности или физическое время.
namespace GroundPairs
{
static TAutoConsoleVariable<int32> Compare(TEXT("beholder.CompareGroundPairs"),0,
    TEXT("Сравнить одиночный шаг и пары на четырёх, шести и восьми лапах в начале прямой."));

// У той же последовательности пар выделить путь на передачу веса
// между касанием и следующим отрывом. Контакты и порядок не меняются.
static bool Relay(const FPlan& Source,FVector Travel,int Beats,FWindowScore& Score)
{
    auto Trial=Source.Continuation(Source.Route[0]);
    auto& P=*Trial;
    P.Assist=P.EdgePass=P.ChangingFeet=P.Flow=true;
    P.Landings=Source.Landings;
    constexpr int Intervals=8;
    const auto Stride=Travel/(Beats+.5*(Beats-1));
    const auto Origin=P.Dynamics.Center;
    auto Append=[&](const FSample& Old,double X,double Seat)
    {
        auto& Pose=P.Route.Add_GetRef(Old);
        const auto Delta=Origin+Stride*X-P.Center(Old);
        Pose.Body.AddToTranslation(Delta);
        for (int K=0;K<Pose.Count();++K)
        {
            const int I=FSample::Slot(K);
            const double Follow=Old.FreeSeat(I) ? 1. : K==Old.Swing || K==Old.Partner ? Seat : 0.;
            if (Follow>0.) Pose.Foot(K).Point+=Delta*Follow;
            if (Follow==1.) continue;
            auto& Chain=Pose.Points[I];
            const auto Shift=(P.Roots[I]*Pose.Body).InverseTransformVector(Delta*(1.-Follow));
            for (int J=2;J<=40;++J)
            {
                Chain[J]-=Shift*Smooth(FMath::Min(1.,(J-1)/38.));
                if ((Chain[J]-Chain[J-1]).Size()>P.Limits[I]) return false;
            }
        }
        Pose.Acceleration=FVector::ZeroVector;
        return Balance(Pose,P.Center(Pose),Pose.Swing);
    };
    int Start=0;
    for (int B=0;B<Beats;++B)
    {
        const auto& Grip=Source.Route[Start];
        const auto& Next=Source.Route[Start+1];
        const int K=Next.Swing;
        if (K<0 || Next.Partner<0) return false;
        const bool Extend=!Grip.Loaded(K);
        if (B)
            for (int J=1;J<=Intervals;++J)
            {
                if (!Append(Grip,1.5*B-.5*(1.-double(J)/Intervals),0.)) return false;
                auto& S=P.Route.Last();
                S.MidSwing=S.OpenBeforeLoad=false;
                S.Seconds=.65/Intervals;
                S.Unload=K;
                S.RelayLeft=Intervals-J;
                S.Transfer=double(J)/Intervals;
            }
        int End=Start+1;
        while (Source.Route.IsValidIndex(End) && Source.Route[End].Swing==K) ++End;
        if (!Source.Route.IsValidIndex(End) || Source.Route[End].Swing>=0) return false;
        const bool Fold=!Source.Route[End].Loaded(K);
        for (int J=Start+1;J<=End;++J)
        {
            const double U=double(J-Start)/(End-Start);
            const double Turn=Smooth((U-.22)/.56);
            if (!Append(Source.Route[J],1.5*B+U,Extend ? 1.-Turn : Fold ? Turn : 0.)) return false;
        }
        Start=End;
    }
    return Start+1==Source.Route.Num() && P.Center(P.Route.Last()).Equals(Origin+Travel,1.e-6) &&
        ScoreSupports(P,Score);
}

static void Check(const FPlan& Source,FVector Axis,double Range,int Mode)
{
    if (!Compare.GetValueOnGameThread() || !Source.OnFeet() || Source.Route.Num()!=1 ||
        !Source.Dynamics.Velocity.IsNearlyZero() || !Source.Dynamics.Omega.IsNearlyZero() ||
        Source.Route[0].Count()!=4 || Source.Route[0].Missing || Range<500.) return;
    const auto& Start=Source.Route[0];
    const FVector Origin=Source.Center(Start);
    constexpr double Distance=80.;
    auto Short=Source.Continuation(Start);
    FWindowScore Singles;
    for (int J=0;J<4;++J)
    {
        const double Left=Distance-((Short->Dynamics.Center-Origin)|Axis);
        FWindowScore Single;
        if (!Short->Cruise(Axis,Left,Distance,Mode) ||
            !ScoreSurfaceWindow(*Short,Short->Center(Short->Route.Last()),Single)) break;
        auto Next=Short->Continuation(Short->Route.Last());
        FWindowScore CheckExit;
        if (!CheckExit.Evaluate(*Short,1.,&Next->Dynamics,&Next->Effort)) break;
        if (J && Short->Dynamics.Velocity.IsNearlyZero(.001)) ++Singles.Breaks;
        Singles.Time+=Single.Time;
        Singles.Breaks+=Single.Breaks;
        Singles.Changes+=Single.Changes;
        Short=MoveTemp(Next);
        if (Short->Dynamics.Center.Equals(Origin+Axis*Distance,.01)) break;
    }
    UE_LOG(LogTemp,Display,TEXT("Ground singles %.2f cm time %.4f changes %.0f breaks %.0f"),
        (Short->Dynamics.Center-Origin)|Axis,Singles.Time,Singles.Changes,Singles.Breaks);
    auto Together=Source.Continuation(Start);
    Reach::FWindow Window(*Together,Axis,{1.});
    FWindowScore Joined;
    if (Window.Square(Distance) && Joined.Evaluate(*Together))
    {
        UE_LOG(LogTemp,Display,TEXT("Ground square %.2f cm time %.4f changes %.0f breaks %.0f"),
            Window.Travel,Joined.Time,Joined.Changes,Joined.Breaks);
    }
    else
    {
        UE_LOG(LogTemp,Verbose,TEXT("Ground square declined after %.2f"),Window.Travel);
    }
    // На обычном полу двух оставшихся кистей недостаточно. Проверяем
    // доступность шести зацепов до допуска специальной динамической фазы.
    for (int K=0;K<2;++K)
    {
        FSample Pair=Start;
        Pair.Swing=K;
        Pair.Partner=3-K;
        UE_LOG(LogTemp,Display,TEXT("Ground overlap %d %d six anchored tips %d"),
            FSample::Slot(K),FSample::Slot(3-K),RimContacts(Pair));
    }
    // Отдельные полосы снаружи нижних лап. Учитываем и выдвижение
    // верхних кистей, и их возвращение после двух нижних диагоналей.
    int Index[8]{};
    int Mask=0;
    for (int K=0;K<8;++K)
    {
        const auto Arm=(Source.Roots[FSample::Slot(K)]*Start.Body).GetLocation()-Origin;
        const int Quadrant=((Arm|Axis)>0. ? 1 : 0)+((Arm|(FVector::UpVector^Axis))>0. ? 2 : 0);
        const int Slot=Quadrant+(K>=4 ? 4 : 0);
        Index[Slot]=K;
        Mask|=1<<Slot;
    }
    if (Mask!=255) return;
    for (int Count:{6,8})
    for (double Width:{155.,180.,135.})
    for (int Bank:{0,1})
    for (int Order=0;Order<(Count==6 ? 2 : 1);++Order)
    {
        auto Trial=Source.Continuation(Start);
        auto& P=*Trial;
        if (!Motion::UpperSeats(P)) return;
        P.EdgePass=P.ChangingFeet=P.Flow=true;
        P.Pace=Mode ? Mode : 3;
        const int Extra=(Count-4)/2;
        const auto Carry=Axis*(Distance/(2+2*Extra));
        auto Step=[&](int Corner,bool Upper,bool Fold)
        {
            const int K=Index[Corner+(Upper ? 4 : 0)],L=Index[3-Corner+(Upper ? 4 : 0)];
            const auto& S=P.Route.Last();
            if (S.Repeated(K) || S.Repeated(L) || S.Loaded(K)!=S.Loaded(L)) return false;
            int Held=0;
            for (int I=0;I<8;++I)
                if (I!=K && I!=L && S.Loaded(I) && !S.Foot(I).SplitGrip()) ++Held;
            if (Held<4) return false;
            FaceStride::FPlanner Planner(P);
            FAnchor A,B;
            auto Land=[&](int Which,FAnchor& Site)
            {
                const auto& Seed=Start.Foot(Index[Which]);
                auto Point=Seed.Point+Axis*Distance;
                if (Upper)
                    Point=Origin+Axis*(Distance*(Count==8 ? .5 : Order ? .8 : .2)+((Which&1) ? 52. : -52.))+
                        (FVector::UpVector^Axis)*((Which&2) ? Width : -Width)-FVector::UpVector*105.;
                return P.Probe(Point+FVector::UpVector*8.,Point-FVector::UpVector*8.,Site) &&
                    P.Plant(Seed,Site) && !Site.SplitGrip() && Site.Normal.Z>.999999;
            };
            if (!Fold && (!Land(Corner,A) || !Land(3-Corner,B))) return false;
            const auto R=Planner.Reach(K,A),Other=Planner.Reach(L,B);
            return Planner.Beat(K,R.Site,{},FQuat::Identity,{},Carry,&Other);
        };
        int Beats=0;
        for (int J=0;J<2+2*Extra;++J)
        {
            const bool Fold=J>=Extra+2;
            const int Side=J<Extra ? J : Fold ? J-Extra-2 : J-Extra;
            const bool Upper=J<Extra || Fold;
            if (!Step(Side^Bank^(Upper ? Order : 0),Upper,Fold)) break;
            ++Beats;
        }
        if (Beats!=2+2*Extra)
        {
            UE_LOG(LogTemp,Display,TEXT("Ground pairs %d width %.0f bank %d order %d refused after %d"),Count,Width,Bank,Order,Beats);
            continue;
        }
        FWindowScore Score;
        const bool Accepted=ScoreSupports(P,Score);
        UE_LOG(LogTemp,Display,TEXT("Ground pairs %d width %.0f bank %d order %d accepted %d distance %.2f time %.4f changes %.0f breaks %.0f"),
            Count,Width,Bank,Order,Accepted,(P.Center(P.Route.Last())-Origin)|Axis,Score.Time,Score.Changes,Score.Breaks);
        FWindowScore Moving;
        const bool JoinedPairs=Relay(P,Axis*Distance,Beats,Moving);
        UE_LOG(LogTemp,Display,TEXT("Ground relay %d width %.0f bank %d order %d accepted %d distance %.2f time %.4f changes %.0f breaks %.0f"),
            Count,Width,Bank,Order,JoinedPairs,Distance,Moving.Time,Moving.Changes,Moving.Breaks);
    }
}
}
