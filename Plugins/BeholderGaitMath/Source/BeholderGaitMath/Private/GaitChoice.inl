// Общая цена проверенного окна. Недопустимое усилие, потеря опоры
// или пересечение исключают вариант до сравнения, независимо от выигрыша.
struct FWindowScore
{
    double Breaks=0.,Changes=0.,Time=0.,Peak=0.;
    bool Better(const FWindowScore& Other) const
    {
        if (!FMath::IsNearlyEqual(Breaks,Other.Breaks,1.e-6)) return Breaks<Other.Breaks;
        if (!FMath::IsNearlyEqual(Changes,Other.Changes,1.e-6)) return Changes<Other.Changes;
        if (!FMath::IsNearlyEqual(Time,Other.Time,1.e-6)) return Time<Other.Time;
        return Peak<Other.Peak;
    }

    // Одна и та же проверка для целого окна и для порционной проверки
    // длинного маршрута. Состояние между порциями принадлежит кандидату.
    struct FCursor
    {
        GaitDynamics::FState State;
        GaitDynamics::FForces Effort;
        bool Moving,Stopped=false;
        explicit FCursor(const FPlan& P):State(P.Dynamics),Effort(P.Effort),
            Moving(!State.Velocity.IsNearlyZero(.001) || !State.Omega.IsNearlyZero(.0001)) {}
    };

    bool Step(const FPlan& P,int J,FCursor& C,double Rate)
    {
        const auto& A=P.Route[J-1];
        const auto& B=P.Route[J];
        const auto Entry=C.Effort;
        GaitDynamics::FForces Mid;
        if (!(B.Seconds>0.) || !FMath::IsFinite(B.Seconds) || !P.Integrate(J,C.State,C.Effort,&Mid)) return false;
        Time+=B.Seconds;
        const bool Travel=!C.State.Velocity.IsNearlyZero(.001) || !C.State.Omega.IsNearlyZero(.0001);
        if (Travel && C.Stopped) ++Breaks;
        C.Stopped=!Travel && C.Moving;
        C.Moving|=Travel;
        for (int K=0;K<8;++K)
        {
            const bool Was=K<A.Count() && A.Loaded(K),Now=K<B.Count() && B.Loaded(K);
            if (Now!=Was) ++Changes;
            if (Was && Now && !P.MovingDeck && !A.Foot(K).Head().Equals(B.Foot(K).Head(),.001)) return false;
            const double Delta=FMath::Max((Mid.Drive(K)-Entry.Drive(K)).Size(),
                (C.Effort.Drive(K)-Mid.Drive(K)).Size());
            Peak=FMath::Max(Peak,Delta/(Rate*B.Seconds*(P.ReachLoads.IsEmpty() || A.Swing>=0 || B.Swing>=0 ? .5 : 1.)));
        }
        return FMath::IsFinite(Time) && FMath::IsFinite(Peak);
    }

    bool Evaluate(const FPlan& P,double Horizon=1.,GaitDynamics::FState* Exit=nullptr,
        GaitDynamics::FForces* Loads=nullptr)
    {
        const int Last=P.Route.Num()-1;
        if (Last<=P.Cursor || P.TimedThrough<Last || P.RatesOfBody.Num()<=Last ||
            !(Horizon>=1.) || !FMath::IsFinite(Horizon)) return false;
        FCursor C(P);
        const double Rate=P.ForceRate();
        if (!(Rate>0.) || !FMath::IsFinite(Rate)) return false;
        for (int J=P.Cursor+1;J<=Last;++J) if (!Step(P,J,C,Rate)) return false;
        // Промежуточное окно не должно побеждать только потому, что
        // оканчивается через несколько сантиметров. Это оценка, не обещание
        // посадок за пределами рассчитанного участка.
        if (Horizon>1. && C.Stopped) ++Breaks;
        Breaks*=Horizon;
        Changes*=Horizon;
        Time*=Horizon;
        if (Exit) *Exit=C.State;
        if (Loads) *Loads=MoveTemp(C.Effort);
        return FMath::IsFinite(Time) && FMath::IsFinite(Peak);
    }
};

#include "GaitSupportClock.inl"

static TSharedPtr<FPlan> SupportTrial(const FPlan& P)
{
    auto Trial=P.Continuation(P.Route[0]);
    Trial->Dynamics=P.Dynamics;
    Trial->Route=P.Route;
    Trial->Landings=P.Landings;
    Trial->FinalSpeed=P.FinalSpeed;
    Trial->Assist=P.Assist;
    Trial->Spatial=P.Spatial;
    Trial->EdgePass=P.EdgePass;
    Trial->ChangingFeet=P.ChangingFeet;
    Trial->FootDrive=P.FootDrive;
    if (!Trial->SupportsCurrent(&Trial->Route[0])) return nullptr;
    if (const auto* Goal=SurfaceTarget(*Trial); Goal && Trial->Center(Trial->Route.Last()).Equals(Goal->Center,.1))
        Trial->FinalSpeed=GaitDynamics::FSpeed{Goal->Velocity,Goal->AngularVelocity};
    Trial->AllowTransfers();
    return Trial;
}

// Синхронная проверка нужна, если передача уже началась и ни одного
// проверенного интервала для ожидания не осталось.
static bool ScoreSupports(const FPlan& P,FWindowScore& Score)
{
    auto Trial=SupportTrial(P);
    return Trial && Trial->ClearBeat(1) && Trial->PrepareDynamics(Trial->Route.Num()-1,true) && Score.Evaluate(*Trial);
}

// До сравнения довести геометрию до исполнимого окна. Предварительный
// расчёт и исполнение пользуются одними и теми же временами и опорами.
static bool ScoreSurfaceWindow(FPlan& P,FVector Goal,FWindowScore& Score)
{
    if (!P.Flow || P.Baking.IsValid() || P.Route.Num()<2 || P.Waiting) return false;
    FSweepBatch Batch;
    while (P.Checked+1<P.Route.Num())
        if (!P.PreflightNext(Batch)) return false;
    if (!P.SupportsCurrent(&P.Route[0]) || !P.PrepareDynamics(P.Checked,true)) return false;
    const double Range=(Goal-P.Dynamics.Center).Size(),Left=(Goal-P.Center(P.Route.Last())).Size();
    if (Left>=Range-.01) return false;
    return Score.Evaluate(P,Left<=.1 ? 1. : Range/(Range-Left));
}

// Только после отказа обычной волны. Не переносим пробное торможение
// в живой маршрут: к этому окну ещё может присоединиться предыдущий шаг.
bool FPlan::CompareCycles(FVector Direction,double Range,double Length,int Mode)
{
    FWindowScore Best;
    TSharedPtr<FPlan> Selected;
    auto Check=[](FPlan& P)
    {
        FSweepBatch Sweep;
        while (P.Checked+1<P.Route.Num()) if (!P.PreflightNext(Sweep)) return false;
        return P.SupportsCurrent(&P.Route[0]);
    };
    for (const double Limit:{Length,.5*(Length+38.),38.})
    {
        auto Shape=Continuation(Route[0]);
        if (!Shape->Cruise(Direction,Range,Limit,Mode,false) || Shape->StrideTimes.IsEmpty() ||
            !FMath::IsNearlyEqual((Shape->Center(Shape->Route.Last())-Dynamics.Center).Size(),Limit,.001)) continue;
        auto Pair=Shape->Continuation(Shape->Route[0]);
        Pair->Flow=true;
        Pair->Pace=Shape->Pace;
        Pair->Remaining=Range;
        Pair->Route=Shape->Route;
        Pair->StrideTimes=Shape->StrideTimes;
        for (int K=0;K<4;++K) Pair->Goals[K]=Shape->Goals[K];
        if (!Check(*Pair) || !Pair->PrepareDynamics(Pair->Checked,true)) continue;
        FWindowScore Stop;
        GaitDynamics::FState State;
        GaitDynamics::FForces Loads;
        if (!Stop.Evaluate(*Pair,1.,&State,&Loads)) continue;
        auto Next=Pair->Continuation(Pair->Route.Last());
        Next->Dynamics=State;
        Next->Effort=Loads;
        if (!Next->Cruise(Direction,Range-Limit,Length,Mode,false) || Next->StrideTimes.IsEmpty() ||
            (Pair->Handoff>=0 && !Next->CarryLanding(*Pair)) || !Check(*Next)) continue;
        const double Distance=(Next->Center(Next->Route.Last())-Dynamics.Center)|Direction;
        if (Distance<=Limit || Distance>Range+.001) continue;
        // Как в JoinStride: отбросить амортизацию первого цикла только
        // в копии. Полностью просчитать второй, включая выход в покой.
        const int Cut=Pair->TravelEnd();
        auto Both=Continuation(Pair->Route[0]);
        for (int J=1;J<=Cut;++J)
        {
            auto& Pose=Both->Route.Add_GetRef(Pair->Route[J]);
            if (Pair->StrideTimes.IsValidIndex(J)) Pose.Seconds=Pair->StrideTimes[J];
        }
        for (int J=1;J<=Next->Checked;++J)
        {
            auto& Pose=Both->Route.Add_GetRef(Next->Route[J]);
            if (J<=Next->TravelEnd() && Next->StrideTimes.IsValidIndex(J)) Pose.Seconds=Next->StrideTimes[J];
        }
        FWindowScore Score;
        if (!Both->PrepareDynamics(Both->Route.Num()-1,true) ||
            !Score.Evaluate(*Both,FMath::Max(1.,Range/Distance))) continue;
        UE_LOG(LogTemp,Verbose,TEXT("Cycle option at %s length %.1f through %.1f breaks %.3f changes %.3f time %.3f"),
            *Dynamics.Center.ToString(),Limit,Distance,Score.Breaks,Score.Changes,Score.Time);
        if (!Selected || Score.Better(Best))
        {
            Best=Score;
            Selected=MoveTemp(Shape);
        }
    }
    if (!Selected) return false;
    Route=MoveTemp(Selected->Route);
    StrideTimes=MoveTemp(Selected->StrideTimes);
    End=Selected->End;
    for (int K=0;K<4;++K) Goals[K]=Selected->Goals[K];
    Flow=true;
    UE_LOG(LogTemp,Verbose,TEXT("Cycle selected at %s length %.1f"),*Dynamics.Center.ToString(),
        (Center(Route.Last())-Dynamics.Center).Size());
    return true;
}

// На открытой прямой у навигатора два разных способа перенести вес:
// перейти на следующую диагональ либо переставить обычный опорный квадрат.
// Сравниваем из одного состояния, включая запасной путь до остановки.
// Для короткого окна стоимость приводим к оставшемуся пути до цели.
static bool ChooseStride(FPlan& P,FVector Direction,double Range,double Limit,int Mode)
{
    auto Long=P.Continuation(P.Route[0]);
    if (!Long->LongStride(Direction,Range,Mode)) return false;
    TSharedPtr<FPlan> Selected;
    FWindowScore Best;
    int Compared=0;
    auto Consider=[&](const TSharedPtr<FPlan>& Option)
    {
        FWindowScore Score;
        if (!ScoreSurfaceWindow(*Option,P.Dynamics.Center+Direction*Range,Score)) return;
        if (!Selected || Score.Better(Best))
        {
            Best=Score;
            Selected=Option;
        }
        ++Compared;
    };
    Consider(Long);
    auto Short=P.Continuation(P.Route[0]);
    if (Short->Cruise(Direction,Range,Limit,Mode)) Consider(Short);
    if (!Selected) return false;
    UE_LOG(LogTemp,Display,TEXT("Stride choice at %s candidates %d selected %s stops %.2f changes %.2f time %.3f"),
        *P.Dynamics.Center.ToString(),Compared,Selected==Long ? TEXT("diagonal") : TEXT("square"),
        Best.Breaks,Best.Changes,Best.Time);
    P=MoveTemp(*Selected);
    return true;
}
