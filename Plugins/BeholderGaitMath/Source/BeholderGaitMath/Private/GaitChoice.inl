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

    bool Evaluate(const FPlan& P,double Horizon=1.,GaitDynamics::FState* Exit=nullptr,
        GaitDynamics::FForces* Loads=nullptr)
    {
        const int Last=P.Route.Num()-1;
        if (Last<=P.Cursor || P.TimedThrough<Last || P.RatesOfBody.Num()<=Last ||
            !(Horizon>=1.) || !FMath::IsFinite(Horizon)) return false;
        auto State=P.Dynamics;
        auto Effort=P.Effort;
        bool Moving=!State.Velocity.IsNearlyZero(.001) || !State.Omega.IsNearlyZero(.0001);
        bool Stopped=false;
        const double Rate=LegForceRate.GetValueOnGameThread();
        if (!(Rate>0.) || !FMath::IsFinite(Rate)) return false;
        for (int J=P.Cursor+1;J<=Last;++J)
        {
            const auto& A=P.Route[J-1];
            const auto& B=P.Route[J];
            const auto Entry=Effort;
            GaitDynamics::FForces Mid;
            if (!(B.Seconds>0.) || !FMath::IsFinite(B.Seconds) || !P.Integrate(J,State,Effort,&Mid)) return false;
            Time+=B.Seconds;
            const bool Travel=!State.Velocity.IsNearlyZero(.001) || !State.Omega.IsNearlyZero(.0001);
            if (Travel && Stopped) ++Breaks;
            Stopped=!Travel && Moving;
            Moving|=Travel;
            for (int K=0;K<8;++K)
            {
                const bool Was=K<A.Count() && A.Loaded(K),Now=K<B.Count() && B.Loaded(K);
                if (Now!=Was) ++Changes;
                if (Was && Now && !P.MovingDeck && !A.Foot(K).Head().Equals(B.Foot(K).Head(),.001)) return false;
                const double Delta=FMath::Max((Mid.Drive(K)-Entry.Drive(K)).Size(),
                    (Effort.Drive(K)-Mid.Drive(K)).Size());
                Peak=FMath::Max(Peak,Delta/(Rate*B.Seconds*(P.ReachLoads.IsEmpty() || A.Swing>=0 || B.Swing>=0 ? .5 : 1.)));
            }
        }
        // Промежуточное окно не должно побеждать только потому, что
        // оканчивается через несколько сантиметров. Это оценка, не обещание
        // посадок за пределами рассчитанного участка.
        if (Horizon>1. && Stopped) ++Breaks;
        Breaks*=Horizon;
        Changes*=Horizon;
        Time*=Horizon;
        if (Exit) *Exit=State;
        if (Loads) *Loads=MoveTemp(Effort);
        return FMath::IsFinite(Time) && FMath::IsFinite(Peak);
    }
};

// Пробные интервалы и нагрузки принадлежат только данной расстановке.
// Не изменять исходный маршрут до выбора победителя.
static bool ScoreSupports(const FPlan& P,FWindowScore& Score)
{
    auto Trial=P.Continuation(P.Route[0]);
    Trial->Route=P.Route;
    Trial->Landings=P.Landings;
    Trial->FinalSpeed=P.FinalSpeed;
    Trial->Assist=P.Assist;
    Trial->Spatial=P.Spatial;
    Trial->EdgePass=P.EdgePass;
    Trial->ChangingFeet=P.ChangingFeet;
    Trial->FootDrive=P.FootDrive;
    if (!Trial->SupportsCurrent(&Trial->Route[0])) return false;
    if (const auto* Goal=SurfaceTarget(*Trial); Goal && Trial->Center(Trial->Route.Last()).Equals(Goal->Center,.1))
        Trial->FinalSpeed=GaitDynamics::FSpeed{Goal->Velocity,Goal->AngularVelocity};
    Trial->AllowTransfers();
    return Trial->ClearBeat(1) && Trial->PrepareDynamics(Trial->Route.Num()-1,true) && Score.Evaluate(*Trial);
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
