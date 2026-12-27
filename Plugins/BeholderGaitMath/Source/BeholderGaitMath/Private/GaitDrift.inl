// Если расчёт следующего действия не дал траектории, строим только
// физический прогноз из сохранённых усилий. Он не требует точки назначения.
static bool Coast(AActor* Body,FPlan& Source,double Time)
{
    if (!Source.Effort.Hands.Coupled || Source.OnTrack() || !(Time>0.) ||
        !Source.Route.IsValidIndex(Source.Cursor) || Body->GetWorld()->bIsTearingDown ||
        IndexOf(Body,"GaitCommandSerial")!=Source.Serial ||
        !Body->GetActorTransform().Equals(Source.Route[Source.Cursor].Body,1.e-6)) return false;
    auto P=From(Source);
    if (!P) return false;
    Begin(*P);
    P->Coasting=true;
    auto& Initial=P->Route[0];
    for (int K=0;K<Initial.Count();++K)
    {
        if (Initial.Loaded(K)) continue;
        Initial.Missing|=1<<K;
    }
    Initial.Falling=Holds(Initial)==0;
    FState State=P->Dynamics;
    FForces Loads=P->Effort;
    FSweepBatch Batch;
    int BlockedTether=INDEX_NONE;
    const int Steps=FMath::Max(1,FMath::CeilToInt(Time*240.));
    for (int J=0;J<Steps;++J)
    {
        FSample Next;
        const auto& A=P->Route.Last();
        if (!InertiaSlice(*P,A,Next,Time/Steps,State,Loads,nullptr,BlockedTether) ||
            !ClearDrift(*P,A,Next,Batch,Loads)) break;
        P->RatesOfBody.Add({State.Velocity,State.Omega});
        P->Route.Add(MoveTemp(Next));
    }
    // Последний вариант на оставшихся захватах. Ранее проверенные
    // интервалы по-прежнему исполняются, за границей нужен новый расчёт.
    if (BlockedTether>=0)
        Remind(Body,EMoveLimit::WrappedTether,P->Route.Num()<2 ?
            TEXT("прямой трос перекрыт. Нет шага без расчёта огибания") :
            TEXT("прямой трос перекрыт. Прогноз сокращён до препятствия"),BlockedTether);
    if (P->Route.Num()<2) return false;
    P->End=P->Route.Last().Body;
    P->TimedThrough=P->Checked=P->Route.Num()-1;
    P->TimedForceRate=LegForceRate.GetValueOnGameThread();
    auto Order=MakeShared<FMotionOrder>();
    Order->Started=P->Simulated;
    Order->Recovering=Order->Continue=true;
    Order->Method="Inertia";
    Order->Scheduled=Duration(*P);
    Install(Body,P,Order);
    return true;
}
