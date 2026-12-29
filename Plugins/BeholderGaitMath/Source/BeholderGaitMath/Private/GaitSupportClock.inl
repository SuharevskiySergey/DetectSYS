// Вторая половина проверки опор. Мир и геометрия остаются в игровом
// потоке; фоновая задача владеет отдельной сеткой, без планов-соседей,
// таблицы тел, прогнозов движения препятствий и обращений к компонентам.
static double MaterialLoad(const FPlan& P,const FAnchor& A);

// Проверка входа для живого окна и для перебора расстановок между
// кадрами. Нулевая скорость не означает совпадение тормозных реакций.
static bool SameClockEntry(const GaitDynamics::FState& Entry,const GaitDynamics::FForces& Loads,const FPlan& P)
{
    const auto& F=P.Effort;
    if (Entry.Center!=P.Dynamics.Center || Entry.Orientation!=P.Dynamics.Orientation ||
        Entry.Velocity!=P.Dynamics.Velocity || Entry.Omega!=P.Dynamics.Omega ||
        !F.Hands.Coupled || !F.Impacts.IsEmpty() || Loads.Field.Applied.Force!=F.Field.Applied.Force ||
        Loads.Field.Applied.Torque!=F.Field.Applied.Torque || Loads.Contact.Force!=F.Contact.Force ||
        Loads.Contact.Torque!=F.Contact.Torque || Loads.Total.Force!=F.Total.Force ||
        Loads.Total.Torque!=F.Total.Torque) return false;
    for (int K=0;K<8;++K)
        if (Loads.Hands.Velocity[K]!=F.Hands.Velocity[K] || Loads.Feet[K]!=F.Feet[K] ||
            Loads.Hands.Inertial[K]!=F.Hands.Inertial[K] || Loads.Hands.Seat[K]!=F.Hands.Seat[K] ||
            Loads.Hands.Passive[K]!=F.Hands.Passive[K] || Loads.Hands.Contact[K]!=F.Hands.Contact[K] ||
            Loads.Hands.Tension[K]!=F.Hands.Tension[K]) return false;
    return true;
}

struct FClockTask
{
    struct FResult
    {
        TArray<double> Seconds;
        TArray<GaitDynamics::FSpeed> Rates;
        TArray<FPlan::FReleaseTimes> Releases;
        double WorkerSeconds=0.;
        FWindowScore Score;
    };
    TFuture<TSharedPtr<FResult>> Job;
    TFuture<TSharedPtr<FPlan>> Stroke;
    bool ShortExchange=false;
    TArray<FAnchor> Contacts;
    GaitDynamics::FState Entry;
    GaitDynamics::FForces Loads;
    TOptional<GaitDynamics::FSpeed> Final;
    FVector Exit;
    FClockInput Input;
    uint32 Revision;
    int Count,First,Brake,Handoff,Arrival;
    bool Terrain;
    const FSample* Grid;
    TSharedPtr<FPlan> Copying;
    int LastContact[8]{};

    // Без поля после вставки разгрузок и окончания входной амортизации
    // PreflightNext только проверяет мир. Ни одного наклона в хвосте
    // оставаться не должно. С полем дождаться окончательной геометрии.
    static bool StableGrid(const FPlan& P)
    {
        return P.Checked+1==P.Route.Num() ||
            (P.Checked>0 && P.Checked>=P.ArrivalEnd && IsTelekinesisSuppressed(P.Host.Get()) &&
             !Algo::AnyOf(MakeConstArrayView(P.Route.GetData()+P.Checked+1,P.Route.Num()-P.Checked-1),
                [](const FSample& S){ return S.SettlingFoot>=0; }));
    }

    static bool LongTerrain(const FPlan& P)
    {
        return P.Vault && !P.Assist && P.Route.Num()-P.Cursor>256 && !P.Baking.IsValid() &&
            !P.LeanTrial.Landing && P.Cursor==P.EntryBrake && P.TimedThrough<=P.Cursor && StableGrid(P);
    }

    static bool GroundTurn(const FPlan& P)
    {
        return P.Flow && P.Narrow && P.OnFeet() && !P.Waypoints.IsEmpty() &&
            P.Waypoints.Last().HalfSpan>0. && !P.Assist && !P.Vault && !P.StrideSpeed;
    }

    // После снятия верхних захватов остаётся короткая серия с четырьмя
    // независимыми посадками. Даже 50–70 поз требуют нескольких полных
    // прогонов усилий. Сквозной шаг с общим графиком двух окон сюда не входит.
    static bool NarrowStep(const FPlan& P)
    {
        return P.Flow && P.Narrow && !P.Assist && !P.Vault && !P.BridgeStep && !P.SearchPass &&
            !P.EdgePass && !P.Spatial && !P.StrideSpeed && P.StrideTimes.IsEmpty() &&
            P.Waypoints.IsEmpty() && P.Checked>0 && P.Checked<=256 && !P.LowPass() && !P.JoinedStride;
    }

    static bool Eligible(const FPlan& P)
    {
        // Квадрат из четырёх перестановок содержит до 544 интервалов,
        // даже когда до цели осталось всего несколько сантиметров.
        // У шага через разрыв в StrideTimes остаются нижние границы
        // длительностей. Копируем их только для отдельного шага без
        // сквозного разгона, в котором нет задания скорости на выходе.
        const bool Bridge=P.BridgeStep && P.OnFeet() && !P.FinalSpeed && P.Handoff<0 &&
            !P.JoinedStride && !P.ArrivalEnd && !P.FootDrive;
        const bool Local=(P.SearchPass || GroundTurn(P) || NarrowStep(P) || (P.Flow && (P.Checked>256 || Bridge))) && !P.Vault && !P.Spatial &&
            !P.Pivoting && !P.Aligning && P.Checked+1==P.Route.Num() && !P.LeanTrial.Landing && !P.Baking.IsValid();
        return (((P.Assist || Local) && !P.Cursor && !P.EntryBrake && !P.TimedThrough) || LongTerrain(P)) &&
            !P.BetweenSamples && !P.Prescribed && !P.Frozen &&
            !P.MovingDeck && !P.Opening && !P.Deploying && !P.Levitating &&
            !P.Directed && !P.Coasting && !P.SpanInProgress && P.VineAxis.IsZero() && !P.StrideSpeed &&
            P.RollPath.IsEmpty() && (P.StrideTimes.IsEmpty() || Bridge) && P.ReachBeats.IsEmpty() &&
            P.ReachLoads.IsEmpty() && P.Suspension.IsEmpty() && P.Route.Num()>1 &&
            P.Effort.Hands.Coupled && P.Effort.Impacts.IsEmpty() && P.Traffic && P.Traffic->Moving.IsEmpty() &&
            !P.Route[P.Cursor].Falling && !P.Route[P.Cursor].Arrest;
    }

    // Промежуточный шаг допускается только для расчёта состояния на выходе:
    // его таблицу времени нельзя принять через Take.
    static bool ShortApproach(const FPlan& P)
    {
        return P.Flow && !P.Cursor && !P.EntryBrake && !P.TimedThrough && !P.BetweenSamples &&
            !P.Frozen && !P.Opening && !P.Deploying && !P.Directed && !P.Prescribed && !P.Levitating &&
            !P.Assist && !P.Vault && !P.Spatial && !P.MovingDeck && !P.Coasting && !P.SpanInProgress &&
            P.VineAxis.IsZero() && P.RollPath.IsEmpty() && P.ReachBeats.IsEmpty() &&
            P.ReachLoads.IsEmpty() && P.Suspension.IsEmpty() && !P.LeanTrial.Landing && !P.Baking.IsValid() &&
            !P.Survey && P.Checked>0 && P.Checked<=256 && P.Checked+1==P.Route.Num() &&
            P.Traffic && P.Traffic->Moving.IsEmpty() && !P.Route[0].Falling && !P.Route[0].Arrest;
    }

    explicit FClockTask(const FPlan& P):
        Entry(P.Dynamics),Loads(P.Effort),Final(P.FinalSpeed),Exit(P.CruiseExit),Count(P.Route.Num()),
        First(P.Cursor),Brake(P.EntryBrake),Handoff(P.Handoff),Arrival(P.ArrivalEnd),
        Terrain(LongTerrain(P)),Grid(P.Route.GetData())
    {
        check(IsInGameThread() && (Eligible(P) || ShortApproach(P)));
        const auto& Status=Conditions.FindChecked(P.Host);
        Revision=Status.LoadRevision;
        Input.Rate=P.ForceRate();
        Input.Spin=P.SpinLimit();
        Input.Bare=P.OnFeet();
        Input.FrameSeconds=P.Traffic->FrameSeconds;
        for (int I=0;I<8;++I) Input.Health[I]=Status.Health[I];
    }

    TSharedPtr<FPlan> BeginCopy(const FPlan& P)
    {
        check(IsInGameThread());
        auto Work=MakeShared<FPlan>();
        Work->Dynamics=Entry;
        Work->Effort=Loads;
        Work->FinalSpeed=Final;
        Work->CruiseExit=P.CruiseExit;
        Work->StrideTimes=P.StrideTimes;
        Work->StrideSpeed=P.StrideSpeed;
        Work->Handoff=Handoff;
        Work->ArrivalEnd=Arrival;
        Work->Flow=P.Flow;
        Work->Assist=P.Assist;
        Work->Vault=P.Vault;
        Work->Cursor=First;
        Work->EntryBrake=Brake;
        Work->ChangingFeet=P.ChangingFeet;
        Work->Spatial=P.Spatial;
        Work->EdgePass=P.EdgePass;
        Work->Shell=P.Shell;
        Work->Radius=P.Radius;
        Work->RequestedPace=P.RequestedPace;
        for (int I=0;I<8;++I)
        {
            Work->Roots[I]=P.Roots[I];
            Work->Limits[I]=P.Limits[I];
        }
        Work->Frozen=Input;
        Work->Route.Reserve(Count);
        for (int& Index:LastContact) Index=INDEX_NONE;
        return Work;
    }

    bool CopyPoses(const FPlan& P,FPlan& Work,double Until)
    {
        check(IsInGameThread());
        if (P.Route.GetData()!=Grid || P.Route.Num()!=Count || P.Cursor!=First || P.EntryBrake!=Brake)
            return false;
        // Между двумя постановками три кончика неизменны. Каждую новую
        // площадку запоминаем вместе с известной на этот момент прочностью.
        for (int J=Work.Route.Num();J<Count;++J)
        {
            auto& S=Work.Route.Add_GetRef(P.Route[J]);
            if (S.Falling || S.Ballistic || S.VerticalThrust || S.Arrest || S.RollIndex>=0) return false;
            for (int K=0;J>=First && K<S.Count();++K)
            {
                if (!S.Loaded(K)) continue;
                auto& A=S.Foot(K);
                const int Last=LastContact[K];
                if (Last>=0 && Work.Route[Last].Foot(K).SameSupport(A))
                    A.ForecastLimit=Work.Route[Last].Foot(K).ForecastLimit;
                else
                {
                    A.ForecastLimit=MaterialLoad(P,A);
                    Contacts.Add(A);
                    LastContact[K]=J;
                }
            }
            if (Until>0. && (J&31)==31 && FPlatformTime::Seconds()>=Until) break;
        }
        return true;
    }

    TSharedPtr<FPlan> Snapshot(const FPlan& P)
    {
        auto Work=BeginCopy(P);
        return CopyPoses(P,*Work,0.) ? Work : nullptr;
    }

    FClockTask(const FPlan& P,bool Compare):FClockTask(P)
    {
        check(Eligible(P));
        // Копия десятков тысяч поз с восемью цепочками сама может занять
        // целый кадр. Собирать её частями только на стабильной сетке.
        if (Terrain && !Compare && Count>1024) Copying=BeginCopy(P);
        else if (auto Work=Snapshot(P)) Launch(MoveTemp(Work),Compare);
    }

    void Launch(TSharedPtr<FPlan> Copy,bool Compare)
    {
        Job=Async(EAsyncExecution::ThreadPool,[Work=MoveTemp(Copy),Compare,Relief=Terrain]() -> TSharedPtr<FResult>
        {
            const double Start=FPlatformTime::Seconds();
            const int N=Work->Route.Num();
            auto Table=MakeShared<FResult>();
            if (!Work->PrepareDynamics(N-1,true) || (Compare && !Table->Score.Evaluate(*Work)))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Rejected clock %d compare %d worker %.3f ms at %s"),
                    N-1,Compare,(FPlatformTime::Seconds()-Start)*1000.,*Work->Dynamics.Center.ToString());
                return nullptr;
            }
            Table->Seconds.Reserve(N);
            for (const auto& S:Work->Route) Table->Seconds.Add(S.Seconds);
            Table->Rates=MoveTemp(Work->RatesOfBody);
            Table->Releases=MoveTemp(Work->ReleaseTimes);
            Table->WorkerSeconds=FPlatformTime::Seconds()-Start;
            const double Ms=Table->WorkerSeconds*1000.;
            if (Work->EdgePass && Work->ChangingFeet && Work->OnFeet() && UE_LOG_ACTIVE(LogTemp,Verbose))
                for (int J=1;J<N;++J)
                    if (Work->Route[J].RelayLeft>=0)
                        UE_LOG(LogTemp,Verbose,TEXT("Edge relay at %d left %d time %.6f spin %.7f"),
                            J,Work->Route[J].RelayLeft,Table->Seconds[J],Table->Rates[J].Angular.Size());
            if (Relief)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Terrain worker %d intervals %.3f ms at %s"),
                    N-1-Work->Cursor,Ms,*Work->Dynamics.Center.ToString());
            }
            else
            {
                UE_LOG(LogTemp,Verbose,TEXT("Support clock %d compare %d worker %.3f ms"),N-1,Compare,Ms);
            }
            return Table;
        });
    }

    bool Current(const FPlan& P) const
    {
        const auto& Status=Conditions.FindChecked(P.Host);
        auto Reject=[&](const TCHAR* Reason,int Slot=INDEX_NONE)
        {
            if (Terrain)
                UE_LOG(LogTemp,Verbose,TEXT("Terrain mismatch %s slot %d grid %d cursor %d/%d brake %d/%d revision %u/%u"),
                    Reason,Slot,Grid==P.Route.GetData(),First,P.Cursor,Brake,P.EntryBrake,Revision,Status.LoadRevision);
            return false;
        };
        if (Grid!=P.Route.GetData() || First!=P.Cursor || Brake!=P.EntryBrake || Terrain!=LongTerrain(P) ||
            Handoff!=P.Handoff || Arrival!=P.ArrivalEnd ||
            Count!=P.Route.Num()) return Reject(TEXT("grid"));
        if (Revision!=Status.LoadRevision || Input.Bare!=P.OnFeet() ||
            Input.Rate!=P.ForceRate() || Input.Spin!=P.SpinLimit()) return Reject(TEXT("limits"));
        if (Exit!=P.CruiseExit || Final.IsSet()!=P.FinalSpeed.IsSet() ||
            (Final && (Final->Linear!=P.FinalSpeed->Linear || Final->Angular!=P.FinalSpeed->Angular)))
            return Reject(TEXT("exit"));
        if (!SameClockEntry(Entry,Loads,P))
        {
            if (Terrain)
            {
                const auto& F=P.Effort;
                double Feet=0.,Hands=0.,Speed=0.;
                for (int K=0;K<8;++K)
                {
                    Feet=FMath::Max(Feet,(Loads.Feet[K]-F.Feet[K]).Size());
                    Hands=FMath::Max(Hands,(Loads.Hands.Inertial[K]-F.Hands.Inertial[K]).Size());
                    Speed=FMath::Max(Speed,(Loads.Hands.Velocity[K]-F.Hands.Velocity[K]).Size());
                }
                UE_LOG(LogTemp,Verbose,TEXT("Terrain deltas center %.9g rotation %d speed %.9g spin %.9g field %.9g torque %.9g net %.9g moment %.9g feet %.9g hands %.9g wrist %.9g impacts %d"),
                    (Entry.Center-P.Dynamics.Center).Size(),Entry.Orientation!=P.Dynamics.Orientation,
                    (Entry.Velocity-P.Dynamics.Velocity).Size(),(Entry.Omega-P.Dynamics.Omega).Size(),
                    (Loads.Field.Applied.Force-F.Field.Applied.Force).Size(),(Loads.Field.Applied.Torque-F.Field.Applied.Torque).Size(),
                    (Loads.Total.Force-F.Total.Force).Size(),(Loads.Total.Torque-F.Total.Torque).Size(),Feet,Hands,Speed,F.Impacts.Num());
            }
            return Reject(TEXT("entry"));
        }
        for (int I=0;I<8;++I) if (Input.Health[I]!=Status.Health[I]) return Reject(TEXT("health"),I);
        for (const auto& A:Contacts)
            if (!P.Current(A) || A.ForecastLimit!=MaterialLoad(P,A)) return Reject(TEXT("contact"));
        return true;
    }

    bool Waiting() const { return Copying || (Job.IsValid() && !Job.IsReady()); }

    bool Take(FPlan& P,FWindowScore* Score=nullptr)
    {
        if ((Terrain && P.Checked+1!=Count) || !Job.IsValid() || !Job.IsReady() || !Current(P)) return false;
        auto Table=Job.Get();
        if (!Table || Table->Seconds.Num()!=Count || Table->Rates.Num()!=Count) return false;
        if (Terrain)
        {
            auto& History=Conditions.FindChecked(P.Host);
            History.TerrainPoses=Count-First-1;
            History.ClockCost=FMath::Lerp(History.ClockCost,Table->WorkerSeconds/History.TerrainPoses,.4);
        }
        // Не переносим с копии состояние, время игры, реакции или импульсы.
        for (int J=First+1;J<Count;++J) P.Route[J].Seconds=Table->Seconds[J];
        P.Route[First].TailHands.Reset();
        P.RatesOfBody=MoveTemp(Table->Rates);
        P.ReleaseTimes=MoveTemp(Table->Releases);
        P.TimedForceRate=Input.Rate;
        P.TimedThrough=Count-1;
        if (Score) *Score=Table->Score;
        return true;
    }
};

void FPlan::CopyTerrainSlice(double FrameSeconds)
{
    auto& Task=*ClockTask;
    if (!Task.Copying) return;
    const double Until=FPlatformTime::Seconds()+FMath::Clamp(FrameSeconds*.06,.002,.009);
    if (!Task.CopyPoses(*this,*Task.Copying,Until))
    {
        ClockTask.Reset();
        return;
    }
    if (Task.Copying->Route.Num()==Task.Count)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Terrain snapshot %d intervals at %s checked %d"),
            Task.Count-1-Task.First,*Task.Entry.Center.ToString(),Checked);
        Task.Launch(MoveTemp(Task.Copying),false);
    }
}
