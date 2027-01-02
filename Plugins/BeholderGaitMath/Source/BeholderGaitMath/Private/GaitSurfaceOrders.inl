// Исполнитель желаний с опорой. Тот же планировщик и интегратор, что в
// AdvanceSurfaceGait, но срок, выбор и завершение принадлежат FMotionOrder.
// Навигатор хранит контекст поиска, его Blueprint-таймер здесь не запускается.
bool RequestSurfaceMotion(AActor* Body,AActor* Nav,AActor* Marker,const FBeholderMotionGoal& Goal,
    int Index,const FBeholderMotionGoal* Preview,AActor* RequiredSupport,FVector RequiredFrom,AActor* PreviewSupport,
    FVector PreviewExit)
{
    const auto Source=Plans.FindRef(Body);
    if (!Source || !IsValid(Nav) || !IsValid(Marker) || Source->Directed ||
        !Body->ActorHasTag("BeholderWalkStand") || Body->GetWorld()!=Nav->GetWorld() ||
        Body->GetWorld()!=Marker->GetWorld() || !FMath::IsFinite(Goal.Seconds) || Goal.Seconds<=0. || Goal.Reference ||
        Goal.Center.ContainsNaN() || Goal.Orientation.ContainsNaN() || Goal.Velocity.ContainsNaN() ||
        Goal.AngularVelocity.ContainsNaN() || Goal.AngularVelocity.Size()>MaxAngularSpeed.GetValueOnGameThread())
        return false;
    auto& State=Conditions.FindChecked(Body);
    const bool Joined=Source->Running;
    if (Joined && (!State.Order || State.Order->Navigator!=Nav || !State.Order->Reached ||
        !State.Order->Preview || !State.Order->Preview->Center.Equals(Goal.Center,.001) ||
        Source->Cursor || !Source->Live(Body))) return false;

    if (Source->NextEdge && (Joined || !State.Order || !State.Order->Reached || State.Order->Navigator!=Nav ||
        !State.Order->Preview || State.Order->Preview->Center!=Goal.Center ||
        State.Order->Preview->Orientation!=Goal.Orientation || State.Order->Preview->Velocity!=Goal.Velocity ||
        State.Order->Preview->AngularVelocity!=Goal.AngularVelocity))
        Source->NextEdge.Reset();

    auto Order=MakeShared<FMotionOrder>();
    Order->Navigator=Nav;
    Order->RequiredSupport=RequiredSupport;
    Order->PreviewSupport=PreviewSupport;
    Order->PreviewExit=PreviewExit;
    Order->RequiredFrom=RequiredFrom;
    Order->Started=Source->Simulated;
    Order->Scheduled=Goal.Seconds;
    Order->Target=Goal;
    Order->Selected=Index;
    Order->Method="Walk";
    auto& Item=Order->Goals.AddDefaulted_GetRef();
    Item.Value=Goal;
    Item.Index=Index;
    if (Preview) Order->Preview=*Preview;
    // При остановке передаётся только численный прогноз. Build заново
    // сверит фактические захваты, нагрузки и параметры уже выданной цели.
    if (!Joined && State.Order && State.Order->Reached &&
        State.Order->Navigator==Nav && State.Order->Preview && State.Order->Preview->Center==Goal.Center)
        Order->GroundPreview=MoveTemp(State.Order->NextGround);
    // Определять принимающую грань по месту назначения. Ось Z корпуса
    // может быть направлена и вдоль стены, и от потолка.
    // При повторном поиске из-под перекрытия перепад высоты корпуса
    // не является ступенью на опорной поверхности.
    const FVector Delta=Goal.Center-Source->Dynamics.Center-Source->Route[Source->Cursor].Up()*Source->Route[Source->Cursor].Drop;
    if (Delta.Size()<=600. && (FMath::Abs(Delta.Z)>=32. || Source->Route[Source->Cursor].Up().Z<.99))
        Order->Normal=Source->TerminalFace(Goal.Center);

    if (!Marker->ActorHasTag("BeholderWalkFinish") &&
        !Marker->SetActorLocationAndRotation(Goal.Center,Goal.Orientation)) return false;
    if (FVector::Dist2D(Marker->GetActorLocation(),Goal.Center)>.01) return false;
    for (FName Name: {FName("Host"),FName("CommandHost"),FName("Goal"),FName("CommandGoal")})
    {
        auto* FieldRef=Field<FObjectPropertyBase>(Nav,Name);
        if (!FieldRef) return false;
        FieldRef->SetObjectPropertyValue_InContainer(Nav,Name=="Host" || Name=="CommandHost" ? Body : Marker);
    }
    auto Set=[Nav](FName Name,double Value)
    {
        auto* Prop=Field<FDoubleProperty>(Nav,Name);
        if (Prop) Prop->SetPropertyValue_InContainer(Nav,Value);
        return Prop!=nullptr;
    };
    if (!Set("MaxStep",20.) || !Set("MaxLift",12.) || !Set("TravelLimit",80.) ||
        !Set("Acceptance",.1) || !Set("AttackRange",0.)) return false;
    SetIndex(Nav,"CompletedSegments",0);
    SetIndex(Nav,"Phase",0);
    SetIndex(Nav,"Result",1);
    SetFlag(Nav,"Active",true);
    if (Joined)
    {
        const auto& Expected=State.Order->Preview.GetValue();
        const bool Continue=Source->SurveyBeyond && Source->SurveyRevision==State.LoadRevision &&
            Source->Target==Marker && !Source->OnFeet() && !FacingRequests.Contains(Body) &&
            Source->Traffic && Source->Traffic->Moving.IsEmpty() && Order->Normal.IsZero() &&
            Expected.Center==Goal.Center && Expected.Orientation==Goal.Orientation &&
            Expected.Velocity==Goal.Velocity && Expected.AngularVelocity==Goal.AngularVelocity;
        if (!Continue) Source->Ahead.Reset();
        int Depth=0;
        for (auto* Step=Source.Get();Step;Step=Step->Ahead.Get())
        {
            Step->Target=Marker;
            Step->Intent=Marker->GetActorTransform();
            Step->SurveyBeyond=false;
            if (Step->Ahead && (!Step->Ahead->SurveyBeyond || Step->Ahead->SurveyRevision!=State.LoadRevision ||
                Step->Ahead->Owner!=Nav || Step->Ahead->Target!=Marker ||
                Step->Ahead->RequestedPace!=IndexOf(Nav,"Pace") ||
                Step->Ahead->Tempo!=GaitDrive::MovementRate(Body,Nav) ||
                !Step->Ahead->SupportsCurrent(&Step->Ahead->Route[0]))) Step->Ahead.Reset();
            Step->Previewed=Step->Ahead.IsValid();
            ++Depth;
        }
        if (Depth>1) UE_LOG(LogTemp,Verbose,TEXT("Survey across wish %d depth %d"),Index+1,Depth);
    }
    State.Order=Order;
    UE_LOG(LogTemp,Display,TEXT("Wish %d to %s normal %s forecast %d"),Index+1,*Goal.Center.ToString(),
        *Order->Normal.ToString(),Joined);
    // Если прогноз не состыковался, принять следующую команду ещё
    // в кадре прихода. Следующий тик уже должен расходовать время движения.
    if (!Joined && Motion::InMotion(*Source) && Math::AdvanceSurfaceGait(Nav,Body,Marker)<0)
        return Motion::Recover(Body,*Source);
    return true;
}

// Переход к равновесию один и тот же при прогнозе следующей расстановки
// и при исполнении. Обе половины считаются от переданных реакций.
static bool RestInterval(const FPlan& P,const FSample& Here,FSample& Rest,
    GaitDynamics::FState& State,GaitDynamics::FForces& Loads)
{
    const double Delay=Motion::SettleTime(P,Here,Loads,Rest);
    if (Delay<0.) return false;
    Rest.Seconds=FMath::Max(Delay,1./60.);
    FSweepBatch Sweep;
    return P.Clear(Here,Rest,Sweep,true) &&
        P.IntegrateSpan(Here,Rest,{},State,Loads,nullptr,P.Route.Num()) &&
        Loads.Total.Force.Equals(FVector::UpVector*GaitDynamics::Weight,1.e-5) &&
        Loads.Total.Torque.IsNearlyZero(1.e-6);
}

// В узком месте подходящие площадки могут не образовывать квадрат.
// После отказа расчёта усилий сначала сменить ведущую диагональ или
// порядок задней пары, затем укоротить шаг. Номер пробы живёт только
// до первого принятого окна. Геометрию и часы проверит обычный план.
static bool RetryApproach(FPlan& P)
{
    if (!P.Narrow || P.Cursor || P.BetweenSamples || P.FinalSpeed || P.Handoff>=0 ||
        !P.OnFeet() || P.LowPass() || P.Directed || P.Pivoting || P.MovingDeck || P.Prescribed ||
        !P.Waypoints.IsEmpty() || !P.Traffic || !P.Traffic->Moving.IsEmpty() ||
        !SurfaceTarget(P) || FacingRequests.Contains(P.Host) || !P.Live(P.Host.Get()) ||
        !P.Effort.Hands.Coupled || Motion::InMotion(P)) return false;
    const auto& Start=P.Route[0];
    if (Start.Count()!=4 || Start.Missing || Start.Swing>=0 || Start.Partner>=0) return false;
    auto* Nav=P.Owner.Get();
    if (Start.Body.GetRotation().GetAxisZ().Z<.99999)
    {
        // После аварийного торможения обе схемы перестановки требуют
        // вертикальной стойки. Сначала погасить остаточный наклон на
        // тех же четырёх захватах. Проходная скорость принадлежит цели,
        // а не дуге выравнивания в текущей точке.
        auto Upright=*SurfaceTarget(P);
        if (Upright.Orientation.Quaternion().GetAxisZ().Z<.999999 ||
            Algo::AnyOf(Start.Feet,[](const FAnchor& A){return A.Contoured || A.Normal.Z<.99999;}))
            return false;
        Upright.Center=P.Dynamics.Center;
        Upright.Velocity=Upright.AngularVelocity=FVector::ZeroVector;
        auto Turn=Motion::GroundFlow::Align(P,Upright,Nav,P.Target.Get());
        if (!Turn || !Turn->Live(P.Host.Get())) return false;
        Turn->Running=Turn->Aligning=true;
        P=MoveTemp(*Turn);
        return true;
    }
    const FVector Delta=P.Intent.GetLocation()-P.Dynamics.Center;
    const double Step=Scalar(Nav,"MaxStep");
    const double Range=Delta.Size2D()-Scalar(Nav,"AttackRange");
    if (Step<=1. || Range<=Step || Scalar(Nav,"TravelLimit")<Step) return false;
    const FVector Move=Delta.GetSafeNormal2D()*Step;
    struct FTrial { double Scale; int Order; };
    constexpr FTrial Choices[]={{1.,2},{1.,1},{.6,0},{.6,2},{.6,1}};
    for (int I=P.ApproachTrial;I<UE_ARRAY_COUNT(Choices);++I)
    {
        const auto& Option=Choices[I];
        const FVector Travel=Move*Option.Scale;
        auto Next=P.Continuation(Start);
        Next->Dynamics=P.Dynamics;
        Next->Serial=P.Serial;
        Next->Running=P.Running;
        Next->LastTime=P.LastTime;
        Next->Credit=P.Credit;
        Next->Reactions=P.Reactions;
        Next->Pace=P.Pace;
        Next->RequestedPace=P.RequestedPace;
        Next->Narrow=Next->Flow=true;
        Next->Remaining=Range;
        Next->ApproachTrial=I+1;
        if (!Next->Ground(Travel,Scalar(Nav,"MaxLift")) ||
            !Next->Cycle(Travel,Next->CruiseSpeed(Next->Pace),false,false,0.,Option.Order)) continue;
        UE_LOG(LogTemp,Verbose,TEXT("Narrow alternative %d at %s order %d travel %.3f"),
            I+1,*P.Dynamics.Center.ToString(),Option.Order,Travel.Size());
        P=MoveTemp(*Next);
        return true;
    }
    return false;
}

static bool LongApproach(const FPlan& P)
{
    return P.Handoff<0 && P.ReachJoin<0 && P.Ahead && P.Ahead->Vault && !P.Ahead->Assist &&
        (P.Ahead->Baking.IsValid() || P.Ahead->Route.Num()>256);
}

// Закончить торможение до подбора времени или перебора местных замен.
// В первом случае сохранить исходную пробу, во втором она уже отклонена.
static bool BrakeBeforeSearch(FPlan& P,bool KeepStep=false)
{
    const auto& Here=P.Route[0];
    if (P.Assist || P.Vault || P.Spatial || P.Opening || P.MovingDeck || P.Directed ||
        P.Prescribed || P.Aligning || !P.Waypoints.IsEmpty() || !P.Traffic || !P.Traffic->Moving.IsEmpty() ||
        !P.ReachLoads.IsEmpty() || Here.Count()!=4 || Here.Missing || !Motion::CanSettle(Here,P.Effort))
        return false;
    FSample Rest;
    auto State=P.Dynamics;
    auto Loads=P.Effort;
    if (!RestInterval(P,Here,Rest,State,Loads)) return false;
    auto Brake=P.Continuation(Here);
    Brake->Dynamics=P.Dynamics;
    Brake->Serial=P.Serial;
    Brake->LastTime=P.LastTime;
    Brake->Credit=P.Credit;
    Brake->Reactions=P.Reactions;
    Brake->DesiredDrop=P.DesiredDrop;
    Brake->SearchPass=P.SearchPass;
    Brake->Pace=P.Pace;
    Brake->RequestedPace=P.RequestedPace;
    for (int K=0;K<4;++K) Brake->Goals[K]=Here.Feet[K];
    Brake->Route.Add(MoveTemp(Rest));
    Brake->RatesOfBody.SetNum(2);
    Brake->TimedForceRate=P.ForceRate();
    Brake->Checked=Brake->TimedThrough=1;
    Brake->Running=Brake->Flow=Brake->Prescribed=Brake->SettlingLoads=true;
    Brake->RetryLocal=!KeepStep;
    if (!Brake->Live(P.Host.Get())) return false;
    UE_LOG(LogTemp,Verbose,TEXT("Local braking at %s for %.6f s retain %d"),
        *State.Center.ToString(),Brake->Route[1].Seconds,KeepStep);
    if (KeepStep) Brake->Ahead=MakeShared<FPlan>(MoveTemp(P));
    P=MoveTemp(*Brake);
    return true;
}

// По окончательной сетке следующего окна можно начать подбор длительностей
// ещё во время текущего. Для входа нужны реакции, а не только скорость
// последнего узла. Проходить остаток пути порциями из фактического состояния.
static bool ForecastArrival(const FPlan& P,FPlan& Next)
{
    auto& Start=Next.TerrainArrival;
    if (!Start || Start->Through<=P.Cursor)
        Start=FPlan::FArrival{P.Dynamics,P.Effort,P.Cursor};
    auto& Predicted=Start.GetValue();
    const double Until=FPlatformTime::Seconds()+.002;
    while (Predicted.Through<P.TravelEnd())
    {
        if (!P.Integrate(++Predicted.Through,Predicted.State,Predicted.Loads))
        {
            Start.Reset();
            return false;
        }
        if (Predicted.Through<P.TravelEnd() && FPlatformTime::Seconds()>=Until) return false;
    }
    const auto& End=P.Route[P.TravelEnd()];
    return Predicted.Through==P.TravelEnd() && End.Body.Equals(Next.Route[0].Body,1.e-6) &&
        Predicted.Loads.Impacts.IsEmpty();
}

static bool BrakingHands(const FSample& S,const GaitDynamics::FForces& F)
{
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K) && !F.Hands.Inertial[K].IsNearlyZero(1.e-5)) return true;
    return false;
}

// На выходе с уступа шар уже в равновесии, но у последней кисти
// ещё есть ускорение торможения. На неподвижном захвате его нельзя
// превращать в натяг при запуске следующей прямой.
static bool FinishBraking(const FPlan& P,const FSample& End,const GaitDynamics::FForces& Loads)
{
    if (!BrakingHands(End,Loads)) return false;
    if (!P.OnFeet()) return true;
    const auto* Next=SurfaceTarget(P,true);
    return Next && FMath::Abs(Next->Center.Z-P.Center(End).Z)<=.1 && End.SupportNormal.IsZero() &&
        End.Up().Z>.99999 && Motion::Holds(End)==4 && Motion::CanSettle(End,Loads);
}

static bool ForecastRest(const FPlan& P,FPlan& Next,bool AtGoal)
{
    const auto& End=P.Route.Last();
    // Как в Stance: даже если ход рассчитан только лапами (FootDrive),
    // в конечной позе разрешено включённое поле.
    const bool Field=!IsTelekinesisSuppressed(P.Host.Get());
    if (Field && Next.Dynamics.Velocity.IsNearlyZero() && Next.Dynamics.Omega.IsNearlyZero())
        P.BalanceField(End,Next.Effort);
    if (Motion::Still(Next) && (!Motion::Balanced(Next) ||
        (AtGoal && FinishBraking(P,End,Next.Effort))))
    {
        FSample Rest;
        if (!Motion::CanSettle(End,Next.Effort) ||
            !RestInterval(P,End,Rest,Next.Dynamics,Next.Effort)) return false;
        if (Field) P.BalanceField(Rest,Next.Effort);
    }
    // У обязательной остановки после публикации последней позы Stop
    // повторно вызывает Stance. Supply заново раскладывает момент поля
    // на пару сил: даже остаток округления важен для SameClockEntry.
    if (Field && AtGoal && Motion::Still(Next)) P.BalanceField(End,Next.Effort);
    return true;
}

// У местного шага нет Ahead. Перед обязательной остановкой также
// можно подготовить следующий запрос, но нельзя выдать его раньше.
static void ForecastGround(FPlan& P)
{
    if (P.TriedGround || (P.Directed && !P.CatPath) || P.Ahead || P.RetryLocal ||
        P.MovingDeck || P.Handoff>=0 || !P.OnFeet() || P.TimedThrough+1!=P.Route.Num() ||
        P.Cursor>=P.TimedThrough || !P.Owner.IsValid()) return;
    const auto* Goal=SurfaceTarget(P);
    if (!Goal || Goal->CruiseSpeed || !Goal->AngularVelocity.IsZero()) return;
    auto& Order=*Conditions.FindChecked(P.Host).Order;
    const auto& End=P.Route.Last();
    const auto Center=P.Center(End);
    const bool AtGoal=Center.Equals(Goal->Center,.1) && Goal->Velocity.IsZero();
    if (Order.Recovering || (End.Missing&15) || End.Drop || !End.SupportNormal.IsZero()) return;
    // Stop уберёт только сложенные верхние лапы. До конца интервала
    // разгрузки их геометрия и реакции остаются в прогнозе.
    if (End.Count()!=4 && (!AtGoal || !P.Assist ||
        End.Upper.ContainsByPredicate([](const FAnchor& A){return A.Tripod;}))) return;
    if (AtGoal)
    {
        Goal=Order.Preview.GetPtrOrNull();
        if (!Goal || Order.NextGround || FMath::Abs(Goal->Center.Z-Center.Z)>.1) return;
    }
    else if ((!P.SearchPass && !P.Replanted) || Order.GroundPreview || !Order.Normal.IsZero() ||
        (Order.RequiredSupport.IsValid() && Order.RequiredSupport->GetActorEnableCollision())) return;
    if (!P.GroundArrival) P.GroundArrival=P.Continuation(End);
    if (!ForecastArrival(P,*P.GroundArrival)) return;
    auto Next=MoveTemp(P.GroundArrival);
    P.TriedGround=true;
    Next->Dynamics=Next->TerrainArrival->State;
    Next->Effort=Next->TerrainArrival->Loads;
    if (P.CatPath)
    {
        const auto& Last=P.CatPath->Steps.Last();
        Next->CatWork=Last.Ledger(Last.At(1.),1.);
    }
    auto* Nav=P.Owner.Get();
    if (!ForecastRest(P,*Next,AtGoal) || !Motion::GroundFlow::Eligible(*Next,*Goal,Nav)) return;
    Next->Route[0].Upper.Reset();
    Next->Route[0].Missing&=15;
    auto& Pending=AtGoal ? Order.NextGround : Order.GroundPreview;
    Pending=Motion::GroundFlow::Forecast(*Next,Motion::GroundFlow::Pace(*Goal,Nav));
    if (Pending)
        UE_LOG(LogTemp,Verbose,TEXT("Ground forecast %d/%d search %d replant %d next %d"),
            P.Cursor,P.TimedThrough,P.SearchPass,P.Replanted,AtGoal);
}

static void ForecastTerrain(FPlan& P,const FPlan::FArrival* Early=nullptr)
{
    if (!P.Ahead || P.Ahead->ClockTask) return;
    const bool Turn=FClockTask::GroundTurn(*P.Ahead);
    const bool Narrow=FClockTask::NarrowStep(*P.Ahead);
    if ((!Turn && !Narrow && !FClockTask::LongTerrain(*P.Ahead)) ||
        !FClockTask::Eligible(*P.Ahead) || P.ReachJoin>=0 || (!P.ReachLoads.IsEmpty() && !P.StepApproach) ||
        (!Early && P.TimedThrough<P.TravelEnd()) || P.Cursor>=P.TravelEnd() || !P.Effort.Hands.Coupled) return;
    auto& Next=*P.Ahead;
    if (!Early && !ForecastArrival(P,Next)) return;
    const auto& Arrival=Early ? *Early : Next.TerrainArrival.GetValue();
    // Прогноз не становится входом исполнителя. На стыке Next получает
    // заново проинтегрированные скорости и реакции, Current требует точного совпадения.
    TGuardValue<GaitDynamics::FState> State(Next.Dynamics,Arrival.State);
    TGuardValue<GaitDynamics::FForces> Forces(Next.Effort,Arrival.Loads);
    if (!Turn && !Narrow && P.Handoff<0 && !ForecastRest(P,Next,false)) return;
    Next.ClockTask=MakeShared<FClockTask>(Next,false);
    if (Narrow)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Narrow forecast at %s intervals %d before %d"),
            *Next.Dynamics.Center.ToString(),Next.Checked,P.TravelEnd()-P.Cursor);
        return;
    }
    if (Turn)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Detour forecast at %s intervals %d before %d"),
            *Next.Dynamics.Center.ToString(),Next.Checked,P.TravelEnd()-P.Cursor);
        return;
    }
    UE_LOG(LogTemp,Verbose,TEXT("Terrain forecast at %s intervals %d before %d"),
        *Next.Dynamics.Center.ToString(),Next.Route.Num()-1-Next.Cursor,P.TravelEnd()-P.Cursor);
    UE_LOG(LogTemp,Verbose,TEXT("Terrain grid verified %d/%d early %d"),Next.Checked,Next.Route.Num()-1,Early!=nullptr);
}

// Перенести только подогнанную кривую. Проверка кончиков в точках
// поворота требует мира и выполняется до выдачи сетки подбору времени.
static bool TakeStroke(FPlan& P,FClockTask& Task)
{
    auto Work=Task.Stroke.Get();
    if (!Work || Work->Route.Num()!=P.Route.Num() ||
        Algo::AnyOf(Work->Route,[](const FSample& S){return S.RimPivot && !RimContacts(S);}))
        return false;
    Swap(P.Route,Work->Route);
    P.End=P.Route.Last().Body;
    P.Pace=Work->Pace;
    Async(EAsyncExecution::ThreadPool,[Work](){ Work->Route.Empty(); });
    return true;
}

// У кромки уже известно следующее желание, в том числе скорость выхода.
// Не двигать маркер и не передавать команду заранее: только измерить
// грани и запустить расчёт из ожидаемой стойки. Отказ не меняет подход.
static void ForecastEdge(FPlan& P,const FPlan::FArrival* Early,int Serial,
    AActor* Navigator,const FTransform* Destination)
{
    const bool Deploy=Destination && P.Deploying;
    const bool Approach=Serial!=INDEX_NONE && !P.Running && P.CatPath && P.CatPath->Surface && P.FinalSpeed &&
        (Early || P.NextEdge) && P.Checked+1==P.Route.Num() && P.TimedThrough==P.Checked;
    if (((P.Prescribed || P.Directed) && !Approach) || P.MovingDeck || P.Opening || P.Ahead || P.Handoff>=0 ||
        (P.ReachJoin>=0 && (!P.Previewed || P.ReachLoads.IsEmpty())) ||
        (Serial==INDEX_NONE && P.TimedThrough+1!=P.Route.Num()) ||
        P.Cursor>=P.TravelEnd() || (!Deploy && !P.Effort.Hands.Coupled) || !P.Traffic || !P.Traffic->Moving.IsEmpty() ||
        !P.Target.IsValid() || !P.Owner.IsValid() || FacingRequests.Contains(P.Host)) return;
    auto& Preview=P.NextEdge;
    if (!Destination && !SurfaceTarget(P,true)) return;
    if (!Preview)
    {
        if (P.TriedNextEdge) return;
        const auto* Goal=SurfaceTarget(P);
        const auto* Next=SurfaceTarget(P,true);
        const auto& End=P.Route.Last();
        if (!Destination && (!Goal || !Goal->AngularVelocity.IsZero() ||
            !Next->AngularVelocity.IsZero() || End.Missing)) return;
        if ((!Deploy && !P.Center(End).Equals(Destination ? P.Intent.GetLocation() : Goal->Center,.1)) ||
            Motion::Holds(End)!=4 || End.Swing>=0 || End.Partner>=0 || End.Falling) return;
        P.TriedNextEdge=true;
        const FVector To=Destination ? Destination->GetLocation() : Next->Center;
        const auto Travel=To-P.Center(End)-End.Up()*End.Drop;
        if (Travel.Size()<200. || Travel.Size()>600. || FMath::Abs(Travel.Z)<32.) return;
        const auto Normal=Destination ? Destination->GetRotation().GetAxisZ() : P.TerminalFace(To);
        if (Normal.IsZero()) return;
        const bool Through=!Destination && (!Goal->Velocity.IsZero() || !Next->Velocity.IsZero());
        if (Through && (!P.NeedsExchange(End.Up(),Normal) || FMath::Abs(End.Up()|Normal)>.001 ||
            FMath::Abs(End.Up()|Goal->Velocity)>.001 || FMath::Abs(Normal|Next->Velocity)>.001)) return;
        Preview=P.Continuation(End);
        Preview->PreviewNormal=Normal;
        Preview->PreviewExchange=P.NeedsExchange(End.Up(),Normal);
        if (Destination)
        {
            Preview->Intent=*Destination;
            Preview->Owner=Navigator;
            Preview->Tempo=GaitDrive::MovementRate(P.Host.Get(),Navigator);
        }
        else
        {
            Preview->Intent.SetLocation(To);
            Preview->Intent.SetRotation(Next->Orientation.Quaternion());
            if (Through) Preview->FinalSpeed=GaitDynamics::FSpeed{Next->Velocity,Next->AngularVelocity};
        }
        Preview->RequestedPace=IndexOf(Preview->Owner.Get(),"Pace");
        Preview->Serial=Early ? Serial : P.Serial;
    }
    auto& T=*Preview;
    if (T.ClockTask)
    {
        // Сквозная цель не допускает ожидания на месте. Пока рабочий
        // поток считает силы, в игровом потоке порциями проверяем весь
        // объём движения. Принять можно только ту же сетку и те же опоры.
        if (T.ClockTask->Job.IsValid() && !T.Dynamics.Velocity.IsNearlyZero())
        {
            // Готовая задача может означать отказ. До прихода к ребру
            // остаётся время проверить следующий вариант из той же позы.
            if (T.ClockTask->Job.IsReady() && !T.ClockTask->Job.Get())
            {
                auto Previous=MoveTemp(T.ClockTask);
                if (!Previous->Current(T) || !T.RetryEdge() || T.ClockTask ||
                    !FClockTask::Eligible(T))
                {
                    Preview.Reset();
                    return;
                }
                T.AllowTransfers();
                T.ClockTask=MakeShared<FClockTask>(T,false);
            }
            FSweepBatch Sweep;
            const double Until=FPlatformTime::Seconds()+FMath::Clamp(.18*P.Traffic->FrameSeconds,.003,.028);
            while (T.Checked+1<T.Route.Num() && FPlatformTime::Seconds()<Until)
                if (!T.PreflightNext(Sweep))
                {
                    Preview.Reset();
                    return;
                }
            return;
        }
        if (!T.ClockTask->Stroke.IsValid() || !T.ClockTask->Stroke.IsReady()) return;
        auto Task=MoveTemp(T.ClockTask);
        if (!Task->Current(T) || (!TakeStroke(T,*Task) &&
            (!Task->ShortExchange || !T.OverlapSheet(T.Intent.GetLocation(),T.PreviewNormal))))
        {
            Preview.Reset();
            return;
        }
        if (T.ClockTask) return;
    }
    else
    {
        if (!Early && !ForecastArrival(P,T)) return;
        const auto& Arrival=Early ? *Early : T.TerrainArrival.GetValue();
        T.Dynamics=Arrival.State;
        T.Effort=Arrival.Loads;
        const auto* Goal=Destination ? nullptr : SurfaceTarget(P);
        const bool FlyingStart=Goal && !Goal->Velocity.IsZero();
        if (FlyingStart ? !T.Dynamics.Velocity.Equals(Goal->Velocity,.001) ||
            !T.Dynamics.Omega.Equals(Goal->AngularVelocity,.0001) : !ForecastRest(P,T,true) || Motion::InMotion(T))
        {
            Preview.Reset();
            return;
        }
        // При развёртывании поле снимается только ПОСЛЕ передачи веса.
        // На копии учитываем тот же переход, что в SuppressTelekinesis.
        if (Deploy && GaitDrive::PendingFieldOff(P.Host.Get()))
        {
            T.FootDrive=true;
            T.Effort.Total.Force-=T.Effort.Field.Applied.Force*(GaitDynamics::Mass/GaitDynamics::BodyMass);
            T.Effort.Total.Torque-=T.Effort.Field.Applied.Torque;
            T.Effort.Field={};
            if (Motion::InMotion(T)) { Preview.Reset(); return; }
        }
        // При выдаче нового желания Init прочтёт позу ещё раз. Здесь
        // от предыдущего движения нужны опоры и порядок, а не маски толчка.
        auto& Base=T.Route[0];
        FSample Start;
        Start.Body=Base.Body;
        Start.SupportNormal=Base.SupportNormal;
        Start.LastLanding=Base.LastLanding;
        Start.LastPartner=Base.LastPartner;
        Start.ExitVelocity=T.Dynamics.Velocity;
        T.DesiredDrop=Start.Drop=Base.Drop;
        Start.Upper=Base.Upper;
        for (int K=0;K<Base.Count();++K)
        {
            const int I=FSample::Slot(K);
            Start.Points[I]=Base.Points[I];
            Start.Last[I]=Base.Last[I];
            Start.Foot(K)=Base.Foot(K);
            Start.Foot(K).LandingIndex=INDEX_NONE;
        }
        for (int I=1;I<8 && Base.Count()==4;I+=2) Start.Points[I]=Base.Points[I];
        Base=MoveTemp(Start);
        T.Assist=Base.Count()==8;
        T.EdgePass=T.StageSheet=true;
        T.Pace=1;
        if (!Motion::UpperSeats(T) || !T.SupportsCurrent(&Base) ||
            (!T.CrossEdge(T.Intent.GetLocation(),T.PreviewNormal) && !T.RetryEdge()))
        {
            Preview.Reset();
            return;
        }
        if (T.ClockTask) return;
    }
    FSweepBatch Sweep;
    if (T.Route.Num()<2 || !T.PreflightNext(Sweep) || !FClockTask::Eligible(T))
    {
        Preview.Reset();
        return;
    }
    if (!Destination && !T.FinalSpeed && T.Center(T.Route.Last()).Equals(T.Intent.GetLocation(),.1))
        T.FinalSpeed=GaitDynamics::FSpeed{};
    T.ClockTask=MakeShared<FClockTask>(T,false);
    // Результат должен совпасть с ревизией после единственной ожидаемой
    // команды K. Повторное переключение, урон или иные изменения его отменят.
    if (Deploy && T.FootDrive && !IsTelekinesisSuppressed(P.Host.Get())) ++T.ClockTask->Revision;
    UE_LOG(LogTemp,Verbose,TEXT("Edge forecast at %s intervals %d before %d"),
        *T.Dynamics.Center.ToString(),T.Route.Num()-1,P.TravelEnd()-P.Cursor);
}

void PreviewReturn(AActor* Body,AActor* Navigator,AActor* Marker,const FTransform& Destination)
{
    const auto Plan=Plans.FindRef(Body);
    if (!Plan || !Plan->Running || Plan->Owner!=Navigator || Plan->Target!=Marker ||
        !Plan->Intent.Equals(Marker->GetActorTransform(),.001) ||
        Plan->Serial!=IndexOf(Body,"GaitCommandSerial") || !Plan->Spatial) return;
    ForecastEdge(*Plan,nullptr,INDEX_NONE,Navigator,&Destination);
}

// Если обычные шаги уже проверены вплоть до следующего препятствия,
// не ждать отрыва последней лапы на подходе. Ход текущего окна считаем
// порциями; будущие короткие окна — только на числовых копиях. При смене
// продолжения прогноз остаётся на отброшенной ветви, а при изменении
// фактической тяги его отклонят Current либо AcceptEdge.
static void ForecastBeyond(FPlan& P)
{
    if (!P.Ahead || P.Cursor>=P.TravelEnd() || P.TimedThrough<P.TravelEnd() ||
        !P.Effort.Hands.Coupled || P.ReachJoin>=0 || !P.ReachLoads.IsEmpty() ||
        P.MovingDeck || P.Directed || P.Prescribed || !P.Traffic || !P.Traffic->Moving.IsEmpty()) return;
    const auto* Goal=SurfaceTarget(P);
    if (!Goal) return;
    FPlan* Last=&P;
    TArray<FPlan*,TInlineAllocator<4>> Path;
    while (Last->Ahead && Path.Num()<P.PreviewDepth && FClockTask::ShortApproach(*Last->Ahead))
    {
        auto& Step=*Last->Ahead;
        if (!Last->Route[Last->TravelEnd()].Body.Equals(Step.Route[0].Body,1.e-6) ||
            Step.Intent.GetLocation()!=P.Intent.GetLocation() || Step.Owner!=P.Owner || Step.Target!=P.Target) return;
        Last=&Step;
        Path.Add(Last);
    }
    if (Path.IsEmpty()) return;
    const bool Terrain=Last->Ahead.IsValid();
    if (Terrain)
    {
        if (Last->Ahead->ClockTask || !FClockTask::LongTerrain(*Last->Ahead) ||
            !Last->Route[Last->TravelEnd()].Body.Equals(Last->Ahead->Route[0].Body,1.e-6)) return;
    }
    else
    {
        const auto* Next=SurfaceTarget(P,true);
        if (!Next || Last->Handoff>=0 || !Goal->AngularVelocity.IsZero() ||
            !Last->Center(Last->Route.Last()).Equals(Goal->Center,.1) ||
            FMath::Abs(Next->Center.Z-Goal->Center.Z)<32.) return;
        if (Last->TriedNextEdge)
        {
            // Подгонка дуги и подбор времени — разные фоновые задачи.
            // После подгонки начать вторую, пока подход ещё продолжается.
            if (Last->NextEdge && Last->NextEdge->ClockTask && (Last->NextEdge->ClockTask->Stroke.IsValid() ||
                !Last->NextEdge->Dynamics.Velocity.IsNearlyZero()))
                ForecastEdge(*Last,nullptr,P.Serial);
            return;
        }
    }
    if (Last->ApproachExit.IsValid())
    {
        if (!Last->ApproachExit.IsReady()) return;
        auto Job=MoveTemp(Last->ApproachExit);
        auto Arrival=Job.Get();
        if (!Arrival || Arrival->Through!=Last->TravelEnd() || !Arrival->Loads.Impacts.IsEmpty()) return;
        if (Terrain) ForecastTerrain(*Last,&Arrival.GetValue());
        else ForecastEdge(*Last,&Arrival.GetValue(),P.Serial);
        return;
    }
    if (Last->TriedApproach || !ForecastArrival(P,*P.Ahead)) return;
    Last->TriedApproach=true;
    TArray<TSharedPtr<FPlan>> Steps;
    for (auto* Step:Path)
    {
        auto Copy=FClockTask(*Step).Snapshot(*Step);
        if (!Copy) return;
        Steps.Add(MoveTemp(Copy));
    }
    auto Entry=P.Ahead->TerrainArrival.GetValue();
    const bool Field=!IsTelekinesisSuppressed(P.Host.Get());
    if (P.Handoff<0 && Field && Entry.State.Velocity.IsNearlyZero() && Entry.State.Omega.IsNearlyZero())
        P.BalanceField(P.Route.Last(),Entry.Loads);
    for (auto* Step:Path) Step->ExactApproach=true;
    UE_LOG(LogTemp,Verbose,TEXT("Approach forecast at %s through %d steps to %s"),
        *P.Dynamics.Center.ToString(),Path.Num(),*Last->Center(Last->Route[Last->TravelEnd()]).ToString());
    Last->ApproachExit=Async(EAsyncExecution::ThreadPool,
        [Steps=MoveTemp(Steps),Entry,Field]() mutable -> TOptional<FPlan::FArrival>
    {
        for (const auto& Step:Steps)
        {
            Step->Dynamics=Entry.State;
            Step->Effort=Entry.Loads;
            if (!Step->PrepareDynamics(Step->Route.Num()-1,true)) return {};
            Entry.Through=Step->TravelEnd();
            for (int J=1;J<=Entry.Through;++J)
                if (!Step->Integrate(J,Entry.State,Entry.Loads)) return {};
            if (Step!=Steps.Last() && Step->Handoff<0 && Field &&
                Entry.State.Velocity.IsNearlyZero() && Entry.State.Omega.IsNearlyZero())
                Step->BalanceField(Step->Route.Last(),Entry.Loads);
        }
        return Entry;
    });
}

// Не переносить ни одной реакции, координаты корпуса или накопленного
// импульса. Повторно сверить опоры и вход; незаконченные проверки
// геометрии завершатся перед Take, все живые проверки остаются при исполнении.
static bool AcceptEdge(FPlan& P,const FPlan& Old,FVector Normal)
{
    if (!Old.NextEdge) return false;
    auto& T=*Old.NextEdge;
    auto Reject=[&](const TCHAR* Why,int Slot=INDEX_NONE)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Edge mismatch at %s: %s slot %d"),*P.Dynamics.Center.ToString(),Why,Slot);
        return false;
    };
    if (!T.ClockTask || !T.ClockTask->Job.IsValid() || T.Checked<1 || T.Serial!=Old.Serial ||
        T.Target!=P.Target || T.Owner!=P.Owner || T.Host!=P.Host || T.PreviewNormal!=Normal ||
        !T.Intent.Equals(P.Intent,1.e-6) || T.Tempo!=P.Tempo || T.RequestedPace!=P.RequestedPace ||
        T.LidScale!=P.LidScale || !T.Shell.Equals(P.Shell,1.e-8) || !P.Traffic->Moving.IsEmpty())
        return Reject(TEXT("command"));
    if (const auto* Goal=SurfaceTarget(P); Goal && T.FinalSpeed &&
        (T.FinalSpeed->Linear!=Goal->Velocity || T.FinalSpeed->Angular!=Goal->AngularVelocity))
        return Reject(TEXT("exit"));
    if (!SameClockEntry(T.Dynamics,T.Effort,P))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Edge deltas center %.12g rotation %d speed %.12g spin %.12g net %.12g torque %.12g"),
            (T.Dynamics.Center-P.Dynamics.Center).Size(),T.Dynamics.Orientation!=P.Dynamics.Orientation,
            (T.Dynamics.Velocity-P.Dynamics.Velocity).Size(),(T.Dynamics.Omega-P.Dynamics.Omega).Size(),
            (T.Effort.Total.Force-P.Effort.Total.Force).Size(),(T.Effort.Total.Torque-P.Effort.Total.Torque).Size());
        if (T.Dynamics.Center!=P.Dynamics.Center || T.Dynamics.Orientation!=P.Dynamics.Orientation ||
            T.Dynamics.Velocity!=P.Dynamics.Velocity || T.Dynamics.Omega!=P.Dynamics.Omega)
            return Reject(TEXT("body"));
        if (T.Effort.Field.Applied.Force!=P.Effort.Field.Applied.Force ||
            T.Effort.Field.Applied.Torque!=P.Effort.Field.Applied.Torque) return Reject(TEXT("field"));
        return Reject(TEXT("loads"));
    }
    if (!T.ClockTask->Current(T) || !T.SupportsCurrent(&T.Route[0])) return Reject(TEXT("clock"));
    const auto& A=T.Route[0];
    const auto& B=P.Route[0];
    if (A.Count()!=8 || B.Count()!=8 || !A.Body.Equals(B.Body,1.e-6) || A.Missing!=B.Missing ||
        A.SupportNormal!=B.SupportNormal || A.LastLanding!=B.LastLanding || A.LastPartner!=B.LastPartner ||
        A.Drop!=B.Drop || P.NeedsExchange(B.Up(),Normal)!=T.PreviewExchange) return Reject(TEXT("stance"));
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        if (T.Legs[I]!=P.Legs[I] || T.Drivers[I]!=P.Drivers[I] || !T.Roots[I].Equals(P.Roots[I],1.e-8) ||
            T.Bends[I]!=P.Bends[I] || T.Limits[I]!=P.Limits[I] || T.Widths[I]!=P.Widths[I] ||
            T.Types[I]!=P.Types[I] || A.Points[I]!=B.Points[I] || !A.Last[I].Equals(B.Last[I],1.e-7) ||
            A.Loaded(K)!=B.Loaded(K) || A.Foot(K).Angles!=B.Foot(K).Angles ||
            (A.Loaded(K) && !A.Foot(K).SameSupport(B.Foot(K)))) return Reject(TEXT("limb"),I);
    }
    if (T.ClockTask->Job.IsReady() && !T.ClockTask->Job.Get()) return Reject(TEXT("forces"));
    if (!P.PrepareUpperRigs()) return false;
    P.Route=MoveTemp(T.Route);
    if (!P.Dynamics.Velocity.IsNearlyZero()) P.Checked=T.Checked;
    P.Landings=MoveTemp(T.Landings);
    P.End=T.End;
    P.Pace=T.Pace;
    P.ChangingFeet=T.ChangingFeet;
    P.PairEdges=T.PairEdges;
    P.RetrySeparate=T.RetrySeparate;
    P.RetrySingles=T.RetrySingles;
    P.ShortRunup=T.ShortRunup;
    P.RetryRunup=T.RetryRunup;
    P.EdgeRetryNormal=T.EdgeRetryNormal;
    P.FinalSpeed=T.FinalSpeed;
    P.ClockTask=MoveTemp(T.ClockTask);
    UE_LOG(LogTemp,Verbose,TEXT("Edge forecast matched at %s intervals %d ready %d checked %d"),
        *P.Dynamics.Center.ToString(),P.Route.Num()-1,!P.ClockTask->Waiting(),P.Checked);
    return true;
}

// Последний взмах может закончиться с нулевой скоростью, но ненулевым
// тормозным моментом. Оставить тот же маршрут и его владельца до конца
// проверенного перехода на статические усилия. Сквозных целей это не касается.
static bool SettleSurface(FPlan& P)
{
    using namespace Motion;
    const auto* Goal=SurfaceTarget(P);
    if (!P.Effort.Hands.Coupled || !Still(P) || P.MovingDeck || !P.ReachLoads.IsEmpty() ||
        !P.Suspension.IsEmpty() || P.Cursor+1!=P.Route.Num()) return false;
    const auto& Here=P.Route.Last();
    if (Here.Falling || Here.Swing>=0 || Here.Partner>=0 || Holds(Here)<3) return false;
    // У конца опорного окна скорость может уже стать нулевой, а
    // ускорение последнего полушага — ещё нет. До ожидания прогноза
    // выполнить отдельный проверенный переход к статическим реакциям.
    // Только готовая серия рассчитана на исходные входные усилия.
    // При опоздании или потере будущей площадки сначала уравновесить
    // захваты: тогда обычный шаг можно искать порциями через AdvanceBrace.
    const auto* Swing=P.VineForecast.Get();
    const auto* Trial=Swing && Swing->Distance && Swing->Done && Swing->Selected>=0 ?
        &Swing->Trials[Swing->Selected] : nullptr;
    const bool CanSwing=Trial && Swing->Matches(P) && Swing->SameEntry(P) && Trial->Current() &&
        !Trial->Plan->Intercept(0.,Trial->Score.Time);
    // Местный шаг завершается на четырёх опорах без продолжения. Не
    // переносить тормозное усилие в поиск следующего квадрата.
    // У пропавшей полосы может остаться нулевая скорость, но ненулевая
    // тормозная реакция. Снять её до порционного поиска с другой стороны.
    const bool Detour=!P.Waypoints.IsEmpty() && P.Waypoints.Last().HalfSpan>0.;
    // На выходе из приседа и после снижения гасим остаток тормозной
    // реакции до поиска нового квадрата. Иначе при нулевой скорости
    // первый интервал следующего разгона может вести назад.
    const bool Height=P.OnFeet() && P.Flow && !P.Vault && !P.Aligning && P.Route[0].Drop!=Here.Drop;
    const bool Terrace=P.OnFeet() && P.Vault && !P.Assist && !P.Spatial && P.GradeAxis.IsZero() &&
        P.Target.IsValid() && FVector::Dist2D(P.Intent.GetLocation(),P.Dynamics.Center)>=64. &&
        FVector::Dist2D(P.Intent.GetLocation(),P.Dynamics.Center)<=280.;
    // После замены сорванной опоры дать тот же интервал разгрузки,
    // из которого ForecastGround рассчитал первый совместный взмах.
    const bool Regrip=P.Replanted && Goal && !P.BankCatch && P.OnFeet();
    const bool Local=(Regrip || P.SearchPass || Detour || Height || Terrace) && !P.Ahead && !P.FinalSpeed && !P.Directed && P.Handoff<0 &&
        Here.Count()==4 && !Here.Missing;
    const bool Transfer=(P.Assist || LongApproach(P) || Local) && !P.Prescribed && !Balanced(P) &&
        !CanSwing && CanSettle(Here,P.Effort);
    if (!Transfer && Goal)
    {
        if (!Goal->Velocity.IsZero() || !Goal->AngularVelocity.IsZero() ||
            !P.Dynamics.Center.Equals(Goal->Center,.1)) return false;
    }
    else if (!Transfer && (!P.Target.IsValid() || !P.Dynamics.Center.Equals(P.Target->GetActorLocation(),.1))) return false;
    // Обычный RequestNavigate тоже должен закончить торможение до
    // передачи цели. Иначе уже после финиша придётся гасить раскачку.
    // С полем шар может быть уравновешен уже в кадре касания, но
    // ускорение последнего полушага кисти нельзя продлевать в стойке.
    if (!Transfer && Balanced(P) && !FinishBraking(P,Here,P.Effort)) return false;
    FSample Rest;
    auto State=P.Dynamics;
    auto Loads=P.Effort;
    if (!RestInterval(P,Here,Rest,State,Loads)) return false;
    // У нового плана после Init есть только исходная поза. Для неё
    // также нужна строка в таблице скоростей, как у готового подхода.
    if (P.Cursor==0 && P.RatesOfBody.IsEmpty())
    {
        P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
        P.TimedForceRate=P.ForceRate();
    }
    P.Route.Add(MoveTemp(Rest));
    P.RatesOfBody.Add(GaitDynamics::FSpeed{});
    P.Checked=P.TimedThrough=P.Cursor+1;
    // Срок фиксирован, но переход может быть длиннее кадра. Публиковать
    // фактические промежуточные усилия без ожидания всей длительности.
    P.Prescribed=P.SettlingLoads=true;
    UE_LOG(LogTemp,Verbose,TEXT("Surface settling at %s for %.6f s"),*State.Center.ToString(),P.Route.Last().Seconds);
    return true;
}

static double BraceDistance(double Range,double Limit,double Acceptance)
{
    const double Step=FMath::Min3(60.,Limit,Range);
    // Не оставлять перед снятием верхних захватов кусок короче 1 см.
    if (Range>Step+Acceptance && Range-Step<1.) return Range<=Limit ? Range : .5*Range;
    return Step;
}

// Единственный порядок перебора для предварительного и живого выбора.
// Смена длины или отступа начинается с первой расстановки.
static bool AdvanceBrace(FPlan& P,double Range,FSupportSearch& Search)
{
    const int Option=Search.Option;
    const double Fraction=Option<2 ? 1. : Option<4 ? .6 : .35;
    const double Distance=Search.Step.Size();
    const bool Last=Range-Distance*Fraction<=Search.Acceptance;
    const double Inset=Search.Bare && ((P.Route[0].Missing==15)!=(Option%2!=0)) ? 26. : 0.;
    if (P.SelectSupports(Search.Step*Fraction,Last,Inset,&Search)) return true;
    if (!Search.More && Search.Bare && Option<5 && Distance*(Option<1 ? 1. : Option<3 ? .6 : .35)>=1.)
    {
        const bool Preview=Search.Preview;
        Search=FSupportSearch(P,Search.Step);
        Search.Option=Option+1;
        Search.Preview=Preview;
        Search.More=true;
    }
    return false;
}

// На последней паре верхних захватов следующий поиск уже не восьмиопорный.
// У обычного шага без поля сетка после AllowTransfers неизменна. Запустить
// подбор времени до втягивания кистей, но проверять мир из живой стойки.
static void ForecastShore(FPlan& P,const FSample& End)
{
    if (P.ShoreStep || P.Cursor || P.BetweenSamples || P.Prescribed || !P.Effort.Hands.Coupled ||
        !IsTelekinesisSuppressed(P.Host.Get()) || !P.OnFeet() || End.Drop || P.Route.Num()>1024 ||
        FacingRequests.Contains(P.Host)) return;
    const auto Delta=(P.Intent.GetLocation()-End.Body.GetLocation())*FVector(1.,1.,0.);
    const double Distance=Delta.Size()-Scalar(P.Owner.Get(),"AttackRange");
    const double Step=Scalar(P.Owner.Get(),"MaxStep");
    if (Distance<=Scalar(P.Owner.Get(),"Acceptance") || Step<2. || Step>20. ||
        Scalar(P.Owner.Get(),"TravelLimit")<=20.) return;
    FSample Base;
    Base.Body=End.Body;
    Base.LastLanding=End.LastLanding;
    Base.LastPartner=End.LastPartner;
    for (int K=0;K<4;++K)
    {
        if (!End.Loaded(K) || !End.FreeSeat(2*K+1)) return;
        Base.Feet[K]=End.Feet[K];
        Base.Last[2*K]=End.Last[2*K];
        for (int I:{2*K,2*K+1}) Base.Points[I]=End.Points[I];
    }
    auto T=P.Continuation(Base);
    T->Dynamics=P.Dynamics;
    for (int J=1;J<=P.TimedThrough;++J)
        if (!P.Integrate(J,T->Dynamics,T->Effort)) return;
    if (!ForecastRest(P,*T,false) || Motion::InMotion(*T)) return;
    // При чистом переносе UE оставляет в корне прежний кватернион
    // (InternalSetWorldLocationAndRotation). Init прочтёт именно его.
    // Не округлять ориентацию интегратора: SameClockEntry сравнит её
    // отдельно, а AcceptShore потребует точного совпадения конца шага.
    const auto Facing=P.Host->GetActorQuat();
    if (!Facing.Equals(T->Dynamics.Orientation,1.e-10) ||
        Algo::AnyOf(P.Route,[&](const FSample& S){return !Facing.Equals(S.Body.GetRotation(),1.e-10);})) return;
    T->Route[0].Body=P.PublishedPose(End,T->Dynamics);
    T->Route[0].Body.SetRotation(Facing);
    const auto Move=(P.Intent.GetLocation()-T->Route[0].Body.GetLocation())*FVector(1.,1.,0.);
    const double Remaining=Move.Size()-Scalar(P.Owner.Get(),"AttackRange");
    // BeholderAssist разрешает верхние опоры, но на сплошном берегу
    // PlanSurface снова выбирает нижние. Проверяем из будущей стойки.
    if (Remaining<=Scalar(P.Owner.Get(),"Acceptance") || T->NeedsBraces(Move.GetSafeNormal(),Remaining)) return;
    T->Route[0].ExitVelocity=T->Dynamics.Velocity;
    T->Serial=P.Serial;
    if (!T->Approach(Move.GetSafeNormal()*FMath::Min(Remaining,Step),Scalar(P.Owner.Get(),"MaxLift"),
        IndexOf(P.Owner.Get(),"Pace")) || !T->Flow || !T->Narrow) return;
    T->AllowTransfers();
    if (const auto* Goal=SurfaceTarget(*T); Goal && T->Center(T->Route.Last()).Equals(Goal->Center,.1))
        T->FinalSpeed=GaitDynamics::FSpeed{Goal->Velocity,Goal->AngularVelocity};
    T->Checked=T->Route.Num()-1;
    if (!FClockTask::NarrowStep(*T) || !FClockTask::Eligible(*T) ||
        Algo::AnyOf(T->Route,[](const FSample& S){return S.SettlingFoot>=0;})) return;
    T->ClockTask=MakeShared<FClockTask>(*T,false);
    UE_LOG(LogTemp,Verbose,TEXT("Shore forecast at %s intervals %d"),*T->Dynamics.Center.ToString(),T->Checked);
    P.ShoreStep=MoveTemp(T);
}

static void AcceptShore(FPlan& P,FPlan& Old)
{
    // SelectSurface может вернуться в PlanSurface на следующем кадре,
    // пока проверяется финишная стойка. Прогноз отдаёт сетку и задачу
    // только одной пробе. При повторном выборе строится новый живой шаг.
    auto Forecast=MoveTemp(Old.ShoreStep);
    if (!Forecast || Forecast->Host!=P.Host || Forecast->Route.Num()<2 || P.Route.IsEmpty() || !Forecast->ClockTask)
        return;
    auto& T=*Forecast;
    const bool Current=T.ClockTask->Current(T);
    const bool SameEntry=SameClockEntry(T.Dynamics,T.Effort,P);
    if (!P.Flow || !P.Narrow || P.MovingDeck || !P.OnFeet() || !IsTelekinesisSuppressed(P.Host.Get()) ||
        !P.Traffic->Moving.IsEmpty() || FacingRequests.Contains(P.Host) || T.Serial!=Old.Serial ||
        T.Serial!=IndexOf(P.Host.Get(),"GaitCommandSerial") || T.Owner!=P.Owner || T.Target!=P.Target ||
        !T.Intent.Equals(P.Intent,0.) || T.Tempo!=P.Tempo || T.Pace!=P.Pace ||
        T.RequestedPace!=P.RequestedPace || T.Remaining!=P.Remaining || !T.End.Equals(P.End,0.) ||
        T.LidScale!=P.LidScale || !T.Shell.Equals(P.Shell,1.e-8) || !Current || !SameEntry)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Shore discarded at %s clock %d entry %d remaining %.12g end %d position %.12g rotation %d input %.12g rotation %d"),
            *P.Dynamics.Center.ToString(),Current,SameEntry,
            T.Remaining-P.Remaining,T.End.Equals(P.End,0.),(T.End.GetLocation()-P.End.GetLocation()).Size(),
            T.End.GetRotation().Equals(P.End.GetRotation(),0.),
            (T.Route[0].Body.GetLocation()-P.Route[0].Body.GetLocation()).Size(),
            T.Route[0].Body.GetRotation().Equals(P.Route[0].Body.GetRotation(),0.));
        return;
    }
    const auto& A=T.Route[0];
    const auto& B=P.Route[0];
    if (B.Count()!=4 || B.Missing || B.Drop || !A.Body.Equals(B.Body,1.e-8) ||
        B.LastLanding!=A.LastLanding || B.LastPartner!=A.LastPartner || !B.SupportNormal.IsZero())
    {
        UE_LOG(LogTemp,Verbose,TEXT("Shore stance changed at %s"),*P.Dynamics.Center.ToString());
        return;
    }
    for (int I=0;I<8;++I)
        if (T.Legs[I]!=P.Legs[I] || T.Drivers[I]!=P.Drivers[I] || !T.Roots[I].Equals(P.Roots[I],1.e-8) ||
            T.Bends[I]!=P.Bends[I] || T.Limits[I]!=P.Limits[I] || T.Widths[I]!=P.Widths[I] ||
            T.Types[I]!=P.Types[I] || A.Points[I]!=B.Points[I] || !A.Last[I].Equals(B.Last[I],1.e-7))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Shore slot %d at %s points %d rotation %.9g"),
                I,*P.Dynamics.Center.ToString(),A.Points[I]!=B.Points[I],A.Last[I].AngularDistance(B.Last[I]));
            return;
        }
    for (int K=0;K<4;++K)
        if (!A.Feet[K].SameSupport(B.Feet[K]) || A.Feet[K].Angles!=B.Feet[K].Angles ||
            !T.Goals[K].SameSupport(P.Goals[K]) || T.Goals[K].Head()!=P.Goals[K].Head() ||
            T.Goals[K].Angles!=P.Goals[K].Angles || !T.Goals[K].Rotation.Equals(P.Goals[K].Rotation,0.))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Shore support %d at %s start %d end %d head %.12g"),
                K,*P.Dynamics.Center.ToString(),A.Feet[K].SameSupport(B.Feet[K]),T.Goals[K].SameSupport(P.Goals[K]),
                (T.Goals[K].Head()-P.Goals[K].Head()).Size());
            return;
        }
    // Checked остаётся нулём: ни один интервал ещё не проверен на столкновения.
    P.Route=MoveTemp(T.Route);
    P.Landings=MoveTemp(T.Landings);
    P.FinalSpeed=T.FinalSpeed;
    P.ClockTask=MoveTemp(T.ClockTask);
    UE_LOG(LogTemp,Verbose,TEXT("Shore matched at %s ready %d"),*P.Dynamics.Center.ToString(),!P.ClockTask->Waiting());
}

// Будущая стойка не управляет телом. Даже готовый шаг проходит Init,
// сравнение с фактическим входом и новую проверку пути перед отрывом.
static void ForecastBrace(FPlan& P)
{
    auto& Search=P.FirstBrace;
    if (!P.Assist || !P.ChangingFeet || P.Spatial || P.EdgePass || P.Directed || P.MovingDeck ||
        P.Route.Num()<2 || P.TimedThrough+1!=P.Route.Num() || !P.Target.IsValid() || !P.Owner.IsValid() ||
        !P.Traffic->Moving.IsEmpty() || P.Target->ActorHasTag("BeholderReserve") ||
        (P.VineForecast && P.VineForecast->Distance)) return;
    const auto& End=P.Route.Last();
    if (End.Count()!=8 || End.Swing>=0 || End.Partner>=0 || End.Up().Z<.9999 ||
        !End.SupportNormal.IsZero() || Motion::Holds(End)<3) return;
    if (!(End.Missing&15) && !End.Upper.ContainsByPredicate([](const FAnchor& A){return A.Tripod;}))
    {
        ForecastShore(P,End);
        return;
    }
    const auto Delta=(P.Intent.GetLocation()-End.Body.GetLocation())*FVector(1.,1.,0.);
    const double Range=Delta.Size()-Scalar(P.Owner.Get(),"AttackRange");
    if (!Search)
    {
        if (P.Cursor || P.BetweenSamples || P.Prescribed || P.Route.Num()>1024 || !P.Effort.Hands.Coupled) return;
        const double Acceptance=Scalar(P.Owner.Get(),"Acceptance");
        if (Range<=Acceptance || Range<1.) return;
        const double Distance=BraceDistance(Range,Scalar(P.Owner.Get(),"TravelLimit"),Acceptance);
        auto Entry=P.Continuation(End);
        Entry->Dynamics=P.Dynamics;
        Entry->Assist=true;
        Entry->Pace=1;
        Entry->Recent=P.Recent;
        P.RememberReleases(P.TimedThrough,Entry->Recent);
        for (int J=1;J<=P.TimedThrough;++J)
            if (!P.Integrate(J,Entry->Dynamics,Entry->Effort)) return;
        if (!Motion::Still(*Entry)) return;
        if (!P.OnFeet()) P.BalanceField(End,Entry->Effort);
        if (!Motion::Balanced(*Entry))
        {
            FSample Rest;
            if (!Motion::CanSettle(End,Entry->Effort) ||
                !RestInterval(P,End,Rest,Entry->Dynamics,Entry->Effort)) return;
            if (!P.OnFeet()) P.BalanceField(Rest,Entry->Effort);
        }
        if (Motion::InMotion(*Entry) || !Entry->Effort.Impacts.IsEmpty()) return;
        Search=MakeShared<FSupportSearch>(*Entry,Delta.GetSafeNormal()*Distance);
        Search->Preview=Search->More=true;
    }
    if (!Search->Preview || !Search->More) return;
    auto Start=Search->Start;
    if (!Search->Command(P) || !Start->SupportsCurrent(&Start->Route[0]))
    {
        Search.Reset();
        return;
    }
    if (AdvanceBrace(*Start,Range,*Search))
        UE_LOG(LogTemp,Verbose,TEXT("Grip forecast at %s ready world %.6f elapsed %.3f"),
            *Start->Dynamics.Center.ToString(),P.Host->GetWorld()->GetTimeSeconds(),P.Simulated);
}

// Прогноз предоставляет геометрию. Состояние и неистраченная часть
// кадра всегда приходят от фактически завершённого окна.
static bool AdoptForecast(FPlan& P,AActor* Body,AActor* Navigator,AActor* Goal,double Time)
{
    auto Next=P.Ahead;
    if (!Next || Next->Survey || Next->Baking.IsValid() ||
        (!Next->Vault && Next->Checked+1!=Next->Route.Num()) ||
        (P.Handoff>=0 && (P.Cursor!=P.Handoff || !Next->ArrivalEnd || Next->Checked<Next->ArrivalEnd)) ||
        !Next->FocusCurrent() || !Goal->GetActorTransform().Equals(P.Intent,.001) ||
        Next->Tempo!=GaitDrive::MovementRate(Body,Navigator) ||
        IndexOf(Navigator,"Pace")!=Next->RequestedPace || Next->Intercept(0.,2.)) return false;
    Next->Running=true;
    Next->LastTime=Time;
    Next->Credit=P.Credit;
    Next->Serial=P.Serial;
    Next->Dynamics=P.Dynamics;
    Next->Effort=P.Effort;
    Next->TimedThrough=0;
    if (!Next->Live(Body) || !Next->PrepareEntry() ||
        ((P.CatPath || P.ReachJoin>=0 || !Next->ReachBeats.IsEmpty() || (P.JoinedStride && P.StrideSpeed)) &&
         !Next->PrepareDynamics(Next->Checked,true))) return false;
    Next->Reactions=P.Reactions;
    Next->Simulated=P.Simulated;
    Next->Impulse=P.Impulse;
    Next->AngularImpulse=P.AngularImpulse;
    Next->CatWork=P.CatWork;
    Plans.Add(Body,Next);
    SetIndex(Navigator,"ActivePace",Next->Pace);
    return true;
}

static bool AtSurfaceGoal(const FPlan& P,const FMotionOrder& Order)
{
    const auto& S=P.Route[P.Cursor];
    const auto& G=Order.Target;
    const auto& D=P.Dynamics;
    return S.Swing<0 && S.Partner<0 && !S.Falling && Motion::Holds(S)>=3 &&
        (Order.Normal.IsZero() || (S.Up()|Order.Normal)>.999) &&
        D.Center.Equals(G.Center,.1) && D.Orientation.Equals(G.Orientation.Quaternion(),.0001) &&
        D.Velocity.Equals(G.Velocity,.001) && D.Omega.Equals(G.AngularVelocity,.0001) &&
        (!G.Velocity.IsZero() || !G.AngularVelocity.IsZero() || !Motion::InMotion(P)) &&
        Flag(P.Host.Get(),"StanceValid") && P.Host->GetActorTransform().Equals(S.Body,1.e-6);
}

EProgress AdvanceSurfaceMotion(AActor* Body,AActor* Nav,AActor* Marker)
{
    auto P=Plans.FindRef(Body);
    auto Order=Conditions.FindRef(Body).Order;
    if (!P || !Order || !Flag(Nav,"Active") || ObjectField<AActor>(Nav,"CommandHost")!=Body ||
        ObjectField<AActor>(Nav,"CommandGoal")!=Marker || IndexOf(Body,"GaitCommandSerial")!=P->Serial)
        return EProgress::Failed;
    auto End=[Nav](EProgress Result)
    {
        SetFlag(Nav,"Active",false);
        SetIndex(Nav,"ActivePace",0);
        SetIndex(Nav,"Result",Result==EProgress::Arrived ? 2 : -4);
        return Result;
    };
    if (Order->Navigator==Nav && !Order->Recovering && (Order->Target.CruiseSpeed>0. || Order->Method=="Stride"))
    {
        if (!P->Running && IsTelekinesisSuppressed(Body) && Motion::Still(*P) && Motion::Balanced(*P) &&
            !Motion::Leap::Cat::Ready(*P,Order->Target)) return EProgress::Moving;
        if (P->Directed && P->CatPath && Order->Method=="Stride")
        {
            if (!P->Running || P->Owner!=Nav || P->Target!=Marker ||
                !Marker->GetActorTransform().Equals(P->Intent,.001)) return End(EProgress::Failed);
            const double Now=Body->GetWorld()->GetTimeSeconds();
            // На ходу прежний прогноз не имеет права продолжать опираться
            // на исчезнувший настил. Передать перехвату измеренные скорости,
            // силы и остаток кадра, пока владелец и цель ещё действительны.
            bool Lost=!P->Live(Body) && P->Live(Body,false);
#if WITH_DEV_AUTOMATION_TESTS
            Lost=Lost && !Motion::BypassForecast.GetValueOnGameThread();
#endif
            if (Lost && P->CatchBank(FVector::ZeroVector))
            {
                Order->NextGround.Reset();
                Order->Method="Walk";
            }
            else
            {
                ForecastGround(*P);
                Motion::RunFrame(Body,P,Order,Now-P->LastTime);
                if (Plans.FindRef(Body)!=P || !Order->Reached) return EProgress::Moving;
                if (!AtSurfaceGoal(*P,*Order)) return End(EProgress::Failed);
                Order->Scheduled=P->Simulated-Order->Started;
                if (Order->Target.Velocity.IsZero() || !AdoptForecast(*P,Body,Nav,Marker,Now))
                {
                    // Изменилась принимающая опора или режим. Повторный
                    // поиск из фактического состояния начнётся в этом же тике.
                    P->Stop(Body,2);
                    P->Directed=false;
                    P->CatPath.Reset();
                }
                SetIndex(Nav,"CompletedSegments",IndexOf(Nav,"CompletedSegments")+1);
                return End(EProgress::Arrived);
            }
        }
    }
    if (P->Directed && Motion::HandBack(Body,Nav,Marker,*P))
    {
        Order=Conditions.FindChecked(Body).Order;
        if (!Order) return End(EProgress::Retry);
    }
    if (P->Directed)
    {
        // TickMotions доводит торможение до конца. Его Reached относится
        // только к восстановлению, даже если оно закончилось над самой целью.
        if (!Order->Recovering || !P->Running || Order->Navigator!=Nav || P->Target!=Marker)
            return End(EProgress::Failed);
        if (!Order->Reached) return EProgress::Moving;
        if (!P->Dynamics.Velocity.IsNearlyZero() || !P->Dynamics.Omega.IsNearlyZero() ||
            !P->Live(Body) || !P->Stance(Body)) return End(EProgress::Failed);
        P->Stop(Body,2);
        P->Directed=false;
        return End(EProgress::Retry);
    }
    if (Order->Navigator!=Nav) return End(EProgress::Failed);
    const int Result=Math::AdvanceSurfaceGait(Nav,Body,Marker);
    P=Plans.FindRef(Body);
    if (!P) return End(EProgress::Failed);
    if (P->Directed) return EProgress::Moving;
    if (Result==2) SetIndex(Nav,"CompletedSegments",IndexOf(Nav,"CompletedSegments")+1);
    const double Elapsed=P->Simulated-Order->Started;
    if (Result>0 && (Result==2 || !P->Running) && AtSurfaceGoal(*P,*Order))
    {
        Order->Reached=true;
        Order->Scheduled=Elapsed;
        return End(EProgress::Arrived);
    }
    // Подхваченный на ходу прогноз минует Select. Учесть его длительность
    // и замедление под нагрузкой, не начиная отсчёт желания заново.
    if (Result>0 && (Result==2 || Elapsed>Order->Scheduled))
        Order->Scheduled=FMath::Max(Order->Scheduled,Elapsed+Motion::Duration(*P));
    if (Result<0 || Result==3)
    {
        if (P->Running || !P->Dynamics.Velocity.IsNearlyZero() || !P->Dynamics.Omega.IsNearlyZero())
            return Motion::Recover(Body,*P) ? EProgress::Moving : End(EProgress::Failed);
        if (Order->Unreachable) return End(EProgress::Failed);
        return End(P->Stance(Body) ? EProgress::Retry : EProgress::Failed);
    }
    return EProgress::Moving;
}
