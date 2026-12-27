// Исполнитель желаний с опорой. Тот же планировщик и интегратор, что в
// AdvanceSurfaceGait, но срок, выбор и завершение принадлежат FMotionOrder.
// Навигатор хранит контекст поиска, его Blueprint-таймер здесь не запускается.
bool RequestSurfaceMotion(AActor* Body,AActor* Nav,AActor* Marker,const FBeholderMotionGoal& Goal,
    int Index,const FBeholderMotionGoal* Preview)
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

    auto Order=MakeShared<FMotionOrder>();
    Order->Navigator=Nav;
    Order->Started=Source->Simulated;
    Order->Scheduled=Goal.Seconds;
    Order->Target=Goal;
    Order->Selected=Index;
    Order->Method="Walk";
    auto& Item=Order->Goals.AddDefaulted_GetRef();
    Item.Value=Goal;
    Item.Index=Index;
    if (Preview) Order->Preview=*Preview;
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
        Source->Target=Marker;
        Source->Intent=Marker->GetActorTransform();
        Source->Previewed=false;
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

static bool AtSurfaceGoal(const FPlan& P,const FMotionOrder& Order)
{
    const auto& S=P.Route[P.Cursor];
    const auto& G=Order.Target;
    const auto& D=P.Dynamics;
    return S.Swing<0 && S.Partner<0 && !S.Falling && Motion::Holds(S)>=3 &&
        (Order.Normal.IsZero() || (S.Up()|Order.Normal)>.999) &&
        D.Center.Equals(G.Center,.1) && D.Orientation.Equals(G.Orientation.Quaternion(),.0001) &&
        D.Velocity.Equals(G.Velocity,.001) && D.Omega.Equals(G.AngularVelocity,.0001) &&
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
    if (P->Directed)
    {
        // TickMotions доводит торможение до конца. Его Reached относится
        // только к восстановлению, даже если оно закончилось над самой целью.
        if (!Order->Recovering || !P->Running) return End(EProgress::Failed);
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
        return End(P->Stance(Body) ? EProgress::Retry : EProgress::Failed);
    }
    return EProgress::Moving;
}
