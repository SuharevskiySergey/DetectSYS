// Команды дерева желаний. Планы используют те же позы, проверки сцены,
// гнёзда, распределитель нагрузки и публикацию, что и навигатор.
struct FMotionOrder
{
    struct FGoal
    {
        FBeholderMotionGoal Value;
        TWeakObjectPtr<AActor> Reference;
        int Index=INDEX_NONE;
        bool Relative=false;
        bool World(FBeholderMotionGoal& Out) const
        {
            Out=Value;
            if (!Relative) return true;
            if (!Reference.IsValid()) return false;
            const auto T=Reference->GetActorTransform();
            Out.Center=T.TransformPositionNoScale(Value.Center);
            Out.Orientation=(T.GetRotation()*Value.Orientation.Quaternion()).Rotator();
            return true;
        }
    };
    TArray<FGoal> Goals;
    FBeholderMotionGoal Target;
    // Для желания с обязательной опорой исполнитель может строить
    // несколько окон рельефа. Окно не меняет номер и срок желания.
    TWeakObjectPtr<AActor> Navigator;
    // Одно неисполненное желание на всю серию окон восстановления.
    // У обычного Blueprint-навигатора вместо него пара Navigator/Target.
    TSharedPtr<FMotionOrder> Interrupted;
    TSharedPtr<FSupportSearch> FinishSquare;
    TWeakObjectPtr<AActor> RequiredSupport,PreviewSupport;
    FVector RequiredFrom=FVector::ZeroVector;
    // Только для выбора диагонали будущего шага. Не выдаёт следующую команду.
    FVector PreviewExit=FVector::ZeroVector;
    TSharedPtr<Motion::Leap::Cat::FPreview> GroundPreview,NextGround;
    bool Regrouped=false;
    TOptional<FBeholderMotionGoal> Preview;
    FVector Normal=FVector::ZeroVector;
    int Selected=INDEX_NONE;
    int WithdrawSlot=INDEX_NONE;
    double Started=0.,Scheduled=0.;
    FName Method;
    bool Reached=false,Continue=false,Reconsider=false,Recovering=false,Unreachable=false;
};

static const FBeholderMotionGoal* SurfaceTarget(const FPlan& P,bool Preview)
{
    const auto* State=Conditions.Find(P.Host);
    const auto* Order=State ? State->Order.Get() : nullptr;
    if (!Order || !Order->Navigator.IsValid() || Order->Navigator!=P.Owner) return nullptr;
    return Preview ? Order->Preview.GetPtrOrNull() : &Order->Target;
}

static int PlanSurface(AActor* Navigator,AActor* Body,AActor* Goal,const TSharedPtr<FPlan>& Old,
    UBeholderCombatDummy* Dummy,TSharedPtr<FPlan>& Plan,FVector TerminalNormal);
static void ForecastEdge(FPlan& P,const FPlan::FArrival* Early=nullptr,int Serial=INDEX_NONE,
    AActor* Navigator=nullptr,const FTransform* Destination=nullptr);

namespace Motion
{
using namespace GaitDynamics;
using FGoal=FBeholderMotionGoal;

static int Holds(const FSample& Pose)
{
    int Count=0;
    for (int K=0;K<Pose.Count();++K) Count+=Pose.Loaded(K);
    return Count;
}

static bool UpperSeats(FPlan& P);

static bool Still(const FPlan& P)
{
    return P.Dynamics.Velocity.IsNearlyZero(1.e-7) && P.Dynamics.Omega.IsNearlyZero(1.e-9) &&
        !Algo::AnyOf(P.Effort.Hands.Velocity,[](const FVector& V){return !V.IsNearlyZero(1.e-7);});
}

static bool Balanced(const FPlan& P)
{
    return P.Effort.Total.Force.Equals(FVector::UpVector*Weight,1.e-5) &&
        P.Effort.Total.Torque.IsNearlyZero(1.e-6);
}

static TSharedPtr<FPlan> From(const FPlan& Source)
{
    auto Plan=Source.Continuation(Source.Route[Source.Cursor]);
    auto& S=Plan->Route[0];
    Plan->Directed=true;
    Plan->Dynamics=Source.Dynamics;
    // У проходной точки навигатор уже мог завершить окно и снять Running.
    // Остаток текущего кадра принадлежит телу, а не завершённой команде.
    if (Source.Running || (Source.Effort.Hands.Coupled && !Source.Deploying))
    {
        Plan->Credit=Source.Credit;
        Plan->LastTime=Source.LastTime;
    }
    Plan->Assist=!S.Upper.IsEmpty();
    Plan->Owner=Source.Host;
    const auto& Current=Conditions.FindChecked(Source.Host).Order;
    Plan->AvoidSlot=Source.Obstructed>=0 ? Source.Obstructed :
        Current && Current->Recovering ? Current->WithdrawSlot : INDEX_NONE;
    Plan->Serial=Source.Serial;
    Plan->Reactions=Source.Reactions;
    S.RollIndex=INDEX_NONE;
    S.TailHands.Reset();
    S.InterceptMask=0;
    S.ExitVelocity=Source.Dynamics.Velocity;
    S.PushFeet=0;
    S.RimPivot=S.Arrest=S.Ballistic=false;
    S.VerticalThrust=0;
    S.OpenBeforeLoad=S.MidSwing=false;
    S.Unload=S.SettlingFoot=S.RelayLeft=INDEX_NONE;
    S.Acceleration=S.Moment=FVector::ZeroVector;
    // В паузе свободный глаз мог навестись независимо от навигатора.
    // Переходим от измеренной формы, а не от копии до начала наведения.
    if (!Plan->Assist)
        for (int I=1;I<8;I+=2)
        {
            const auto* Actual=Chain(Plan->Legs[I].Get());
            if (Actual && !Actual->IsEmpty() && !Actual->Last().IsZero())
            {
                if (!UpperSeats(*Plan)) return nullptr;
                break;
            }
        }
    for (int K=0;K<S.Count();++K)
    {
        const int I=FSample::Slot(K);
        if (S.Loaded(K) && (!Plan->Current(S.Foot(K)) ||
            Conditions.FindChecked(Plan->Host).Health[I]<=0.)) S.Missing|=1<<K;
        if (!S.Loaded(K) && !Plan->Effort.Feet[K].IsZero())
            Plan->Effort.LoseGrip(K,((Plan->Roots[I]*S.Body).GetLocation()-Plan->Center(S))*.01,
                (Plan->HandAt(S,K)-Plan->Center(S))*.01);
    }
    return Plan;
}

static bool Validate(FPlan& P)
{
    if (P.Route.Num()<2) return false;
    if (!P.TimedThrough) P.AllowTransfers();
    FSweepBatch Batch;
    for (int J=P.Cursor+1;J<P.Route.Num();++J)
    {
        if (!P.Clear(P.Route[J-1],P.Route[J],Batch,true))
        {
            UE_LOG(LogTemp,Display,TEXT("Motion sweep %d/%d slot %d: %s"),J,P.Route.Num(),Batch.Slot,
                Batch.Obstruction ? Batch.Obstruction : TEXT("геометрия"));
            return false;
        }
    }
    P.Checked=P.Route.Num()-1;
    P.End=P.Route.Last().Body;
    return P.PrepareDynamics(P.Checked);
}

static double Duration(const FPlan& P)
{
    double T=0.;
    for (int J=P.Cursor+1;J<P.Route.Num();++J) T+=P.Route[J].Seconds;
    return T;
}

// Управляющая кривая с независимыми граничными скоростями. Поворот
// в мировой системе: на обоих концах производная задана самим желанием.
struct FArc
{
    FState A,B;
    double T;
    FQuat Attitude(double U) const
    {
        const double V=1.-U;
        const FQuat Q=FQuat::Slerp(A.Orientation,B.Orientation,U*U*(1.+2.*V));
        return (FQuat::MakeFromRotationVector((A.Omega*V-B.Omega*U)*(U*V*T))*Q).GetNormalized();
    }
    FState At(double U) const
    {
        if (U<=0.) return A;
        if (U>=1.) return B;
        FState S;
        const double V=1.-U;
        S.Center=FMath::Lerp(A.Center,B.Center,U*U*(1.+2.*V))+
            (A.Velocity*V-B.Velocity*U)*(T*U*V);
        S.Velocity=(B.Center-A.Center)*(6.*U*V/T)+A.Velocity*(V*(1.-3.*U))+B.Velocity*(U*(3.*U-2.));
        S.Orientation=Attitude(U);
        constexpr double H=.00001;
        S.Omega=Turn(Attitude(U+H),Attitude(U-H))/(2.*H*T);
        return S;
    }
};

static FSample& Append(FPlan& P,const FSample& Base,const FState& State,double Dt)
{
    auto& S=P.Route.Add_GetRef(Base);
    P.Orient(S,State.Orientation,State.Center);
    S.Seconds=Dt;
    S.Swing=S.Partner=-1;
    S.OpenBeforeLoad=S.MidSwing=S.Falling=S.Ballistic=false;
    S.VerticalThrust=0;
    P.RatesOfBody.Add({State.Velocity,State.Omega});
    return S;
}

static void Begin(FPlan& P)
{
    P.Prescribed=true;
    P.Levitating=false;
    P.TimedThrough=P.Checked=0;
    P.Route.SetNum(1,EAllowShrinking::No);
    P.RatesOfBody.Reset();
    P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
}

// После отключения поля растяжение первого интервала при ненулевой
// входной скорости иногда требует сначала проехать мимо его конца, а
// затем вернуться. Такую петлю нельзя считать замедленным шагом.
static bool ResumeWithoutField(FPlan& P)
{
    const auto& A=P.Route[P.Cursor];
    if (!P.Flow || P.Directed || P.Prescribed || P.Spatial || P.Assist || P.Vault || P.MovingDeck ||
        P.Opening || P.Pivoting || P.Checked+1!=P.Route.Num() || P.Cursor>=P.TravelEnd() ||
        A.Swing<0 || A.Arrest || A.Falling || Holds(A)!=3 || Still(P))
        return P.PrepareDynamics(P.Checked);

    const auto& Start=P.Dynamics;
    const auto& Next=P.Route[P.Cursor+1];
    // В том числе после дробления: сначала проверить остаток с прежними
    // скоростями и длительностями, не растягивая уже начатый интервал.
    if (P.TimedForceRate==LegForceRate.GetValueOnGameThread() && P.RatesOfBody.Num()==P.Route.Num())
    {
        FState State=Start;
        FForces Loads=P.Effort;
        int J=P.Cursor+1;
        while (J<=P.Checked && P.Integrate(J,State,Loads)) ++J;
        if (J>P.Checked)
        {
            P.TimedThrough=P.Checked;
            return true;
        }
    }
    // При наклоне на месте поступательной скорости может ещё не быть.
    // Не растягивать остаток наклона без поля: сначала вернуть четвёртую
    // опору прямым расчётом из фактических скоростей шара и кистей.
    const bool TurningInPlace=Start.Velocity.IsNearlyZero() && !Start.Omega.IsNearlyZero();
    if (TurningInPlace && P.CatchBank(FVector::ZeroVector)) return true;
    if (P.PrepareDynamics(P.Checked,true))
    {
        const auto Mid=Midpoint(Start,P.Center(Next),Next.Body.GetRotation(),P.RatesOfBody[P.Cursor+1],Next.Seconds);
        const auto& Exit=P.RatesOfBody[P.Cursor+1];
        if ((Mid.Linear|Start.Velocity)>=0. && (Exit.Linear|Start.Velocity)>=0. &&
            (!TurningInPlace || ((Mid.Angular|Start.Omega)>=0. && (Exit.Angular|Start.Omega)>=0.))) return true;
    }

    // На трёх опорах поле могло нести значительную долю веса. Если
    // продолжать до далёкой посадки уже нельзя, тормозим тремя лапами
    // и ищем раннее касание под свободной кистью, сохраняя её скорость.
    if (!TurningInPlace && P.CatchBank(FVector::ZeroVector)) return true;
    if (Start.Velocity.IsNearlyZero()) return false;

    // Оставить кистям проверенные траектории и те же места посадки.
    // При необходимости раньше вернуть четвёртую опору, чтобы она
    // участвовала в торможении только ПОСЛЕ фактического касания.
    const auto& Last=P.Route.Last();
    const FVector Delta=P.Center(Last)-Start.Center;
    const double Speed=Start.Velocity.Size();
    if (Holds(Last)!=4 || (Delta|Start.Velocity)<.95*Delta.Size()*Speed ||
        Delta.IsNearlyZero() || Delta.Size()>Speed) return false;
    const int Travel=P.TravelEnd()-P.Cursor;
    auto Trial=P.Continuation(A);
    auto Brake=[&](const FState& End,double Scale)
    {
        // При T=2s/v замедление вдоль прямой постоянно. При меньшем
        // времени пик торможения смещается к концу, на четыре лапы.
        const double T=Scale*(End.Center-Start.Center).Size()/Speed;
        const FArc Arc{Start,End,T};
        for (double Contact:{.7,.5,.35,.25})
        {
            Begin(*Trial);
            const int Finish=FMath::Max(P.Checked-P.TravelEnd(),FMath::CeilToInt(120.*T*(1.-Contact)));
            for (int J=1;J<=Travel+Finish;++J)
            {
                const bool Moving=J<=Travel;
                const auto& Base=Moving ? P.Route[P.Cursor+J] : Last;
                const double U=Moving ? Contact*J/Travel : Contact+(1.-Contact)*(J-Travel)/Finish;
                const auto State=Arc.At(U);
                auto& S=Trial->Route.Add_GetRef(Base);
                Trial->Orient(S,State.Orientation,State.Center);
                S.Seconds=T*(Moving ? Contact/Travel : (1.-Contact)/Finish);
                S.ExitVelocity=State.Velocity;
                S.Acceleration=(State.Velocity-Trial->RatesOfBody.Last().Linear)/S.Seconds;
                Trial->RatesOfBody.Add({State.Velocity,State.Omega});
                if (!Arrest::Fit(*Trial,Base,S))
                {
                    Trial->Route.Pop(EAllowShrinking::No);
                    break;
                }
            }
            const int Count=Travel+Finish;
            if (Trial->Route.Num()!=Count+1 || !Trial->PrepareDynamics(Count,true) ||
                Trial->Intercept(0.,T)) continue;
            FSweepBatch Batch;
            int J=1;
            while (J<=Count && Trial->Clear(Trial->Route[J-1],Trial->Route[J],Batch,true)) ++J;
            if (J<=Count) continue;
            P.Route.SetNum(P.Cursor+1,EAllowShrinking::No);
            P.RatesOfBody.SetNum(P.Cursor+1,EAllowShrinking::No);
            for (int I=1;I<=Count;++I)
            {
                P.Route.Add(MoveTemp(Trial->Route[I]));
                P.RatesOfBody.Add(Trial->RatesOfBody[I]);
            }
            P.Prescribed=true;
            P.End=P.Route.Last().Body;
            P.Handoff=INDEX_NONE;
            P.TimedThrough=P.Checked=P.Cursor+Count;
            return true;
        }
        return false;
    };
    FState End{P.Center(Last),FVector::ZeroVector,FVector::ZeroVector,Last.Body.GetRotation()};
    for (double Scale:{2.,1.8,1.65,1.5}) if (Brake(End,Scale)) return true;

    // На сквозном ходу тормозной путь может оказаться длиннее остатка
    // цикла. На прямой разрешаем корпусу пройти дальше над теми же четырьмя
    // зацепами. Сами кисти и цель не сдвигаются. Проверяем весь выбег.
    if (P.Handoff<0 || P.FinalSpeed || P.StrideTimes.IsEmpty() || !P.Waypoints.IsEmpty() ||
        !P.Traffic->Moving.IsEmpty() || FMath::Abs(Delta.Z)>1.) return false;
    const auto Axis=Delta.GetSafeNormal2D();
    const auto ToGoal=P.Intent.GetLocation()-P.Center(Last);
    const double Room=FMath::Min(20.,(ToGoal|Axis)-Scalar(P.Owner.Get(),"AttackRange"));
    if (Room<=0. || (Axis|ToGoal.GetSafeNormal2D())<.999) return false;
    double Extra=0.;
    for (double Decel:{360.,260.,180.})
    {
        const double Distance=FMath::Min(Room,Speed*Speed/(2.*Decel)-Delta.Size2D());
        if (Distance<=Extra) continue;
        Extra=Distance;
        End.Center=P.Center(Last)+Axis*Extra;
        if (Brake(End,2.)) return true;
    }
    return false;
}

using GaitClaws::FreeAngles;

// Пока кисть держит опору, её мировая система неподвижна. После
// разгрузки сначала выводим когти по нормали, затем складываем секции.
static bool Withdraw(const FPlan& P,const FSample& A,FSample& B,int K,double U,bool LiftOffFloor=false)
{
    const int I=FSample::Slot(K);
    const auto Frame=P.Roots[I]*B.Body;
    const auto& Old=A.Foot(K);
    auto& Foot=B.Foot(K);
    const auto& Seed=A.Points[I];
    auto& Points=B.Points[I];
    const auto& Seat=Conditions.FindChecked(P.Host).Seats[I];
    const auto Axis=FVector::ForwardVector;
    const auto Rest=Seat ? Seat.GetValue() :
        (FQuat::FindBetweenNormals(A.Last[I].GetAxisZ(),Axis)*A.Last[I]).GetNormalized();
    B.Missing|=1<<K;
    Foot=FAnchor();
    if (Seed.Last().IsZero() || U>=1.)
    {
        B.Last[I]=Seed.Last().IsZero() ? A.Last[I] : Rest;
        Points.Init(FVector::ZeroVector,Seed.Num());
        Foot.Point=Frame.GetLocation();
        Foot.Rotation=Frame.GetRotation()*B.Last[I];
        return true;
    }
    const double Lift=Smooth(U/.28);
    const double Fold=Smooth((U-.22)/.62);
    const double Shrink=1.-Smooth((U-.55)/.45);
    // При отмене посадки свободная кисть уже летит вместе с гнездом.
    // Отвод по нормали есть только у фактической опоры: у короткой
    // выдвигающейся лапы он развернул бы секции обратно через корень.
    const bool Free=(A.Falling || (A.Missing&(1<<K))) && !Old.Tripod && Old.Grip<=0.;
    const auto Normal=LiftOffFloor ? FVector::UpVector : Old.Normal;
    const FVector Delta=Free && !LiftOffFloor ? FVector::ZeroVector :
        Frame.InverseTransformPosition(Old.Head()+Normal*((LiftOffFloor ? 24. : 16.)*Lift))-Seed.Last();
    // Когда шар лежит на полу, обычный прямой вылет перед втягиванием
    // направил бы уже закрытый коготь под пол. Оставить только короткую
    // прямую часть и закончить разворот над уровнем посадочного гнезда.
    const double Span=FMath::Min(LiftOffFloor ? 24. : 95.,Seed.Last().Size());
    const auto Start=Free ? A.Last[I] : (Frame.GetRotation().Inverse()*Old.Rotation).GetNormalized();
    B.Last[I]=FQuat::Slerp(Start,Rest,Fold);
    // Прерванная у гнезда лапа может смотреть поперёк направления
    // посадки. Сначала распрямляем вдоль её собственной касательной,
    // поворачивая сразу всю цепь. Иначе последняя секция выворачивается.
    const bool TurnTogether=Free && !LiftOffFloor && Seed.Last().Size()*Frame.GetScale3D().X<32.;
    const auto TurnToSeat=B.Last[I]*Start.Inverse();
    for (int J=1;J<Points.Num();++J)
    {
        const double W=double(J)/(Points.Num()-1);
        Points[J]=TurnTogether ?
            TurnToSeat.RotateVector(FMath::Lerp(Seed[J],Start.GetAxisZ()*(Span*W),Fold))*Shrink :
            FMath::Lerp(Seed[J]+Delta*(W*W*(3.-2.*W)),Rest.GetAxisZ()*(Span*W),Fold)*Shrink;
    }
    const double Link=FMath::Lerp((Seed.Last()-Seed.Last(1)).Size(),Span/(Points.Num()-1),Fold)*Shrink;
    if (LiftOffFloor)
    {
        // Перед сжатием распустить старый изгиб. У короткой цепи глаз
        // и оставшиеся звенья движутся по одной оси до самой посадки.
        const double Straight=Smooth((U-.22)/.30);
        const auto Tip=Points.Last();
        const auto Along=Tip.GetSafeNormal(1.e-20);
        if (Along.IsZero()) return false;
        const auto Align=FQuat::FindBetweenNormals(B.Last[I].GetAxisZ(),Along);
        B.Last[I]=(FQuat::Slerp(FQuat::Identity,Align,Straight)*B.Last[I]).GetNormalized();
        for (int J=1;J<Points.Num()-1;++J)
            Points[J]=FMath::Lerp(Points[J],Tip*(double(J)/(Points.Num()-1)),Straight);
        Points.Last(1)=Tip-B.Last[I].GetAxisZ()*FMath::Lerp(Link,Tip.Size()/(Points.Num()-1),Straight);
    }
    else Points.Last(1)=Points.Last()-B.Last[I].GetAxisZ()*Link;
    for (int J=1;J<Points.Num();++J)
        if ((Points[J]-Points[J-1]).Size()>P.Limits[I]) return false;
    Foot.Point=Frame.TransformPosition(Points.Last());
    Foot.Rotation=Frame.GetRotation()*B.Last[I];
    Foot.Normal=Old.Normal;
    if (U<.22 && Old.Grip>0.) { Foot.Grip=Old.Grip; Foot.Offset=-Old.Normal*.8; }
    Foot.Angles=FreeAngles(Old.Angles*(1.-Smooth((U-.22)/.48)));
    return true;
}

// При нулевой скорости после посадки приводы ещё могут тормозить.
// Вычислить время до статического распределения, не подменяя им
// фактические силы. Интервал проходит ту же интеграцию, что и движение.
static double SettleTime(const FPlan& P,const FSample& Base,const FForces& Loads,FSample& Rest)
{
    Rest=Base;
    Rest.OpenBeforeLoad=Rest.MidSwing=false;
    Rest.Unload=Rest.SettlingFoot=Rest.RelayLeft=INDEX_NONE;
    Rest.Transfer=0.;
    Rest.PushFeet=0;
    Rest.TailHands.Reset();
    FForces Neutral;
    const double Rate=LegForceRate.GetValueOnGameThread();
    if (!(Rate>0.) || !P.Coupled(Base,Rest,{FVector::UpVector*Weight},{},Neutral,0,&Loads)) return -1.;
    double Change=0.;
    for (int K=0;K<8;++K)
        Change=FMath::Max3(Change,(Neutral.Drive(K)-Loads.Drive(K)).Size(),
            (Neutral.Feet[K]-Loads.Feet[K]).Size());
    return Change>Rate/120. ? 2.05*Change/Rate : 0.;
}

// Неиспользуемая пара в гнёздах не мешает перераспределению сил
// на смешанной стойке. Свободная летящая кисть, напротив, требует дуги.
static bool CanSettle(const FSample& S,const FForces& Loads)
{
    if (Holds(S)<3 || S.Swing>=0 || S.Partner>=0 || S.Falling) return false;
    for (int K=0;K<8;++K)
    {
        if (!Loads.Hands.Velocity[K].IsNearlyZero(1.e-6)) return false;
        if ((K>=S.Count() || !S.Loaded(K)) && !S.FreeSeat(FSample::Slot(K))) return false;
    }
    return true;
}

static bool Track(FPlan& P,const FGoal& Goal,bool Air)
{
    FSample Initial=P.Route[0];
    const FState End{Goal.Center,Goal.Velocity,Goal.AngularVelocity,Goal.Orientation.Quaternion()};
    const double Limit=100.*MaxLevitationSpeed.GetValueOnGameThread();
    if (Air && (!(Limit>0.) || Goal.Velocity.Size()>Limit)) return false;
    // На одном-двух захватах поворот нельзя считать статической стойкой.
    // Поле должно воспроизвести остаток и силы, и момента на каждом
    // полушаге, включая остановку. Без поля остаётся рассчитанная дуга.
    const int Held=Holds(Initial);
    const bool Hanging=!Air && Held<3;
    if (Hanging)
    {
        if (!Held || P.OnFeet() || Initial.Falling || Initial.Guided ||
            !End.Velocity.IsZero() || !End.Omega.IsZero()) return false;
        for (int K=0;K<Initial.Count();++K)
            if (Initial.Loaded(K) && !Vines::Grip(Initial.Foot(K))) return false;
    }
    double T=FMath::Max(.05,Goal.Seconds);
    const double Range=(End.Center-P.Dynamics.Center).Size();
    if (Hanging && (!(Limit>0.) || Range>65.)) return false;
    if (Air || Hanging) T=FMath::Max(T,Range/Limit);
    else if (Range>65.) return false;
    bool Folding=false;
    double UnloadSeconds=0.;
    for (int K=0;K<Initial.Count();++K)
    {
        Folding|=(Air || !Initial.Loaded(K)) && !Initial.Points[FSample::Slot(K)].Last().IsZero();
        if (Air && Initial.Loaded(K))
            UnloadSeconds=FMath::Max(UnloadSeconds,P.Effort.Feet[K].Size()/LegForceRate.GetValueOnGameThread());
    }
    if (UnloadSeconds>120. || (UnloadSeconds>0. &&
        (!P.Dynamics.Velocity.IsNearlyZero() || !P.Dynamics.Omega.IsNearlyZero()))) return false;
    double Settle=0.;
    if (!Air && P.OnFeet() && CanSettle(Initial,P.Effort) &&
        P.Dynamics.Velocity.IsNearlyZero(1.e-7) && P.Dynamics.Omega.IsNearlyZero(1.e-9))
    {
        Settle=SettleTime(P,P.Route[0],P.Effort,Initial);
        if (Settle>0.) T=FMath::Max(.05,T-Settle);
    }
    if (Folding) T=FMath::Max(T,.40);
    const double Hz=FMath::Clamp(1./FMath::Max(.001,double(P.Host->GetWorld()->GetDeltaSeconds())),30.,240.);
    for (int Trial=0;Trial<24 && T<=120.;++Trial,T*=1.28)
    {
        const FArc Arc{P.Dynamics,End,T};
        const int Count=FMath::Clamp(FMath::CeilToInt(FMath::Max(60.,Hz)*T),Folding ? 64 : 8,7200);
        // При подборе времени полёта замедляются и массивные кисти.
        const int FoldSteps=FMath::Max(64,Count*3/4);
        const double Dt=T/Count;
        Begin(P);
        P.Levitating=Air || Hanging;
        if (Settle>0.) Append(P,Initial,P.Dynamics,Settle);
        // При взлёте из стойки поле принимает вес до втягивания лап.
        const int Wait=FMath::CeilToInt(UnloadSeconds*Hz);
        for (int J=0;J<Wait;++J) Append(P,Initial,P.Dynamics,UnloadSeconds*1.001/Wait);
        bool Safe=true;
        for (int J=1;J<=Count && Safe;++J)
        {
            const double U=double(J)/Count;
            auto State=Arc.At(U);
            if ((P.Levitating && State.Velocity.Size()>FMath::Max(Limit,P.Dynamics.Velocity.Size())+.0001) ||
                State.Omega.Size()>MaxAngularSpeed.GetValueOnGameThread()) { Safe=false; break; }
            auto& S=Append(P,Initial,State,Dt);
            if (Air)
            {
                const double Fold=FMath::Min(1.,double(J)/FoldSteps);
                for (int K=0;K<S.Count();++K)
                    if (!Withdraw(P,Initial,S,K,Fold)) { Safe=false; break; }
                S.OpenBeforeLoad=J==FoldSteps*7/8;
            }
            else
            {
                S.Missing=Initial.Missing;
                for (int K=0;K<Initial.Count();++K) if (!Initial.Loaded(K)) S.Missing|=1<<K;
                Safe=Arrest::Fit(P,Initial,S,Hanging);
                for (int K=0;K<Initial.Count() && Safe;++K)
                    if (!Initial.Loaded(K)) Safe=Withdraw(P,Initial,S,K,FMath::Min(1.,double(J)/FoldSteps));
                S.OpenBeforeLoad=Folding && J==FoldSteps*7/8;
            }
        }
        // Нулевая скорость в конце дуги ещё не означает равновесия.
        // В полёте снять инерцию втянутых кистей, а на опорах без поля
        // проверить переход от торможения к статическим реакциям. Если
        // привод не успевает, увеличить время всей дуги и проверить снова.
        if (Safe && (P.Levitating || P.OnFeet()) && End.Velocity.IsZero() && End.Omega.IsZero())
        {
            const auto Rest=P.Route.Last();
            Append(P,Rest,End,Dt);
        }
        if (!Safe || !P.PrepareDynamics(P.Route.Num()-1)) continue;
        return Validate(P);
    }
    return false;
}

static bool Walk(FPlan& P,const FGoal& Goal,bool& More)
{
    if (P.Assist && Holds(P.Route[0])==4)
    {
        auto& Base=P.Route[0];
        for (int K=4;K<Base.Count();++K)
            if (Base.Loaded(K) || !Base.Points[FSample::Slot(K)].Last().IsZero() ||
                !Base.Foot(K).Angles.IsZero()) return false;
        P.Assist=false;
        Base.Upper.Reset();
        Base.Missing&=15;
    }
    const FSample A=P.Route[0];
    if (Holds(A)!=4 || P.Assist || A.Up().Z<.9999 || A.Swing>=0) return false;
    const FVector Delta=Goal.Center-P.Dynamics.Center;
    if (FMath::Abs(Delta.Z)>.01 || !Goal.Orientation.Quaternion().GetAxisZ().Equals(FVector::UpVector,.001))
        return false;
    const double Distance=Delta.Size2D();
    const double Yaw=HeadingError(A.Body.GetRotation().GetAxisX(),Goal.Orientation.Quaternion().GetAxisX());
    const int Mode=Goal.Stealth ? 1 : 3;
    P.Intent=FTransform(Goal.Orientation,Goal.Center);
    P.Route[0].ExitVelocity=P.Dynamics.Velocity;
    if (FMath::Abs(Yaw)>.005)
    {
        // Переносить опоры к новой ориентации и к цели одним тактом.
        // Не портить вход для разворота на месте при отказе проверки.
        if (Distance>=12. && !P.MovingDeck && P.Traffic && P.Traffic->Moving.IsEmpty())
        {
            auto Turn=P.Continuation(A);
            Turn->Directed=true;
            Turn->AvoidSlot=P.AvoidSlot;
            Turn->Reactions=P.Reactions;
            Turn->Credit=P.Credit;
            Turn->LastTime=P.LastTime;
            if (Turn->Cruise(Delta.GetSafeNormal2D(),Distance,80.,Mode,false,Yaw) &&
                !Turn->StrideTimes.IsEmpty())
            {
                Turn->MovingTransfers();
                if (Turn->StrideSpeed>0.)
                {
                    P=MoveTemp(*Turn);
                    UE_LOG(LogTemp,Verbose,TEXT("Directed turn at %s yaw %.3f step %.3f"),
                        *P.Dynamics.Center.ToString(),Yaw,(P.Center(P.Route.Last())-P.Dynamics.Center).Size());
                }
            }
        }
        if (!P.StrideSpeed && !P.PivotStep(Yaw,Mode)) return false;
    }
    else
    {
        if (Distance<1.) return false;
        const FVector Along=Delta.GetSafeNormal2D();
        if (!P.Cruise(Along,Distance,80.,Mode))
        {
            bool Fits=false;
            for (double Span:{105.,91.,78.})
            {
                P.Route.SetNum(1,EAllowShrinking::No);
                if (P.LocalStep(Along*FMath::Min(24.,Distance),Span)) { Fits=true; break; }
            }
            if (!Fits) return false;
        }
    }
    More=!P.Center(P.Route.Last()).Equals(Goal.Center,.001) ||
        !P.Route.Last().Body.GetRotation().Equals(Goal.Orientation.Quaternion(),.0001);
    const double Moved=(P.Center(P.Route.Last())-P.Dynamics.Center).Size();
    if (More && Moved<.01 && P.Route.Last().Body.GetRotation().Equals(A.Body.GetRotation(),.0001)) return false;
    if (!More) P.FinalSpeed=FSpeed{Goal.Velocity,Goal.AngularVelocity};
    const double Requested=Goal.Seconds*(More ? Moved/FMath::Max(1.,Distance) : 1.);
    const double Stretch=FMath::Max(1.,Requested/FMath::Max(.001,Duration(P)));
    for (int J=1;J<P.Route.Num();++J) P.Route[J].Seconds*=Stretch;
    P.StrideSpeed/=Stretch;
    if (More) P.CruiseExit=P.Route.Last().ExitVelocity/Stretch;
    else if (Goal.Velocity.IsZero() && Goal.AngularVelocity.IsZero() && P.Effort.Hands.Coupled)
    {
        // Завершить торможение статическим интервалом. Скорость ноль
        // в точке прихода ещё не гарантирует, что приводы уравновешены.
        auto Rest=P.Route.Last();
        Rest.OpenBeforeLoad=Rest.MidSwing=false;
        Rest.Unload=Rest.SettlingFoot=Rest.RelayLeft=INDEX_NONE;
        Rest.Transfer=0.;
        Rest.PushFeet=0;
        Rest.TailHands.Reset();
        Rest.Seconds=1./60.;
        if (!P.StrideTimes.IsEmpty()) P.StrideTimes.Add(Rest.Seconds);
        P.Route.Add(MoveTemp(Rest));
    }
    return Validate(P);
}

// Тот же поиск кромки и посадок, что и на маршруте навигатора.
// Ориентация целевого корпуса независима от нормали принимающей грани.
static bool Cross(FPlan& P,const FGoal& Goal)
{
    if (Holds(P.Route[0])!=4 || P.Route[0].Swing>=0 || !UpperSeats(P)) return false;
    const auto Destination=Goal.Center-(P.Center(P.Route[0])-P.Route[0].Body.GetLocation());
    const auto Normal=P.TerminalFace(Goal.Center);
    if (Normal.IsZero()) return false;
    P.Intent=FTransform(Goal.Orientation,Destination);
    P.EdgePass=true;
    P.Pace=1;
    P.RequestedPace=Goal.Stealth ? 1 : 0;
    P.FinalSpeed=FSpeed{Goal.Velocity,Goal.AngularVelocity};
    if (!P.CrossEdge(Destination,Normal)) return false;
    const auto& Last=P.Route.Last();
    if (!P.Center(Last).Equals(Goal.Center,.001) ||
        !Last.Body.GetRotation().Equals(Goal.Orientation.Quaternion(),1.e-5)) return false;
    const double Scale=FMath::Max(1.,Goal.Seconds/FMath::Max(.001,Duration(P)));
    for (int J=1;J<P.Route.Num();++J) P.Route[J].Seconds*=Scale;
    return Validate(P);
}

// Вход в опорный ход на лету. Пока кисти раскрываются, действует только
// поле; до касания они не помогают разгонять и тормозить корпус.
static bool TouchDown(FPlan& P,const FGoal& Goal)
{
    const auto Base=P.Route[0];
    if (Holds(Base) || Goal.Orientation.Quaternion().GetAxisZ().Z<.999) return false;
    for (int K=0;K<Base.Count();++K)
        if (!Base.Points[FSample::Slot(K)].Last().IsZero()) return false;
    FAnchor Feet[4];
    for (int K=0;K<4;++K)
    {
        if (Conditions.FindChecked(P.Host).Health[2*K]<=0.) return false;
        const auto Offset=Goal.Orientation.Quaternion().RotateVector(P.Roots[2*K].GetLocation()).GetSafeNormal2D();
        if (!P.FindFoot(K,Goal.Center+Offset*122.,140.,Feet[K],true) ||
            FMath::Abs(Goal.Center.Z-Feet[K].Point.Z-105.)>5.) return false;
    }
    if (!Track(P,Goal,true)) return false;
    FaceStride::FPlanner Rig(P);
    const int End=P.Route.Num()-1;
    const int N=FMath::Min(End,64);
    for (int J=End-N+1;J<=End;++J)
    {
        auto& S=P.Route[J];
        for (int K=0;K<4;++K)
            if (!Arrest::ReachHook(Rig,Base,S,K,Feet[K],double(J-End+N)/N)) return false;
        if (J==End-1) S.OpenBeforeLoad=true;
        if (J==End) S.Missing&=~15;
    }
    P.TimedThrough=0;
    return Validate(P);
}

#include "GaitJump.inl"
#include "GaitBounds.inl"

static bool Drop(FPlan& P,const FGoal& Goal);
static bool CatchStride(FPlan& P,const FGoal& Goal,FWindowScore& Score);

// Прыжок начинается с разгрузки четырёх опор. Если желание пришло на
// переносе, нужен только остаток этого переноса, а не весь старый цикл.
// Из его выходных скоростей и реакций рассчитываем торможение и проверяем
// весь прыжок. По факту передачи Select заново проверит место приземления.
static bool LaunchTransfer(FPlan& P,const FGoal& Goal,FWindowScore& Score)
{
    const int Count=P.Route.Num();
    const auto Base=P.Route.Last();
    if (Base.Count()!=4 || Holds(Base)!=4 || Base.Missing || Base.Up().Z<.99999 ||
        !P.ReachLoads.IsEmpty() || Goal.Seconds>120. || !Goal.Velocity.IsNearlyZero() ||
        !Goal.AngularVelocity.IsNearlyZero() || FMath::Abs(Goal.Center.Z-P.Center(Base).Z)>100.) return false;
    P.Checked=P.TimedThrough=Count-1;
    P.TimedForceRate=P.ForceRate();
    FWindowScore Incoming;
    auto Entry=P.Dynamics;
    auto Loads=P.Effort;
    if (Count>1 && !Incoming.Evaluate(P,1.,&Entry,&Loads)) return false;
    const auto Target=Goal.Orientation.Quaternion();
    if (Target.AngularDistance(Entry.Orientation)>.35) return false;
    const double T0=FMath::Max3(.12,Entry.Velocity.Size()/300.,Entry.Omega.Size()/6.);
    for (double Scale:{1.,2.,4.,8.})
    {
        const double T=T0*Scale;
        auto End=Entry;
        End.Center+=Entry.Velocity*(.5*T);
        End.Center-=Target.GetAxisY()*((End.Center-Goal.Center)|Target.GetAxisY());
        End.Velocity=End.Omega=FVector::ZeroVector;
        End.Orientation=Target;
        const FArc Brake{Entry,End,T};
        P.Route.SetNum(Count,EAllowShrinking::No);
        P.RatesOfBody.SetNum(Count,EAllowShrinking::No);
        P.Route.Last().TailHands.Reset();
        P.LaunchBalance=0;
        FSweepBatch Checks;
        auto State=Entry;
        auto Forces=Loads;
        auto Add=[&](const FState& To,double Dt)
        {
            auto& Sample=Append(P,Base,To,Dt);
            Sample.TailHands.Reset();
            Sample.Unload=Sample.RelayLeft=Sample.SettlingFoot=INDEX_NONE;
            Sample.Transfer=0.;
            Sample.ExitVelocity=To.Velocity;
            return Arrest::Fit(P,Base,Sample) && P.Clear(P.Route.Last(1),Sample,Checks,true) &&
                P.Integrate(P.Route.Num()-1,State,Forces);
        };
        // При ненулевом повороте проверять и промежуточные плечи гнёзд.
        const int N=FMath::Max(1,FMath::CeilToInt((Entry.Velocity.Size()*T+50.*Target.AngularDistance(Entry.Orientation))/2.));
        int J=1;
        for (;J<=N;++J) if (!Add(Brake.At(double(J)/N),T/N)) break;
        if (J<=N || !CanSettle(P.Route.Last(),Forces)) continue;
        FSample Rest;
        const double Delay=SettleTime(P,P.Route.Last(),Forces,Rest);
        FForces Neutral;
        if (Delay<0. || !P.Coupled(Rest,Rest,{FVector::UpVector*Weight},{},Neutral,0,nullptr)) continue;
        double Shift=0.;
        for (int K=0;K<4;++K)
            Shift=FMath::Max(Shift,(Neutral.Feet[K]-Forces.Feet[K]).Size());
        P.LaunchBalance=P.Route.Num();
        if (!Add(End,FMath::Max3(Delay,1./60.,1.05*Shift/P.ForceRate()))) continue;
        P.End=P.Route.Last().Body;
        P.Checked=P.TimedThrough=P.Route.Num()-1;
        auto Tail=P.Continuation(P.Route.Last());
        Tail->Directed=true;
        Score={};
        if (!Score.Evaluate(P,1.,&Tail->Dynamics,&Tail->Effort) || !Still(*Tail) || !Balanced(*Tail)) continue;
        auto Want=Goal;
        Want.Seconds=FMath::Max(.05,Goal.Seconds-Score.Time);
        FWindowScore Flight;
        if (!Jump(*Tail,Want) || !Flight.Evaluate(*Tail)) continue;
        Score.Time+=Flight.Time;
        Score.Changes+=Flight.Changes;
        Score.Breaks+=1.+Flight.Breaks;
        Score.Peak=FMath::Max(Score.Peak,Flight.Peak);
        P.Prescribed=P.SettlingLoads=true;
        UE_LOG(LogTemp,Verbose,TEXT("Launch transfer %d + %d at %s brake %.4f jump %.4f"),
            Count-1,N,*State.Center.ToString(),T,Flight.Time);
        return true;
    }
    return false;
}

// Новый импульс нельзя подставить вместо уже начатого взмаха. Сравнить
// немедленный уход и короткую передачу через первую подтверждённую посадку.
// Для передачи нужны ОБА прогноза. После касания снова решаем из живой позы.
static bool Redirect(const FPlan& Source,FPlan& P,const FGoal& Goal,FWindowScore& Score)
{
    const int Start=Source.Cursor;
    const auto& A=Source.Route[Start];
    if (!Source.Running || (A.Swing<0 && !Goal.Jump) || A.Falling || A.Arrest || Source.Coasting ||
        !Source.RollPath.IsEmpty() || Source.MovingDeck || !Source.Suspension.IsEmpty() ||
        Source.TimedForceRate!=LegForceRate.GetValueOnGameThread() ||
        A.Count()!=P.Route[0].Count() || Holds(A)!=Holds(P.Route[0])) return false;
    P.FootDrive=Source.FootDrive;
    P.Route[0].TailHands=A.TailHands;
    P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
    if (!Source.ReachLoads.IsEmpty()) P.ReachLoads.Add(P.Effort);
    if (!Source.ReleaseTimes.IsEmpty()) P.ReleaseTimes.AddDefaulted();
    if (A.Swing<0 && !Source.SpanInProgress) return LaunchTransfer(P,Goal,Score);
    if (Source.SpanInProgress)
    {
        auto Span=MakeShared<FForceSpan>(*Source.SpanInProgress);
        if (Span->Index!=Start+1) return false;
        Span->Index=1;
        P.SpanInProgress=Span;
    }
    FSweepBatch Checks;
    for (int J=Start+1;J<=FMath::Min(Source.Checked,Source.TimedThrough);++J)
    {
        const auto& B=Source.Route[J];
        if (B.Count()!=A.Count() || (B.Swing>=0 && B.Swing!=A.Swing) ||
            !P.Clear(P.Route.Last(),B,Checks,true)) return false;
        for (int K=0;K<B.Count();++K)
            if (B.Loaded(K) && !P.Current(B.Foot(K))) return false;
        P.Route.Add(B);
        P.RatesOfBody.Add(Source.RatesOfBody[J]);
        if (!Source.ReachLoads.IsEmpty()) P.ReachLoads.Add(Source.ReachLoads[J]);
        if (!Source.ReleaseTimes.IsEmpty()) P.ReleaseTimes.Add(Source.ReleaseTimes[J]);
        if (B.Swing>=0 || B.Partner>=0) continue;
        if ((A.Swing>=0 && !B.Loaded(A.Swing)) || (A.Partner>=0 && !B.Loaded(A.Partner)) || Holds(B)<3) return false;
        if (Goal.Jump) return LaunchTransfer(P,Goal,Score);
        if (!Source.VineAxis.IsZero())
        {
            if (A.Partner<0 || Holds(B)!=4 || !Vines::Brake(Source,J,P)) return false;
        }
        P.End=P.Route.Last().Body;
        P.TimedThrough=P.Checked=P.Route.Num()-1;
        P.TimedForceRate=Source.TimedForceRate;
        auto Tail=P.Continuation(P.Route.Last());
        Tail->Directed=true;
        Tail->Assist=P.Assist;
        if (!Score.Evaluate(P,1.,&Tail->Dynamics,&Tail->Effort)) return false;
        // При посадке скорость уже может быть нулевой, а усилие ещё
        // содержит торможение кисти. Проверить передачу на четыре опоры,
        // прежде чем пробовать новое ускорение на коротком первом отсчёте.
        if (P.OnFeet() && P.ReachLoads.IsEmpty() && Tail->Dynamics.Velocity.IsNearlyZero(1.e-7) &&
            Tail->Dynamics.Omega.IsNearlyZero(1.e-9) && CanSettle(B,Tail->Effort))
        {
            FSample Settle;
            const double Delay=SettleTime(P,B,Tail->Effort,Settle);
            if (Delay<0.) return false;
            if (Delay>0.)
            {
                Settle.Seconds=Delay;
                if (!P.Clear(B,Settle,Checks,true)) return false;
                P.Route.Add(Settle);
                P.RatesOfBody.Add(FSpeed{});
                ++P.Checked;
                P.TimedThrough=P.Checked;
                Tail->Route[0]=MoveTemp(Settle);
                Score={};
                if (!Score.Evaluate(P,1.,&Tail->Dynamics,&Tail->Effort)) return false;
            }
        }
        auto Want=Goal;
        Want.Seconds=FMath::Max(.05,Goal.Seconds-Score.Time);
        const double Distance=(Goal.Center-Tail->Dynamics.Center).Size();
        bool More=false;
        if (Distance>65. || !Track(*Tail,Want,false))
        {
            if (Distance<=65.)
            {
                Tail->Route.SetNum(1);
                Tail->Prescribed=false;
                Tail->TimedThrough=0;
            }
            if (!Walk(*Tail,Want,More)) return false;
        }
        const double Left=(Goal.Center-Tail->Center(Tail->Route.Last())).Size();
        if (More && Left>=Distance-.01) return false;
        FWindowScore Next;
        if (!Next.Evaluate(*Tail,More ? Distance/(Distance-Left) : 1.)) return false;
        Score.Changes+=Next.Changes;
        Score.Breaks+=Next.Breaks+int(Tail->Dynamics.Velocity.IsNearlyZero() &&
            Tail->Dynamics.Omega.IsNearlyZero() && Distance>.01);
        Score.Time+=Next.Time;
        Score.Peak=FMath::Max(Score.Peak,Next.Peak);
        UE_LOG(LogTemp,Verbose,TEXT("Handoff after %d samples, goal in %.3f s"),P.Checked,Score.Time);
        return true;
    }
    return false;
}

static TSharedPtr<FPlan> ReceiveStride(const TSharedPtr<FPlan>& P,const FGoal& Goal)
{
    // Конечная скорость допустима только вместе с проверенным принимающим шагом.
    P->Flow=true;
    P->FinalSpeed=FSpeed{Goal.Velocity,Goal.AngularVelocity};
    P->Forecast(0.,1,0.);
    if (!P->Ahead || P->Ahead->Route.Num()<2 || P->Ahead->Baking.IsValid())
    {
        UE_LOG(LogTemp,Verbose,TEXT("Stride exit has no continuation at %s"),*P->End.GetLocation().ToString());
        return nullptr;
    }
    auto& Next=*P->Ahead;
    FSweepBatch Sweeps;
    while (Next.Checked+1<Next.Route.Num())
        if (!Next.PreflightNext(Sweeps)) return nullptr;
    if (!Next.PrepareDynamics(Next.Checked,true))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Stride exit loads rejected at %s"),*P->End.GetLocation().ToString());
        return nullptr;
    }
    UE_LOG(LogTemp,Display,TEXT("Surface stride through %s next %d reach %d"),
        *Goal.Center.ToString(),Next.Checked,Next.ReachBeats.Num());
    return P;
}

static TSharedPtr<FPlan> ThroughStride(const FPlan& Source,const FGoal& Goal,AActor* Nav,AActor* Marker)
{
    if (!Source.PouncePreview || !Source.PouncePreview->Ready() || !Still(Source) || !Balanced(Source) ||
        !IsTelekinesisSuppressed(Source.Host.Get()) || FacingRequests.Contains(Source.Host)) return nullptr;
    auto P=From(Source);
    if (!P || P->Assist) return nullptr;
    P->Owner=Nav;
    P->Target=Marker;
    P->Intent=Marker->GetActorTransform();
    P->Tempo=GaitDrive::MovementRate(P->Host.Get(),Nav);
    P->Pace=P->RequestedPace=IndexOf(Nav,"Pace");
    P->Traffic->Observe(Nav->GetWorld(),P->Dynamics.Center,P->BoundsQuery);
    if (!P->Traffic->Moving.IsEmpty()) return nullptr;
    P->Credit=0.;
    TOptional<FWindowScore> Score;
    if (!Leap::Bounds(*P,Goal,Score)) return nullptr;
    return ReceiveStride(P,Goal);
}

#include "GaitGroundFlow.inl"

// У навигационного желания обязательна опора на выходе. На рельефе
// расстановки сравнивают SelectSupports и ChooseStride. На подходе к цели
// есть ещё два варианта: принять её на старых захватах или завершить
// квадрат одним тактом. Нельзя ради короткого финиша срезать обход,
// покинуть движущуюся плиту или потерять стойку для следующего препятствия.
static bool SelectSurface(const FPlan& Source,FMotionOrder& Order,const FGoal& Goal,
    AActor* Nav,AActor* Marker,TSharedPtr<FPlan>& Result)
{
    if (!Source.Running && Order.Normal.IsZero() && !Order.Recovering && !Order.FinishSquare)
    {
        if (auto Turn=GroundFlow::Align(Source,Goal,Nav,Marker))
        {
            Result=MoveTemp(Turn);
            Order.Method="Stance";
            return true;
        }
        if (auto Flow=GroundFlow::Take(Source,Order,Goal,Nav,Marker))
        {
            Result=MoveTemp(Flow);
            Order.Method="Stride";
            return true;
        }
        if (Order.GroundPreview) return false;
    }
    if (Goal.CruiseSpeed>0. && !Goal.Velocity.IsZero() && !Goal.Stealth && Order.Preview &&
        Order.Normal.IsZero() && IsTelekinesisSuppressed(Source.Host.Get()))
    {
        if (auto Fast=ThroughStride(Source,Goal,Nav,Marker))
        {
            Result=MoveTemp(Fast);
            Order.Method="Stride";
            return true;
        }
        UE_LOG(LogTemp,Display,TEXT("Surface stride unavailable, checking terrain"));
    }
    auto Pending=MoveTemp(Order.FinishSquare);
    TSharedPtr<FPlan> Path;
    if (PlanSurface(Nav,Source.Host.Get(),Marker,Plans.FindRef(Source.Host),nullptr,Path,Order.Normal)!=1)
        return false;
    GaitMeter::FSample Choice(GaitMeter::Choice);
    Result=Path;
    Order.Method=Path->EdgePass || Path->Spatial ? "Climb" : Path->Assist ? "Brace" :
        Path->Vault ? "Terrain" : "Walk";
    const auto Delta=Goal.Center-Source.Dynamics.Center;
    const auto& Base=Path->Route[0];
    if (!Path->Flow || Path->Waiting || Path->Baking.IsValid() || Path->Assist || Path->Vault ||
        Path->Spatial || Path->LowPass() || Path->MovingDeck || Path->Opening || Path->Aligning ||
        Path->Pivoting || Path->EntryBrake || !Path->Waypoints.IsEmpty() || Path->ContinueGrade ||
        !Path->Traffic->Moving.IsEmpty() || FacingRequests.Contains(Source.Host) ||
        !Order.Normal.IsZero() || Delta.Size()>80. || Delta.Size()<1. || FMath::Abs(Delta.Z)>.01 ||
        Base.Count()!=4 || Holds(Base)!=4 || Base.Up().Z<.99999 || Base.Drop ||
        !Base.Body.GetRotation().Equals(Goal.Orientation.Quaternion(),.0001) ||
        !Goal.AngularVelocity.IsNearlyZero() || !Goal.Velocity.IsNearlyZero() ||
        Algo::AnyOf(Base.Feet,[&](const FAnchor& A)
            { return A.Contoured || A.Grip>0. || A.Normal.Z<.99999 || FMath::Abs(A.Point.Z-Base.Feet[0].Point.Z)>.1; }))
        return true;

    FWindowScore Best;
    int Compared=0;
    auto Consider=[&](const TSharedPtr<FPlan>& Candidate,FName Method,const FWindowScore* Prepared=nullptr)
    {
        FWindowScore Score;
        if (Prepared) Score=*Prepared;
        else if (!ScoreSurfaceWindow(*Candidate,Goal.Center,Score)) return;
        const auto& End=Candidate->Route.Last();
        if (End.Swing>=0 || End.Partner>=0 || End.Falling || Holds(End)<3) return;
        if (Candidate->Center(End).Equals(Goal.Center,.1))
        {
            const auto& Rate=Candidate->RatesOfBody.Last();
            if (!End.Body.GetRotation().Equals(Goal.Orientation.Quaternion(),.0001) ||
                !Rate.Linear.Equals(Goal.Velocity,.001) || !Rate.Angular.Equals(Goal.AngularVelocity,.0001)) return;
        }
        UE_LOG(LogTemp,Verbose,TEXT("Finish option at %s advance %.2f stops %.2f changes %.2f time %.3f"),
            *Source.Dynamics.Center.ToString(),Delta.Size()-(Goal.Center-Candidate->Center(End)).Size(),
            Score.Breaks,Score.Changes,Score.Time);
        if (!Compared || Score.Better(Best))
        {
            Result=Candidate;
            Order.Method=Method;
            Best=Score;
        }
        ++Compared;
    };
    // Между кадрами удерживать только пробный квадрат. Штатный путь
    // и входную позу каждый раз получаем из фактического состояния.
    const bool Slice=!Source.Running && Still(Source) && Balanced(Source) &&
        Source.Effort.Hands.Coupled && Source.Effort.Impacts.IsEmpty() && Order.Goals.Num()==1;
    if (Pending && (!Slice || !Pending->Matches(*Path,Delta))) Pending.Reset();
    auto Square=Pending ? Pending->FinishSquare : Path->Continuation(Base);
    if (Pending || (Square->LocalStep(Delta,105.) && Square->Center(Square->Route.Last()).Equals(Goal.Center,.1)))
    {
        if (Slice && Square->Route.Num()>257)
        {
            if (!Pending)
            {
                Pending=MakeShared<FSupportSearch>(*Path,Delta);
                Pending->FinishSquare=Square;
            }
            // В ожидании продолжали действовать статические реакции.
            Square->Simulated=Source.Simulated;
            Square->Impulse=Source.Impulse;
            Square->AngularImpulse=Source.AngularImpulse;
            FSweepBatch Sweep;
            const double Until=FPlatformTime::Seconds()+.009;
            bool Valid=true;
            while (Valid && Square->Checked+1<Square->Route.Num() && FPlatformTime::Seconds()<Until)
                Valid=Square->PreflightNext(Sweep);
            Valid=Valid && Square->SupportsCurrent(&Square->Route[0]);
            if (Valid && Square->Checked+1==Square->Route.Num() && !Square->ClockTask)
            {
                if (FClockTask::Eligible(*Square)) Square->ClockTask=MakeShared<FClockTask>(*Square,true);
                else Consider(Square,"Walk");
            }
            if (Valid && (Square->Checked+1<Square->Route.Num() ||
                (Square->ClockTask && Square->ClockTask->Waiting())))
            {
                if (Path->ClockTask)
                    UE_LOG(LogTemp,Verbose,TEXT("Finish square pending at %s after shore transfer"),
                        *Source.Dynamics.Center.ToString());
                Order.FinishSquare=MoveTemp(Pending);
                return false;
            }
            FWindowScore Score;
            if (Valid && Square->ClockTask && Square->ClockTask->Take(*Square,&Score))
                Consider(Square,"Walk",&Score);
            Square->ClockTask.Reset();
        }
        else Consider(Square,"Walk");
    }
    // После втягивания верхних лап захваты на берегу не всегда
    // образуют правильный квадрат. Сравнить один полный перенос
    // каждой нижней лапы с коротким подходом из той же фактической позы.
    // Не растягивать уже начатый шаг и не менять предел навигатора.
    if (Path->Narrow && Path->OnFeet() && !Base.Missing && Still(Source) && !Flag(Nav,"Pursuing") &&
        !Scalar(Nav,"AttackRange") && !Path->NeedsBraces(Delta.GetSafeNormal2D(),Delta.Size2D()) &&
        Delta.Size()>Scalar(Nav,"MaxStep") && Delta.Size()<=Scalar(Nav,"TravelLimit") &&
        !Path->Center(Path->Route.Last()).Equals(Goal.Center,.1))
    {
        auto Finish=Path->Continuation(Base);
        if (Finish->Approach(Delta*FVector(1.,1.,0.),Scalar(Nav,"MaxLift"),IndexOf(Nav,"Pace")) &&
            Finish->Flow && Finish->Center(Finish->Route.Last()).Equals(Goal.Center,.1) &&
            !Algo::AnyOf(Finish->Goals,[&](const FAnchor& Foot)
                { return !Foot.Tripod || Foot.Contoured || Foot.Grip || Foot.Normal.Z<.99999 ||
                    FMath::Abs(Foot.Point.Z-Base.Feet[0].Point.Z)>.1; }))
            Consider(Finish,"Walk");
    }
    if (!Order.Preview && Delta.Size()<=65.)
    {
        auto Fixed=Path->Continuation(Base);
        if (Track(*Fixed,Goal,false))
        {
            Fixed->Flow=true;
            Fixed->Pace=1;
            for (int K=0;K<4;++K) Fixed->Goals[K]=Base.Feet[K];
            Consider(Fixed,"Stance");
        }
    }
    // Оставить штатную поэтапную проверку и её варианты обхода, когда
    // дополнительных кандидатов не нашлось.
    if (!Compared) return true;
    Consider(Path,"Walk");
    UE_LOG(LogTemp,Display,TEXT("Surface choice at %s candidates %d selected %s changes %.2f time %.3f"),
        *Source.Dynamics.Center.ToString(),Compared,*Order.Method.ToString(),Best.Changes,Best.Time);
    return true;
}

static bool Select(const FPlan& Source,FMotionOrder& Order,TSharedPtr<FPlan>& Result)
{
    const auto& Status=Conditions.FindChecked(Source.Host);
    if (Status.Neutralized()) return false;
    const auto& Start=Source.Route[Source.Cursor];
    int Held=0;
    for (int K=0;K<Start.Count();++K)
        if (Start.Loaded(K) && Status.Health[FSample::Slot(K)]>0. && Source.Current(Start.Foot(K))) ++Held;
    const bool Ground=Held>=3;
    for (const auto& Item:Order.Goals)
    {
        FGoal Goal;
        if (!Item.World(Goal)) continue;
        const double Elapsed=Source.Simulated-Order.Started;
        Goal.Seconds=FMath::Max(.05,Goal.Seconds-Elapsed);
        const FVector Delta=Goal.Center-Source.Dynamics.Center;
        if (auto* Nav=Order.Navigator.Get())
        {
            auto* Marker=ObjectField<AActor>(Nav,"CommandGoal");
            if (!Ground || !Marker) continue;
            if (!SelectSurface(Source,Order,Goal,Nav,Marker,Result)) continue;
            Order.Selected=Item.Index;
            Order.Scheduled=FMath::Max(Order.Scheduled,Elapsed+Duration(*Result));
            return true;
        }
        const bool Precise=FMath::Abs(Delta.Z)>.01 || !Goal.AngularVelocity.IsZero() || !Goal.Velocity.IsZero();
        const double Range=Delta.Size();
        FWindowScore Best;
        FName Selected;
        bool Continue=false;
        int Candidates=0;
        auto Try=[&](FName Method)
        {
            auto P=From(Source);
            if (!P) return false;
            bool More=false;
            FWindowScore Score;
            TOptional<FWindowScore> CheckedScore;
            if (Method=="Handoff")
            {
                if (!Redirect(Source,*P,Goal,Score)) return false;
                More=true;
            }
            else if (Method=="AimPair" || Method=="RelayTurn")
            {
                if (!Vines::Steer(Source,*P,Goal,Method=="AimPair")) return false;
            }
            else if (Method=="Walk")
            {
                if (!Ground || !Walk(*P,Goal,More))
                {
                    if (Goal.Stealth) UE_LOG(LogTemp,Display,TEXT("Шаг недоступен: захватов %d, верх %d, перенос %d, смещение %s, поз %d"),
                        Holds(P->Route[0]),P->Assist,P->Route[0].Swing,*Delta.ToString(),P->Route.Num());
                    return false;
                }
            }
            else if (Method=="Stride" && Source.Running && Source.CatPath && Source.CatPath->Pace.Num())
            {
                if (!Leap::Cat::Build(*P,Goal,CheckedScore,&Source)) return false;
            }
            else if (Method=="Bound" || Method=="Stride")
            {
                if (!Ground || !Leap::Bounds(*P,Goal,CheckedScore)) return false;
            }
            else if (Method=="Jump")
            {
                if (Source.Running && Source.JumpWindow && Source.Cursor<Source.JumpWindow->Braked)
                {
                    if (!Leap::RedirectJump(Source,*P,Goal)) return false;
                }
                else if (!Ground || !Jump(*P,Goal)) return false;
            }
            else if (Method=="Drop")
            {
                if (!Ground || Status.Suppressed || !Drop(*P,Goal)) return false;
            }
            else if (Method=="Climb")
            {
                if (!Ground || !Cross(*P,Goal)) return false;
            }
            else if (Method=="Land")
            {
                if (Status.Suppressed || !TouchDown(*P,Goal)) return false;
            }
            else if (Method=="CatchStride")
            {
                if (!CatchStride(*P,Goal,Score)) return false;
            }
            else if (Method=="Roll")
            {
                if (!Ground || FMath::Abs(Delta.Z)>.01 || P->Assist) return false;
                auto Stowed=P->Route[0];
                Stowed.Upper.SetNum(4);
                for (int K=0;K<8;++K)
                {
                    const int I=FSample::Slot(K);
                    if (!Status.Seats[I] || !Status.Health[I]) return false;
                    Stowed.Last[I]=Status.Seats[I].GetValue();
                    Stowed.Points[I].Init(FVector::ZeroVector,41);
                    const auto Frame=P->Roots[I]*Stowed.Body;
                    Stowed.Foot(K)=FAnchor();
                    Stowed.Foot(K).Point=Frame.GetLocation();
                    Stowed.Foot(K).Rotation=Frame.GetRotation()*Stowed.Last[I];
                }
                auto Start=P->Route[0];
                if (Start.Count()!=4 || Holds(Start)!=4) return false;
                Start.Upper=Stowed.Upper;
                for (int I=1;I<8;I+=2) Start.Last[I]=Stowed.Last[I];
                P->Assist=true;
                P->Route[0]=Stowed;
                P->Route.Add(Start);
                P->Intent=FTransform(Goal.Orientation,Goal.Center);
                if (!P->BuildRoll()) return false;
                P->Cursor=1;
                if (!Validate(*P)) return false;
                More=true;
            }
            else if (Method=="Levitate")
            {
                if (Status.Suppressed || !Track(*P,Goal,true)) return false;
            }
            else if (!Track(*P,Goal,false)) return false;
            const double Remaining=(P->Center(P->Route.Last())-Goal.Center).Size();
            // При развороте на месте продолжением будет поступательный ход.
            // Сравнивать длины частичных проходов только по приближению к цели.
            const double Horizon=More && Range>Remaining+.01 ? Range/(Range-Remaining) : 1.;
            if (CheckedScore) Score=*CheckedScore;
            else if (Method!="Handoff" && Method!="CatchStride" && !Score.Evaluate(*P,Horizon)) return false;
            ++Candidates;
            const bool Quiet=Goal.Stealth && Method!="Levitate";
            const bool BestQuiet=Goal.Stealth && Selected!="Levitate";
            if (Selected.IsNone() || (Quiet!=BestQuiet ? Quiet : Score.Better(Best)))
            {
                Best=Score;
                Selected=Method;
                Continue=More;
                Result=MoveTemp(P);
            }
            return true;
        };
        if (Goal.Drop)
        {
            if (!Goal.Jump) Try("Drop");
        }
        else
        {
            if (Goal.Jump)
            {
                if (!Try(Goal.Bounds ? "Bound" : "Jump") && Ground && !Goal.Bounds && !Source.JumpWindow && !Source.Assist &&
                    !Source.Vault && !Source.Spatial && !Source.MovingDeck &&
                    (!Still(Source) || !Balanced(Source))) Try("Handoff");
            }
            else if (Goal.CruiseSpeed>0.)
            {
                const bool Moving=Source.Running && Source.CatPath && Source.CatPath->Pace.Num() && !Still(Source);
                if ((Ground || Moving) && !Goal.Stealth) Try("Stride");
                if (!Candidates && Ground && !Moving) Try("Walk");
            }
            else
            {
                if (!Ground && Source.JumpWindow) Try("Jump");
                if (!Ground && Goal.Stealth) Try("Land");
                if (Held && !Ground)
                {
                    if (!Status.Suppressed && Range<=65.) Try("AnchorTurn");
                    if (!Candidates) Try("CatchStride");
                }
                if (Ground && Range<=65.) Try("Stance");
                const double Turns=Range/(2.*UE_DOUBLE_PI*Source.Radius*1.04);
                if (Ground && !Goal.Stealth && !Precise && Turns>=2.5 && Turns<12.5) Try("Roll");
                if (Ground && FMath::Abs(Delta.Z)>=32. && Range<=600.) Try("Climb");
                if (!Source.VineAxis.IsZero())
                {
                    Try("AimPair");
                    Try("RelayTurn");
                }
                if (Source.Route[Source.Cursor].Swing>=0) Try("Handoff");
                if (Ground) Try("Walk");
                // При скрытном желании любой принятый опорный вариант
                // уже выигрывает у полёта. Не рассчитывать снятие тех же
                // захватов и втягивание всех кистей вторично.
                if (!Status.Suppressed && !(Goal.Stealth && Selected=="CatchStride")) Try("Levitate");
            }
        }
        if (Candidates)
        {
            Order.Target=Goal;
            Order.Selected=Item.Index;
            Order.Method=Selected;
            Order.Scheduled=Elapsed+Best.Time;
            Order.Reached=Order.Reconsider=false;
            Order.Continue=Continue;
            UE_LOG(LogTemp,Display,TEXT("Motion choice wish %d candidates %d selected %s stops %.2f changes %.2f time %.3f"),
                Item.Index,Candidates,*Selected.ToString(),Best.Breaks,Best.Changes,Best.Time);
            return true;
        }
    }
    if (!Ground && Held>0)
        UE_LOG(LogTemp,Verbose,TEXT("Манёвр на подвесе отклонён: захватов %d, центр %s"),
            Held,*Source.Dynamics.Center.ToString());
    return false;
}

static void Install(AActor* Body,const TSharedPtr<FPlan>& Plan,const TSharedPtr<FMotionOrder>& Order)
{
    auto& P=*Plan;
    auto& Current=Conditions.FindChecked(Body).Order;
    // Восстановление может состоять из нескольких коротких окон. Ответ
    // об отказе маршрута принадлежит только навигатору, который его начал.
    // Например, таймер старой демонстрации не владеет RequestGaitMotion.
    if (Order->Recovering)
    {
        const auto Source=Plans.FindRef(Body);
        if (Source && Order->Method!="Regroup")
        {
            // Обход препятствия может потребовать сначала погасить
            // движение в нескольких окнах. Не терять номер мешающей лапы.
            Order->WithdrawSlot=Source->Obstructed;
            if (Order->WithdrawSlot<0 && Current && Current->Recovering)
                Order->WithdrawSlot=Current->WithdrawSlot;
        }
        if (Current && Current->Recovering)
        {
            Order->Navigator=Current->Navigator;
            Order->Interrupted=Current->Interrupted;
            Order->Unreachable=Current->Unreachable;
        }
        else if (Source && Source->Directed && Source->Running && Current && !Current->Reached &&
            !Current->Navigator.IsValid() && !Current->Goals.IsEmpty())
        {
            Order->Interrupted=Current;
        }
        else if (Source && (Source->Running || Current) && (!Source->Directed ||
            (Source->CatPath && Source->Running && Current && Current->Method=="Stride" && !Current->Reached)))
        {
            auto* Nav=Source->Owner.Get();
            if (Nav && (!Current || Current->Navigator==Nav) &&
                Flag(Nav,"Active") && ObjectField<AActor>(Nav,"CommandHost")==Body &&
                Source->Target.IsValid() && ObjectField<AActor>(Nav,"CommandGoal")==Source->Target.Get())
            {
                Order->Navigator=Nav;
                Order->Interrupted=Current;
            }
        }
    }
    P.Running=true;
    if (Order->Method=="Walk" && P.PouncePreview && P.PouncePreview->Walk)
        P.PouncePreview->Walk->Arm(P);
    P.Serial=IndexOf(Body,"GaitCommandSerial")+1;
    SetIndex(Body,"GaitCommandSerial",P.Serial);
    SetIndex(Body,"GaitResult",1);
    SetFlag(Body,"GaitActive",true);
    for (auto D:P.Drivers) SetFlag(D.Get(),"ClockOwned",true);
    Plans.Add(Body,Plan);
    Current=Order;
    Refusals.Remove(Body);
    // Смена команды не расходует времени. В частности, освобождённая
    // или исчезнувшая кисть не может сохранять силу из предыдущей фазы.
    P.Stance(Body);
    if (auto* Eyes=Body->FindComponentByClass<UBeholderEyeControl>())
    {
        if (Eyes->ChargingCount() && P.Assist)
            for (int K=4;K<8;++K)
            {
                const int I=FSample::Slot(K);
                if (!P.RollPath.IsEmpty() || P.Route.ContainsByPredicate([&](const FSample& S)
                    { return S.Loaded(K) || S.Points[I]!=P.Route[P.Cursor].Points[I]; }))
                    ClaimForMotion(Body,*Eyes,I);
            }
        if (Eyes->ProtectingEye() && P.RollPath.IsEmpty() && P.Dynamics.Omega.IsNearlyZero()) Eyes->FinishRoll();
    }
}

#include "GaitDrift.inl"
#include "GaitRecovery.inl"
static bool HoldBalance(FPlan& P,double Dt=0.);
static bool HoldUntil(FPlan& P,double Now);
#include "GaitEmergency.inl"

// Навигатор продолжит с измеренной стойки, без старого окна, его будущих
// контактов и обещанной скорости. Проверка владельца предшествует Stop:
// старый таймер не должен останавливать новое желание.
static bool HandBack(AActor* Body,AActor* Nav,AActor* Goal,FPlan& P)
{
    auto& Status=Conditions.FindChecked(Body);
    const auto Order=Status.Order;
    if (!P.Directed || !P.Running || !Order || !Order->Recovering || !Order->Reached ||
        Status.Neutralized() || Order->Navigator!=Nav || P.Target!=Goal || !Nav || !Goal ||
        !Flag(Nav,"Active") || IndexOf(Nav,"Phase")!=0 || ObjectField<AActor>(Nav,"CommandHost")!=Body ||
        ObjectField<AActor>(Nav,"CommandGoal")!=Goal || !Goal->GetActorTransform().Equals(P.Intent,.001) ||
        (Order->Interrupted && Order->Interrupted->Navigator!=Nav) ||
        !Still(P) || !Balanced(P) || P.OnTrack() || !P.Live(Body)) return false;
    auto& Here=P.Route[P.Cursor];
    if (Here.Falling || Here.Swing>=0 || Here.Partner>=0 || Holds(Here)<4) return false;
    for (int K=0;K<Here.Count();++K)
        if (!Here.Loaded(K) && !Here.FreeSeat(FSample::Slot(K))) return false;
    if (!P.Stance(Body) || !HoldUntil(P,Body->GetWorld()->GetTimeSeconds())) return false;
    // Missing у свободного верхнего гнезда — признак прямого расчёта.
    // Штатная опорная маска на горизонтали помечает только нижние места.
    Here.Missing&=Here.SupportNormal.IsZero() ? 15 : 0;
    P.Stop(Body,2);
    P.Directed=false;
    P.Owner=Nav;
    Status.Order=Order->Interrupted;
    if (Status.Order)
    {
        Status.Order->Regrouped=Order->Method=="Regroup";
        Status.Order->GroundPreview.Reset();
        Status.Order->NextGround.Reset();
    }
    UE_LOG(LogTemp,Display,TEXT("Recovery: replanning %s from %s on %d grips"),
        *Goal->GetName(),*P.Dynamics.Center.ToString(),Holds(P.Route[0]));
    return true;
}

static bool InMotion(const FPlan& P)
{
    if (!P.Effort.Hands.Coupled || P.Deploying || P.StrikeSlot>=0) return false;
    // В том числе на площадке: Ride учитывает движение самих захватов,
    // но ни скорость шара, ни потерю равновесия площадка не отменяет.
    return !Still(P) || !Balanced(P);
}

static bool Recover(AActor* Body,FPlan& Source,bool AllowEmergency=true)
{
    if (!IsValid(Body) || !Body->GetWorld() || !Source.Route.IsValidIndex(Source.Cursor)) return false;
    const auto& A=Source.Route[Source.Cursor];
    if (Source.EdgePass)
        UE_LOG(LogTemp,Display,TEXT("Edge interrupted %d/%d at %s, speed %s spin %s, field %d, missing %d swing %d partner %d live %d"),
            Source.Cursor,Source.Route.Num(),*Source.Dynamics.Center.ToString(),*Source.Dynamics.Velocity.ToString(),
            *Source.Dynamics.Omega.ToString(),!Source.OnFeet(),A.Missing,A.Swing,A.Partner,Source.Live(Body));
    // При незавершённом втягивании нельзя заменить восемь скоростей
    // скоростью центра шара. В свободном полёте продолжаем прямой расчёт.
    bool Free=false;
    if (Source.Effort.Hands.Coupled && IsTelekinesisSuppressed(Body) && !Holds(A) &&
        !(Source.Effort.Contact.Force.Z>0. && Still(Source)))
        for (int I=0;I<8;++I) Free|=!A.Points[I].Last().IsZero();
#if WITH_DEV_AUTOMATION_TESTS
    if (!BypassForecast.GetValueOnGameThread())
#endif
    {
        if (ResumeBank(Body,Source)) return true;
        if (Free ? (Coast(Body,Source,.1) || PlanRecovery(Body,Source)) :
            (PlanRecovery(Body,Source) || Coast(Body,Source,.1))) return true;
    }
    return AllowEmergency && EnterEmergency(Body,Source);
}

// Если закрытая кисть у пола мешает начать тормозной вылет, разрешить
// не более 50 мс проверенного качения до следующей попытки. Сам путь
// шара проверяем на 1,2 с вперёд, пока есть место для выбега.
constexpr double BrakeWindow=.05;
static bool RollBlocked(const FPlan& P)
{
    if (!P.OnTrack() || P.Dynamics.Velocity.Size2D()<1.) return false;
    const auto Ball=FCollisionShape::MakeSphere(P.Radius+.05);
    auto From=P.Dynamics.Center;
    double Look=0.;
    for (int J=P.Cursor+1;J<=P.Checked && Look<1.2;++J)
    {
        Look+=P.Route[J].Seconds;
        if ((J-P.Cursor)%16 && J<P.Checked && Look<1.2) continue;
        const auto To=P.Center(P.Route[J]);
        if (P.Host->GetWorld()->SweepTestByObjectType(From,To,FQuat::Identity,
            P.Filters[0],Ball,P.BoundsQuery)) return true;
        From=To;
    }
    return false;
}

// В равновесии время идёт с постоянными реакциями. Ударный импульс
// нельзя продлевать как статическую нагрузку на следующий интервал.
static bool HoldBalance(FPlan& P,double Dt)
{
    const double Time=P.Credit+Dt;
    if (!P.Effort.Hands.Coupled || !Still(P) || !Balanced(P) || !P.Effort.Impacts.IsEmpty()) return false;
    const auto& Pose=P.Route[P.Cursor];
    if (!P.Effort.Contact.Force.IsZero() && (!P.OnTrack() || !P.RollContact(Pose))) return false;
    const auto& Status=Conditions.FindChecked(P.Host);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        const auto Drive=P.Effort.Drive(K);
        const auto Frame=P.Roots[I]*Pose.Body;
        if (Drive.Size()>Status.Health[I]*GaitDynamics::Capacity(Pose.Points[I],P.Limits[I]*(Pose.Points[I].Num()-1),
            Frame.GetRotation().UnrotateVector(Drive))+1.e-6) return false;
        if (K<Pose.Count() && Pose.Loaded(K))
        {
            if (!P.Current(Pose.Foot(K)) || P.Effort.Feet[K].Size()>MaterialLoad(P,Pose.Foot(K))) return false;
        }
        else if (!Pose.Points[I].Last().IsZero() &&
            !P.Effort.Hands.Inertial[K].IsNearlyZero(1.e-5)) return false;
    }
    if (Time>0.) P.React(P.Cursor,Time,P.Effort,P.Effort);
    P.Credit=0.;
    return true;
}

// Ожидание планировщика и стойка после окончания команды подчиняются
// тем же часам. В случае отказа интервал ещё не списан: его берёт Recover.
static bool HoldUntil(FPlan& P,double Now)
{
    if (P.Effort.Hands.Coupled && !HoldBalance(P,FMath::Max(0.,Now-P.LastTime))) return false;
    P.LastTime=Now;
    return true;
}

static bool Run(AActor* Body,FPlan& P,FMotionOrder& Order,double Dt)
{
    P.LastTime=Body->GetWorld()->GetTimeSeconds();
    if (P.Emergency) return AdvanceEmergency(Body,P,Order,Dt);
    P.Credit+=Dt;
    if (!P.Live(Body)) return false;
    for (const auto& Bound:P.BoundWindows)
    {
        if (P.Cursor>=Bound.Landing) continue;
        const auto& Catch=P.Route[Bound.Landing];
        for (int K=0;K<Catch.Count();++K)
            if (Catch.Loaded(K) && !P.Current(Catch.Foot(K))) return false;
        break;
    }
    if (P.JumpWindow && P.Route[P.Cursor].Falling && !Leap::Landing(P,Order,false)) return false;
    if (!P.PrepareDynamics(P.Checked)) return false;
    const bool Obstacle=RollBlocked(P);
    if (Obstacle && Recover(Body,P)) return true;
    double Budget=Obstacle ? FMath::Min(P.Credit,BrakeWindow) : P.Credit;
    int Next=P.Cursor;
    // Опубликовать первый проход порога, даже если он внутри длинной
    // передачи веса. Не расходовать остаток кадра до смены желания.
    if (P.PounceTail>0. && P.PounceAt==Next+1 && Budget>=.0002)
    {
        const double Left=P.Route[P.PounceAt].Seconds-P.PounceTail;
        if (Left>=.0002)
        {
            double Cut=FMath::Min(Left,Budget);
            if (Cut<Left && Left-Cut<.0002 && Left>=.00042) Cut=Left*.5;
            return P.CommitChecked(Body,Next,nullptr,Cut);
        }
    }
    while (Next<P.Checked && Budget+1.e-9>=P.Route[Next+1].Seconds)
    {
        const auto& A=P.Route[Next];
        const auto& B=P.Route[Next+1];
        if (Next>P.Cursor)
        {
            if (A.Swing!=B.Swing || A.Partner!=B.Partner) break;
            // Если кадр без опор уже был, последний подшаг полёта можно
            // довести до касания. Само касание завершит кадр ниже, после
            // проверки принимающей опоры. Из толчка сразу в посадку нельзя.
            const bool Landing=P.CatPath && P.Route[P.Cursor].Falling && A.Falling && B.OpenBeforeLoad;
            if (A.Falling!=B.Falling && !Landing) break;
        }
        bool Touch=false,Seat=false,Release=false;
        for (int K=0;K<B.Count();++K)
        {
            // При нулевой длине секция сохраняет последнюю фактическую
            // ориентацию. На редком кадре нельзя пропускать выравнивание
            // только что втянутой кисти перед посадкой в гнездо.
            const int I=FSample::Slot(K);
            if (P.Levitating && K<A.Count() && A.Loaded(K) && !B.Loaded(K)) Release=true;
            if (Next>P.Cursor && B.Points[I].Last().IsZero() && !A.Points[I].Last().IsZero() &&
                !B.Last[I].Equals(P.Route[P.Cursor].Last[I],1.e-7)) Seat=true;
            if (B.Loaded(K) && !A.Loaded(K))
            {
                if (!P.Current(B.Foot(K))) return false;
                Touch=true;
            }
        }
        // Сохранить границу полной разгрузки для смены намерения до
        // отрыва, в том числе когда у втягивания нет номера Swing.
        if (Seat || (Release && Next>P.Cursor)) break;
        ++Next;
        Budget-=B.Seconds;
        if (Touch || B.OpenBeforeLoad || (A.Swing>=0 && B.Swing<0) || Next==P.PublishGrip || Next==P.PounceAt ||
            (P.PounceTail>0. && Next+1==P.PounceAt)) break;
    }
    if (Next==P.Cursor && P.Credit>=.0002 && P.CanSubstep(Dt))
        return P.CommitChecked(Body,Next,nullptr,P.Credit);
    if (Next>P.Cursor)
    {
        auto* Eyes=Body->FindComponentByClass<UBeholderEyeControl>();
        if (!P.RollPath.IsEmpty())
        {
            if (!Eyes) return false;
            if (!P.RollPath[P.Cursor].ProtectEye && P.RollPath[Next].ProtectEye &&
                !Eyes->BeginRoll(P.End.GetLocation()-P.Dynamics.Center)) return false;
            if (P.RollPath[Next].ProtectEye && !P.RollPath[Next].Omega.IsNearlyZero(1.e-10) && !Eyes->RollReady())
                return Eyes->ProtectingEye() && Eyes->IsComponentTickEnabled() && HoldBalance(P);
        }
        const double Available=P.Credit,Before=P.Simulated;
        P.Credit=Budget;
        const bool Published=P.CommitChecked(Body,Next);
        P.Credit=FMath::Max(0.,Available-(P.Simulated-Before));
        if (!Published) return false;
        if (Eyes && Eyes->ProtectingEye())
        {
            if (P.RollPath.IsValidIndex(P.Cursor) && P.RollPath[P.Cursor].ProtectEye) Eyes->TrackRoll(P.Dynamics.Velocity);
            else if (P.Dynamics.Omega.IsNearlyZero()) Eyes->FinishRoll();
        }
    }
    if (P.Cursor==P.Checked)
    {
        if (Order.Continue) Order.Reconsider=true;
        else
        {
            Order.Reached=true;
            if (!Order.Navigator.IsValid() || Order.Target.Velocity.IsZero()) HoldBalance(P);
        }
    }
    return true;
}

// Время, уже выданное навигатору, бывает ещё не израсходовано. Проверять
// остаток также после отказа повторной интеграции или частичного касания.
static void RunFrame(AActor* Body,TSharedPtr<FPlan> Plan,TSharedPtr<FMotionOrder> Order,double Dt)
{
    int Refused=0;
    for (int Attempt=0;Attempt<8 && Order && Plan && Plan->Running && Plan->Directed &&
        !Plan->AirBlocked && !Order->Reached && Plans.FindRef(Body)==Plan;++Attempt)
    {
        if (Plan->LastTime==Body->GetWorld()->GetTimeSeconds()) Dt=0.;
        if (Dt<=0. && Plan->Credit<=1.e-8) return;
        const double Available=Plan->Credit+Dt,Before=Plan->Simulated;
        const int Start=Plan->Cursor;
        const bool Advanced=Run(Body,*Plan,*Order,Dt);
        Dt=0.;
        if (Plans.FindRef(Body)==Plan)
        {
            if (Advanced)
            {
                if (Plan->Cursor>Start && Plan->Cursor==Plan->PublishGrip) return;
                // На редком кадре пройти несколько смен опоры. Между
                // ними Run проверяет фактическое касание и остаток времени.
                if (Plan->CatPath && Plan->CatPath->Pace.Num() && !Order->Reached &&
                    Plan->Cursor>Start && Plan->Credit>=.0002 && !Order->Reconsider) continue;
                if (Plan->CatPath && !Order->Reconsider && !Order->Reached &&
                    Leap::Cat::PaidLaunch(*Plan,Order->Target,Start)) continue;
                // Окно Coast короче кадра при частоте ниже 10 Гц. После
                // последнего подшага продолжить с фактическими импульсами.
                // При серии укороченных прогнозов остаток берёт прямой расчёт.
                if (!Plan->Coasting || Plan->Emergency || !Order->Recovering ||
                    !Order->Reconsider || Plan->Credit<1./240. || Plan->Simulated<=Before) return;
                if (!(Attempt<5 ? Recover(Body,*Plan) : EnterEmergency(Body,*Plan))) return;
            }
            else
            {
                Plan->Credit=FMath::Max(0.,Available-(Plan->Simulated-Before));
                if (!Plan->Live(Body,false)) { Plan->Stop(Body,-1); return; }
                if (Plan->Emergency)
                {
                    // В начале кадра могли пройти другие пачки. После отказа
                    // последней нельзя снова запустить Physics с той же позы.
                    // ResumeBank может сменить исполнителя внутри того же плана.
                    if (!Recover(Body,*Plan,false))
                    {
                        Order->Unreachable=true;
                        Order->Reconsider=false;
                        Plan->BlockedRevision=Conditions.FindChecked(Body).LoadRevision;
                        Refuse(Body,TEXT("Нет допустимого физического подшага"),Plan->Obstructed);
                        Plan->Stop(Body,-2);
                        return;
                    }
                }
                else if (!(Refused++==0 ? Recover(Body,*Plan) : EnterEmergency(Body,*Plan))) return;
            }
        }
        Plan=Plans.FindRef(Body);
        Order=Conditions.FindChecked(Body).Order;
    }
}
}

void TickMotions(UWorld* World,double Seconds)
{
    const auto Snapshot=Plans;
    for (const auto& Pair:Snapshot)
    {
        auto* Body=Pair.Key.Get();
        auto Plan=Pair.Value;
        if (!Body || Body->GetWorld()!=World || Plans.FindRef(Body)!=Plan) continue;
        if (!Plan->Running)
        {
            // После передачи управления другому исполнителю нельзя применять
            // ни движение, ни статические реакции от имени старой команды.
            if (!Flag(Body,"GaitActive") && !Flag(Body,"BodyShiftSaved") && !Plan->Deploying &&
                IndexOf(Body,"GaitCommandSerial")==Plan->Serial &&
                Body->GetActorTransform().Equals(Plan->Route[Plan->Cursor].Body,1.e-6))
            {
                const double Now=World->GetTimeSeconds();
                if (!Plan->Effort.Hands.Coupled || Plan->StrikeSlot>=0) continue;
                if (Plan->BlockedRevision && *Plan->BlockedRevision==Conditions.FindChecked(Body).LoadRevision)
                {
                    const auto& Held=Plan->Route[Plan->Cursor];
                    int K=0;
                    while (K<Held.Count() && (!Held.Loaded(K) || Plan->Current(Held.Foot(K)))) ++K;
                    if (K==Held.Count()) continue;
                }
                if (!Motion::InMotion(*Plan) && Motion::HoldUntil(*Plan,Now)) continue;
                if (Plan->LastTime==Now && Motion::Still(*Plan)) continue;
                if (Motion::Recover(Body,*Plan))
                    Motion::RunFrame(Body,Plans.FindRef(Body),Conditions.FindChecked(Body).Order,Seconds);
                else Plan->Stance(Body);
            }
            continue;
        }
        if (!Plan->Directed)
        {
            // Таймер навигатора может пропустить короткий кадр. Продолжить
            // его же команду после таймеров, если она ещё не учла это время.
            // В стойке при ожидании прогноза тоже нужны HoldUntil и реакции.
            // Маршруты с FMotionOrder обслуживаются своим владельцем.
            auto* Nav=Plan->Owner.Get();
            if (Plan->LastTime<World->GetTimeSeconds() && Nav && Plan->Target.IsValid() &&
                !Conditions.FindChecked(Body).Order && Plan->Effort.Hands.Coupled &&
                !Plan->Deploying && Plan->StrikeSlot<0 &&
                IndexOf(Body,"GaitCommandSerial")==Plan->Serial && Flag(Body,"GaitActive") &&
                Flag(Nav,"Active") && IndexOf(Nav,"Phase")==0 &&
                ObjectField<AActor>(Nav,"CommandHost")==Body && ObjectField<AActor>(Nav,"CommandGoal")==Plan->Target.Get())
                Invoke(Nav,"PumpNavigation");
            continue;
        }
        auto Order=Conditions.FindChecked(Body).Order;
        if (!Order) continue;
        // Сквозной ход уже обслужен очередью желаний. Остаток кадра
        // принимает следующий шаг, включая кадр последнего касания.
        if (Order->Navigator.IsValid() && Order->Method=="Stride" && !Order->Recovering) continue;
        if (Order->Recovering && Order->Reached && Order->Interrupted &&
            !Order->Navigator.IsValid() && !Order->Interrupted->Navigator.IsValid() &&
            Motion::Still(*Plan) && Motion::Balanced(*Plan) && Motion::Holds(Plan->Route[Plan->Cursor])>=3 &&
            Plan->Live(Body))
        {
            // Заново разрешить относительные цели и перебрать список по
            // приоритету. Истёкший срок не меняет параметры конца движения.
            auto Wish=Order->Interrupted;
            TSharedPtr<FPlan> Next;
            if (Motion::Select(*Plan,*Wish,Next))
            {
                Motion::Install(Body,Next,Wish);
                UE_LOG(LogTemp,Display,TEXT("Recovery: resumed wish %d via %s"),Wish->Selected,*Wish->Method.ToString());
                Plan=Next;
                Order=Wish;
            }
            else
            {
                Order->Interrupted.Reset();
                Order->Unreachable=true;
                Refuse(Body,TEXT("После восстановления нет безопасного пути к желанию"));
            }
        }
        if (Plan->AirBlocked)
        {
            if (!Plan->Live(Body,false)) { Plan->Stop(Body,-1); continue; }
            if (World->GetTimeSeconds()<Plan->RetryTime) continue;
        }
        bool TargetMoved=false;
        if (!Order->Recovering) for (const auto& Item:Order->Goals)
        {
            if (Item.Index!=Order->Selected || !Item.Relative) continue;
            FBeholderMotionGoal Now;
            if (!Item.World(Now) || !Now.Center.Equals(Order->Target.Center,.01) ||
                !Now.Orientation.Equals(Order->Target.Orientation,.01)) TargetMoved=Order->Reconsider=true;
        }
        if (Order->Reconsider || (Order->Reached && (!Plan->Live(Body) || Motion::InMotion(*Plan) ||
            !Plan->Dynamics.Velocity.IsNearlyZero() || !Plan->Dynamics.Omega.IsNearlyZero())))
        {
            if (!Plan->Live(Body,false)) { Plan->Stop(Body,-1); continue; }
            TSharedPtr<FPlan> Next;
            if (Order->Reconsider && !Order->Recovering && Motion::Select(*Plan,*Order,Next))
            {
                Motion::Install(Body,Next,Order);
                Plan=Next;
            }
            else
            {
                if (TargetMoved)
                    Remind(Body,EMoveLimit::NewGoal,TEXT("Привязанная цель изменилась. Вместо нового плана запрошено восстановление"));
                if (!Motion::Recover(Body,*Plan)) { Plan->Stop(Body,-2); continue; }
                Plan=Plans.FindRef(Body);
                Order=Conditions.FindChecked(Body).Order;
                if (!Plan->Directed && Plan->LastTime<World->GetTimeSeconds())
                {
                    // Таймер уже вызвал PumpNavigation в этом кадре, когда
                    // телом ещё управляла аварийная физика. Передать время
                    // первому интервалу торможения без повторного тика BP.
                    Math::AdvanceSurfaceGait(Plan->Owner.Get(),Body,Plan->Target.Get());
                    continue;
                }
            }
        }
        if (Order && Order->Reached && Plan->LastTime<World->GetTimeSeconds())
        {
            if (Motion::HoldBalance(*Plan,Seconds)) Plan->LastTime=World->GetTimeSeconds();
            else if (Motion::Recover(Body,*Plan))
            {
                Plan=Plans.FindRef(Body);
                Order=Conditions.FindChecked(Body).Order;
            }
        }
        Motion::RunFrame(Body,Plan,Order,Seconds);
    }
}
