// Внутри Motion. Расчёт до конца желания включает все промежуточные
// захваты и проверенное торможение. До приёмки остаётся исходный план.
namespace GroundFlow
{
using namespace Leap::Cat;

// После возврата опоры центр уже может совпасть с целью, а ориентация
// ещё нет. В этой точке PlanSurface не строит новый шаг. Повернуться
// на действующих захватах с настоящими разгоном и торможением.
static TSharedPtr<FPlan> Align(const FPlan& Source,FGoal Goal,AActor* Nav,AActor* Marker)
{
    const auto& D=Source.Dynamics;
    const auto& S=Source.Route[Source.Cursor];
    if (!D.Center.Equals(Goal.Center,.1) || !Goal.Velocity.IsZero() || !Goal.AngularVelocity.IsZero() ||
        D.Orientation.Equals(Goal.Orientation.Quaternion(),.0001) || !Still(Source) || !Balanced(Source) ||
        S.Count()!=4 || Holds(S)!=4 || S.Missing || S.Drop || !S.SupportNormal.IsZero() ||
        Source.MovingDeck || FacingRequests.Contains(Source.Host) || !Source.Traffic ||
        !Source.Traffic->Moving.IsEmpty() || !Source.Effort.Impacts.IsEmpty()) return nullptr;
    const auto Angle=D.Orientation.AngularDistance(Goal.Orientation.Quaternion());
    if (Angle>FMath::DegreesToRadians(1.)) return nullptr;
    auto P=From(Source);
    if (!P || P->Assist) return nullptr;
    P->Owner=Nav;
    P->Target=Marker;
    P->Intent=Marker->GetActorTransform();
    P->Pace=P->RequestedPace=IndexOf(Nav,"Pace");
    P->Tempo=GaitDrive::MovementRate(P->Host.Get(),Nav);
    Goal.Seconds=.05;
    if (!Track(*P,Goal,false)) return nullptr;
    P->Directed=false;
    P->Flow=true;
    for (int K=0;K<4;++K) P->Goals[K]=S.Feet[K];
    UE_LOG(LogTemp,Display,TEXT("Ground align %.8f deg on four grips at %s time %.6f"),
        FMath::RadiansToDegrees(Angle),*D.Center.ToString(),Duration(*P));
    return P;
}

static bool Eligible(const FPlan& P,const FGoal& Goal,AActor* Nav,bool Regrouped=false)
{
    const int Mode=IndexOf(Nav,"Pace");
    const auto Delta=Goal.Center-P.Dynamics.Center;
    // На малом темпе после перехвата разнесённые захваты могут не
    // допускать обычный первый шаг. Рассчитать одиночные переносы
    // сразу до остановки, сохраняя не менее трёх опор.
    const bool Single=Regrouped && (Mode==1 || Mode==2) && Delta.Size2D()<=165. && Goal.Velocity.IsZero();
    return (!Mode || Mode==3 || Mode==4 || Single) && !Goal.CruiseSpeed &&
        (Goal.Velocity.IsZero() || (Delta.Size2D()>=400. &&
        Goal.Velocity.GetSafeNormal().Equals(Delta.GetSafeNormal2D(),1.e-8))) &&
        Goal.AngularVelocity.IsZero() && Delta.Size2D()>=1. && Delta.Size2D()<=1600. &&
        FMath::Abs(Delta.Z)<=.1 && P.Dynamics.Orientation.GetAxisZ().Z>.99999 &&
        (Delta.GetSafeNormal2D()|Goal.Orientation.Vector())>=GaitPounce::SurfaceFacing &&
        !P.MovingDeck && !FacingRequests.Contains(P.Host) && IsTelekinesisSuppressed(P.Host.Get()) &&
        P.Traffic && P.Traffic->Moving.IsEmpty() && P.Effort.Hands.Coupled &&
        P.Effort.Impacts.IsEmpty() && !P.Effort.Field.Spent && Still(P) && Balanced(P);
}

static FGoal Pace(FGoal Goal,AActor* Nav)
{
    const int Mode=IndexOf(Nav,"Pace");
    Goal.WalkOnly=Mode>=1 && Mode<=3;
    Goal.CruiseSpeed=Goal.WalkOnly ? 200. : 240.;
    return Goal;
}

static TSharedPtr<FPreview> Forecast(const FPlan& P,const FGoal& Goal)
{
    const auto& S=P.Route[P.Cursor];
    if (S.Count()!=4 || S.Drop || S.Missing || S.Swing>=0 || S.Partner>=0 ||
        !S.SupportNormal.IsZero() || Holds(S)!=4) return nullptr;
    for (const auto& A:S.Feet)
        if (A.Contoured || A.Normal.Z<.999999 || A.SplitGrip() || !P.Current(A) ||
            (A.Grip && Algo::AnyOf(A.Claws,[](const FPatch& Tip)
                { return Tip.Grip<=0. || Tip.Normal.Z<.999999; }))) return nullptr;
    // Не заменять подвес над разрывом, порог или обход прямой по воздуху.
    const auto Delta=Goal.Center-P.Dynamics.Center;
    const int N=FMath::CeilToInt(Delta.Size2D()/20.);
    const auto Up=FVector::UpVector;
    for (int I=0;I<=N;++I)
    {
        const auto Floor=Goal.Center-Delta*(double(I)/N)-Up*105.;
        FPatch Test;
        if (!P.Probe(Floor+Up,Floor-Up,Test) || Test.Normal.Z<.999999 ||
            Test.Component->ComponentHasTag("BeholderCarrier")) return nullptr;
    }
    const auto Input=MakeShared<FInput>();
    if (!Prepare(P,Goal,*Input,true))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Ground placement refused at %s for %s"),
            *P.Dynamics.Center.ToString(),*Goal.Center.ToString());
        return nullptr;
    }
    auto Pending=MakeShared<FPreview>();
    Pending->Input=Input;
    if (UE_LOG_ACTIVE(LogTemp,Verbose))
    {
        const auto& R=Input->Request;
        for (int K=0;K<4;++K)
        {
            const auto& A=R.Start.Hand[K];
            const auto& B=R.ExitHand[K];
            const auto& F=R.Drive[K];
            UE_LOG(LogTemp,Verbose,TEXT("Ground grip %d %.9f %.9f %.9f -> %.9f %.9f %.9f drive %.9f %.9f %.9f"),
                2*K,A.X,A.Y,A.Z,B.X,B.Y,B.Z,F.X,F.Y,F.Z);
            UE_LOG(LogTemp,Verbose,TEXT("Ground toes %d %.9f %.9f"),2*K,R.ToeBack[K],R.ToeFront[K]);
        }
        for (int Side=0;Side<2;++Side)
            for (int J=0;J<R.Seams[Side].Num();++J)
                UE_LOG(LogTemp,Verbose,TEXT("Ground edge %d %.9f levels %.9f %.9f"),Side,
                    R.Seams[Side][J],R.Levels[Side][J],R.Levels[Side][J+1]);
    }
    for (int I=0;I<Input->Trials.Num();++I)
        Pending->Jobs.Add(Async(EAsyncExecution::ThreadPool,[Input,I](){ return Input->Solve(I); }));
    UE_LOG(LogTemp,Verbose,TEXT("Ground preview at %s distance %.6f keep %d recent %d yaw %.9f %.9f dz %.9f"),
        *P.Dynamics.Center.ToString(),Delta.Size2D(),Input->Request.Keep,Input->Request.Recent,
        Input->Request.Start.Q.Rotator().Yaw,Input->Request.Face.Rotator().Yaw,-Delta.Z*.01);
    return Pending;
}

// Обязательный контакт должен увидеть и владелец желания, даже если весь
// период опоры короче кадра. Касание с нулевой реакцией не подходит.
static bool CheckSupport(FPlan& P,const FMotionOrder& Order)
{
    auto* Required=Order.RequiredSupport.Get();
    if (!Required || !Required->GetActorEnableCollision()) return true;
    const auto& Path=*P.CatPath;
    for (int J=1;J<P.Route.Num();++J)
    {
        const auto& S=P.Route[J];
        if (Holds(S)!=4 || ((P.Center(S)-Order.RequiredFrom)|Path.Frame.GetAxisX())<=0.) continue;
        const auto Slice=Path.Slices[J];
        const auto& Step=Path.Steps[Slice.Step];
        for (int K=0;K<4;++K)
        {
            const auto& Foot=S.Foot(K);
            if (!Step.Held(K) || !Foot.Component.IsValid() || Foot.Component->GetOwner()!=Required ||
                Foot.SplitGrip() || Step.Reaction(K,Slice.Until).Z<=HeadWeight) continue;
            const auto Pose=Step.At(Slice.Until);
            if (S.Up().Z<.98 || Step.Ledger(Pose,Slice.Until).Stored>1.e-6) return false;
            P.PublishGrip=J;
            UE_LOG(LogTemp,Display,TEXT("Ground contact slot %d at %s under %.3f N"),2*K,
                *P.Center(S).ToString(),Step.Reaction(K,Slice.Until).Z);
            return true;
        }
    }
    return false;
}

static TSharedPtr<FPlan> Take(const FPlan& Source,FMotionOrder& Order,const FGoal& Goal,AActor* Nav,AActor* Marker)
{
    auto Preview=MoveTemp(Order.GroundPreview);
    if (!Eligible(Source,Goal,Nav,Order.Regrouped) || (!Goal.Velocity.IsZero() && !Order.Preview))
        return nullptr;
    const auto Target=Pace(Goal,Nav);
    if (!Preview) Preview=Forecast(Source,Target);
    if (!Preview) return nullptr;
    if (!Preview->Ready())
    {
        Order.GroundPreview=MoveTemp(Preview);
        return nullptr;
    }
    auto P=MoveTemp(Preview->EdgeApproach);
    if (!P)
    {
        P=From(Source);
        if (!P || P->Assist) return nullptr;
        P->Owner=Nav;
        P->Target=Marker;
        P->Intent=Marker->GetActorTransform();
        P->Tempo=GaitDrive::MovementRate(P->Host.Get(),Nav);
        P->Pace=P->RequestedPace=IndexOf(Nav,"Pace");
        P->Traffic->Observe(Nav->GetWorld(),P->Dynamics.Center,P->BoundsQuery);
        if (!P->Traffic->Moving.IsEmpty()) return nullptr;
        P->FootDrive=true;
        P->PouncePreview=Preview;
        TOptional<FWindowScore> Score;
        const int Pivot=Preview->Input->Request.FirstPivot;
        if (!Build(*P,Target,Score,nullptr,true,[&](FPlan& Candidate)
            {return !Candidate.Route.Last().Repeated(Pivot) && CheckSupport(Candidate,Order);})) return nullptr;
        P->Flow=true;
        for (int K=0;K<4;++K) P->Goals[K]=P->Route.Last().Feet[K];
    }
    if (!Goal.Velocity.IsZero() && FMath::Abs(Order.Preview->Center.Z-Goal.Center.Z)>=32.)
    {
        // Нельзя выдать быстрый подход до подтверждения принимающей дуги.
        // Расчёт идёт порциями в исходной стойке. В момент передачи самого
        // ребра AcceptEdge ещё раз сравнит вход с фактическим концом шага.
        if (P->Serial!=Source.Serial || P->Owner!=Nav || P->Target!=Marker ||
            !Marker->GetActorTransform().Equals(P->Intent,.001) ||
            P->Tempo!=GaitDrive::MovementRate(P->Host.Get(),Nav) || P->RequestedPace!=IndexOf(Nav,"Pace") ||
            !SameClockEntry(P->Dynamics,P->Effort,Source)) return nullptr;
        if (!P->TriedNextEdge)
        {
            P->FinalSpeed=FSpeed{Goal.Velocity,Goal.AngularVelocity};
            FPlan::FArrival Exit{P->Dynamics,P->Effort,P->Checked};
            for (int J=1;J<=Exit.Through;++J)
                if (!P->Integrate(J,Exit.State,Exit.Loads)) return nullptr;
            ForecastEdge(*P,&Exit,Source.Serial+1);
        }
        else ForecastEdge(*P,nullptr,Source.Serial+1);
        auto Edge=P->NextEdge;
        if (!Edge || !Edge->ClockTask || !Edge->PairEdges || Edge->ShortRunup) return nullptr;
        const auto& Task=*Edge->ClockTask;
        if (Task.Stroke.IsValid() || (Task.Job.IsValid() && (!Task.Job.IsReady() || Edge->Checked+1<Edge->Route.Num())))
        {
            Preview->EdgeApproach=MoveTemp(P);
            Order.GroundPreview=MoveTemp(Preview);
            return nullptr;
        }
        FInput Actual;
        if (!Task.Job.IsValid() || !Task.Job.Get() || !Task.Current(*Edge) ||
            !Edge->SupportsCurrent(&Edge->Route[0]) || !P->SupportsCurrent(&P->Route[0]) ||
            !Prepare(Source,Target,Actual,true) || !Preview->Input->Matches(Actual) ||
            !CheckSupport(*P,Order) || !Validate(*P)) return nullptr;
        P->Simulated=Source.Simulated;
        P->Impulse=Source.Impulse;
        P->AngularImpulse=Source.AngularImpulse;
        P->Credit=Source.Credit;
        UE_LOG(LogTemp,Verbose,TEXT("Stride to edge ready %d/%d at %s"),P->Checked,Edge->Checked,*P->End.GetLocation().ToString());
    }
    else if (!Goal.Velocity.IsZero() && !ReceiveStride(P,Goal)) return nullptr;
    UE_LOG(LogTemp,Display,TEXT("Ground stride wish %d from %s to %s time %.4f force rate %.4f"),
        Order.Selected+1,*P->Dynamics.Center.ToString(),*Goal.Center.ToString(),P->CatPath->Seconds,P->CatPath->PeakRate);
    return P;
}
}
