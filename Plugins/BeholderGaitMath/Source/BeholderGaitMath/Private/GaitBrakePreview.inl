// Внутри Motion::Leap::Cat. Сокращение уже принятой прямой. В фоне
// решаем только числа, захваты и проход по сцене проверяем на игровом потоке.
static bool BrakeInput(const FPlan& Live,const FGoal& Goal,GaitPounce::FRequest& R)
{
    const auto& Old=*Live.CatPath;
    const auto& Status=Conditions.FindChecked(Live.Host);
    if (!Status.Order || Status.Order->Reached || !Status.Suppressed || Live.Route[Live.Cursor].Missing ||
        !Goal.Velocity.IsZero() || !Goal.AngularVelocity.IsZero() ||
        Status.Order->Target.WalkOnly!=Goal.WalkOnly || Status.Order->Target.CruiseSpeed!=Goal.CruiseSpeed ||
        !Goal.Orientation.Quaternion().Equals(Old.Frame,1.e-6) || Live.ForceRate()!=3500.) return false;
    R.Rate=Live.ForceRate();
    R.Limit=Live.SpinLimit();
    R.Goal=Old.Frame.UnrotateVector(Goal.Center-Old.Origin)*.01;
    R.Course[0]=FVector::ForwardVector;
    R.Face=FQuat::Identity;
    R.Cruise=Goal.CruiseSpeed*.01;
    R.WalkOnly=Goal.WalkOnly;
    for (int K=0;K<4;++K)
    {
        R.Strength[K]=Status.Health[2*K];
        if (R.Strength[K]<=0.) return false;
    }
    return true;
}

static TSharedPtr<GaitPounce::FPath> BrakePath(const GaitPounce::FPath& Old,int At,
    const GaitPounce::FRequest& Request,int& Keep)
{
    GaitPounce::FResult Brake;
    if (!GaitPounce::Shorten(Old,At,Request,Keep,Brake)) return nullptr;
    auto Path=MakeShared<GaitPounce::FPath>();
    Path->Pattern=Old.Pattern;
    Path->Frame=Old.Frame;
    Path->Origin=Old.Origin;
    for (int K=0;K<4;++K) Path->Down[K]=Old.Down[K];
    Path->Steps.Append(Old.Steps.GetData(),Keep);
    Path->Pace.Append(Old.Pace.GetData(),Keep);
    Path->Steps.Append(MoveTemp(Brake.Steps));
    Path->Pace.Append(MoveTemp(Brake.Pace));
    for (const auto& S:Path->Steps) Path->Seconds+=S.Dt;
    Path->Peak=Brake.Peak;
    Path->PeakRate=Brake.PeakRate;
    Path->Reserve=Brake.Reserve;
    Path->Residual=Brake.Residual;
    return Path;
}

struct FBrakePreview : FRouteCheck
{
    struct FBranch
    {
        TSharedPtr<GaitPounce::FPath> Plan;
        int Prefix=0;
    };
    TFuture<FBranch> Job;
    int Base=0,Keep=0;

    static int PrepareNext(FPlan& Live,const FGoal& Goal)
    {
        auto& Pending=Live.BrakePreview;
        const auto Data=MakeShared<FInput>();
        if (!BrakeInput(Live,Goal,Data->Request)) return -1;
        const auto Now=CurrentSlice(Live);
        const uint32 Revision=Conditions.FindChecked(Live.Host).LoadRevision;
        if (!Pending || Pending->Input->Request.Goal!=Data->Request.Goal || Revision!=Pending->Revision)
        {
            // Не забивать очередь расчётами при непрерывном движении цели.
            if (Pending && Pending->Job.IsValid() && !Pending->Job.IsReady()) return 0;
            Pending=MakeShared<FBrakePreview>();
            Pending->Revision=Revision;
            Pending->Input=Data;
            Pending->Job=Async(EAsyncExecution::ThreadPool,[Old=Live.CatPath,Data,At=Now.Step]()
            {
                FBranch Result;
                Result.Plan=BrakePath(*Old,At,Data->Request,Result.Prefix);
                return Result;
            });
            return 0;
        }
        auto& B=*Pending;
        if (B.Job.IsValid())
        {
            if (!B.Job.IsReady()) return 0;
            auto Branch=B.Job.Consume();
            B.Keep=Branch.Prefix;
            B.Path=MoveTemp(Branch.Plan);
            if (!B.Path || Now.Step>=B.Keep) return -1;
            B.Base=Live.Cursor;
            B.Candidate=From(Live);
            if (!B.Candidate) return -1;
            B.Candidate->FootDrive=true;
            if (!Route(*B.Candidate,B.Path.ToSharedRef(),B.Input->Request,B.Input->Seed,true,&Live,B.Keep))
            {
                B.Candidate.Reset();
                return -1;
            }
            return 0;
        }
        if (!B.Candidate || Now.Step>=B.Keep) return -1;
        if (B.Done) return B.Scene(Live) ? 1 : -1;
        if (!B.CheckPortion()) return 0;
        return B.Done ? 1 : -1;
    }

    bool Take(const FPlan& Live,FPlan& P,TOptional<FWindowScore>& Out)
    {
        const auto Now=CurrentSlice(Live);
        const int Skip=Live.Cursor-Base;
        if (!Done || !Candidate || Skip<0 || Now.Step>=Keep || !Scene(P) || !Live.Live(P.Host.Get()) ||
            !Live.Route.IsValidIndex(Live.Cursor+1) || !Candidate->Route.IsValidIndex(Skip+1) ||
            Path->Slices[Skip+1].Step>=Keep || !P.Effort.Impacts.IsEmpty()) return false;
        for (const auto& Catch:Catches) if (!P.Current(Catch)) return false;
        // При расчёте корпус продолжал двигаться по общему началу. Первым
        // должен стать остаток текущего интервала, включая разрез внутри него.
        auto& Trial=*Candidate;
        for (int J=1;J<=Skip;++J)
            for (int K=0;K<4;++K)
                if (Trial.Route[J].Loaded(K)!=Trial.Route[J-1].Loaded(K)) --Score.Changes;
        Begin(P);
        P.CatWork=Live.CatWork;
        P.CatPath=Path;
        P.Route[0].Ballistic=Live.Route[Live.Cursor].Ballistic;
        Trial.Route.RemoveAt(0,Skip,EAllowShrinking::No);
        Trial.RatesOfBody.RemoveAt(0,Skip,EAllowShrinking::No);
        Path->Slices.RemoveAt(0,Skip,EAllowShrinking::No);
        Path->Slices[0]=Now;
        Trial.Route[0]=P.Route[0];
        Trial.Route[1].Seconds=Live.Route[Live.Cursor+1].Seconds;
        Trial.RatesOfBody[0]=P.RatesOfBody[0];
        P.Route=MoveTemp(Trial.Route);
        P.RatesOfBody=MoveTemp(Trial.RatesOfBody);
        for (const auto& Catch:Trial.BoundWindows)
        {
            if (Catch.Landing<=Skip) continue;
            const int Land=Catch.Landing-Skip;
            P.BoundWindows.Add({FMath::Max(0,Catch.Launch-Skip),Land,Land,Land});
        }
        Candidate.Reset();
        auto State=P.Dynamics;
        auto Effort=P.Effort;
        FSweepBatch Batch;
        if (!P.Clear(P.Route[0],P.Route[1],Batch,true) || !P.Integrate(1,State,Effort)) return false;
        P.End=P.Route.Last().Body;
        P.Checked=P.TimedThrough=P.Route.Num()-1;
        P.TimedForceRate=P.ForceRate();
        Score.Time=Path->Seconds-Now.Elapsed;
        Out=Score;
        UE_LOG(LogTemp,Display,TEXT("Stride brake forecast matched skip %d step %d u %.9f"),Skip,Now.Step,Now.Until);
        return true;
    }
};
