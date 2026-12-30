// Внутри Motion::Leap. Плоский толчок задаёт начальное приближение.
// В маршрут попадают только проверенные интервалы четырёхлапой модели.
namespace Cat
{
struct FPhase { int Count; double Seconds; };
struct FSetting { int Pair,From,To; double Travel,Stiffness,Resistance; };
struct FDrive
{
    double RearX,RearZ,FrontX,FrontZ;
    double Impulse[3];
    FVector At(int Pair) const { return Pair ? FVector(FrontX,0.,FrontZ) : FVector(RearX,0.,RearZ); }
};
struct FControl
{
    TConstArrayView<FPhase> Timing;
    TConstArrayView<FSetting> Support;
    TConstArrayView<FDrive> Drive;
    double Unload;
};

#include "GaitCatDrive.inl"

static bool Initial(const FControl& Control,const GaitCat::FStance& Stance,GaitPounce::FSeed& Seed)
{
    using namespace GaitCat;
    FBody Body;
    Body.G=FVector::UpVector*(Stance.Z+Offset);
    Body.Hand[0]=Stance.Contact(false,1.);
    Body.Hand[1]=Stance.Contact(true,1.);
    Body.Speed[0]=Body.Speed[1]=FVector::ZeroVector;
    Seed.Unload=Control.Unload;
    Seed.Nodes.Reserve(Control.Drive.Num());
    FRegulator Regulator;
    double Time=0.;
    int Node=0;
    auto Record=[&]()
    {
        auto& Point=Seed.Nodes.AddDefaulted_GetRef();
        Point.Time=Time;
        Point.Pose=Body;
        for (int K=0;K<2;++K) Point.Drive[K]=Control.Drive[Node].At(K);
    };
    Record();
    for (int Phase=0;Phase<Control.Timing.Num();++Phase)
    {
        const auto Timing=Control.Timing[Phase];
        const int Stage=Phase%4;
        if (Stage==1) Seed.Arcs.Add({Node,0,0,0});
        if (Stage==2) Seed.Arcs.Last().Lift=Node;
        if (Stage==3) Seed.Arcs.Last().Touch=Node;
        if (Stage==0 && Phase) Seed.Arcs.Last().Land=Node;
        for (int N=0;N<Timing.Count;++N)
        {
            FStep Step;
            Step.Start=Body;
            Step.Dt=Timing.Seconds/Timing.Count;
            Step.Hold[0]=Stage<2;
            Step.Hold[1]=Stage==0 || Stage==3;
            if (Stage==2 && !N && !Step.Catch()) return false;
            for (int K=0;K<2;++K)
            {
                Step.Drive[K]=Control.Drive[Node].At(K);
                Step.Change[K]=Control.Drive[Node+1].At(K)-Step.Drive[K];
            }
            for (const auto& Law:Control.Support)
            {
                if (Node<Law.From || Node+1>=Law.To) continue;
                const int K=Law.Pair;
                auto& Setting=Seed.Laws[K ? (Phase+1)/4 : Phase/4][K];
                if (Node==Law.From) Setting={Body.Span(K).Size()-Law.Travel,Law.Stiffness,Law.Resistance};
                const double Left=double(Law.To-Node-1)/(Law.To-Law.From);
                const double Scale=K || Law.To==Control.Drive.Num()-1 ?
                    FMath::Min(1.,FMath::Square(Left/Seed.Unload)) : 1.;
                Step.Spring[K]={Setting.Rest,Law.Stiffness*Scale,Law.Resistance*Scale};
            }
            const auto& Target=Control.Drive[Node].Impulse;
            if (!Regulator.Advance(Step,Body,FVector(Target[0],Target[1],Target[2]),
                Stage<2 && N+1==Timing.Count,3500.)) return false;
            Time+=Step.Dt;
            ++Node;
            Record();
        }
    }
    return Node+1==Control.Drive.Num();
}

static bool Route(FPlan& P,const TSharedRef<GaitPounce::FPath>& Path,
    const GaitPounce::FRequest& Request,const GaitPounce::FSeed& Seed)
{
    Begin(P);
    P.BoundWindows.Reset();
    P.CatPath=Path;
    Path->Slices.Add({INDEX_NONE,0.});
    int Launch=0,Land=0,Arc=0;
    enum class EStroke { Start, Compress, Extend };
    EStroke Stroke=EStroke::Start;
    for (int I=0;I<Path->Steps.Num();++I)
    {
        const auto& Step=Path->Steps[I];
        const int Next=I+1<Path->Steps.Num() ? Path->Steps[I+1].Mask : 15;
        const int Touch=Next & ~Step.Mask;
        const int Pieces=FMath::CeilToInt(Step.Dt*120.);
        if (I && !Path->Steps[I-1].Mask && Step.Mask) Stroke=EStroke::Start;
        for (int Part=1;Part<=Pieces;++Part)
        {
            const bool Last=Part==Pieces;
            const double U=double(Part)/Pieces;
            const auto Here=Step.At(U);
            const auto Speed=Here.Velocity();
            constexpr double Epsilon=1.e-5;
            const bool Down=Speed.Z< -Epsilon,Up=Speed.Z>Epsilon;
            const auto Axis=Request.Course[Arc];
            if ((Speed|Axis)<-Epsilon || (Here.Travel()|Axis)<-Epsilon ||
                (Step.Mask && ((Up && Stroke==EStroke::Start) || (Down && Stroke==EStroke::Extend))))
            {
                UE_LOG(LogTemp,Display,TEXT("Bound reversal %d:%d velocity %s"),I,Part,*Speed.ToString());
                return false;
            }
            if (Step.Mask && (Down || Up)) Stroke=Down ? EStroke::Compress : EStroke::Extend;
            auto S=P.Route.Last();
            S.Seconds=Step.Dt/Pieces;
            S.Ballistic=!Step.Mask;
            S.OpenBeforeLoad=Last && (Step.Mask!=Next || I+1==Path->Steps.Num());
            for (int K=0;K<4;++K)
            {
                if (Step.Held(K)) continue;
                auto& Foot=S.Feet[K];
                Foot.Tripod=false;
                if (!Last || !(Touch&(1<<K))) continue;
                auto Aim=Foot;
                Aim.Rotation=Path->Down[K];
                if (!Here.Speed[K].IsNearlyZero(1.e-7) ||
                    !P.CatSite(Aim,Path->World(Here.Hand[K]),Foot))
                {
                    UE_LOG(LogTemp,Display,TEXT("Bound missed site %d slot %d at %s"),I,2*K,*Here.Hand[K].ToString());
                    return false;
                }
            }
            if (!P.CatShape(S,Here))
            {
                UE_LOG(LogTemp,Display,TEXT("Bound reach %d:%d"),I,Part);
                return false;
            }
            const auto State=Path->State(Here);
            P.RatesOfBody.Add({State.Velocity,State.Omega});
            P.Route.Add(MoveTemp(S));
            Path->Slices.Add({I,U});
        }
        const auto& Window=Seed.Arcs[Arc];
        if (I+1==Window.Lift) Launch=P.Route.Num()-1;
        if (I+1==Window.Touch) Land=P.Route.Num()-1;
        if (I+1==Window.Land)
        {
            P.BoundWindows.Add({Launch,Land,P.Route.Num()-1,P.Route.Num()-1});
            if (Arc+1<Seed.Arcs.Num()) ++Arc;
        }
    }
    const auto End=Path->Steps.Last().At(1.);
    return Stroke==EStroke::Extend && End.Center().Equals(Request.Goal,1.e-6) &&
        End.Q.Equals(Request.Face,1.e-8) && End.Velocity().IsNearlyZero(1.e-9) &&
        End.Omega().IsNearlyZero(1.e-9) && P.PrepareDynamics(P.Route.Num()-1) && Validate(P);
}

struct FTrial { int Pattern; double Height; };
struct FInput
{
    GaitPounce::FRequest Request;
    GaitPounce::FSeed Seed;
    FVector Origin;
    FQuat Frame=FQuat::Identity;
    TArray<FTrial> Trials;

    TSharedPtr<GaitPounce::FPath> Solve(int I) const
    {
        auto Path=MakeShared<GaitPounce::FPath>();
        Path->Frame=Frame;
        Path->Origin=Origin;
        if (!GaitPounce::Solve(Request,Seed,Trials[I].Pattern,Trials[I].Height,*Path)) return nullptr;
        return Path;
    }

    bool Matches(const FInput& Other) const
    {
        const auto& A=Request;
        const auto& B=Other.Request;
        if (!Origin.Equals(Other.Origin,1.e-7) || !Frame.Equals(Other.Frame,1.e-10) ||
            !A.Start.G.Equals(B.Start.G,1.e-9) || !A.Start.Q.Equals(B.Start.Q,1.e-10) ||
            !A.Goal.Equals(B.Goal,1.e-9) || !A.Face.Equals(B.Face,1.e-10) ||
            A.Rate!=B.Rate || A.Limit!=B.Limit || A.MinAir!=B.MinAir || A.MinApex!=B.MinApex ||
            A.LastAir!=B.LastAir || A.NearEdge!=B.NearEdge || A.FarEdge!=B.FarEdge ||
            A.Ridges.Num()!=B.Ridges.Num() || Seed.Arcs.Num()!=Other.Seed.Arcs.Num()) return false;
        for (int J=0;J<Seed.Arcs.Num();++J)
            if (!A.Course[J].Equals(B.Course[J],1.e-10)) return false;
        for (int I=0;I<A.Ridges.Num();++I)
            if (A.Ridges[I].From!=B.Ridges[I].From || A.Ridges[I].To!=B.Ridges[I].To ||
                A.Ridges[I].Top!=B.Ridges[I].Top) return false;
        for (int K=0;K<4;++K)
            if (A.Strength[K]!=B.Strength[K] || !A.Start.Hand[K].Equals(B.Start.Hand[K],1.e-9) ||
                !A.Drive[K].Equals(B.Drive[K],1.e-8)) return false;
        return true;
    }
};

static bool Prepare(FPlan& P,const FGoal& Goal,FInput& Input)
{
    if ((Goal.Bounds!=1 && Goal.Bounds!=3) || P.ForceRate()!=3500. ||
        (!Goal.FlightDirections.IsEmpty() && Goal.FlightDirections.Num()!=Goal.Bounds) ||
        !(Goal.FlightDistance>=0. && Goal.FlightDistance<=600.) ||
        !(Goal.LastFlightDistance>=0. && Goal.LastFlightDistance<=600.) ||
        !(Goal.FlightHeight>=0. && Goal.FlightHeight<=500.)) return false;
    const auto& Start=P.Deploying ? P.Route.Last() : P.Route[P.Cursor];
    const auto Center=P.Center(Start);
    const auto Delta=Goal.Center-Center;
    auto& Request=Input.Request;
    auto& Frame=Input.Frame;
    for (int J=0;J<Goal.Bounds;++J)
    {
        const auto Direction=Goal.FlightDirections.IsEmpty() ? Delta : Goal.FlightDirections[J];
        if (Direction.ContainsNaN() || Direction.Size2D()<1.e-5) return false;
        const auto Axis=Direction.GetSafeNormal2D();
        if (!J) Frame=Axis.ToOrientationQuat();
        Request.Course[J]=Frame.UnrotateVector(Axis);
    }
    const auto Origin=Input.Origin=FVector(Center.X,Center.Y,Start.Feet[0].Point.Z);
    auto Local=[&](FVector V){return Frame.UnrotateVector(V-Origin)*.01;};
    Request.Start.Q=(Frame.Inverse()*Start.Body.GetRotation()).GetNormalized();
    Request.Start.G=Local(Center)+Request.Start.Bias();
    Request.Face=(Frame.Inverse()*Goal.Orientation.Quaternion()).GetNormalized();
    Request.Goal=Local(Goal.Center);
    Request.Rate=P.ForceRate();
    Request.Limit=P.SpinLimit();
    Request.MinAir=Goal.FlightDistance*.01;
    Request.LastAir=Goal.LastFlightDistance*.01;
    Request.MinApex=Goal.FlightHeight*.01;
    const auto& Status=Conditions.FindChecked(P.Host);
    for (int K=0;K<8;++K)
    {
        const auto Socket=(P.Roots[FSample::Slot(K)]*Start.Body).GetLocation();
        if (!Request.Start.Socket(K).Equals(Local(Socket),1.e-6)) return false;
        if (K>=4) continue;
        Request.Start.Hand[K]=Local(P.HandAt(Start,K));
        Request.Start.Speed[K]=FVector::ZeroVector;
        // В конце развёртывания стенд поровну передаёт вес четвёрке.
        // Пуск возможен только после сверки с реальным приводом в стойке.
        Request.Drive[K]=P.Deploying ? FVector::UpVector*(GaitCat::Group*Gravity*.25) :
            Frame.UnrotateVector(P.Effort.Drive(K));
        Request.Strength[K]=Status.Health[2*K];
        if (Request.Strength[K]<=0. || FMath::Abs(Request.Start.Hand[K].Z-GaitCat::Height)>.00001) return false;
    }
    // Просмотр коридора перед выбором высоты. Полная проверка всех
    // секций, кончиков и шара обязательна и при отсутствии попаданий.
    const bool FromStance=Goal.Bounds==1 && Request.Start.Center().Z<1.5;
    const bool FindGap=FromStance || Request.LastAir>0. || Request.MinAir>3.01;
    const double Spacing=Request.Goal.X/(32*Goal.Bounds);
    bool OverGap=false;
    double Lip=0.;
    for (int N=1;N<32*Goal.Bounds;++N)
    {
        const auto At=Origin+Frame.RotateVector(Request.Goal.GetSafeNormal2D())*
            (N*Request.Goal.Size2D()*100./(32*Goal.Bounds));
        FPatch Hit;
        const bool Found=P.Probe(At+FVector::UpVector*510.,At-FVector::UpVector*5.,Hit);
        if (FindGap && Found==OverGap)
        {
            // Уточнить обе кромки между соседними лучами. При разбеге
            // предыдущие посадки должны остаться на ближнем берегу.
            const auto Step=(At-Origin)/double(N);
            auto Left=At-Step,Right=At;
            for (int Pass=0;Pass<14;++Pass)
            {
                const auto Mid=(Left+Right)*.5;
                FPatch Test;
                if (P.Probe(Mid+FVector::UpVector*510.,Mid-FVector::UpVector*5.,Test)==Found) Right=Mid;
                else Left=Mid;
            }
            OverGap=!Found;
            if (OverGap) Lip=Local(Left).X;
            else
            {
                Request.NearEdge=Lip;
                Request.FarEdge=Local(Right).X;
            }
        }
        if (!Found) continue;
        const auto H=Local(Hit.Point);
        if (H.Z>.05)
        {
            // Место требуется и для кистей под шаром. При высоком пороге
            // выбирать траекторию по нему, а не только поджимать лапы.
            if (Goal.Bounds==1) Request.MinApex=FMath::Max(Request.MinApex,H.Z+1.25);
            const double Half=FMath::Abs(Spacing)*.65;
            if (Request.Ridges.Num() && Request.Ridges.Last().To>=H.X-Half)
            {
                auto& Ridge=Request.Ridges.Last();
                Ridge.To=H.X+Half;
                Ridge.Top=FMath::Max(Ridge.Top,H.Z);
            }
            else Request.Ridges.Add({H.X-Half,H.X+Half,H.Z});
        }
        else if (!FindGap && Goal.Bounds==1 && Request.MinAir>0. && H.X>Request.Goal.X*.5 && Request.FarEdge==0.)
            Request.FarEdge=H.X;
    }
    if (Request.MinApex>4.5 || OverGap) return false;
    const auto& Control=FromStance ? Standing : Goal.Bounds==1 ? Crossing : Series;
    if (!Initial(Control,FromStance ? GaitCat::Normal : GaitCat::Raised,Input.Seed)) return false;
    auto& Trials=Input.Trials;
    Trials={{0,0.},{0,Goal.Bounds==1 ? .055 : .005}};
    // На больших пролётах начать поиск также с более длинной безопорной
    // фазы. Меняется только приближение, длительность выбирает решатель.
    if (Request.LastAir>0.) Trials={{0,.015},{0,.035},{0,.075}};
    else if (Request.MinAir>=4.) Trials={{0,.07},{0,.08}};
    const auto LocalTravel=Request.Start.Q.UnrotateVector(Request.Course[0]);
    if (FMath::Min(FMath::Abs(LocalTravel.X),FMath::Abs(LocalTravel.Y))>.05)
    {
        Trials.Add({1,0.});
        Trials.Add({3,0.});
        Trials.Add({2,.025});
    }
    return true;
}

struct FPreview
{
    TSharedPtr<const FInput> Input;
    TArray<TFuture<TSharedPtr<GaitPounce::FPath>>> Jobs;
    bool Ready() const
    {
        for (const auto& Job:Jobs) if (!Job.IsReady()) return false;
        return true;
    }
};

static bool Ready(FPlan& P,const FGoal& Goal)
{
    if (!P.PouncePreview)
    {
        P.PouncePreview=MakeShared<FPreview>();
        const auto Input=MakeShared<FInput>();
        if (!Prepare(P,Goal,*Input)) return true;
        P.PouncePreview->Input=Input;
        // Числовой снимок не удерживает мир при Backspace или выходе из PIE.
        for (int I=0;I<Input->Trials.Num();++I)
            P.PouncePreview->Jobs.Add(Async(EAsyncExecution::ThreadPool,[Input,I](){return Input->Solve(I);}));
    }
    return P.PouncePreview->Ready();
}

static bool Build(FPlan& P,const FGoal& Goal)
{
    FInput Input;
    if (!Prepare(P,Goal,Input)) return false;
    const auto& Request=Input.Request;
    const auto& Seed=Input.Seed;
    const auto& Trials=Input.Trials;
    TArray<TSharedPtr<GaitPounce::FPath>> Options;
    if (auto Forecast=MoveTemp(P.PouncePreview))
    {
        if (!Forecast->Input || !Forecast->Ready() || !Forecast->Input->Matches(Input))
        {
            UE_LOG(LogTemp,Display,TEXT("Bound preview expired"));
            return false;
        }
        for (auto& Job:Forecast->Jobs) Options.Add(Job.Get());
        Forecast->Jobs.Reset();
        UE_LOG(LogTemp,Display,TEXT("Bound preview matched %d layouts"),Options.Num());
    }
    else
    {
        Options.SetNum(Trials.Num());
        ParallelFor(Trials.Num(),[&](int I){Options[I]=Input.Solve(I);});
    }
    Options.RemoveAll([](const auto& Path){return !Path;});
    Options.StableSort([](const auto& A,const auto& B){return A->Score<B->Score;});
    for (const auto& Path:Options)
    {
        for (int K=0;K<4;++K) Path->Down[K]=P.Route[0].Foot(K).Rotation;
        UE_LOG(LogTemp,Display,TEXT("Bound candidate %d score %.5f time %.4f peak %.2f N reserve %.4f rate %.3f residual %.3g"),
            Path->Pattern,Path->Score,Path->Seconds,Path->Peak,Path->Reserve,Path->PeakRate,Path->Residual);
        if (!Route(P,Path.ToSharedRef(),Request,Seed)) continue;
        // Для независимого интегрирования реакции в журнале нужны обе
        // границы интервала: во время удара следующий отсчёт уже другой.
        if (UE_LOG_ACTIVE(LogTemp,VeryVerbose))
        {
            int Index=0;
            for (const auto& Step:Path->Steps)
            {
                FString Loads;
                for (int K=0;K<4;++K)
                {
                    const auto A=Step.Reaction(K,0.),B=Step.Reaction(K,1.);
                    Loads+=FString::Printf(TEXT(" %.8f %.8f %.8f %.8f %.8f %.8f"),A.X,A.Y,A.Z,B.X,B.Y,B.Z);
                }
                UE_LOG(LogTemp,VeryVerbose,TEXT("Bound span %d %d %.12f%s"),Index++,Step.Mask,Step.Dt,*Loads);
            }
        }
        for (int J=1;J<Goal.Bounds;++J)
            UE_LOG(LogTemp,Display,TEXT("Bound carry %d entry %.9f minimum %.9f exit %.9f"),
                J,Path->Speed[J-1],Path->MinSpeed[J-1],Path->Speed[J]);
        for (int J=0;J<Goal.Bounds;++J)
        {
            auto Record=[&](const TCHAR* Phase,const GaitPounce::FResult::FShare& Share)
            {
                UE_LOG(LogTemp,Display,TEXT("Bound impulse %d %s four %.6f total %.6f slots %.6f %.6f %.6f %.6f"),
                    J,Phase,Share.Four,Share.Total,Share.Limb[0],Share.Limb[1],Share.Limb[2],Share.Limb[3]);
            };
            Record(TEXT("launch"),Path->Thrust[J]);
            Record(TEXT("brake"),Path->Brake[J]);
            UE_LOG(LogTemp,Display,TEXT("Bound landing %d compression %.6f flight %.6f"),J,Path->CompressionTime[J],Path->Flight[J]);
        }
        UE_LOG(LogTemp,Display,TEXT("Bound selected %d of %d apex %.6f retained %.7f rise %.5f"),
            Path->Pattern,Options.Num(),Path->Apex,Path->Retention,Path->PeakRise);
        return true;
    }
    UE_LOG(LogTemp,Display,TEXT("Bound rejected %d solutions from %d layouts"),Options.Num(),Trials.Num());
    return false;
}
}
