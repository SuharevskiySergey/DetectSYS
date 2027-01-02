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

static GaitCat::FSlice CurrentSlice(const FPlan& P)
{
    const auto& Path=*P.CatPath;
    auto Now=Path.Slices[P.Cursor+P.BetweenSamples];
    if (P.BetweenSamples)
    {
        const double Left=P.Route[P.Cursor+1].Seconds;
        Now.Until-=Left/Path.Steps[Now.Step].Dt;
        Now.Elapsed-=Left;
    }
    return Now;
}

static bool Route(FPlan& P,const TSharedRef<GaitPounce::FPath>& Path,
    const GaitPounce::FRequest& Request,const GaitPounce::FSeed& Seed,bool Preview=false,
    const FPlan* Live=nullptr,int Keep=0)
{
    Begin(P);
    P.BoundWindows.Reset();
    P.CatPath=Path;
    const bool Striding=Path->Pace.Num()!=0;
    if (Striding && Path->Pace.Num()!=Path->Steps.Num()) return false;
    Path->Slices.Add({INDEX_NONE,0.});
    const bool Through=Striding && Request.ExitSpeed>0.;
    Path->Linked=Request.OnStride || Through || Request.Surface;
    Path->Surface=Request.Surface;
    int Count=1;
    for (const auto& Step:Path->Steps) Count+=FMath::CeilToInt(Step.Dt*120.);
    P.Route.Reserve(Count);
    Path->Slices.Reserve(Count);
    P.RatesOfBody.Reserve(Count);
    if (Path->Linked)
    {
        const auto& Start=P.Route[0];
        for (int K=0;K<4;++K)
        {
            const int I=FSample::Slot(K);
            auto& Bend=Path->EntryBend[K];
            Bend=Start.Points[I];
            const double Wrist=(Bend.Last()-Bend.Last(1)).Size();
            if (!CatChain(Bend,Bend.Last(),Start.Last[I].GetAxisZ(),P.Limits[I])) return false;
            Path->WristDelta[K]=Wrist-(Bend.Last()-Bend.Last(1)).Size();
            for (int J=0;J<Bend.Num();++J) Bend[J]=Start.Points[I][J]-Bend[J];
            Path->SeatDelta[K]=P.Effort.Drive(K+4)+FVector::UpVector*HeadWeight;
            // В повороте бывшая ходовая кисть может быть наклонена.
            // Подобрать её первую посадку до построения самого взмаха.
            int Lift=0;
            const int Range=Striding ? Path->Steps.Num() : Path->WalkIntervals;
            while (Lift<Range && Path->Steps[Lift].Held(K))
                Path->ReleaseTime[K]+=Path->Steps[Lift++].Dt;
            int Touch=Lift;
            while (Touch<Range && !Path->Steps[Touch].Held(K)) ++Touch;
            if (Request.Surface && Lift==Range)
            {
                Path->Down[K]=Path->EntryRotation[K]=Start.Foot(K).Rotation;
                Path->DownAngles[K]=Path->EntryAngles[K]=Start.Foot(K).Angles;
                continue;
            }
            FAnchor Target;
            if (Touch==Lift) return false;
            const auto Landing=Path->World(Path->Steps[Touch-1].At(1.).Hand[K]);
            if (!P.CatSite(Start.Foot(K),Landing,Target,Through || Request.Surface))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Bound first site refused slot %d at %s split %d"),
                    2*K,*Landing.ToString(),Target.SplitGrip());
                return false;
            }
            Path->EntryRotation[K]=Start.Foot(K).Rotation;
            Path->EntryAngles[K]=Start.Foot(K).Angles;
            Path->Down[K]=Target.Rotation;
            Path->DownAngles[K]=Target.Angles;
        }
    }
    double Time=0.;
    int Launch=0,Land=0,Arc=0;
    if (Live)
    {
        // Остаток частично пройденного интервала уже обрезан исполнителем.
        // Не выполнять второй раз начало взмаха и не сбрасывать амортизацию.
        const auto& Old=Live->CatPath->Slices;
        const int J=Live->Cursor;
        Path->Slices[0]=CurrentSlice(*Live);
        P.CatWork=Live->CatWork;
        P.Route[0].Ballistic=Live->Route[J].Ballistic;
        int Stop=J+1;
        while (Stop<Old.Num() && Old[Stop].Step<Keep) ++Stop;
        if (Stop>=Old.Num() || Stop==J+1) return false;
        const int N=Stop-J-1;
        P.Route.Append(Live->Route.GetData()+J+1,N);
        Path->Slices.Append(Old.GetData()+J+1,N);
        P.RatesOfBody.Append(Live->RatesOfBody.GetData()+J+1,N);
        Time=Path->Slices.Last().Elapsed;
        for (const auto& Catch:Live->BoundWindows)
        {
            if (Catch.Landing<=J || Catch.Landing>=Stop) continue;
            Land=Catch.Landing-J;
            P.BoundWindows.Add({FMath::Max(0,Catch.Launch-J),Land,Land,Land});
            Launch=Land;
        }
    }
    enum class EStroke { Start, Compress, Extend };
    EStroke Stroke=EStroke::Start;
    for (int I=Keep;I<Path->Steps.Num();++I)
    {
        const auto& Step=Path->Steps[I];
        const int Exit=Path->Steps.Num()-Path->ExitIntervals;
        const bool Walking=Striding || I<Path->WalkIntervals || I>=Exit;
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
            // Если старая команда уже дала обратный импульс, допускается
            // только его гашение на исходной четвёрке до первого взмаха.
            const bool Brake=Path->Linked && !I && Step.Mask==15 && U<.75 &&
                (Request.Start.Velocity().X<=1.e-9 || Request.Start.Travel().X<=1.e-9);
            if ((!Brake && ((Speed|Axis)<-Epsilon || (Here.Travel()|Axis)<-Epsilon)) ||
                (!Walking && Step.Mask && ((Up && Stroke==EStroke::Start) || (Down && Stroke==EStroke::Extend))))
            {
                UE_LOG(LogTemp,Display,TEXT("Bound reversal %d:%d velocity %s"),I,Part,*Speed.ToString());
                return false;
            }
            if (!Walking && Step.Mask && (Down || Up)) Stroke=Down ? EStroke::Compress : EStroke::Extend;
            auto S=P.Route.Last();
            if (S.Swing>=0)
            {
                // В исходном Walk свободная кисть обозначена Swing, в
                // пространственной модели — маской опор интервала.
                S.Feet[S.Swing].Tripod=false;
                S.Swing=INDEX_NONE;
            }
            S.Seconds=Step.Dt/Pieces;
            S.Ballistic=!Step.Mask;
            S.OpenBeforeLoad=Last && (Step.Mask!=Next || I+1==Path->Steps.Num() ||
                I+1==Path->WalkIntervals || I+1==Exit);
            for (int K=0;K<4;++K)
            {
                if (Step.Held(K)) continue;
                auto& Foot=S.Feet[K];
                Foot.Tripod=false;
                if (!Last || !(Touch&(1<<K))) continue;
                auto Aim=Foot;
                Aim.Rotation=Path->Down[K];
                if (!Here.Speed[K].IsNearlyZero(1.e-7) ||
                    !P.CatSite(Aim,Path->World(Here.Hand[K]),Foot,Through || Request.Surface))
                {
                    UE_LOG(LogTemp,Display,TEXT("Bound missed site %d slot %d at %s"),I,2*K,*Here.Hand[K].ToString());
                    return false;
                }
                if (Through || Request.Surface)
                {
                    S.LastPartner=S.LastLanding;
                    S.LastLanding=K;
                    if (!(Touch&(Touch-1))) S.LastPartner=INDEX_NONE;
                }
            }
            const double Elapsed=Time+Step.Dt*U;
            if (!P.CatShape(S,Here,Elapsed))
            {
                UE_LOG(LogTemp,Display,TEXT("Bound reach %d:%d"),I,Part);
                return false;
            }
            const auto State=Path->State(Here);
            P.RatesOfBody.Add({State.Velocity,State.Omega});
            P.Route.Add(MoveTemp(S));
            Path->Slices.Add({I,U,Elapsed});
        }
        Time+=Step.Dt;
        if (Striding)
        {
            // Точку передачи каждой кисти проверяем и при обычной ходьбе.
            // Окно не требует ни толчка, ни фазы полёта.
            if (Step.Mask && !Next) Launch=P.Route.Num()-1;
            if (Touch)
            {
                Land=P.Route.Num()-1;
                P.BoundWindows.Add({Launch,Land,Land,Land});
                Launch=Land;
            }
            continue;
        }
        const int JumpIndex=I+1-Path->WalkIntervals;
        const auto& Window=Seed.Arcs[Arc];
        if (JumpIndex==Window.Lift) Launch=P.Route.Num()-1;
        if (JumpIndex==Window.Touch) Land=P.Route.Num()-1;
        if (JumpIndex==Window.Land)
        {
            P.BoundWindows.Add({Launch,Land,P.Route.Num()-1,P.Route.Num()-1});
            if (Arc+1<Seed.Arcs.Num()) ++Arc;
        }
    }
    const auto End=Path->Steps.Last().At(1.);
    return (Striding || Stroke==EStroke::Extend) && End.Center().Equals(Request.Goal,1.e-6) &&
        End.Q.Equals(Request.Face,1.e-8) &&
        End.Velocity().Equals(FVector::ForwardVector*(Through ? Request.ExitSpeed : 0.),1.e-9) &&
        End.Omega().IsNearlyZero(1.e-9) && (Preview || (P.PrepareDynamics(P.Route.Num()-1) && Validate(P)));
}

// На редком кадре весь ход на четвёрке и остаток толчка могут уже
// укладываться в накопленное время. Вернуться в Run с нулевым dt:
// заново проверить мир после публикации разгрузки, дойти только до
// отрыва. Первый толчок, полёт и оба касания остаются отдельными.
static bool PaidLaunch(const FPlan& P,const FGoal& Goal,int Before)
{
    if (!P.CatPath || P.CatPath->Pace.Num() || P.Credit<=0. || P.Cursor<=Before || P.Cursor>=P.Checked ||
        !P.Route[P.Cursor].OpenBeforeLoad || Holds(P.Route[P.Cursor])!=4 ||
        Holds(P.Route[P.Cursor+1])!=2) return false;
    for (int J=1;J<P.BoundWindows.Num();++J)
    {
        const int Lift=P.BoundWindows[J].Launch;
        if (Before!=P.BoundWindows[J-1].End || P.Cursor>=Lift || Lift>P.Checked) continue;
        double Time=0.;
        for (int I=P.Cursor+1;I<=Lift;++I)
        {
            if (I<Lift && P.Route[I].OpenBeforeLoad) return false;
            Time+=P.Route[I].Seconds;
        }
        if (Time>P.Credit) return false;
        // Внешний наблюдатель увидит отрыв. Сохранить отдельно измерения
        // на последней четвёрке до начала следующего физического интервала.
        if (UE_LOG_ACTIVE(LogTemp,Display))
        {
            const auto& Pose=P.Route[P.Cursor];
            const auto State=Math::GaitMotion(P.Host.Get());
            const auto Axis=Goal.FlightDirections.IsValidIndex(J) ?
                Goal.FlightDirections[J].GetSafeNormal2D() : P.CatPath->Frame.GetAxisX();
            double Along[4],Force=0.;
            for (int K=0;K<4;++K)
            {
                const auto Root=(P.Roots[2*K]*Pose.Body).GetLocation();
                Along[K]=(P.HandAt(Pose,K)-Root)|Axis;
                if (!P.Route[P.Cursor+1].Loaded(K)) Force=FMath::Max(Force,P.Effort.Feet[K].Size());
            }
            UE_LOG(LogTemp,Display,TEXT("Bound release %d %.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f"),
                J,P.Simulated,State.SystemVelocity.Size2D()*.01,State.Velocity.Z,Force,Along[0],Along[1],Along[2],Along[3]);
        }
        return true;
    }
    return false;
}

struct FTrial { int Pattern; double Height; bool Reserve=false; };
struct FInput
{
    GaitPounce::FRequest Request;
    GaitPounce::FSeed Seed;
    FVector Origin;
    FQuat Frame=FQuat::Identity;
    TArray<FTrial> Trials;

    TSharedPtr<GaitPounce::FPath> Solve(int I,GaitPounce::FEstimate* Estimate=nullptr) const
    {
        auto Path=MakeShared<GaitPounce::FPath>();
        Path->Frame=Frame;
        Path->Origin=Origin;
        if (Request.Cruise>0.)
        {
            const double Before=FPlatformTime::Seconds();
            const bool Solved=GaitPounce::Stride(Request,Trials[I].Pattern,*Path);
            UE_LOG(LogTemp,Verbose,TEXT("Stride solver at %s layout %d accepted %d worker %.3f ms"),
                *Origin.ToString(),Trials[I].Pattern,Solved,(FPlatformTime::Seconds()-Before)*1000.);
            if (!Solved)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Stride rejected %d steps %d iterations %d residual %.5g"),
                    I,Path->Steps.Num(),Path->Iterations,Path->Residual);
                return nullptr;
            }
        }
        else if (!GaitPounce::Solve(Request,Seed,Trials[I].Pattern,Trials[I].Height,*Path,Estimate)) return nullptr;
        return Path;
    }

    bool Matches(const FInput& Other) const
    {
        const auto& A=Request;
        const auto& B=Other.Request;
        if (!Origin.Equals(Other.Origin,1.e-7) || !Frame.Equals(Other.Frame,1.e-10) ||
            !A.Start.G.Equals(B.Start.G,1.e-9) || !A.Start.Q.Equals(B.Start.Q,1.e-10) ||
            !A.Start.V.Equals(B.Start.V,1.e-9) || !A.Start.L.Equals(B.Start.L,1.e-8) ||
            !A.Goal.Equals(B.Goal,1.e-9) || !A.Face.Equals(B.Face,1.e-10) ||
            A.Rate!=B.Rate || A.Limit!=B.Limit || A.MinAir!=B.MinAir || A.MinApex!=B.MinApex ||
            A.LastAir!=B.LastAir || A.NearEdge!=B.NearEdge || A.FarEdge!=B.FarEdge ||
            A.Approach!=B.Approach || A.WalkAfter!=B.WalkAfter || A.Swing!=B.Swing ||
            A.OnStride!=B.OnStride || A.Cruise!=B.Cruise || A.WalkOnly!=B.WalkOnly || A.ExitSpeed!=B.ExitSpeed ||
            A.Surface!=B.Surface || A.Single!=B.Single || A.Recent!=B.Recent || A.Keep!=B.Keep ||
            A.FirstPivot!=B.FirstPivot ||
            A.ProofFoot!=B.ProofFoot || FMath::Abs(A.ProofAt-B.ProofAt)>1.e-6 ||
            FMath::Abs(A.ProofNear-B.ProofNear)>1.e-6 || FMath::Abs(A.ProofFar-B.ProofFar)>1.e-6 ||
            A.Work.Returned!=B.Work.Returned || A.Work.Lost!=B.Work.Lost || A.Work.Stored!=B.Work.Stored ||
            A.Work.Compression!=B.Work.Compression || A.Work.StrokePeak!=B.Work.StrokePeak ||
            A.Gaps.Num()!=B.Gaps.Num() ||
            A.Ridges.Num()!=B.Ridges.Num() || Seed.Arcs.Num()!=Other.Seed.Arcs.Num()) return false;
        for (int J=0;J<A.Gaps.Num();++J)
            if (A.Gaps[J].Lip!=B.Gaps[J].Lip || A.Gaps[J].Landing!=B.Gaps[J].Landing ||
                A.Gaps[J].Level!=B.Gaps[J].Level) return false;
        for (int J=0;J<Seed.Arcs.Num();++J)
            if (!A.Course[J].Equals(B.Course[J],1.e-10)) return false;
        for (int I=0;I<A.Ridges.Num();++I)
            if (A.Ridges[I].From!=B.Ridges[I].From || A.Ridges[I].To!=B.Ridges[I].To ||
                A.Ridges[I].Top!=B.Ridges[I].Top) return false;
        for (int Side=0;Side<2;++Side)
        {
            if (A.Seams[Side].Num()!=B.Seams[Side].Num()) return false;
            for (int I=0;I<A.Seams[Side].Num();++I)
                if (FMath::Abs(A.Seams[Side][I]-B.Seams[Side][I])>1.e-6) return false;
            if (A.Levels[Side].Num()!=B.Levels[Side].Num()) return false;
            for (int I=0;I<A.Levels[Side].Num();++I)
                if (FMath::Abs(A.Levels[Side][I]-B.Levels[Side][I])>1.e-6) return false;
        }
        for (int K=0;K<4;++K)
            if (A.Strength[K]!=B.Strength[K] || !A.Start.Hand[K].Equals(B.Start.Hand[K],1.e-9) ||
                !A.Lip[K].Along.Equals(B.Lip[K].Along,1.e-8) || FMath::Abs(A.Lip[K].Run-B.Lip[K].Run)>1.e-6 ||
                FMath::Abs(A.ToeFront[K]-B.ToeFront[K])>1.e-6 || FMath::Abs(A.ToeBack[K]-B.ToeBack[K])>1.e-6 ||
                ((A.ExitSpeed>0. || A.Surface) && !A.ExitHand[K].Equals(B.ExitHand[K],1.e-9)) ||
                !A.Start.Speed[K].Equals(B.Start.Speed[K],1.e-9) ||
                !A.Drive[K].Equals(B.Drive[K],1.e-8)) return false;
        return true;
    }
};

// В коротком шаге известны обе тройки. Ищем боковую грань между ними
// уже после фактической посадки. В фоновый расчёт передаём только плоскость.
static void MeasureLip(const FPlan& P,const FAnchor& Start,const FAnchor& Site,
    GaitPounce::FRequest& R,int K,FQuat Frame)
{
    if (R.Goal.X>1.65 || Site.Point.Z-Start.Point.Z<=GaitClaws::Clearance) return;
    auto A=Start.Head(),B=Site.Head();
    A.Z=B.Z=.5*(Start.Point.Z+Site.Point.Z);
    FHitResult Hit;
    if (!P.Host->GetWorld()->LineTraceSingleByChannel(Hit,A,B,ECC_Visibility,P.ContactQuery) ||
        Hit.bStartPenetrating || Hit.GetComponent()!=Site.Component.Get() ||
        FMath::Abs(Hit.ImpactNormal.Z)>.001) return;
    const auto N=-Hit.ImpactNormal.GetSafeNormal2D();
    double Reach=P.LidScale*GaitClaws::LidRadius;
    for (const auto* Foot:{&Start,&Site})
        for (const auto& Toe:Foot->Claws)
            Reach=FMath::Max(Reach,(Toe.Point-Foot->Head())|N);
    const double Run=((Hit.ImpactPoint-A)|N)-Reach;
    if (Run<=0. || Run>=((B-A)|N)) return;
    R.Lip[K]={Frame.UnrotateVector(N),Run*.01};
    UE_LOG(LogTemp,Verbose,TEXT("Ground lip %d at %s travel %.6f cm rise %.6f cm"),2*K,
        *Hit.ImpactPoint.ToString(),Run,Site.Point.Z-Start.Point.Z);
}

static bool Prepare(const FPlan& P,const FGoal& Goal,FInput& Input,bool Surface=false)
{
    const bool Striding=Goal.CruiseSpeed>0. && !Goal.Jump;
    if ((!Striding && !GaitPounce::Supported(Goal.Bounds)) || P.ForceRate()!=3500. ||
        (!Goal.FlightDirections.IsEmpty() && Goal.FlightDirections.Num()!=Goal.Bounds) ||
        !(Goal.FlightDistance>=0. && Goal.FlightDistance<=600.) ||
        !(Goal.LastFlightDistance>=0. && Goal.LastFlightDistance<=600.) ||
        !(Goal.FlightHeight>=0. && Goal.FlightHeight<=500.)) return false;
    const auto& Start=P.Deploying ? P.Route.Last() : P.Route[P.Cursor];
    const auto Center=P.Center(Start);
    const auto Delta=Goal.Center-Center;
    auto& Request=Input.Request;
    auto& Frame=Input.Frame;
    if (Striding)
    {
        if (Start.Count()!=4 || Holds(Start)!=4 || Start.Swing>=0 || Start.Missing ||
            Delta.Size2D()<(Surface ? 1. : 400.) || Delta.Size2D()>6000. || FMath::Abs(Delta.Z)>(Surface ? .1 : .001) ||
            !Goal.Velocity.Equals(Delta.GetSafeNormal2D()*Goal.Velocity.Size(),1.e-8) ||
            !Goal.AngularVelocity.IsZero()) return false;
        Frame=Delta.GetSafeNormal2D().ToOrientationQuat();
        Request.Course[0]=FVector::ForwardVector;
        Request.Cruise=Goal.CruiseSpeed*.01;
        Request.ExitSpeed=Goal.Velocity.Size()*.01;
        if (Request.ExitSpeed>Request.Cruise) return false;
        Request.WalkOnly=Goal.WalkOnly;
        Request.Surface=Surface;
        if (Surface)
        {
            Request.Work=P.CatWork;
            const int Mode=IndexOf(P.Owner.Get(),"Pace");
            Request.Single=Mode==1 || Mode==2;
        }
    }
    for (int J=0;J<Goal.Bounds;++J)
    {
        const auto Direction=Goal.FlightDirections.IsEmpty() ? Delta : Goal.FlightDirections[J];
        if (Direction.ContainsNaN() || Direction.Size2D()<1.e-5) return false;
        const auto Axis=Direction.GetSafeNormal2D();
        if (!J) Frame=Axis.ToOrientationQuat();
        Request.Course[J]=Frame.UnrotateVector(Axis);
    }
    const auto Origin=Input.Origin=FVector(Center.X,Center.Y,Surface ?
        Goal.Center.Z-GaitCat::Walking.Z*100. : Start.Feet[Start.Swing==0 ? 1 : 0].Point.Z);
    auto Local=[&](FVector V){return Frame.UnrotateVector(V-Origin)*.01;};
    Request.Start.Q=(Frame.Inverse()*Start.Body.GetRotation()).GetNormalized();
    Request.Start.G=Local(Center)+Request.Start.Bias();
    if (!P.Deploying)
        Request.Start.SetVelocity(Frame.UnrotateVector(P.Dynamics.Velocity)*.01,Frame.UnrotateVector(P.Dynamics.Omega));
    Request.Approach=Goal.WalkApproach*.01;
    Request.WalkAfter=Goal.WalkAfter*.01;
    Request.Swing=Start.Swing;
    const auto& Status=Conditions.FindChecked(P.Host);
    const bool Moving=Goal.Bounds==1 && !Request.Approach && (Request.Start.Velocity().X>.00001 ||
        (Status.Order && Status.Order->Method=="Walk" && !Status.Order->Reached));
    const bool Predict=Goal.WalkAfter>0. && P.Deploying && !Request.Approach;
    Request.Face=(Frame.Inverse()*Goal.Orientation.Quaternion()).GetNormalized();
    Request.Goal=Local(Goal.Center);
    Request.Rate=P.ForceRate();
    Request.Limit=P.SpinLimit();
    Request.MinAir=Goal.FlightDistance*.01;
    Request.LastAir=Goal.LastFlightDistance*.01;
    Request.MinApex=Goal.FlightHeight*.01;
    // Будущая обязательная опора задаёт участок передачи веса. Ни наличие
    // нижнего пола, ни момент возможного разрушения в прогноз не входят.
    if (Surface && Status.Order)
    {
        const auto& Order=*Status.Order;
        // При заходе вдоль ребра перенос веса идёт по инерции вперёд.
        // Первой освободится задняя кисть со стороны будущей стенки.
        // Одинаковый выбор при расчёте издалека и при выдаче желания.
        if (Request.ExitSpeed>0. && Order.Preview)
        {
            const auto Exit=Frame.UnrotateVector(Goal.Center==Order.Target.Center ?
                Order.Preview->Center-Goal.Center : Order.PreviewExit);
            if (Exit.Z<=-32. && FMath::Abs(Exit.Y)>FMath::Abs(Exit.X))
                for (int K=0;K<4;++K)
                {
                    const auto Arm=Request.Face.RotateVector(GaitPounce::Arm(K));
                    if (Arm.X<0. && Arm.Y*Exit.Y>0.) Request.FirstPivot=K;
                }
        }
        auto* Required=Goal.Center==Order.Target.Center ? Order.RequiredSupport.Get() :
            Order.Preview && Goal.Center==Order.Preview->Center ? Order.PreviewSupport.Get() : nullptr;
        if (Required && Required->GetActorEnableCollision())
        {
            const auto Bounds=Required->GetComponentsBoundingBox();
            const auto Mid=Local(Bounds.GetCenter());
            const double Half=(Bounds.GetExtent()|Frame.GetAxisX().GetAbs())*.01;
            Request.ProofAt=Local(Order.RequiredFrom).X;
            if (!(Mid.X>0. && Request.ProofAt>Mid.X && Request.ProofAt<Request.Goal.X)) return false;
            Request.ProofFoot=Mid.Y>0. ? 1 : 0;
            Request.ProofNear=Mid.X-Half;
            Request.ProofFar=Mid.X+Half;
        }
    }
    const bool Through=Striding && Request.ExitSpeed>0.;
    const double Width=Through || Surface ? P.StrideWidth() : 0.;
    for (int K=0;K<8;++K)
    {
        const auto Socket=(P.Roots[FSample::Slot(K)]*Start.Body).GetLocation();
        if (!Request.Start.Socket(K).Equals(Local(Socket),1.e-6)) return false;
        if (K>=4) continue;
        Request.Start.Hand[K]=Local(P.HandAt(Start,K));
        Request.Start.Speed[K]=P.Deploying ? FVector::ZeroVector : Frame.UnrotateVector(P.Effort.Hands.Velocity[K])*.01;
        if (K!=Start.Swing && !Request.Start.Speed[K].IsNearlyZero(1.e-8)) return false;
        // В конце развёртывания стенд поровну передаёт вес четвёрке.
        // Пуск возможен только после сверки с реальным приводом в стойке.
        Request.Drive[K]=P.Deploying ? FVector::UpVector*(GaitCat::Group*Gravity*.25) :
            Frame.UnrotateVector(P.Effort.Drive(K));
        Request.Strength[K]=Status.Health[2*K];
        if (Through || Surface)
        {
            // Постановка для следующего ходового окна — цель последнего
            // взмаха этой же лапы. Проверить все три кончика до расчёта.
            FAnchor Site;
            // Квадрат строится по требуемой ориентации, а не по азимуту
            // возврата с бокового отклонения. У кромки ищем тройку ближе.
            const auto Axis=Surface ? Goal.Orientation.Quaternion() : Frame;
            auto Place=[&](double Span)
            {
                const auto At=Goal.Center+Axis.RotateVector(FVector(K>=2 ? Span : -Span,K%2 ? Span : -Span,-105.));
                Site={};
                return P.Probe(At+FVector::UpVector,At-FVector::UpVector,Site) &&
                    P.Plant(Start.Feet[K],Site) && !Site.Grip && Site.Normal.Z>=.999999 && !Site.SplitGrip() &&
                    (Surface || Site.Angles.Equals(Start.Feet[K].Angles,.001));
            };
            // Передние лапы должны выдержать перенос веса ещё до того,
            // как корпус дойдёт до финишного квадрата.
            const double Span=K>=2 && Request.ProofFoot>=0 ? Width*.5 : Width;
            if (!Place(Span) && (!Surface || (!Place(Span*.9) && !Place(Span*.8)))) return false;
            Request.ExitHand[K]=Local(Site.Head());
            if (Surface)
            {
                MeasureLip(P,Start.Feet[K],Site,Request,K,Frame);
                for (const auto& Tip:Site.Claws)
                {
                    const double X=Local(Tip.Point).X-Request.ExitHand[K].X;
                    Request.ToeFront[K]=FMath::Max(Request.ToeFront[K],X);
                    Request.ToeBack[K]=FMath::Max(Request.ToeBack[K],-X);
                }
                if (Start.Repeated(K)) Request.Recent|=1<<K;
                const auto Relative=Request.Face.UnrotateVector(Request.Start.Hand[K]-Request.Goal);
                // На коротком выходе сначала пробуем оставить кисть, если
                // она остаётся с нужной стороны центра и держит долю веса.
                const auto Arm=GaitPounce::Arm(K);
                const double Lever=(Relative-Arm).Size2D();
                // Не оставлять четвёрку, из которой нельзя разгрузить
                // следующую диагональ. У края задняя кисть, ещё пригодная
                // для стойки, может не нести половину веса при выносе пары.
                if ((Relative.X*Arm.X>0. && Relative.Y*Arm.Y>0. &&
                    LegLimit*Request.Strength[K]*(1.-Lever/2.5)>.5*Weight-HeadWeight) ||
                    Request.ExitHand[K].Equals(Request.Start.Hand[K],.00001))
                    Request.Keep|=1<<K;
            }
            else if (FMath::Abs(Request.ExitHand[K].Z-Request.Start.Hand[K].Z)>.000005) return false;
        }
        if (Request.Strength[K]<=0. || (!Surface && K!=Start.Swing &&
            FMath::Abs(Request.Start.Hand[K].Z-GaitCat::Height)>(Moving || Predict || Through ? .0005 : .00001))) return false;
    }
    if (Striding)
    {
        if (Surface)
        {
            if (Request.Start.Q.GetAxisX().X<GaitPounce::SurfaceFacing ||
                Request.Face.GetAxisX().X<GaitPounce::SurfaceFacing) return false;
            // Измерить границы между компонентами в полосах левых и
            // правых кистей. Это подсказка поиску; CatSite по-прежнему
            // проверяет фактические три кончика каждого приземления.
            if (Request.Goal.X>1.65)
            for (int Side=0;Side<2;++Side)
            {
                const auto Base=Origin+Frame.GetAxisY()*(Side ? Width*.5 : -Width*.5);
                auto Deck=[&](double X,double* Height=nullptr)
                {
                    FPatch Hit;
                    const auto At=Base+Frame.GetAxisX()*X;
                    if (!P.Probe(At+FVector::UpVector,At-FVector::UpVector,Hit)) return static_cast<UPrimitiveComponent*>(nullptr);
                    if (Height) *Height=Hit.Point.Z;
                    return Hit.Component.Get();
                };
                double Height=Base.Z;
                auto* Previous=Deck(0.,&Height);
                auto& Levels=Request.Levels[Side];
                Levels.Add(Height);
                for (double X=0.;X<Delta.Size2D();)
                {
                    const double Left=X;
                    X=FMath::Min(Left+20.,Delta.Size2D());
                    auto* Next=Deck(X,&Height);
                    if (Next!=Previous)
                    {
                        double A=Left,B=X;
                        for (int I=0;I<9;++I)
                            (Deck((A+B)*.5)==Previous ? A : B)=(A+B)*.5;
                        Request.Seams[Side].Add((A+B)*.005);
                        Levels.Add(Height);
                        Previous=Next;
                    }
                }
                const double Reference=Levels.Last();
                for (auto& Z:Levels) Z=(Z-Reference)*.01;
            }
            Input.Trials={{0,0.},{1,0.},{2,0.,true}};
            return true;
        }
        // Диагонали с проходным выходом сравниваем сразу. Раздельная
        // передача переда и зада и запасной шаг могут считаться дольше.
        Input.Trials={{0,0.,Through && Request.WalkOnly},{1,0.},{2,0.,Through}};
        if (!Request.WalkOnly) Input.Trials.Add({3,0.,Through});
        return true;
    }
    // Просмотр коридора перед выбором высоты. Полная проверка всех
    // секций, кончиков и шара обязательна и при отсутствии попаданий.
    const bool FromStance=Goal.Bounds==1 && Request.Start.Center().Z<1.5;
    const bool Banks=Goal.Bounds>=3 && Request.LastAir==0.;
    const bool FindGap=Banks || FromStance || Request.LastAir>0. || Request.MinAir>3.01;
    const double Depth=Banks ? 150. : 5.;
    const double Spacing=Request.Goal.X/(32*Goal.Bounds);
    bool OverGap=false;
    double Lip=0.,Level=0.;
    for (int N=1;N<32*Goal.Bounds;++N)
    {
        const auto At=Origin+Frame.RotateVector(Request.Goal.GetSafeNormal2D())*
            (N*Request.Goal.Size2D()*100./(32*Goal.Bounds));
        FPatch Hit;
        const bool Found=P.Probe(At+FVector::UpVector*510.,At-FVector::UpVector*Depth,Hit);
        if (FindGap && Found==OverGap)
        {
            // Уточнить обе кромки между соседними лучами. При разбеге
            // предыдущие посадки должны остаться на ближнем берегу.
            const auto Step=(At-Origin)/double(N);
            auto Left=At-Step,Right=At;
            const int Precision=Request.WalkAfter>0. ? 38 : 14;
            for (int Pass=0;Pass<Precision;++Pass)
            {
                const auto Mid=(Left+Right)*.5;
                FPatch Test;
                if (P.Probe(Mid+FVector::UpVector*510.,Mid-FVector::UpVector*Depth,Test)==Found) Right=Mid;
                else Left=Mid;
            }
            OverGap=!Found;
            if (OverGap) Lip=Local(Left).X;
            else if (Banks)
            {
                Level=Local(Hit.Point).Z;
                Request.Gaps.Add({Lip,Local(Right).X,Level});
            }
            else
            {
                Request.NearEdge=Lip;
                Request.FarEdge=Local(Right).X;
            }
        }
        if (!Found) continue;
        const auto H=Local(Hit.Point);
        if (H.Z>Level+.05)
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
    if (Request.MinApex>4.5 || OverGap || (Request.Gaps.Num() && Request.Gaps.Num()!=Goal.Bounds)) return false;
    if (Moving || Predict)
    {
        // Считать оставшуюся длину на ходу, а не от точки команды или
        // исходной позиции на стенде. Начатый взмах входит в этот цикл.
        const double Run=Request.NearEdge>0. ? Request.NearEdge-1.8 : Request.Goal.X-Request.WalkAfter-3.8;
        if (Run>=.8 && Run<=2.2 && FromStance && Request.Start.Q.GetAxisX().X>.95)
        {
            Request.Approach=Run;
            Request.OnStride=true;
        }
        else if (Start.Swing>=0 || Predict || Request.WalkAfter>0.) return false;
    }
    if (Goal.Bounds==GaitPounce::MaxFlights)
    {
        Input.Trials={{0,0.}};
        return Input.Seed.Cruise();
    }
    const auto& Control=FromStance ? Standing : Goal.Bounds==1 ? Crossing : Series;
    if (!Initial(Control,FromStance ? GaitCat::Normal : GaitCat::Raised,Input.Seed)) return false;
    auto& Trials=Input.Trials;
    Trials={{0,0.},{0,Goal.Bounds==1 ? .055 : .005}};
    // На больших пролётах начать поиск также с более длинной безопорной
    // фазы. Меняется только приближение, длительность выбирает решатель.
    if (Request.LastAir>0.) Trials={{0,.015},{0,.035},{0,.075}};
    else if (Request.MinAir>=4.) Trials={{0,.07},{0,.08}};
    else if (Request.Approach>0.) Trials={{0,0.},{0,-.025}};
    const auto LocalTravel=Request.Start.Q.UnrotateVector(Request.Course[0]);
    if (!Request.OnStride && FMath::Min(FMath::Abs(LocalTravel.X),FMath::Abs(LocalTravel.Y))>.05)
    {
        Trials.Add({1,0.});
        Trials.Add({3,0.});
        Trials.Add({2,.025});
    }
    return true;
}

struct FWalkPreview;
struct FPreview
{
    TSharedPtr<const FInput> Input;
    TArray<TFuture<TSharedPtr<GaitPounce::FPath>>> Jobs;
    TArray<TFuture<GaitPounce::FEstimate>> Estimates;
    TSharedPtr<FWalkPreview> Walk;
    TSharedPtr<FPlan> EdgeApproach;
    bool Ready() const
    {
        for (const auto& Job:Estimates) if (!Job.IsReady()) return false;
        bool Waiting=false,Solved=false;
        for (int I=0;I<Jobs.Num();++I)
        {
            const auto& Job=Jobs[I];
            if (!Job.IsReady())
            {
                if (!Input->Trials[I].Reserve) return false;
                Waiting=true;
            }
            else if (!Input->Trials[I].Reserve && Job.Get()) Solved=true;
        }
        // При отказе основных вариантов дождаться всех запасных.
        return !Waiting || Solved;
    }
};

static bool Ready(FPlan& P,const FGoal& Goal)
{
    const bool Through=Goal.CruiseSpeed>0. && !Goal.Velocity.IsZero();
    if (Through && P.PouncePreview && P.PouncePreview->Input)
    {
        // Пока лапы раскрываются, игрок может выбрать другой темп.
        // Не дожидаться расчёта для прежнего ограничения на отрыв.
        const auto& Old=P.PouncePreview->Input->Request;
        if (Old.WalkOnly!=Goal.WalkOnly || Old.Cruise!=Goal.CruiseSpeed*.01)
            P.PouncePreview.Reset();
    }
    if (!P.PouncePreview)
    {
        P.PouncePreview=MakeShared<FPreview>();
        const auto Input=MakeShared<FInput>();
        if (!Prepare(P,Goal,*Input)) return true;
        P.PouncePreview->Input=Input;
        if (Through)
            UE_LOG(LogTemp,Display,TEXT("Stride preview deploy %d world %.6f cruise %.0f"),
                P.Deploying,P.Host->GetWorld()->GetTimeSeconds(),Goal.CruiseSpeed);
        // Числовой снимок не удерживает мир при Backspace или выходе из PIE.
        for (int I=0;I<Input->Trials.Num();++I)
        {
            if (Input->Request.OnStride && P.Deploying)
                P.PouncePreview->Estimates.Add(Async(EAsyncExecution::ThreadPool,[Input,I]()
                {
                    GaitPounce::FEstimate Estimate;
                    const auto Trial=Input->Trials[I];
                    if (!GaitPounce::EstimateLanding(Input->Request,Input->Seed,Trial.Pattern,Trial.Height,Estimate))
                        return GaitPounce::FEstimate{};
                    return Estimate;
                }));
            else P.PouncePreview->Jobs.Add(Async(EAsyncExecution::ThreadPool,[Input,I](){return Input->Solve(I);}));
        }
    }
    return P.PouncePreview->Ready();
}

static bool SeedMatches(const FPreview& Forecast,const FInput& Input)
{
    if (!Forecast.Input || !Forecast.Ready() || Forecast.Estimates.Num()!=Input.Trials.Num()) return false;
    // Разные захваты на одной плите дают небольшую погрешность лучей.
    // Допуск 0,1 мм применяется только к затравке, не к исполняемой позе.
    const auto& Old=Forecast.Input->Request;
    const auto& Request=Input.Request;
    const double Dz=Request.Goal.Z-Old.Goal.Z;
    const double Dx=(Request.Goal.X-Request.Approach)-(Old.Goal.X-Old.Approach);
    const double Far=(Request.FarEdge-Request.Approach)-(Old.FarEdge-Old.Approach);
    return Request.OnStride && Request.WalkAfter==Old.WalkAfter &&
        Request.MinAir==Old.MinAir && Request.LastAir==Old.LastAir && Request.MinApex==Old.MinApex &&
        FMath::Abs(Dx)<.0001 && FMath::Abs(Dz)<.0001 &&
        Request.Rate==Old.Rate && Request.Limit==Old.Limit && Request.Face.Equals(Old.Face,1.e-8) &&
        Request.Ridges.IsEmpty() && Old.Ridges.IsEmpty() &&
        ((Request.FarEdge==0. && Old.FarEdge==0.) || FMath::Abs(Far)<.0001);
}

static TSharedPtr<GaitPounce::FPath> Seeded(const FInput& Input,int I,GaitPounce::FEstimate Estimate)
{
    const double Before=FPlatformTime::Seconds();
    auto Path=Estimate.Exit.empty() ? nullptr : Input.Solve(I,&Estimate);
    UE_LOG(LogTemp,Verbose,TEXT("Bound seed %d %d seconds %.6f"),I,Path.IsValid(),FPlatformTime::Seconds()-Before);
    return Path;
}

#include "GaitPouncePreview.inl"
#include "GaitBrakePreview.inl"

static bool Build(FPlan& P,const FGoal& Goal,TOptional<FWindowScore>& CheckedScore,const FPlan* Live=nullptr,
    bool Surface=false,TFunctionRef<bool(FPlan&)> Accept=[](FPlan&){return true;})
{
    FInput Input;
    if (!Live && !Prepare(P,Goal,Input,Surface)) return false;
    const auto& Request=Input.Request;
    const auto& Seed=Input.Seed;
    const auto& Trials=Input.Trials;
    TArray<TSharedPtr<GaitPounce::FPath>> Options;
    auto Forecast=MoveTemp(P.PouncePreview);
    int Keep=0;
    if (Live)
    {
        if (!BrakeInput(*Live,Goal,Input.Request) || P.Route[0].Missing) return false;
        P.FootDrive=true;
        const auto& Pending=Live->BrakePreview;
        if (Pending && Pending->Input->Request.Goal==Request.Goal)
        {
            if (!Pending->Take(*Live,P,CheckedScore)) return false;
            Keep=Pending->Keep;
            Options.Add(Pending->Path);
        }
        else
        {
            auto Path=BrakePath(*Live->CatPath,CurrentSlice(*Live).Step,Request,Keep);
            if (!Path) return false;
            Options.Add(Path);
        }
    }
    else if (Forecast && Forecast->Walk && Forecast->Walk->Take(P,Input,CheckedScore))
    {
        Options.Add(Forecast->Walk->Path);
        UE_LOG(LogTemp,Display,TEXT("Bound landing estimate matched layouts %d"),Trials.Num());
    }
    else if (Forecast && Forecast->Estimates.Num())
    {
        // Взмах и опоры могли измениться. Из фона берём только старт
        // итераций; все три участка интегрируются с измеренными условиями.
        const bool Same=SeedMatches(*Forecast,Input);
        Options.SetNum(Trials.Num());
        if (Same)
        {
            ParallelFor(Trials.Num(),[&](int I)
            {
                Options[I]=Seeded(Input,I,Forecast->Estimates[I].Get());
            });
        }
        // Один неудачный вариант не должен задерживать остальные, уже
        // сошедшиеся из того же снимка. Полный поиск нужен при общем отказе.
        if (!Options.ContainsByPredicate([](const auto& Path){return Path.IsValid();}))
            ParallelFor(Trials.Num(),[&](int I){Options[I]=Input.Solve(I);});
        UE_LOG(LogTemp,Display,TEXT("Bound landing estimate %s layouts %d"),Same ? TEXT("matched") : TEXT("expired"),Trials.Num());
    }
    else if (Forecast)
    {
        if (!Forecast->Input || !Forecast->Ready() || !Forecast->Input->Matches(Input))
        {
            UE_LOG(LogTemp,Display,TEXT("Bound preview expired"));
            return false;
        }
        for (const auto& Job:Forecast->Jobs)
            if (Job.IsReady()) Options.Add(Job.Get());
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
        UE_LOG(LogTemp,Display,TEXT("Bound candidate %d score %.5f time %.4f peak %.2f N reserve %.4f rate %.3f residual %.3g"),
            Path->Pattern,Path->Score,Path->Seconds,Path->Peak,Path->Reserve,Path->PeakRate,Path->Residual);
        const double Before=FPlatformTime::Seconds();
        if (!CheckedScore)
        {
            if (!Live) for (int K=0;K<4;++K) Path->Down[K]=P.Route[0].Foot(K).Rotation;
            if (!Route(P,Path.ToSharedRef(),Request,Seed,false,Live,Keep)) continue;
        }
        if (!Accept(P)) continue;
        UE_LOG(LogTemp,Verbose,TEXT("Bound route poses %d seconds %.6f"),P.Route.Num(),FPlatformTime::Seconds()-Before);
        if (Path->Pace.Num())
        {
            if (Live)
            {
                UE_LOG(LogTemp,Display,TEXT("Stride redirect keep %d seconds %.9f steps %d at %.12f"),
                    Keep,Path->Seconds,Path->Steps.Num(),P.Simulated);
            }
            else
            {
                UE_LOG(LogTemp,Display,TEXT("Stride selected %d of %d seconds %.9f steps %d start %.12f"),
                    Path->Pattern,Options.Num(),Path->Seconds,Path->Steps.Num(),P.Simulated);
            }
        }
        if (Path->WalkIntervals)
        {
            const auto& Entry=Path->Steps[Path->WalkIntervals].Start;
            UE_LOG(LogTemp,Display,TEXT("Bound stride %d ball %.9f system %.9f"),
                Path->WalkIntervals,Entry.Velocity().X,Entry.Travel().X);
        }
        if (Path->ExitIntervals)
        {
            const auto& Exit=Path->Steps[Path->Steps.Num()-Path->ExitIntervals].Start;
            UE_LOG(LogTemp,Display,TEXT("Bound walk out %d ball %.9f system %.9f"),
                Path->ExitIntervals,Exit.Velocity().X,Exit.Travel().X);
        }
        // Для независимого интегрирования реакции в журнале нужны обе
        // границы интервала: во время удара следующий отсчёт уже другой.
        if (UE_LOG_ACTIVE(LogTemp,VeryVerbose))
        {
            int Cursor=1;
            for (int Index=Keep;Index<Path->Steps.Num();++Index)
            {
                const auto& Step=Path->Steps[Index];
                FString Loads;
                for (int K=0;K<4;++K)
                {
                    const auto A=Step.Reaction(K,0.),B=Step.Reaction(K,1.);
                    Loads+=FString::Printf(TEXT(" %.8f %.8f %.8f %.8f %.8f %.8f"),A.X,A.Y,A.Z,B.X,B.Y,B.Z);
                }
                if (Path->Pace.Num())
                {
                    while (Path->Slices[Cursor].Step<Index) ++Cursor;
                    const auto& Sample=P.Route[Cursor-1];
                    // Момент трёх кончиков относительно общего центра масс
                    // имеет степень не выше четырёх. Пять значений достаточно
                    // для независимой проверки и между узлами.
                    FString Measurements;
                    for (int J=0;J<=4;++J)
                    {
                        const double U=J*.25;
                        const auto S=Step.At(U);
                        auto Center=S.G*GaitCat::Group;
                        for (auto H:S.Hand) Center+=H*HeadMass;
                        const auto At=Path->World(Center/Mass);
                        auto Torque=FVector::ZeroVector;
                        for (int K=0;K<4;++K) if (Step.Held(K))
                        {
                            const auto& Foot=Sample.Foot(K);
                            FStrideContact Contact;
                            if (!Contact.Resolve(*Path,Step,Foot,K,U)) return false;
                            for (int M=0;M<3;++M)
                                Torque+=((Foot.Claws[M].Point-At)*.01)^Contact.Forces[M];
                        }
                        Measurements+=FString::Printf(TEXT(" %.9f %.9f %.9f"),Torque.X,Torque.Y,Torque.Z);
                    }
                    const auto End=Step.At(1.);
                    for (int K=0;K<4;++K)
                    {
                        const auto A=Step.Start.Span(K),B=End.Span(K);
                        const auto& Law=Step.Spring[K];
                        Measurements+=FString::Printf(TEXT(" %.10f %.10f %.10f %.8f %.8f %.9f %.9f"),
                            A.Size(),B.Size(),Law.Rest,Law.K,(B-A)|Step.Push[K],
                            Step.Drive[K].Size(),Step.Change[K].Size()/Step.Dt);
                    }
                    UE_LOG(LogTemp,VeryVerbose,TEXT("Stride span %d %d%s"),Index,int(Path->Pace[Index]),*Measurements);
                }
                UE_LOG(LogTemp,VeryVerbose,TEXT("Bound span %d %d %.12f%s"),Index,Step.Mask,Step.Dt,*Loads);
            }
        }
        if (Path->Pace.Num()) return true;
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
