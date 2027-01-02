#include "GaitSurface.h"
#include "BeholderGaitMathLibrary.h"
#include "BeholderInertialRig.h"
#include "BeholderCombatDummy.h"
#include "BeholderEyeControl.h"
#include "GaitBindings.h"
#include "GaitClaws.h"
#include "GaitContact.h"
#include "GaitDrive.h"
#include "GaitDynamics.h"
#include "GaitPounce.h"
#include "GaitConstraints.h"
#include "GaitFilm.h"
#include "GaitFootholds.h"
#include "GaitMeter.h"
#include "GaitPrediction.h"
#include "GaitRollDynamics.h"
#include "GaitScatter.h"
#include "GaitTerrain.h"
#include "GaitWave.h"
#include "GaitWaypoints.h"
#include "Algo/AnyOf.h"
#include "Algo/Count.h"
#include "Async/Async.h"
#include "Async/ParallelFor.h"
#include "Components/ChildActorComponent.h"
#include "Components/BoxComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "Components/SphereComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "PhysicsEngine/BodySetup.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Kismet/GameplayStatics.h"
#include "UObject/StructOnScope.h"

namespace GaitSurface
{
namespace Motion::Leap::Cat { struct FPreview; struct FBrakePreview; }
using namespace GaitBindings;
using Math=UBeholderGaitMathLibrary;

static TAutoConsoleVariable<float> SwingLeanDegrees(TEXT("beholder.SwingLeanDegrees"),4.f,
    TEXT("Touchdown inclination in degrees (0 disables, including overshoot capped at 5)."));
static TAutoConsoleVariable<float> SwingLeanSeconds(TEXT("beholder.SwingLeanSeconds"),.6f,
    TEXT("Planned swing duration in seconds for full inclination."));
static TAutoConsoleVariable<int32> MeleeDemo(TEXT("beholder.MeleeDemo"),0,
    TEXT("Enable the training dummy approach and stab on the next Play."));

static void SetFlag(UObject* O,FName Name,bool Value)
{
    if (auto* P=Field<FBoolProperty>(O,Name)) P->SetPropertyValue_InContainer(O,Value);
}

static void SetIndex(UObject* O,FName Name,int Value)
{
    if (auto* P=Field<FIntProperty>(O,Name)) P->SetPropertyValue_InContainer(O,Value);
}

template<class T>
static const T* ValueOf(UObject* Object,FName Name)
{
    auto* P=Field<FStructProperty>(Object,Name);
    return P && P->Struct==TBaseStructure<T>::Get() ? P->ContainerPtrToValuePtr<T>(Object) : nullptr;
}

static const TArray<FVector>* Chain(AActor* Leg)
{
    auto* P=Field<FArrayProperty>(Leg,"Points");
    auto* V=P ? CastField<FStructProperty>(P->Inner) : nullptr;
    if (!V || V->Struct!=TBaseStructure<FVector>::Get()) return nullptr;
    const auto* Data=P->ContainerPtrToValuePtr<TArray<FVector>>(Leg);
    return Data->Num()==41 ? Data : nullptr;
}

// Call the existing Blueprint guards, including their output-only functions.
static bool Query(AActor* Actor,FName Name,FVector* Point=nullptr)
{
    auto* Fn=IsValid(Actor) ? Actor->FindFunction(Name) : nullptr;
    if (!Fn) return false;
    FStructOnScope Params(Fn);
    uint8* Data=Params.GetStructMemory();
    FBoolProperty* Result=nullptr;
    FStructProperty* Vector=nullptr;
    for (TFieldIterator<FProperty> It(Fn); It; ++It)
    {
        if (!It->HasAnyPropertyFlags(CPF_Parm)) continue;
        if (!It->HasAnyPropertyFlags(CPF_OutParm|CPF_ReturnParm)) return false;
        if (auto* B=CastField<FBoolProperty>(*It)) { if (!Result) Result=B; }
        else if (auto* V=CastField<FStructProperty>(*It); V && V->Struct==TBaseStructure<FVector>::Get()) Vector=V;
    }
    if (!Result || (Point && !Vector)) return false;
    Actor->ProcessEvent(Fn,Data);
    if (Point) *Point=*Vector->ContainerPtrToValuePtr<FVector>(Data);
    return Result->GetPropertyValue_InContainer(Data);
}

static AActor* DriverAt(AActor* Body,int Slot)
{
    auto* Socket=ObjectField<UChildActorComponent>(Body,FName(*FString::Printf(TEXT("Driver%d"),Slot)));
    auto* Driver=Socket ? Socket->GetChildActor() : nullptr;
    return IndexOf(Driver,"SocketIndex")==Slot ? Driver : nullptr;
}

struct FPatch
{
    TWeakObjectPtr<UPrimitiveComponent> Component;
    FTransform Frame=FTransform::Identity;
    FVector Point=FVector::ZeroVector, Normal=FVector::UpVector;
    double Grip=0;
    bool SamePatch(const FPatch& Other) const
    {
        return Point==Other.Point && Normal==Other.Normal && Grip==Other.Grip &&
            Component==Other.Component && Frame.Equals(Other.Frame,0.);
    }
};

struct FAnchor : FPatch
{
    // From eye to contact centroid, including the optional piercing depth.
    FVector Offset=FVector::ZeroVector;
    FQuat Rotation=FQuat::Identity;
    FPatch Claws[3];
    FVector Angles=FVector::ZeroVector;
    bool Tripod=false;
    bool Contoured=false;
    int LandingIndex=INDEX_NONE;
    // Только у числовой копии для подбора времени. Живой контакт всегда
    // запрашивает прочность в мире, в том числе после первого касания.
    double ForecastLimit=0.;
    // Tangent travel since this tripod deliberately skipped a beat.
    // Never shift the actual patch to represent the nominal footprint.
    FVector Lag=FVector::ZeroVector;
    FVector Head() const { return Point-Offset-Normal*(Grip>0 ? .8 : 0.); }
    bool SplitGrip() const
    {
        return Tripod && Algo::AnyOf(Claws,[this](const FPatch& C){return C.Component!=Component;});
    }
    bool SameSupport(const FAnchor& Other) const
    {
        if (Tripod!=Other.Tripod) return false;
        if (!Tripod) return SamePatch(Other);
        for (int I=0;I<3;++I) if (!Claws[I].SamePatch(Other.Claws[I])) return false;
        return true;
    }
};

// Stack-local to one uninterrupted series of sweeps. A new timer call,
// application of a pose or change of plan always starts a fresh batch.
struct FSample;
struct FSweepBatch
{
    struct FTipPose
    {
        FVector Head,Angles,Normal;
        FQuat Rotation;
        bool Piercing,Contoured;
        bool Matches(const FAnchor& A) const
        {
            return Angles==A.Angles && Head==A.Head() && Normal==A.Normal &&
                Rotation==A.Rotation && Piercing==(A.Grip>0.) && Contoured==A.Contoured;
        }
    };
    TOptional<FTipPose> Tips[8];
    TArray<FVector> Before,After,From,To,Pair;
    TArray<AActor*> Ignored;
    const FSample* LastChecked=nullptr;
    const TCHAR* Obstruction=nullptr;
    int Slot=-1;
    int Conflict=0; // физические номера обеих лап при взаимном пересечении
    bool Block(const TCHAR* What,int DriverSlot=-1,int PairMask=0)
    {
        Obstruction=What;
        Slot=DriverSlot;
        Conflict=PairMask;
        return false;
    }
};

namespace Edge { struct FSling; }
struct FSample
{
    FTransform Body;
    // After a change of working sockets the supporting normal need not
    // coincide with the shell's +Z. Zero restores the ordinary frame.
    FVector SupportNormal=FVector::ZeroVector;
    FVector Up() const { return SupportNormal.IsZero() ? Body.GetRotation().GetAxisZ() : SupportNormal; }
    int RollIndex=INDEX_NONE;
    TArray<FVector> Points[8];
    FQuat Last[8];
    FAnchor Feet[4];
    // Optional upper quartet, indexed after the four walking feet.
    TArray<FAnchor> Upper;
    uint8 Missing=0;
    bool Falling=false;
    bool Ballistic=false; // интервал ДО этой позы проходит без опор и поля
    double VerticalThrust=0.; // доля предельного усилия поля до касания
    // Transient angular momentum change, in body weights times cm.
    // A tipping support pair is not a static equilibrium.
    bool Arrest=false;
    uint8 InterceptMask=0;
    uint8 Guided=0; // внутренняя нумерация кистей, форма задана ребром
    TSharedPtr<const GaitDynamics::FHands> TailHands;
    // Только рассчитанные динамические перехваты на двух треногах.
    bool RimPivot=false;
    TSharedPtr<const Edge::FSling> Sling;
    double SlingTime=0.; // конец части исходного интервала
    int Prime=0; // >0: отрезков до толчка; −1: выход на новую грань после доворота
    uint8 Airborne=0; // одновременно движущиеся свободные кисти, включая противовес
    uint8 PushFeet=0;
    uint8 CatchPair=0; // принимающие захваты при довороте против тяжести
    FVector PushAxis=FVector::ZeroVector;
    FVector Moment=FVector::ZeroVector;
    int Count() const { return 4+Upper.Num(); }
    static int Slot(int K) { return K<4 ? 2*K : 2*(K-4)+1; }
    FAnchor& Foot(int K) { return K<4 ? Feet[K] : Upper[K-4]; }
    const FAnchor& Foot(int K) const { return K<4 ? Feet[K] : Upper[K-4]; }
    bool Loaded(int K) const { return !(Missing&(1<<K)) && K!=Swing && K!=Partner && Foot(K).Tripod; }
    bool FreeSeat(int SlotIndex) const
    {
        const int K=SlotIndex/2+4*(SlotIndex%2);
        if (K<Count() && (Foot(K).Tripod || K==Swing || K==Partner || !Foot(K).Angles.IsZero())) return false;
        return Points[SlotIndex].Num()==41 && !Points[SlotIndex].ContainsByPredicate([](FVector V){return !V.IsZero();});
    }
    FVector Acceleration=FVector::ZeroVector;
    FVector ExitVelocity=FVector::ZeroVector;
    double Drop=0.; // cm below the unobstructed walking height
    int Swing=-1;
    int Partner=-1;
    // Physical foot indices, including a pair just folded into their
    // sockets. A body shift or a change of support frame is not a step.
    int LastLanding=-1;
    int LastPartner=-1;
    bool Repeated(int K) const { return K>=0 && (K==LastLanding || K==LastPartner); }
    // A six-limb exchange is either two seated wrists joining four holds,
    // or two of six planted tripods lifting together. Count actual holds,
    // not available sockets, and never recruit a partly withdrawn limb.
    bool CanPair(int K,int L,bool Pivot=false) const
    {
        if (Count()!=8 || Swing>=0 || Partner>=0 || K==L || Repeated(K) || Repeated(L) ||
            Loaded(K)!=Loaded(L)) return false;
        if (!Loaded(K) && (!Points[Slot(K)].Last().IsZero() || !Points[Slot(L)].Last().IsZero())) return false;
        int Held=0;
        for (int I=0;I<Count();++I)
        {
            if (!Loaded(I)) continue;
            // A toe on a different component can disappear independently.
            // Keep an extra hold until the entire tripod has been replaced.
            if (Foot(I).SplitGrip()) return false;
            if (I!=K && I!=L)
            {
                if (Pivot && Foot(I).Grip<=0.) return false;
                ++Held;
            }
        }
        return Held==(Pivot ? 2 : 4);
    }
    bool OpenBeforeLoad=false;
    bool MidSwing=false;
    bool GuardDeparture=false;
    bool InCurl=false;
    bool AdaptiveLoads=false;
    // Positive during the fourth foot's load acceptance and release.
    int Unload=INDEX_NONE;
    double Transfer=0.;
    // Сколько интервалов останется на четырёх кистях после этой позы.
    int RelayLeft=INDEX_NONE;
    uint8 RelayPair=0; // две кисти, разгружаемые до следующей дуги подвеса
    // Длительность интервала на исходной кривой рельефа до локальной
    // коррекции по давлению когтей.
    double TerrainDt=0.;
    // Incoming touchdown, consumed once when the next swing is staged.
    int SettlingFoot=INDEX_NONE;
    double SettlingDegrees=0.,RecoveryWeight=0.;
    double Seconds=0;
    FSample() { for (auto& Q:Last) Q=FQuat::Identity; }
};

struct FRollSlice
{
    GaitDynamics::FWrench Ground;
    // Доля нагрузки на оболочку при подъёме с пола. Отрицательное
    // значение оставляет обычный расчёт удара / качения.
    double ShellShare=-1.;
    double Friction=0.;
    const TCHAR* Phase=nullptr;
    FPatch Pivot;
    bool ProtectEye=false;
    FVector Velocity=FVector::ZeroVector,Omega=FVector::ZeroVector;
    FVector Reaction[8];
    double Slip=0.;
    int Pushes=0;
    FRollSlice() { for (auto& F:Reaction) F=FVector::ZeroVector; }
};

// Исходная сетка интегратора на время одного незавершённого интервала.
// При повторном чтении в следующем кадре граница полушагов не сдвигается.
struct FForceSpan
{
    int Index=INDEX_NONE;
    bool Ramp=false;
    bool UniformReach=false;
    bool ExactDrive=false;
    uint8 FromSeat=0; // начало вылета сохраняется и после первого разреза
    double Duration=0.;
    GaitDynamics::FState Start,Finish;
    GaitDynamics::FForces Entry,Mid,End;
    FVector Wrist[8];
    TSharedPtr<const FSample> InitialShape;

    GaitDynamics::FState At(double T) const
    {
        // Полный интервал уже интегрирован при первом разрезе. Повторное
        // сложение сил после вычитания реакций кистей меняет младшие биты.
        if (T==Duration) return Finish;
        auto S=Start;
        // На прямом взмахе Reach обе руки интегрируются полушагами,
        // но результирующее усилие на шар постоянно. Как в IntegrateSpan,
        // применить его один раз от начала интервала до разреза.
        if (UniformReach)
        {
            S.Advance(End.Total,T);
            return S;
        }
        if (Ramp)
        {
            const double U=T/Duration;
            const GaitDynamics::FWrench To{
                FMath::Lerp(Entry.Total.Force,End.Total.Force,U),FMath::Lerp(Entry.Total.Torque,End.Total.Torque,U)};
            S.AdvanceRamp(Entry.Total,To,T);
            return S;
        }
        S.Advance(Mid.Total,FMath::Min(T,.5*Duration));
        if (T>.5*Duration) S.Advance(End.Total,T-.5*Duration);
        return S;
    }
};

namespace Vines { struct FForecast; }
struct FSupportSearch;
struct FClockTask;
struct FClockInput
{
    double Rate,Spin,Health[8];
    bool Bare;
    double FrameSeconds=0.;
};

// Черновик поперечного сечения: не начинать заново перебор пар после
// тяжёлой подгонки трёх когтей. Индексы относятся только к этому сечению.
struct FGradeSurvey
{
    struct FStrip
    {
        double Begin,Y,Half,Slope,Intercept;
        bool Contour=false;
        double Height(double X) const { return Intercept+Slope*X; }
    };
    struct FOptions { FAnchor Feet[4]; };
    struct FCross
    {
        FStrip Best{};
        TArray<FAnchor> Surface;
        TArray<uint8> Tested,Valid;
        TArray<FVector2D> Lift;
        double Cost=BIG_NUMBER;
        int Left=0,Right=1;
    };
    TOptional<FCross> Cross;
    TArray<FStrip> Strips;
    TArray<GaitTerrain::FStation> Sites;
    TArray<FOptions> Options;
    double Scan=0.,Distance=0.;
    int FrontStart=0,NextSite=0;
};

// Только прогноз с проверенного выхода склона. Пока обследование не
// завершено, этот план нельзя принять даже как частично готовый Vault.
struct FScatterSurvey
{
    TOptional<FGradeSurvey> Grade;
    struct FRun { FAnchor Best; double First,End; };
    struct FFit
    {
        TArray<GaitTerrain::FKnot> Knots;
        int Failed=INDEX_NONE;
    };
    TArray<FRun> Runs;
    TArray<GaitScatter::FSite> Sites;
    TArray<FAnchor> Anchors;
    TArray<GaitScatter::FTransfer> Moves;
    TArray<uint64,TInlineAllocator<3>> Rejected;
    TFuture<TArray<GaitScatter::FTransfer>> Search;
    TFuture<FFit> Fit;
    TArray<int> Order;
    TArray<double> Peaks;
    double Edge=0.,X=0.,Lane=0.;
    int Offered=0,Exits=0;
    bool Started=false,Complete=false,Expanded=false;
};

struct FPlan
{
    TOptional<FClockInput> Frozen;
    TSharedPtr<FClockTask> ClockTask;
    void CopyTerrainSlice(double FrameSeconds);
    // Проход до входа следующего окна ведётся отдельно от живых часов.
    struct FArrival
    {
        GaitDynamics::FState State;
        GaitDynamics::FForces Loads;
        int Through;
    };
    TOptional<FArrival> TerrainArrival;
    // Только прогноз выхода из уже проверенных коротких шагов перед
    // кромкой или длинным рельефом. Ни один из шагов им не исполняется.
    TFuture<TOptional<FArrival>> ApproachExit;
    bool ExactApproach=false,TriedApproach=false;
    // Только обследование за проходной точкой. До выдачи команды
    // владелец и Intent всех окон по-прежнему относятся к старой цели.
    bool SurveyBeyond=false;
    uint32 SurveyRevision=0;
    // Прогноз за точкой обязательного покоя не является продолжением
    // текущей команды. Принимать его можно только после выдачи следующей.
    TSharedPtr<FPlan> NextEdge;
    bool TriedNextEdge=false;
    FVector PreviewNormal=FVector::ZeroVector;
    bool PreviewExchange=false;
    // При движении вдоль грани сохранять место перебора до проверки
    // полной динамики выбранной расстановки. Отказ возможен до отрыва.
    struct FFaceTrial
    {
        FVector Direction;
        double Range,Limit;
        int Mode,Skip=0,Visited=0;
    };
    TOptional<FFaceTrial> FaceTrial;
    bool RetryFace();
    double ForceRate() const;
    double SpinLimit() const;
    TSharedPtr<const FForceSpan> SpanInProgress;
    GaitDynamics::FState Dynamics;
    GaitDynamics::FForces Effort;
    double Simulated=0.;
    FVector Impulse=FVector::ZeroVector,AngularImpulse=FVector::ZeroVector;
    TArray<GaitDynamics::FSpeed> RatesOfBody;
    // При срыве задаём усилия, а не будущую скорость корпуса.
    TArray<GaitDynamics::FForces> Suspension;
    int TimedThrough=0;
    double TimedForceRate=0.;
    // Если на прямой вес уже принят лапами, сохраняем резерв на случай
    // отключения поля. Учитывается и при дроблении шага внутри кадра.
    bool FootDrive=false;
    bool OnFeet() const { return FootDrive || (Frozen ? Frozen->Bare : IsTelekinesisSuppressed(Host.Get())); }
    // Прогноз раскачки и прямое продолжение срыва должны иметь одну
    // область вылета: отказ прогноза не укорачивает натянутую лапу.
    bool SwingRecovery() const { return Emergency || (!Suspension.IsEmpty() && !BankCatch); }
    struct FReleaseTimes { double Left[8]; };
    TArray<FReleaseTimes> ReleaseTimes;
    bool Directed=false;
    bool AirBlocked=false;
    bool Coasting=false;
    bool Emergency=false;
    TOptional<uint32> BlockedRevision;
    struct FLowerStep
    {
        FAnchor Site;
        int Foot;
        double ClearanceZ;
    };
    TOptional<FLowerStep> LowerStep;
    bool BankCatch=false;
    bool Prescribed=false;
    bool SettlingLoads=false;
    int LaunchBalance=0; // выравнивание опор перед приседом или после перехвата
    int PublishGrip=INDEX_NONE; // показать нагруженный захват до его разгрузки
    // При передаче веса и в прыжке можно вывести промежуточную позу
    // предписанного движения, сохраняя усилия исходных полушагов.
    bool CanSplitDrive() const
    {
        return (!Prescribed || SettlingLoads || !BoundWindows.IsEmpty() ||
            (LaunchBalance==Cursor+1 && LaunchBalance==Checked)) && RollPath.IsEmpty();
    }
    bool AdvanceSling(int J,double Seconds,GaitDynamics::FState& State,GaitDynamics::FForces& EffortAt,
        GaitDynamics::FForces* First,FSample* Partial=nullptr) const;
    FVector VineAxis=FVector::ZeroVector;
    // Вход в амортизацию можно пересчитать, пока кисти ещё в полёте.
    struct FJumpWindow
    {
        int Landing;
        double Depth,Air,Travel;
        FVector Forward;
        int Braked=INDEX_NONE; // последняя поза амортизации перед доводкой
    };
    TOptional<FJumpWindow> JumpWindow;
    struct FBound { int Launch,Landing,Bottom,End; };
    TArray<FBound> BoundWindows;
    TSharedPtr<const GaitPounce::FPath> CatPath;
    TSharedPtr<Motion::Leap::Cat::FPreview> PouncePreview;
    TSharedPtr<Motion::Leap::Cat::FBrakePreview> BrakePreview;
    int PounceAt=INDEX_NONE;
    double PounceTail=0.; // остаток интервала после пересечения порога команды
    GaitCat::FWork CatWork;
    bool CatSite(const FAnchor& Seed,FVector Wrist,FAnchor& Result,bool Surface=false) const;
    bool CatShape(FSample& S,const GaitPounce::FPose& Pose,double Elapsed) const;
    bool CatAdvance(int J,double Seconds,GaitDynamics::FState& State,GaitDynamics::FForces& Forces,
        GaitDynamics::FForces* First,FSample* Partial=nullptr) const;
    // Ориентир для внутреннего распора в каждом полушаге; фактическое
    // распределение опорных реакций каждый раз решает Coupled.
    struct FPressure { FVector Aim[2][8]{}; };
    TMap<int,FPressure> BoundPressure;
    TSharedPtr<Vines::FForecast> VineForecast;
    TSharedPtr<FSupportSearch> FirstBrace;
    TSharedPtr<FPlan> ShoreStep;
    void BalanceField(const FSample& Pose,GaitDynamics::FForces& Forces) const;
    bool Levitating=false;
    int Obstructed=INDEX_NONE;
    int AvoidSlot=INDEX_NONE; // преграда на прерванном участке, до отвода
    TOptional<GaitDynamics::FSpeed> FinalSpeed;
    FVector CruiseExit=FVector::ZeroVector; // пожелание на стыке окон, не скорость заданной цели
    // Перегрузка опоры в последнем неудачном проходе подбора, в ньютонах.
    struct FLoadShortage
    {
        int Interval=0,Slot=INDEX_NONE;
        double Needed=0.,Limit=0.;
    };
    bool PrepareDynamics(int Through,bool TrialPlan=false,FLoadShortage* Shortage=nullptr);
    bool TrialDynamics();
    bool Integrate(int J,GaitDynamics::FState& State,GaitDynamics::FForces& Forces,
        GaitDynamics::FForces* First=nullptr,double* Stretch=nullptr) const;
    bool IntegrateSpan(const FSample& A,const FSample& B,const GaitDynamics::FSpeed& Exit,
        GaitDynamics::FState& State,GaitDynamics::FForces& Forces,GaitDynamics::FForces* First,
        int J,double* Stretch=nullptr,const GaitDynamics::FForces* Aim=nullptr) const;
    bool Resolve(const FSample& Pose,const FSample* Before,const GaitDynamics::FWrench& Request,
        GaitDynamics::FForces& Forces,int Release=0,const GaitDynamics::FForces* Aim=nullptr,
        const GaitDynamics::FHands* Hands=nullptr,bool GuardLift=false) const;
    FVector HandAt(const FSample& S,int K) const
    {
        const int I=FSample::Slot(K);
        return (Roots[I]*S.Body).TransformPosition(S.Points[I].Last());
    }
    GaitDynamics::FHands HandExit(const FSample& A,const FSample& B,const FSample* C,
        double T,double U,const GaitDynamics::FSpeed& Exit) const;
    bool Coupled(const FSample& A,const FSample& B,const GaitDynamics::FWrench& Request,
        const GaitDynamics::FHands& Hands,GaitDynamics::FForces& Forces,int Release,
        const GaitDynamics::FForces* Aim,bool GuardLift=false) const;
    bool SwingLoads(const FSample& A,const FSample& B,const GaitDynamics::FHands& Exit,
        double Dt,GaitDynamics::FForces& Loads,GaitDynamics::FForces* First,int Release) const;
    bool LimitEffort(const FSample& S,const GaitDynamics::FForces& Previous,GaitDynamics::FForces& Forces,
        double Dt,double* Stretch=nullptr,int J=INDEX_NONE,double LeftInSample=0.,bool ExactSpan=false) const;
    void React(int J,double Seconds,const GaitDynamics::FForces& First,const GaitDynamics::FForces& Last,
        const FForceSpan* Span=nullptr,double TailSeconds=0.);
    TWeakObjectPtr<AActor> Owner,Target;
    TWeakObjectPtr<AActor> Drivers[8],Legs[8];
    FTransform Roots[8],Shell,Intent;
    TArray<TWeakObjectPtr<AActor>> Excluded;
    FCollisionQueryParams ContactQuery{SCENE_QUERY_STAT(BeholderContact),true};
    FCollisionQueryParams BoundsQuery{SCENE_QUERY_STAT(BeholderChainBounds),false};
    FCollisionObjectQueryParams Filters[8];
    TArray<double> Tubes,Eyes;
    TArray<TEnumAsByte<EObjectTypeQuery>> Types[8];
    double Limits[8],Widths[8],Bends[8];
    double Radius=0, Credit=0, LastTime=0;
    double PreviewSeconds=0.;
    int Serial=0,Cursor=0,Checked=0;
    bool Running=false,Corner=false;
    bool Spatial=false;
    bool Flow=false,Previewed=false;
    double StepClearance[4]={};
    bool Narrow=false;
    // A vault has several successive landings per claw. Keep all of them
    // guarded, rather than only the four contacts at the far end.
    bool Vault=false;
    double CrossHeight=0.;
    bool Opening=false;
    bool Deploying=false;
    bool Deploy();
    bool NewStance=false,Aligning=false,Uneven=false;
    int SearchPass=0;
    int ApproachTrial=0;
    bool RetryLocal=false,BridgeStep=false;
    bool FindFoot(int K,FVector Ray,double Depth,FAnchor& Site,bool Initial) const;
    bool Reposition(bool VerifyNow=false);
    bool LocalStep(FVector Travel,double Span);
    bool SettleClock();
    bool Assist=false;
    // Actual releases only, shared by all sockets. Store in component
    // space so a moving deck does not leave a phantom grip in the air.
    struct FRelease
    {
        TWeakObjectPtr<UPrimitiveComponent> Surface;
        FVector Local;
    };
    TArray<FRelease> Recent;
    void RememberReleases(int Through,TArray<FRelease>& History) const;
    bool Revisit(const FAnchor& Site) const
    {
        return Recent.ContainsByPredicate([&](const FRelease& R)
        {
            return R.Surface==Site.Component &&
                FVector::DistSquared(Site.Frame.TransformPosition(R.Local),Site.Point)<225.;
        });
    }
    bool EdgePass=false;
    bool ChangingFeet=false;
    bool PrepareUpperRigs() const;
    bool LinkFaces(double Limit,int Speed);
    int LinkAttempt=INDEX_NONE;
    TArray<FWaypoint> LinkWaypoints;
    bool RetryLink();
    bool FaceStride(FVector Travel,FVector Normal,bool Exchange);
    bool CrossEdge(FVector Destination,FVector Normal,bool Continuous=true);
    bool StageSheet=false;
    bool OverlapSheet(FVector Destination,FVector Normal);
    FVector EdgeRetryNormal=FVector::ZeroVector;
    bool ShortRunup=false,RetryRunup=false;
    bool RetrySeparate=false,RetrySingles=false,PairEdges=true;
    bool RetryEdge();
    bool CatchEdge();
    int StrikeSlot=INDEX_NONE,ImpactPose=0;
    double StrikeRetry=0.;
    bool StrikeRoute();
    bool StrikeWindow(int Slot,FVector Contact);
    int AdvanceStrike(AActor* Body,UBeholderCombatDummy* Dummy,double Now);
    bool TipHit(FHitResult& Hit) const;
    bool ApproachDummy(double Distance,int Speed);
    TArray<FRollSlice> RollPath;
    bool PlacingFeet() const
    {
        return Deploying && Cursor+1<Route.Num() && (RollPath.IsEmpty() || !RollPath[Cursor].Phase);
    }
    bool OnTrack() const
    {
        return RollPath.IsValidIndex(Cursor) && RollPath[Cursor].Pivot.Component.IsValid();
    }
    bool BuildRoll();
    bool RollContact(const FSample& Pose) const;
    bool RollSupport(AActor* Body);
    bool AssistStep(FVector Travel);
    bool SelectSupports(FVector Travel,bool Finish,double Inset=0.,FSupportSearch* Search=nullptr);
    bool WalkTransfers(TConstArrayView<int> Order,const FSample& Pose,FVector Beat,TFunctionRef<bool()> Accept);
    bool CarryStride(const int (&Order)[4],const FAnchor (&Sites)[4],FVector Travel);
    bool ChangeBrace(int K,const FAnchor& Site,FVector Carry=FVector::ZeroVector);
    bool ChangePair(int K,const FAnchor& A,int L,const FAnchor& B,FVector Carry=FVector::ZeroVector);
    bool ClearBeat(int Base) const;
    bool Brace();
    bool ReleaseBraces();
    bool Transfer(int K,const FAnchor& Goal,FVector Travel,int Partner=-1,const FAnchor* Other=nullptr);
    bool BraceSite(const FSample& S,int K,FVector Travel,FVector Direction,FAnchor& Site,bool Fit,double Inset=0.) const;
    bool Rescue();
    bool CatchDrop();
    bool CatchMotion(FVector Push=FVector::ZeroVector);
    bool CatchBank(FVector Push,AActor* Resume=nullptr);
    bool NeedsBraces(FVector Direction,double Range) const;
    FVector TerminalFace(FVector Destination) const;
    bool Deflect(FVector Velocity);
    bool Ride(AActor* Body,double Dt);
    bool MovingDeck=false;
    FVector DeckVelocity=FVector::ZeroVector;
    FVector DeckAcceleration=FVector::ZeroVector;
    GaitDynamics::FHands DeckMotion;
    double LidScale=0.;
    mutable TSharedPtr<GaitClaws::FHulls> ClawHulls;
    TArray<FAnchor> Landings;
    bool Independent=false;
    bool ScatteredRoute=false;
    int CompletedLandings=0;
    int CheckedRunway=0;
    bool ReplaceCrossing();
    TSharedPtr<FPlan> Continuation(const FSample& StancePose) const;
    // Only a verified four-foot station may hand a long grade to the
    // next window. The direction stays horizontal across changes in pitch.
    FVector GradeAxis=FVector::ZeroVector;
    bool ContinueGrade=false;
    bool Traverse(FVector Direction,double Range,int Mode,double Entry=0.,double Pitch=0.);
    bool Footholds(FVector Direction,double Range,int Mode,double Edge);
    bool Terrain(FVector Direction,double Range,double Limit,int Mode);
    bool Synchronize(const TArray<int>& Order,const TArray<double>& Heights,
        const TArray<FVector>& Profile,FVector Direction,double Distance,double Lateral,bool Joined);
    bool Retiming();
    void AllowTransfers();
    bool Immediate=false;
    TSharedPtr<FScatterSurvey> Survey;
    TFuture<TSharedPtr<FPlan>> Baking;
    // Только параметры запроса, без ссылки на перемещаемый план. Пока
    // выполняется повторный поиск, длинные рёбра графа недоступны.
    TFunction<bool(FPlan&)> ShortCrossing;
    bool Bake(TArray<GaitTerrain::FKnot> Knots,TArray<int> Order,TArray<double> Peaks);
    bool Expand(const TArray<GaitTerrain::FKnot>& Knots,const TArray<int>& Order,const TArray<double>& Peaks);
    bool FitFolds(int I);
    bool Collect();
    bool FitTripod(int Swing,const FAnchor& Arrival,double Apex,FVector Direction,double InitialPitch,
        GaitTerrain::FKnot& Lift,GaitTerrain::FKnot& Land) const;
    bool Scattered(FVector Direction,double Range,int Mode,double Edge,FVector ScanOffset=FVector::ZeroVector);
    double Remaining=0.;
    double RouteRemaining=0.;
    double DesiredDrop=0.,BrakeDistance=BIG_NUMBER;
    bool LowPass() const { return DesiredDrop>0. || Route[0].Drop>0.; }
    static constexpr double StepSetback=140.,StepSlack=15.;
    bool Headroom(FVector Horizon,bool* LowAhead=nullptr,double* StepRunway=nullptr);
    bool AdjustHeight();
    int Pace=0,RequestedPace=0;
    // Snapshot on the game thread. Never change an airborne plan's clock.
    double Tempo=1.;
    double CruiseSpeed(int Mode) const
    {
        return FMath::Min(GaitDrive::Speeds[4],GaitDrive::Speeds[Mode]*Tempo);
    }
    bool TimeBeat(int Base,double Nominal,double Minimum);
    TSharedPtr<GaitPrediction::FTraffic> Traffic;
    GaitPrediction::FDecision Decision;
    uint32 PreviewRevision=0;
    double PredictedStart=-1.;
    bool Waiting=false;
    double RetryTime=0.;
    bool TimedCruise(FVector Direction,double Range,double Limit,int Mode,double Delay);
    bool Intercept(double Delay,double Horizon) const;
    TSharedPtr<FPlan> Ahead;
    TSharedPtr<FPlan> GroundArrival;
    bool TriedGround=false;
    TArray<FSample> Route;
    TArray<FVector> Reactions;
    FAnchor Goals[4];
    FTransform End;
    TWeakObjectPtr<AActor> Host;
    FVector Center(const FSample& S) const { return (Shell*S.Body).GetLocation(); }
    FTransform PublishedPose(const FSample& S,const GaitDynamics::FState& State) const
    {
        FTransform Result(State.Orientation,FVector::ZeroVector,S.Body.GetScale3D());
        Result.SetLocation(State.Center-(Shell*Result).GetLocation());
        return Result;
    }
    void Orient(FSample& S,const FQuat& Rotation,const FVector& Pivot) const
    {
        S.Body.SetRotation(Rotation.GetNormalized());
        S.Body.AddToTranslation(Pivot-Center(S));
    }
    TArray<AActor*> Ignore() const
    {
        TArray<AActor*> List;
        for (auto Item:Excluded) if (Item.IsValid()) List.Add(Item.Get());
        return List;
    }
    bool Init(AActor* Body,const FSample* Previous);
    bool Probe(FVector From,FVector To,FPatch& Out,bool Hook=false) const;
    bool PatchCurrent(const FPatch& A) const;
    bool FitClaws(const FAnchor& Seed,FAnchor& Hit,double MinHeight=0.,bool Contour=false,
        FVector Axis=FVector::ZeroVector,bool FixWrist=false) const;
    bool FitGround(const FAnchor& Seed,FAnchor& Hit,int K,bool Contour,bool ProbeOnly=false) const;
    bool Plant(const FAnchor& Seed,FAnchor& Hit,double Search=0.) const;
    bool SpreadClaws();
    bool ClawsClear(const FAnchor& A,const FAnchor& B) const;
    bool Current(const FAnchor& A) const;
    bool SupportsCurrent(const FSample* Held) const;
    bool Ground(FVector Move,double Lift);
    bool Replanted=false;
    bool Bridge(FVector Direction,double Range,double Limit,int Mode,bool Recover=false);
    bool RedirectLanding();
    bool Replant(int Lost);
    TArray<FWaypoint> Waypoints;
    TSharedPtr<FGroundSearch> Detour;
    FVector ExitTangent=FVector::ZeroVector;
    bool RetriedEdge=false;
    bool FindRoute(FVector Destination,FVector FinalNormal,bool OnGround,FVector Rejected=FVector::ZeroVector,
        bool AllowPartial=false,FGroundSearch* Search=nullptr);
    FVector StanceOffset(int K,double HalfSpan) const;
    bool DetourStep(FVector Move,double HalfSpan,int Speed);
    bool Reroute(int Speed);
    bool Follow(double Step,int Speed);
    bool Approach(FVector Move,double Lift,int Speed);
    bool Cruise(FVector Direction,double Range,double Limit,int Mode,bool LookAhead=true,double GoalYaw=0.);
    bool CompareCycles(FVector Direction,double Range,double Length,int Mode);
    bool Cycle(FVector Travel,double Speed,bool Telescopic,bool RoundStep=false,double Yaw=0.,int OrderTrial=0);
    bool TurnStride(FVector Travel,double Speed,double Angle,bool Complete=false);
    bool PivotStep(double Angle,int Mode);
    bool Steer(FVector Travel,double Speed);
    bool FocusCurrent() const;
    bool Pivoting=false;
    bool PivotInsteadOfStride=false;
    TOptional<FVector> FocusPoint;
    int PreviewDepth=0;
    double BrakeReserve() const;
    int ForecastDepth(double FrameSeconds);
    void Forecast(double FrameSeconds,int Depth,double Delay=0.);
    bool SelectFace(double Step,bool SeekClimb=false);
    bool NeedsExchange(FVector Up,FVector Normal) const;
    bool Surface(FVector Destination,FVector Normal,double Step);
    bool Build(double Seconds);
    bool AddPhase(int Foot,const FTransform& Destination,int Count,double Duration,
        TConstArrayView<GaitTerrain::FKnot> Segment={});
    // Stage a swing through load acceptance. Keep the original poses
    // available for retry, including any already accepted incoming lean.
    struct FLeanTrial
    {
        TArray<FSample> Poses;
        int Landing=0,Finish=0;
        double Duration=0.,Elapsed=0.,Degrees=0.,Recovery=0.;
        int Attempt=0;
    } LeanTrial;
    int LeanThrough=0,ArrivalEnd=0,Handoff=-1;
    int EntryBrake=0;
    bool PrepareEntry();
    double ExitLean=0.,ExitRecovery=0.;
    int TravelEnd() const { return Handoff>=0 ? Handoff : Route.Num()-1; }
    TArray<double> StrideTimes;
    double StrideSpeed=0.;
    // Опорный ход с длинным вылетом. До подтверждения следующего окна
    // за точкой стыка всегда остаётся проверенный выход в обычную стойку.
    struct FReachBeat
    {
        int End;
        // Для переноса сохраняем скорость входа. На четырёх опорах
        // задаём долю крейсерской скорости и усилия перед отрывом.
        double Fraction;
        int Lift;
        GaitDynamics::FForces Goal;
    };
    TArray<FReachBeat> ReachBeats;
    TArray<GaitDynamics::FForces> ReachLoads;
    int ReachJoin=INDEX_NONE,ReachExit=INDEX_NONE;
    bool StepApproach=false;
    double ReachScale=1.,ReachRequest=0.;
    FVector ReachAxis=FVector::ZeroVector;
    bool TimeReach();
    bool LongStride(FVector Axis,double Range,int Mode,double Carry=0.);
    double StrideWidth() const;
    // На стыке интегрированных окон остаток может быть меньше целого
    // цикла на погрешность вычитания координат. Длину пути не округляем.
    static constexpr double MinSquare=60.-UE_DOUBLE_KINDA_SMALL_NUMBER;
    bool SquareRun(FVector Axis,double Range,int Mode,bool Gather=false,double Lane=0.);
    bool Passage(FVector Axis,double Range,int Mode);
    void ForecastReach();
    void MovingTransfers();
    bool TimeStride(double Limit);
    void JoinMovingStride();
    bool JoinedStride=false,TriedJoin=false,BetweenSamples=false;
    void JoinStride();
    bool PrepareSpan(int J,const GaitDynamics::FState& State,const GaitDynamics::FForces& Prior,
        FForceSpan& Span,bool Exact,bool RequireMiddle) const;
    bool FrameSample(int J,double Seconds,FSample& Pose,GaitDynamics::FState& State,
        GaitDynamics::FForces& First,GaitDynamics::FForces& Last,const FForceSpan* Span=nullptr) const;
    bool CanSubstep(double Dt) const;
    double FrameBudget(double Dt,int Through) const;
    bool Incline(FSample& S,int Foot,double Degrees) const;
    int RecoveryEnd(int Land,double& Seconds) const;
    bool Recover(FSample& S,int Foot,double Degrees,double Phase) const;
    bool CarryLanding(const FPlan& Previous);
    bool PreflightNext(FSweepBatch& Batch);
    bool Clear(const FSample& A,const FSample& B,FSweepBatch& Batch,bool Trial=false,bool Prechecked=false) const;
    bool Live(AActor* Body,bool CheckContacts=true) const;
    bool CommitChecked(AActor* Body,int Next,const FPlan* StaticWorld=nullptr,double Partial=0.);
    bool Stance(AActor* Body);
    void Stop(AActor* Body,int Outcome);
};

static TMap<TWeakObjectPtr<AActor>,TSharedPtr<FPlan>> Plans;
bool OwnsMotion(AActor* Body) { return Plans.Contains(Body); }
bool AwaitingFirstStance(AActor* Body)
{
    const auto* Plan=Plans.Find(Body);
    return !Plan || (*Plan)->PlacingFeet();
}
struct FMotionOrder;
static const FBeholderMotionGoal* SurfaceTarget(const FPlan& P,bool Preview=false);
struct FCondition
{
    TArray<FMovementNotice> Notices;
    bool Suppressed=false;
    uint32 LoadRevision=0;
    // Секунды работы на позу и отношение времени мира к реальному.
    // Оценки используются только для очередности проверок, не интегратором.
    double SweepCost=.00016,ClockCost=.00045,WorldRate=1.,LastForecast=0.;
    int TerrainPoses=0;
    FVector FieldImpulse=FVector::ZeroVector;
    TSet<TWeakObjectPtr<AActor>> Known;
    double Health[8]={1.,1.,1.,1.,1.,1.,1.,1.};
    // Only on a completely folded, unloaded hand. The route retains its own
    // closed starting pose so recruiting a lookout never alters a planned grip.
    double Lookout[8]={};
    TOptional<FQuat> Seats[8];
    TSharedPtr<FMotionOrder> Order;
    bool Neutralized() const { return Algo::Count(Health,0.)>=5; }
};
static TMap<TWeakObjectPtr<AActor>,FCondition> Conditions;

// Номера закреплены в docs/MovementFallbacks.md. Сообщаем о решении
// исполнителя, а не о каждой неудачной пробе внутри планировщика.
enum class EMoveLimit : uint8
{
    Role=2, WrappedTether=4, NewGoal=6, Material=7
};

static const TCHAR* Improvement(EMoveLimit Limit)
{
    switch (Limit)
    {
    case EMoveLimit::Role: return TEXT("согласование ролей лап");
    case EMoveLimit::WrappedTether: return TEXT("расчёт натяжения при огибании");
    case EMoveLimit::NewGoal: return TEXT("переход между манёврами");
    case EMoveLimit::Material: return TEXT("расчёт разрушения опоры");
    }
    checkNoEntry();
    return TEXT("");
}

static void Remind(AActor* Body,EMoveLimit Limit,const TCHAR* Decision,int Slot=INDEX_NONE)
{
    if (!IsValid(Body) || !Body->GetWorld() || Body->GetWorld()->bIsTearingDown) return;
    const double Now=Body->GetWorld()->GetTimeSeconds();
    const int Code=int(Limit);
    auto& Notices=Conditions.FindOrAdd(Body).Notices;
    Notices.RemoveAll([Now](const FMovementNotice& N){return N.Until<=Now;});
    // Не скрывать другой исход того же ограничения или конфликт другой лапы.
    constexpr double Lifetime=8.;
    FString Text=FString::Printf(TEXT("MOV-%02d  |  "),Code);
    if (Slot>=0) Text+=FString::Printf(TEXT("Лапа %d: "),Slot);
    Text+=Decision;
    Text+=TEXT("  |  Нужно: ");
    Text+=Improvement(Limit);
    if (auto* Active=Notices.FindByPredicate([&](const auto& N){return N.Text==Text;}))
    {
        Active->Until=Now+Lifetime;
        return;
    }
    UE_LOG(LogTemp,Warning,TEXT("Beholder %s: %s  |  %s"),*Body->GetName(),*Text,*Body->GetActorLocation().ToString());
    Notices.Add(FMovementNotice{Now+Lifetime,MoveTemp(Text)});
}

TConstArrayView<FMovementNotice> MovementNotices(AActor* Body)
{
    if (const auto* State=Conditions.Find(Body)) return State->Notices;
    return {};
}

static void ClaimForMotion(AActor* Body,UBeholderEyeControl& Eyes,int Slot)
{
    const int Before=Eyes.ChargingCount();
    if (Eyes.ReleaseEye(Slot) && Eyes.ChargingCount()<Before)
        Remind(Body,EMoveLimit::Role,TEXT("движению нужна лапа, зарядка луча прервана"),Slot);
}
static TAutoConsoleVariable<float> MaxAngularSpeed(TEXT("beholder.MaxAngularSpeed"),5.f,TEXT("рад/с"));
static TAutoConsoleVariable<float> MaxLevitationSpeed(TEXT("beholder.MaxLevitationSpeed"),.85f,TEXT("м/с"));
static TAutoConsoleVariable<float> RollGrip(TEXT("beholder.RollGrip"),.65f,
    TEXT("Коэффициент трения при контакте корпуса с полом и дорожкой качения."));
static TAutoConsoleVariable<float> LegForceRate(TEXT("beholder.LegForceRate"),3500.f,
    TEXT("Максимальная скорость изменения вектора силы каждой лапы, Н/с (>0)."));
double ActiveForceRate() { return LegForceRate.GetValueOnGameThread(); }
double FPlan::ForceRate() const { return Frozen ? Frozen->Rate : ActiveForceRate(); }
double FPlan::SpinLimit() const { return Frozen ? Frozen->Spin : MaxAngularSpeed.GetValueOnGameThread(); }
static TAutoConsoleVariable<float> WalkSpeed(TEXT("beholder.WalkSpeed"),2.f,
    TEXT("Желаемая скорость длинного шага на прямой, м/с (>0)."));
struct FFacingRequest
{
    EBeholderFacing Mode=EBeholderFacing::Fixed;
    TWeakObjectPtr<AActor> Focus;
};
static TMap<TWeakObjectPtr<AActor>,FFacingRequest> FacingRequests;

bool IsTelekinesisSuppressed(AActor* Body)
{
    const auto* Condition=Conditions.Find(Body);
    return Condition && Condition->Suppressed;
}

bool GazeDirection(AActor* Body,FVector Origin,FVector& Direction)
{
    const auto* Request=FacingRequests.Find(Body);
    if (!Request) return false;
    Direction=Body->GetActorForwardVector();
    if (Request->Mode==EBeholderFacing::Combat && Request->Focus.IsValid())
    {
        auto* Focus=Request->Focus.Get();
        FVector Aim=Focus->GetActorLocation();
        if (Focus->ActorHasTag("BeholderCombatDummy"))
            if (auto* Mesh=Focus->FindComponentByClass<USkeletalMeshComponent>())
                Aim=Mesh->GetSocketLocation("spine_03");
        Direction=(Aim-Origin).GetSafeNormal();
    }
    return true;
}

bool CanRedirectEye(AActor* Body)
{
    const auto* Status=Conditions.Find(Body);
    return (!Status || !Status->Neutralized()) && !FacingRequests.Contains(Body);
}

static TMap<TWeakObjectPtr<AActor>,FString> Refusals;
static int Refuse(AActor* Body,const TCHAR* Reason,int Slot=-1)
{
    const FString Message=Slot<0 ? FString(Reason) : FString::Printf(TEXT("Лапа %d: %s"),Slot,Reason);
    Refusals.Add(Body,Message);
    UE_LOG(LogTemp,Warning,TEXT("Beholder: %s at %s"),*Message,*Body->GetActorLocation().ToString());
    return -1;
}

// ClawContacts публикует только ненулевые реакции. В самый момент
// посадки захват уже есть, но обе полуволны нагрузки ещё впереди.
bool PlantedOn(AActor* Body,AActor* Deck)
{
    const auto P=Plans.FindRef(Body);
    if (!P || !Deck) return false;
    const auto& S=P->Route[P->Cursor];
    bool Any=false;
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K))
        {
            for (const auto& Tip:S.Foot(K).Claws)
                if (!Tip.Component.IsValid() || Tip.Component->GetOwner()!=Deck) return false;
            Any=true;
        }
    return Any;
}

double JumpInterval(AActor* Body,double LookAhead,bool& NearFlight)
{
    NearFlight=false;
    const auto P=Plans.FindRef(Body);
    if (!P || !P->Running || (!P->JumpWindow && P->BoundWindows.IsEmpty()) || P->Cursor>=P->Checked) return 0.;
    // По текущему плану, включая повторный расчёт при смене поля или цели.
    for (int I=P->Cursor;I<P->Checked && LookAhead>=0.;++I)
    {
        if (P->Route[I].Falling) { NearFlight=true; break; }
        LookAhead-=P->Route[I+1].Seconds;
    }
    return P->Route[P->Cursor+1].Seconds;
}

FString Status(AActor* Body,AActor* Nav)
{
    const auto Plan=Plans.FindRef(Body);
    const auto* Reason=Refusals.Find(Body);
    if (!Plan) return Reason ? *Reason : FString();
    const auto& P=*Plan;
    const auto& S=P.Route[P.Cursor];
    const bool Striding=P.Running && P.CatPath && P.CatPath->Pace.Num();
    FString Feet;
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K) && (Striding || (P.Reactions.IsValidIndex(K) && !P.Reactions[K].IsNearlyZero())))
            Feet+=FString::Printf(TEXT(" %d"),FSample::Slot(K));
    const auto* Goal=ObjectField<AActor>(Nav,"CommandGoal");
    const bool Combat=Goal && Goal->ActorHasTag("BeholderCombatDummy") && MeleeDemo.GetValueOnGameThread();
    if (!Reason && Striding)
        return Feet.IsEmpty() ? TEXT("Полёт между шагами") : FString::Printf(TEXT("Опоры:%s"),*Feet);
    if (!Reason && !P.Running && P.PouncePreview && Flag(Nav,"Active"))
        return TEXT("Расчёт шагов и торможения");
    if (!Reason && P.Running && !P.RollPath.IsEmpty())
    {
        const auto& Slice=P.RollPath[P.Cursor];
        const TCHAR* Stage=P.Checked+1<P.Route.Num() ? TEXT("Проверка дорожки") :
            Slice.Phase ? Slice.Phase : TEXT("Постановка лап");
        return FString::Printf(TEXT("%s  |  %.0f см/с  |  %.0f°/с  |  Толчки: %d  |  Опоры:%s%s"),Stage,
            Slice.Velocity.Size2D(),FMath::RadiansToDegrees(Slice.Omega.Size()),Slice.Pushes,
            Feet.IsEmpty() ? TEXT(" —") : *Feet,Slice.Slip>1. ? TEXT("  |  Скольжение") : TEXT(""));
    }
    const TCHAR* JumpPhase=nullptr;
    if (!P.BoundWindows.IsEmpty() && P.Running)
    {
        JumpPhase=P.CatPath && P.CatPath->WalkingOut(P.Cursor) ? TEXT("Ходьба после посадки") : TEXT("Возврат в стойку");
        for (const auto& Bound:P.BoundWindows)
        {
            if (P.Cursor>Bound.End) continue;
            JumpPhase=P.CatPath && P.CatPath->Slices[P.Cursor].Step<P.CatPath->WalkIntervals &&
                P.CatPath->WalkIntervals ? TEXT("Разбег шагом") : P.Cursor>Bound.Bottom ? TEXT("Подбор лап") :
                S.Falling ? TEXT("Полёт") : P.Cursor==Bound.Landing ? TEXT("Касание") :
                P.Cursor>Bound.Landing ? TEXT("Амортизация") : P.Cursor==Bound.Launch ? TEXT("Отрыв") :
                P.Dynamics.Velocity.Z<-.001 ? TEXT("Приседание") :
                P.Dynamics.Velocity.Z>.001 ? TEXT("Толчок") : TEXT("Подготовка");
            break;
        }
    }
    else if (P.JumpWindow && P.Running)
    {
        const auto& Jump=*P.JumpWindow;
        JumpPhase=S.Falling ? TEXT("Полёт") :
            P.Cursor==Jump.Landing ? TEXT("Касание") :
            P.Cursor>Jump.Landing ? (P.Cursor<Jump.Braked ? TEXT("Амортизация") :
                P.Cursor<P.Checked ? TEXT("Выход в стойку") : TEXT("Стойка")) :
            P.Dynamics.Velocity.Z<-.001 ? TEXT("Приседание") :
            P.Dynamics.Velocity.Z>.001 ? TEXT("Толчок") : TEXT("Подготовка");
    }
    const TCHAR* Task=Reason ? **Reason :
        P.Running && P.StrikeSlot>=0 ? (P.Cursor<P.ImpactPose ? TEXT("Выпад") : TEXT("Возврат лапы")) :
        Combat && !P.Running && Flag(Nav,"Active") ? TEXT("Боевая стойка") :
        P.AirBlocked ? TEXT("Падение: нет свободного объёма") :
        !P.Running ? (IndexOf(Nav,"Result")<0 ? TEXT("Остановлен: маршрут отклонён") : TEXT("Стойка")) :
        P.Deploying ? TEXT("Постановка лап") : P.Aligning ? TEXT("Выравнивание корпуса") :
        P.SearchPass ? TEXT("Поиск опор и переступание") : P.Waiting ? TEXT("Жду прохода") :
        JumpPhase ? JumpPhase : S.Falling ? TEXT("Падение") : S.Arrest ? (S.Missing ? TEXT("Перехват") : TEXT("Амортизация")) :
        P.MovingDeck ? TEXT("Платформа") : P.Pivoting ? TEXT("Разворот на месте") :
        !P.VineAxis.IsZero() ? (S.Partner>=0 ? (P.Dynamics.Velocity.Z<0. ? TEXT("Лианы · разгон") :
            TEXT("Лианы · вынос")) : S.RelayPair ? TEXT("Лианы · смена пары") : TEXT("Лианы · торможение")) :
        P.ChangingFeet ? TEXT("Смена опор") : P.Spatial ? TEXT("Переход") : P.Assist ? TEXT("Подстраховка") :
        P.Baking.IsValid() || (!P.Cursor && P.Checked+1<P.Route.Num()) ? TEXT("Проверка пути") :
        P.Vault ? TEXT("Рельеф") :
        !P.Waypoints.IsEmpty() ? TEXT("Обход") : Combat ? TEXT("Сближение") : TEXT("Движение к цели");
    FString Text=FString::Printf(TEXT("%s  |  Опоры:%s"),Task,Feet.IsEmpty() ? TEXT(" —") : *Feet);
    if (Combat) Text=TEXT("Атака: манекен  |  ")+Text;
    if (P.Running && P.StrikeSlot>=0) Text+=FString::Printf(TEXT("  |  Удар: %d"),P.StrikeSlot);
    for (int K:{S.Swing,S.Partner}) if (K>=0) Text+=FString::Printf(TEXT("  |  Перенос: %d"),FSample::Slot(K));
    return Text;
}
void ForgetWorld(UWorld* World)
{
    GaitDrive::Forget(World);
    for (auto It=FacingRequests.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key()->GetWorld()==World) It.RemoveCurrent();
    for (auto It=Refusals.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key()->GetWorld()==World) It.RemoveCurrent();
    for (auto It=Plans.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key()->GetWorld()==World) It.RemoveCurrent();
    for (auto It=Conditions.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key()->GetWorld()==World) It.RemoveCurrent();
}

void ForgetStand(AActor* Body)
{
    if (IsValid(Body) && Body->ActorHasTag("BeholderStand"))
    {
        Plans.Remove(Body);
        Conditions.Remove(Body);
        Refusals.Remove(Body);
        FacingRequests.Remove(Body);
    }
}

static double Capacity(UPrimitiveComponent* Component)
{
    // Explicit material authoring on the collision component, in body weights.
    for (FName Tag:Component->ComponentTags)
    {
        FString Text=Tag.ToString();
        double Strength=0;
        if (Text.RemoveFromStart(TEXT("BeholderPierce=")) && LexTryParseString(Strength,*Text) &&
            Strength>0 && Strength<=100) return Strength;
    }
    return 0.;
}

bool FPlan::Probe(FVector From,FVector To,FPatch& Out,bool Hook) const
{
    auto* Driver=Drivers[0].Get();
    if (!Driver || From.ContainsNaN() || To.ContainsNaN()) return false;
    auto* World=Driver->GetWorld();
    const auto& Params=ContactQuery;
    FHitResult Hit;
    if (!World->LineTraceSingleByChannel(Hit,From,To,ECC_Visibility,Params) || Hit.bStartPenetrating) return false;
    auto* C=Hit.GetComponent();
    if (!IsValid(C) || (C->IsSimulatingPhysics() && !C->ComponentHasTag("BeholderPushable")) ||
        !Hit.ImpactNormal.IsUnit()) return false;
    const bool Carrier=(C->ComponentHasTag("BeholderCarrier") || C->ComponentHasTag("BeholderPushable")) &&
        Hit.ImpactNormal.Z>.999;
    if (!Carrier && C->GetComponentVelocity().Size()>.001) return false;
    if (!Carrier && Traffic && Traffic->Stamp==World->GetTimeSeconds())
        if (const auto* Seen=Traffic->History.Find(C); Seen && !Seen->Velocity.IsZero()) return false;
    Out.Component=C;
    Out.Frame=C->GetComponentTransform();
    Out.Normal=Hit.ImpactNormal;
    Out.Point=Hit.Location;
    Out.Grip=0.;
    if (Out.Normal.Z<.85 || Hook)
    {
        const bool Known=Math::KnowsSupport(Host.Get(),C->GetOwner());
        if (Known) Out.Grip=Capacity(C);
        else if (C->ComponentTags.ContainsByPredicate([](FName Tag)
            {return Tag.ToString().StartsWith(TEXT("BeholderPierce="));})) Out.Grip=3.;
    }
    if (Out.Grip==0) return Out.Normal.Z>=.85;
    // A penetrable patch needs a backing layer and room around the puncture.
    FVector U,V;
    Out.Normal.FindBestAxisVectors(U,V);
    for (FVector Tangent:{U,-U,V,-V})
    {
        const FVector P=Out.Point+Tangent*2.;
        FHitResult Ring;
        if (!World->LineTraceSingleByChannel(Ring,P+Out.Normal,P-Out.Normal,ECC_Visibility,Params) ||
            Ring.GetComponent()!=C || Ring.bStartPenetrating || (Ring.ImpactNormal|Out.Normal)<.99 ||
            (Ring.Location-P).Size()>.15) return false;
    }
    for (double Depth:{.4,.8,1.2})
        if (!C->OverlapComponent(Out.Point-Out.Normal*Depth,FQuat::Identity,FCollisionShape::MakeSphere(.08f))) return false;
    return true;
}

bool FPlan::PatchCurrent(const FPatch& A) const
{
    FPatch Hit;
    return A.Component.IsValid() && Probe(A.Point+A.Normal,A.Point-A.Normal,Hit,A.Grip>0.) &&
        Hit.Component==A.Component && Hit.Frame.Equals(A.Frame,1.e-6) && (Hit.Grip>0.)==(A.Grip>0.) &&
        (Hit.Point-A.Point).Size()<.08 && (Hit.Normal|A.Normal)>.999;
}

bool FPlan::Current(const FAnchor& A) const
{
    if (!A.Tripod) return PatchCurrent(A);
    for (const auto& Patch:A.Claws) if (!PatchCurrent(Patch)) return false;
    return true;
}

bool FPlan::SupportsCurrent(const FSample* Held) const
{
    if (Assist)
    {
        if (!Held) return false;
        for (int K=0;K<Held->Count();++K)
            if (Held->Loaded(K) && !Current(Held->Foot(K))) return false;
        for (int J=CompletedLandings;J<Landings.Num();++J)
            if (!Current(Landings[J])) return false;
        return true;
    }
    // An index is only a hint: carried and redirected feet can come
    // from another window. Only reuse an identical, freshly probed patch.
    for (int J=CompletedLandings;J<Landings.Num();++J)
        if (!Current(Landings[J])) return false;
    auto Verified=[&](const FAnchor& A)
    {
        return (A.LandingIndex>=CompletedLandings && Landings.IsValidIndex(A.LandingIndex) &&
            A.SameSupport(Landings[A.LandingIndex])) || Current(A);
    };
    for (int K=0;K<4;++K)
    {
        if (!Verified(Goals[K])) return false;
        if (Held && !Deploying && !Held->Falling && K!=Held->Swing && !(Held->Missing&(1<<K)) &&
            !Held->Feet[K].SameSupport(Goals[K]) &&
            !Verified(Held->Feet[K])) return false;
    }
    return true;
}

bool FPlan::FitClaws(const FAnchor& Seed,FAnchor& Hit,double MinHeight,bool Contour,FVector Axis,bool FixWrist) const
{
    using namespace GaitClaws;
    const FVector N=Hit.Normal;
    const FQuat Q=(FQuat::FindBetweenNormals(Seed.Rotation.GetAxisZ(),Axis.IsZero() ? -N : -Axis)*Seed.Rotation).GetNormalized();
    const double Embed=Hit.Grip>0. ? .8 : 0.;
    const double Safe=LidRadius*LidScale+Clearance;
    const auto Limit=FCollisionShape::MakeSphere(Safe);
    auto* World=Host->GetWorld();
    const FVector Origin=Hit.Point;
    // Lower the enclosing lid sphere until its first hit. A bump below
    // the eye can limit spread before any of the three toes touches it.
    FHitResult Stop;
    if (!World->SweepSingleByChannel(Stop,Origin+N*(Safe+9.),Origin,
        FQuat::Identity,ECC_Visibility,Limit,ContactQuery) || Stop.bStartPenetrating) return false;
    const double Height=FMath::Max3(Safe,MinHeight,(Stop.Location-Origin)|N)+.01;
    FVector CenterPoint=Origin+N*Height;
    FVector Mean=FVector::ZeroVector;
    const int Passes=Contour ? 10 : 4;
    for (int Pass=0;Pass<Passes;++Pass)
    {
        Mean=FVector::ZeroVector;
        for (int I=0;I<3;++I)
        {
            double Depth=Height+Embed;
            auto& Patch=Hit.Claws[I];
            bool Matched=false;
            for (int Iter=0;Iter<(Contour ? 12 : 6);++Iter)
            {
                if (!Angle(I,Depth,LidScale,Hit.Angles[I])) break;
                const FVector Predicted=CenterPoint+Q.RotateVector(Tip(I,Hit.Angles[I],LidScale))+N*Embed;
                if (Contour)
                {
                    // Lower the entire rigid digit onto the terrain. The
                    // limiting feature may change as the digit rotates.
                    const double A=Hit.Angles[I];
                    if (!ClawHulls) ClawHulls=MakeHulls(LidScale);
                    FHitResult Contact;
                    if (!Sweep(*ClawHulls,I,A,Q,World,ContactQuery,CenterPoint+N*8.,
                        CenterPoint-N*7.,Contact) || Contact.bStartPenetrating) break;
                    // Resolve the material point on the rigid hull, then
                    // re-probe the world face at that point (not the swept
                    // shape centre). Keep a sharp apex exact on planar hits.
                    FVector Feature=Predicted;
                    const FVector At=Contact.ImpactPoint-N*(8.-Contact.Distance);
                    if (!At.Equals(Predicted,.012))
                    {
                        FVector V[4];
                        for (int J=0;J<4;++J) V[J]=CenterPoint+Q.RotateVector(Vertex(I,J,A,LidScale));
                        for (int J=0;J<4;++J)
                        {
                            const auto P=FMath::ClosestPointOnTriangleToPoint(At,V[J],V[(J+1)%4],V[(J+2)%4]);
                            if ((At-P).SizeSquared()<(At-Feature).SizeSquared()) Feature=P;
                        }
                    }
                    if (!Probe(Feature+N*8.,Feature-N*7.,Patch) || Patch.Component.Get()!=Contact.GetComponent() ||
                        Patch.Grip>0.) break;
                    const double Error=(Feature-Patch.Point)|Patch.Normal;
                    if (FMath::Abs(Error)<.0002)
                    {
                        // Intermediate Newton iterates are not supports.
                        // Check the loadable normal at the actual contact.
                        Matched=Patch.Normal.Z>=.875 && (Patch.Normal|N)>=.84;
                        break;
                    }
                    const FVector Arm=Q.UnrotateVector(Feature-CenterPoint)-FVector(0.,.000004025,0.)*LidScale;
                    const FVector Delta=Q.RotateVector(Orbit(I,.01).RotateVector(Arm)-Arm);
                    const double Derivative=(Delta|Patch.Normal)*100.;
                    if (Derivative<.01) break;
                    const double Next=A-FMath::Clamp(Error/Derivative,-12.,12.);
                    if (Next<1. || Next>90.) break;
                    Depth=Tip(I,Next,LidScale).Z;
                    continue;
                }
                if (!Probe(Predicted+N*7.,Predicted-N*7.,Patch,Hit.Grip>0.) ||
                    (Patch.Grip>0.)!=(Hit.Grip>0.)) break;
                if ((Patch.Normal|N)<.995) break;
                const double Error=(Predicted-Patch.Point)|N;
                if (FMath::Abs(Error)<.001) { Matched=true; break; }
                Depth+=Error;
            }
            if (!Matched) return false;
            Mean+=Patch.Point/3.;
        }
        // При перехвате инерция уже задала траекторию кисти. В этом
        // случае луч проходит под глазом, а не через центр трёх кончиков.
        if (FixWrist) break;
        const FVector Correction=FVector::VectorPlaneProject(Origin-Mean,N);
        if (Correction.Size()<.001) break;
        if (Pass+1==Passes || Correction.Size()>5.) return false;
        CenterPoint+=Correction;
    }
    // Reject a collapsed triangle, or a projected centre outside the toes.
    double Sign=0.;
    for (int I=0;I<3;++I)
    {
        const double Area=((Hit.Claws[I].Point-CenterPoint)^(Hit.Claws[(I+1)%3].Point-CenterPoint))|N;
        if (FMath::Abs(Area)<1. || Sign*Area<0.) return false;
        Sign=Area;
    }
    if (World->OverlapBlockingTestByChannel(CenterPoint,FQuat::Identity,ECC_Visibility,Limit,ContactQuery)) return false;
    Hit.Point=Mean;
    Hit.Offset=Mean-CenterPoint-N*Embed;
    Hit.Rotation=Q;
    Hit.Tripod=true;
    Hit.Contoured=Contour;
    for (const auto& Patch:Hit.Claws) Hit.Grip=FMath::Min(Hit.Grip,Patch.Grip);
    return ClawsClear(Hit,Hit);
}

bool FPlan::FitGround(const FAnchor& Seed,FAnchor& Hit,int K,bool Contour,bool ProbeOnly) const
{
    // Height above the measured patch, not depth below a nominal cone.
    // Start at the lid sweep limit. A rail or a steep crown can require a
    // higher centre even though the lid itself has room to descend.
    const double Floor=GaitClaws::LidRadius*LidScale+GaitClaws::Clearance;
    const auto Ignored=Ignore();
    // On a barrel a toe pointing down the flank can limit all three
    // openings. Detect a straight generator and a curved cross-section
    // from the support itself, including the last step off the pipe.
    auto OnBarrel=[&]()
    {
        FVector U,V;
        Hit.Normal.FindBestAxisVectors(U,V);
        // Normals on a pipe share a plane, regardless of the pipe's yaw.
        FVector Axis=FVector::ZeroVector;
        int Samples=0;
        for (const FVector D:{U,-U,V,-V})
        {
            FPatch Side;
            const FVector P=Hit.Point+D*(40.*LidScale);
            if (!Probe(P+Hit.Normal*5.,P-Hit.Normal*5.,Side) || Side.Component!=Hit.Component) continue;
            ++Samples;
            const FVector Cross=Hit.Normal^Side.Normal;
            if (Cross.SizeSquared()<.01) continue;
            if (Axis.IsZero()) Axis=Cross.GetSafeNormal();
            else if (FMath::Abs(Axis|Cross.GetSafeNormal())<.99) return false;
        }
        return Samples>=3 && !Axis.IsZero();
    };
    const bool Barrel=Contour && OnBarrel();
    FAnchor Best;
    double BestHeight=BIG_NUMBER,BestSpread=-1.,BestTurn=0.;
    auto Try=[&](double Height,double Turn,FVector Axis=FVector::ZeroVector)
    {
        // Spin the entire mount before aligning its axis. The three
        // calibrated radial planes stay fixed relative to the eye.
        FAnchor Frame=Seed;
        if (Turn!=0.) Frame.Rotation=(Seed.Rotation*FQuat(FVector::UpVector,FMath::DegreesToRadians(Turn))).GetNormalized();
        FAnchor Candidate=Hit;
        if (!FitClaws(Frame,Candidate,Height,Contour,Axis)) return false;
        // A point just inside a rail is not enough. Require material in
        // both tangent directions on either side of every loaded digit.
        for (const auto& Toe:Candidate.Claws)
        {
            FVector U,V;
            Toe.Normal.FindBestAxisVectors(U,V);
            for (const FVector D:{U,-U,V,-V})
            {
                FPatch Margin;
                const FVector P=Toe.Point+D*.6;
                if (!Probe(P+Toe.Normal,P-Toe.Normal,Margin) || Margin.Component!=Toe.Component ||
                    (Margin.Normal|Toe.Normal)<.95) return false;
            }
        }
        if (!Math::WalkingEyeClear(Host.Get(),Candidate.Head(),Eyes[2*K],Ignored) || !Current(Candidate))
            return false;
        const double Distance=(Candidate.Head()-Hit.Point)|Hit.Normal;
        const FVector Angles=Candidate.Angles;
        // Favour the least open digit as well as the total spread. Keep
        // the original heading when the difference is below 0.1 degree.
        const double Spread=.5*(Angles.GetMin()+(Angles.X+Angles.Y+Angles.Z)/3.);
        if (Distance<BestHeight-.001 || (FMath::Abs(Distance-BestHeight)<=.001 && Spread>BestSpread+.1))
        {
            Best=Candidate;
            BestHeight=Distance;
            BestSpread=Spread;
            BestTurn=Turn;
        }
        return true;
    };
    auto AtHeight=[&](double Height)
    {
        bool Found=Try(Height,0.);
        if (Found && (ProbeOnly || (!Contour && Height==Floor))) return true;
        // Cover a full 120 degree tripod sector on pipes. Opposite
        // sockets can need different turns to reach the same spread.
        for (double Turn:{-15.,15.,-30.,30.,-45.,45.,-60.,60.})
        {
            if (!Barrel && FMath::Abs(Turn)>30.) break;
            if (Try(Height,Turn))
            {
                if (ProbeOnly) return true;
                Found=true;
            }
        }
        return Found;
    };
    double Low=Floor;
    for (double Depth:{0.,38.,46.,52.,60.,66.,70.,73.,74.8,75.})
    {
        double High=FMath::Max(Floor,Depth*LidScale);
        if (Depth>0. && High<=Low) continue;
        if (!AtHeight(High)) { Low=High; continue; }
        // Refine only within the first feasible band. Always retain a
        // tested solution; a mesh edge can change the contact feature.
        for (int Pass=0;!ProbeOnly && Pass<5 && High-Low>.05;++Pass)
        {
            const double Mid=.5*(Low+High);
            if (AtHeight(Mid)) High=Mid;
            else Low=Mid;
        }
        if (!ProbeOnly && Contour)
        {
            const auto* P=Best.Claws;
            FVector Axis=((P[1].Point-P[0].Point)^(P[2].Point-P[0].Point)).GetSafeNormal();
            if (Axis.Z<0.) Axis=-Axis;
            if ((Axis|Hit.Normal)>.97 && (Axis|Hit.Normal)<.999999)
                Try(High,BestTurn,Axis);
        }
        Hit=Best;
        return true;
    }
    return false;
}

bool FPlan::Plant(const FAnchor& Seed,FAnchor& Hit,double Search) const
{
    FAnchor Candidate=Hit;
    if (FitClaws(Seed,Candidate)) { Hit=Candidate; return true; }
    if (Search<=0.) return false;
    FVector U,V;
    Hit.Normal.FindBestAxisVectors(U,V);
    for (double D=4.;D<=Search;D+=4.)
    for (FVector Axis:{U,-U,V,-V})
    {
        const FVector P=Hit.Point+Axis*D;
        if (Probe(P+Hit.Normal*3.,P-Hit.Normal*3.,Candidate) && (Candidate.Normal|Hit.Normal)>.999 &&
            FitClaws(Seed,Candidate)) { Hit=Candidate; return true; }
    }
    return false;
}

bool FPlan::Init(AActor* Body,const FSample* Previous)
{
    auto* Shape=ObjectField<UPrimitiveComponent>(Body,"Shell");
    if (!Shape || Shape->IsSimulatingPhysics() || !Body->GetActorTransform().IsValid()) return false;
    Host=Body;
    Tempo=GaitDrive::MovementRate(Body,Owner.Get());
    auto& S=Route.AddDefaulted_GetRef();
    S.Body=Body->GetActorTransform();
    if (Previous)
    {
        S.SupportNormal=Previous->SupportNormal;
        if (!S.SupportNormal.IsZero()) Assist=true;
        S.LastLanding=Previous->LastLanding;
        S.LastPartner=Previous->LastPartner;
        S.Missing=Previous->Missing;
        DesiredDrop=S.Drop=Previous->Drop;
    }
    Shell=Shape->GetComponentTransform().GetRelativeTransform(S.Body);
    Dynamics.Center=Center(S);
    Dynamics.Orientation=S.Body.GetRotation();
    if (Previous)
    {
        if (const auto Old=Plans.FindRef(Body))
        {
            Dynamics=Old->Dynamics;
            S.ExitVelocity=Dynamics.Velocity;
            Effort=Old->Effort;
            Simulated=Old->Simulated;
            Impulse=Old->Impulse;
            AngularImpulse=Old->AngularImpulse;
            CatWork=Old->CatWork;
        }
    }
    Radius=Shape->Bounds.SphereRadius+(Shape->Bounds.Origin-Shape->GetComponentLocation()).Size();
    TArray<AActor*> Children;
    Body->GetAllChildActors(Children,true);
    for (auto* Child:Children) Excluded.Add(Child);
    Excluded.Add(Body);
    ContactQuery.AddIgnoredActors(Children);
    ContactQuery.AddIgnoredActor(Body);
    BoundsQuery.AddIgnoredActors(Children);
    BoundsQuery.AddIgnoredActor(Body);
    for (int I=0; I<8; ++I)
    {
        auto* D=DriverAt(Body,I);
        auto* Leg=ObjectField<AActor>(D,"Leg7ZLeg");
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        auto* Eye=ObjectField<USphereComponent>(Leg,"GameplayEyeCollision");
        auto* TypesField=Field<FArrayProperty>(D,"Leg7InputObjectTypes");
        const auto* Points=Chain(Leg);
        if (!Eye || !Root || !TypesField || TypesField->Inner->GetSize()!=1 || !Points ||
            Flag(D,"Leg7ZRunning") || Flag(D,"FootStepActive") || Flag(D,"Leg7ZMeleeActive") ||
            ObjectField<USceneComponent>(D,"HostShell")!=Shape) return false;
        Types[I]=*TypesField->ContainerPtrToValuePtr<TArray<TEnumAsByte<EObjectTypeQuery>>>(D);
        for (const auto Type:Types[I])
        {
            const auto Channel=UEngineTypes::ConvertToCollisionChannel(Type);
            if (!FCollisionObjectQueryParams::IsValidObjectQuery(Channel)) return false;
            Filters[I].AddObjectTypesToQuery(Channel);
        }
        Drivers[I]=D;
        Legs[I]=Leg;
        Roots[I]=Root->GetComponentTransform().GetRelativeTransform(S.Body);
        const FVector Scale=Root->GetComponentScale();
        Widths[I]=Scalar(Leg,"RuntimeDiameter");
        Limits[I]=Scalar(Leg,"RuntimeMaxLength");
        Bends[I]=Scalar(D,"Leg7ZMaxBend");
        if (!(Scale.GetMin()>0 && Scale.GetMax()-Scale.GetMin()<1.e-6 && Limits[I]>0 &&
            Widths[I]>0 && Bends[I]>0) || Types[I].IsEmpty()) return false;
        Tubes.Add(GaitFilm::ShaftRadius(Widths[I],0.)*Scale.X);
        Eyes.Add(Eye->GetScaledSphereRadius());
        S.Points[I]=*Points;
        if (I%2 && !Assist)
        {
            if (Deploying && Points->Last().IsZero())
            {
                auto* Tip=ActorAt(Leg,"Sections",40,39);
                if (const auto* Seat=ValueOf<FRotator>(Tip,"LastRotation"))
                    Conditions.FindOrAdd(Body).Seats[I]=Seat->Quaternion();
            }
            continue;
        }
        auto* Mount=ObjectField<USceneComponent>(Leg,"HeadMount");
        if (!Mount) return false;
        if (!I) LidScale=Mount->GetComponentScale().X;
        if (!(LidScale>0.) || !Mount->GetComponentScale().Equals(FVector(LidScale),1.e-6)) return false;
        if (I%2 && S.Upper.IsEmpty()) S.Upper.SetNum(4);
        const int K=I/2+(I%2)*4;
        auto& A=S.Foot(K);
        auto* Last=ActorAt(Leg,"Sections",40,39);
        const auto* Rotation=ValueOf<FRotator>(Last,"LastRotation");
        if (!Rotation) return false;
        S.Last[I]=Rotation->Quaternion();
        if (Deploying && Points->Last().IsZero()) Conditions.FindOrAdd(Body).Seats[I]=S.Last[I];
        const auto Q=Root->GetComponentQuat()*S.Last[I];
        const FVector Head=Root->GetComponentTransform().TransformPosition(Points->Last());
        if (Deploying || (Previous && (K>=Previous->Count() ||
            ((!Previous->SupportNormal.IsZero() || I%2 || (EdgePass && (S.Missing&(1<<K)))) && !Previous->Foot(K).Tripod))))
        {
            if (Points->ContainsByPredicate([](FVector V){ return !V.IsZero(); }) ||
                Flag(D,"FootLocked") || Flag(D,"ClockOwned")) return false;
            A.Point=Head;
            A.Rotation=Q;
        }
        else if (Previous)
        {
            A=Previous->Foot(K);
            if (EdgePass) A.LandingIndex=INDEX_NONE;
            if ((!(Assist && (S.Missing&(1<<K))) && !Current(A)) ||
                !Head.Equals(A.Head(),.001) || !A.Rotation.Equals(Q,.00001)) return false;
        }
        else
        {
            FVector Tip;
            if (!Query(D,"ReadFootContact",&Tip) || !Probe(Tip+FVector::UpVector,Tip-FVector::UpVector,A)) return false;
            A.Offset=A.Point-Head;
            A.Rotation=Q;
        }
    }
    if (!Traffic) Traffic=MakeShared<GaitPrediction::FTraffic>();
    if (Previous && !Assist)
    {
        for (const auto& Foot:S.Feet)
            if (Foot.Component.IsValid() && (Foot.Component->ComponentHasTag("BeholderCarrier") ||
                Foot.Component->ComponentHasTag("BeholderPushable"))) MovingDeck=true;
    }
    if (!Deploying) Traffic->Observe(Body->GetWorld(),Center(S),BoundsQuery);
    return Radius>0;
}

// Геометрическое предпочтение ровной площадки. Наклон сам по себе
// не лишает закреплённый коготь возможности передать боковое усилие.
static double GripRisk(const FAnchor& A)
{
    if (!A.Tripod) return 1.;
    double Risk=0.;
    for (const auto& Patch:A.Claws) Risk=FMath::Max(Risk,1.-FMath::Square(Patch.Normal.Z));
    return Risk;
}

// On crowns the least-norm four-foot solution can unload an outside
// digit even though another distribution has ample pressure. Project
// parallel reactions along effective gravity, reserving the minimum for
// the least favourably inclined toe of each foot. The remaining centre of
// pressure must be a convex combination of at most three projected feet.
static bool Distribute(const FSample& S,FVector Center,int Skip,FVector Load,TArray<FVector>& Forces)
{
    if (Load.Z<.1) return false;
    FVector2D P[4],Target(0.,0.);
    double Base[4],Left=1.;
    int Count=0;
    for (int K=0;K<4;++K)
    {
        if (K==Skip) continue;
        const auto& A=S.Feet[K];
        if (!A.Tripod || A.Grip>0.) return false;
        double Pressure=Load|A.Normal;
        for (const auto& Tip:A.Claws) Pressure=FMath::Min(Pressure,Load|Tip.Normal);
        // Запас сжатия для выбора формы шага. Усилия вычисляет Resolve.
        if (Pressure<=0.) return false;
        const FVector Arm=A.Point-Center;
        P[Count]=FVector2D(Arm-Load*(Arm.Z/Load.Z));
        Base[Count]=.036/Pressure;
        Target-=P[Count]*Base[Count];
        Left-=Base[Count++];
    }
    if (Left<=0.) return false;
    Target/=Left;
    FVector4d Weights(0.,0.,0.,0.),First(0.,0.,0.,0.),Span(0.,0.,0.,0.);
    int Found=0;
    for (int I=0;I<Count-2;++I)
    for (int J=I+1;J<Count-1;++J)
    for (int K=J+1;K<Count;++K)
    {
        const auto U=P[J]-P[I],V=P[K]-P[I],W=Target-P[I];
        const double Det=U^V;
        if (FMath::Abs(Det)<.01) continue;
        const double B=(W^V)/Det,C=(U^W)/Det,A=1.-B-C;
        if (FMath::Min3(A,B,C)<0.) continue;
        FVector4d Choice(0.,0.,0.,0.);
        Choice[I]=A; Choice[J]=B; Choice[K]=C;
        if (!Found) First=Choice;
        else if ((Choice-First).SizeSquared()>Span.SizeSquared()) Span=Choice-First;
        Weights+=Choice;
        ++Found;
    }
    if (!Found) return false;
    Weights/=double(Found);
    if (Count==4 && S.Unload>=0 && Span.SizeSquared()>1.e-10)
    {
        // All feasible four-foot reactions lie on a line. Project the
        // desired handoff onto its feasible segment, keeping the minimum
        // pressure on each toe. No change to net force or moment.
        double Sum=0.,Norm=0.;
        for (int I=0;I<4;++I)
        {
            const double Incoming=I==S.LastLanding ? 1.-S.Transfer : 0.;
            const double Outgoing=I==S.Unload ? S.Transfer : 0.;
            const double Cost=1.+18.*(Incoming*Incoming+Outgoing*Outgoing);
            Sum+=Cost*Span[I]*(First[I]+Base[I]/Left);
            Norm+=Cost*Span[I]*Span[I];
        }
        Weights=First+Span*FMath::Clamp(-Sum/Norm,0.,1.);
    }
    for (int I=0;I<Count;++I) Forces.Add(Load*(Base[I]+Left*Weights[I]));
    return true;
}

// Две кисти разрешены только в фазе динамического перехвата.
// Здесь проверяем топологию; силу и момент проверяем в гнёздах
// уже по сформированным цепям в CarryThrough и на каждом полуинтервале.
static bool RimContacts(const FSample& S)
{
    if (S.Missing) return false;
    int Drivers=0,Held=0;
    for (int K=0;K<S.Count();++K)
    {
        if (!S.Loaded(K)) continue;
        const auto& A=S.Foot(K);
        if (A.SplitGrip() || A.Grip<=0.) return false;
        for (const auto& Claw:A.Claws) if (!Claw.Component.IsValid() || Claw.Grip<=0.) return false;
        if (S.PushFeet&(1<<K)) ++Drivers;
        else ++Held;
    }
    return Held==2 && Drivers==(S.PushFeet ? 2 : 0);
}

// Прогноз опорного многоугольника для выбора позы и наклона. До решения
// цепей точек ещё нет; эти доли не попадают в исполнитель или FootShares.
// Плавность шага задаётся отдельно от физических пределов Resolve.
static constexpr double StrideComfort=240.; // см/с²
static bool BalanceAt(const FSample& S,FVector Center,int Skip,FVector Acceleration,TArray<FVector>* Result)
{
    TArray<FVector> P,N,F;
    TArray<double> Strength;
    if (Acceleration.ContainsNaN() || S.Moment.ContainsNaN()) return false;
    if (S.RimPivot) return !Result && (Skip<0 || !S.Loaded(Skip)) && RimContacts(S);
    // A four-foot rotating step can have wall or ceiling hooks too.
    // Keep the ground pressure solver for the first level stride off
    // a ledge, even when the old feet still have piercing capability.
    if (!S.Upper.IsEmpty() || (!Acceleration.IsZero() &&
        Algo::AnyOf(S.Feet,[](const FAnchor& A){ return A.Grip>0. && A.Normal.Z<.999; })))
    {
        int Keys[8];
        for (int K=0;K<S.Count();++K)
        {
            if (!S.Loaded(K) || K==Skip) continue;
            const auto& A=S.Foot(K);
            Keys[P.Num()]=K;
            P.Add(A.Point);
            N.Add(A.Normal);
            Strength.Add(A.Grip);
        }
        const FVector Load=FVector::UpVector+Acceleration/980.;
        if (!ResolveLoads(Center,P,N,Strength,Load,F,S.Moment))
        {
            // A mixed stance can overload the last bank contact.
            // Give each grounded foot a small parallel reaction and shift
            // the residual load line so its moment exactly cancels theirs.
            TArray<FVector> GripPoints,GripNormals,GripForces;
            TArray<double> CapacityLeft;
            FVector Offset=FVector::ZeroVector;
            double Left=1.;
            constexpr double Share=.06;
            for (int I=0;I<P.Num();++I)
            {
                if (Strength[I]>0.)
                {
                    GripPoints.Add(P[I]);
                    GripNormals.Add(N[I]);
                    CapacityLeft.Add(Strength[I]);
                }
                else { Offset+=(Center-P[I])*Share; Left-=Share; }
            }
            if (Left==1. || GripPoints.Num()<3 ||
                !ResolveLoads(Center+Offset/Left,GripPoints,GripNormals,CapacityLeft,Load*Left,GripForces,S.Moment))
                return false;
            int Index=0;
            for (double Limit:Strength) F.Add(Limit>0. ? GripForces[Index++] : Share*Load);
        }
        if (Result) Result->Init(FVector::ZeroVector,S.Count());
        for (int J=0;J<F.Num();++J)
        {
            if (Result) (*Result)[Keys[J]]=F[J];
        }
        return true;
    }
    for (int K=0; K<4; ++K)
    {
        if (K==Skip) continue;
        P.Add(S.Feet[K].Point);
        N.Add(S.Feet[K].Normal);
        Strength.Add(S.Feet[K].Grip);
    }
    // On level ground the net force through the mass centre intersects
    // the support polygon at the previewed centre of pressure.
    const FVector Inertia=Acceleration/980.;
    if (1.+Inertia.Z<.001) return false;
    const bool Contour=S.AdaptiveLoads || Algo::AnyOf(S.Feet,[](const FAnchor& A){return A.Contoured;});
    if (Contour)
    {
        if (!Distribute(S,Center,Skip,FVector::UpVector+Inertia,F)) return false;
    }
    else if (!Inertia.IsZero())
    {
        // Parallel ground reactions can be moved along their own lines
        // of action without changing torque. Solve on a common plane even
        // when some contacts are on the top and others below the step.
        TArray<FVector> Projected=P;
        const FVector Slope=FVector(Inertia.X,Inertia.Y,0.)/(1.+Inertia.Z);
        for (auto& V:Projected) V+=(FVector::UpVector+Slope)*(P[0].Z-V.Z);
        if (!Math::BalanceSurfaceContacts(Center-Slope*(Center.Z-P[0].Z),Projected,N,Strength,F)) return false;
    }
    else if (!Math::BalanceSurfaceContacts(Center,P,N,Strength,F)) return false;
    if (Contour || !Inertia.IsZero())
    {
        FVector Net=-FVector::UpVector-Inertia,Moment=FVector::ZeroVector;
        for (int I=0;I<F.Num();++I)
        {
            if (!Contour) F[I]=(FVector::UpVector+Inertia)*F[I].Z;
            if ((F[I]|N[I])<.035) return false;
            Net+=F[I];
            Moment+=(P[I]-Center)^F[I];
        }
        if (Net.Size()>1.e-5 || Moment.Size()>.001) return false;
    }
    if (Result)
    {
        if (Skip>=0) F.Insert(FVector::ZeroVector,Skip);
        *Result=MoveTemp(F);
    }
    return true;
}

static bool Balance(const FSample& S,FVector Center,int Skip,TArray<FVector>* Result=nullptr)
{
    return BalanceAt(S,Center,Skip,S.Acceleration,Result);
}

// Short acceleration and braking intervals keep peak foot velocity close
// to its mean without striking the ground at full speed.
static double Progress(double T,double Edge=.15)
{
    if (T<Edge) return .5*T*T/(Edge*(1.-Edge));
    if (T>1.-Edge) return 1.-.5*(1.-T)*(1.-T)/(Edge*(1.-Edge));
    return (T-.5*Edge)/(1.-Edge);
}

static double Smooth(double T)
{
    T=FMath::Clamp(T,0.,1.);
    return T*T*T*(10.+T*(-15.+6.*T));
}

// Ход при ограниченном рывке: знаки +, −, + меняются на четвертях
// времени. На концах нулевые скорость и ускорение. На ровной дуге
// разрезаем сетку точно по четвертям, у ребра примешиваем квинтику.
static double FreeSwing(double V)
{
    const double U=FMath::Clamp(V,0.,1.);
    const double T=FMath::Min(U,1.-U);
    const double Excess=FMath::Max(0.,T-.25);
    const double S=(16./3.)*(T*T*T-2.*Excess*Excess*Excess);
    return U<.5 ? S : 1.-S;
}

static double WristPhase(double V)
{
    return FMath::Lerp(Smooth(V),FreeSwing(V),.65);
}

#include "GaitStart.inl"

// Solve 2*(distance/dt - previousSpeed) <= a*(dt + previousDt).
// The positive root in this form avoids cancellation at high speed.
static double MinimumInterval(double Distance,double PreviousSpeed,double PreviousDt,double Accel)
{
    if (Distance<=0.) return 0.;
    const double B=Accel*PreviousDt+2.*PreviousSpeed;
    return 4.*Distance/(B+FMath::Sqrt(B*B+8.*Accel*Distance));
}

// Each interval already has a lower time bound from every moving link.
// Propagate a scalar speed limit from both ends before testing the full
// vector acceleration. If a corner or a grip rejects it, retain the
// uniform profile with its original, conservative braking envelope.
bool FPlan::TimeBeat(int Base,double Nominal,double Minimum)
{
    const double Slow=FMath::Max(Nominal,Minimum);
    double Period=FMath::Max(Nominal/Tempo,Minimum);
    auto Fits=[&](double Uniform)
    {
        for (int J=Base;J<Route.Num();++J)
        {
            auto& S=Route[J];
            if (Uniform>0.) S.Seconds=Uniform;
            S.Acceleration=FVector::ZeroVector;
            const auto C=Center(S);
            if (J+1<Route.Num())
                S.Acceleration=GaitDrive::Acceleration(Center(Route[J-1]),C,Center(Route[J+1]),
                    S.Seconds,Uniform>0. ? Uniform : Route[J+1].Seconds);
            if (!Balance(S,C,S.Swing)) return false;
        }
        return true;
    };
    if (Tempo>1. && Minimum>Nominal/Tempo)
    {
        // The reverse pass reserves room to stop without borrowing time
        // from a following swing. A stationary turn is still joint limited.
        constexpr double A=210.;
        const int Count=Route.Num()-Base;
        TArray<FVector,TInlineAllocator<128>> Travel;
        Travel.Reserve(Count);
        for (int J=Base;J<Route.Num();++J)
            Travel.Add(Center(Route[J])-Center(Route[J-1]));
        double Total=0.;
        for (int Dir:{1,-1})
        {
            double Speed=0.,Dt=0.;
            for (int I=0;I<Count;++I)
            {
                const int L=Dir>0 ? I : Count-1-I;
                auto& Time=Route[Base+L].Seconds;
                // The sag reverses at its lowest point. Speed on the
                // incoming side is not launch speed for the climb back.
                if (I && (Travel[L]|Travel[L-Dir])<=0.) Speed=Dt=0.;
                const double D=Travel[L].Size();
                Time=FMath::Max(Time,MinimumInterval(D,Speed,Dt,A));
                Speed=D/Time;
                Dt=Time;
                if (Dir<0) Total+=Time;
            }
        }
        // A curved carry also needs transverse acceleration. Scaling both
        // adjacent intervals by s divides that acceleration by s². Sweep
        // back through their neighbours before the full load test.
        for (int Pass=0;Pass<6 && Total<Period*Count;++Pass)
        {
            bool Changed=false;
            for (int I=1;I<Count;++I)
            {
                const int L=Pass%2 ? Count-I : I;
                auto& Before=Route[Base+L-1].Seconds;
                auto& After=Route[Base+L].Seconds;
                const double Acc=2.*(Travel[L]/After-Travel[L-1]/Before).Size()/(Before+After);
                if (Acc<=StrideComfort-5.) continue;
                const double Scale=FMath::Sqrt(Acc/(StrideComfort-15.));
                Total+=(Scale-1.)*(Before+After);
                Before*=Scale;
                After*=Scale;
                Changed=true;
            }
            if (!Changed) break;
        }
        if (Total<.99*Period*Count && Fits(0.)) return true;
    }
    for (;;)
    {
        if (Fits(Period)) return true;
        if (Period>=Slow) return false;
        Period=FMath::Min(Slow,Period*1.25);
    }
}

// Shape the four unloaded limbs together. Extend straight out of each
// socket first; start bending only once there is room for the whole eye.
// На стенде задаётся центр неподвижного навершия. Центр треугольника
// кончиков слегка смещён относительно него, даже на горизонтальной плите.
bool FPlan::CatSite(const FAnchor& Seed,FVector Wrist,FAnchor& Result,bool Surface) const
{
    FVector Ray=Wrist;
    for (int Pass=0;Pass<3;++Pass)
    {
        Result={};
        if (!Probe(Ray,Ray-FVector::UpVector*12.,Result) || Result.Normal.Z<.999999 ||
            Result.Grip || !FitClaws(Seed,Result,Surface ? 0. : GaitCat::Height*100.-.01) || Result.SplitGrip())
        {
            UE_LOG(LogTemp,Verbose,TEXT("Bound support %s normal %.7f grip %.3f tripod %d split %d toes %s %s %s"),
                *Ray.ToString(),Result.Normal.Z,Result.Grip,Result.Tripod,Result.SplitGrip(),
                *Result.Claws[0].Point.ToString(),*Result.Claws[1].Point.ToString(),*Result.Claws[2].Point.ToString());
            return false;
        }
        const auto Delta=Wrist-Result.Head();
        if (Delta.IsNearlyZero(.0005)) return true;
        if (Pass==2) UE_LOG(LogTemp,Verbose,TEXT("Bound wrist %s delta %.7f %.7f %.7f"),
            *Wrist.ToString(),Delta.X,Delta.Y,Delta.Z);
        Ray+=FVector(Delta.X,Delta.Y,0.);
    }
    return false;
}

// На высокой стойке у ходовой арки может не хватить длины средних
// секций. От развёртывания до посадки сохраняем одну форму прыжковой
// лапы: прямая до запястья и отдельное звено по оси кисти.
static bool CatChain(TArray<FVector>& Points,FVector Tip,FVector Axis,double Limit,double Open=1.)
{
    const int N=Points.Num()-1;
    if (N<2 || Tip.ContainsNaN() || !Axis.IsNormalized()) return false;
    // Запас от округления при вычитании координат в CommitEndpoints.
    const double Length=FMath::Lerp(Tip.Size()/N,Limit,Open)*(1.-1.e-10);
    const FVector Wrist=Tip-Axis*Length;
    if (Length>Limit || Wrist.Size()>(N-1)*Limit) return false;
    for (int J=1;J<N;++J) Points[J]=Wrist*(double(J)/(N-1));
    Points[N]=Tip;
    return true;
}

bool FPlan::Deploy()
{
    constexpr int Count=120;
    Route.Reserve(Count+1);
    const FSample Start=Route[0];
    const bool StrideStand=Host->ActorHasTag("BeholderStrideStand");
    const bool JumpStand=StrideStand || Host->ActorHasTag("BeholderJumpStand");
    const auto& Launch=StrideStand || Host->ActorHasTag("BeholderWalkingJump") ? GaitCat::Walking :
        Host->ActorHasTag("BeholderNormalJump") ? GaitCat::Normal : GaitCat::Raised;
    USceneComponent* Rigs[4];
    USceneComponent* Meshes[4];
    for (int K=0;K<4;++K)
    {
        auto* Module=ObjectField<UChildActorComponent>(Legs[2*K].Get(),"HeadModule");
        auto* Head=Module ? Module->GetChildActor() : nullptr;
        Rigs[K]=ObjectField<USceneComponent>(Head,"HeadRig");
        Meshes[K]=ObjectField<USceneComponent>(Head,"HeadMesh");
        if (!Rigs[K] || !Meshes[K] || Rigs[K]->GetOwner()!=Head || Meshes[K]->GetOwner()!=Head) return false;
        // The original target points were placed 460 local cm along each
        // socket. Reconstruct that footprint from the live folded pose.
        constexpr double StanceExtension=460.;
        const auto Frame=Roots[2*K]*Start.Body;
        const auto& A=Start.Feet[K];
        const double TipLength=GaitClaws::Tip(0,0.,LidScale).Z;
        FVector Ray=Frame.TransformPosition(FVector(StanceExtension,0.,0.))+A.Rotation.GetAxisZ()*TipLength;
        Ray.Z=Frame.GetLocation().Z;
        const double Depth=Limits[2*K]*(Start.Points[2*K].Num()-1)*Frame.GetScale3D().X+TipLength;
        auto& B=Goals[K];
        if (JumpStand)
        {
            // Стартовые плиты стенда ориентированы вдоль мировой X.
            const GaitPounce::FRole Role(K,Start.Body.GetRotation().UnrotateVector(FVector::ForwardVector));
            const auto Place=Launch.Contact(Role.Front!=0,Role.Side)-FVector::UpVector*Launch.Z;
            if (!CatSite(A,Center(Start)+Place*100.,B))
            {
                UE_LOG(LogTemp,Warning,TEXT("Bound launch site %d %s"),K,*B.Head().ToString());
                return false;
            }
            continue;
        }
        if (!FindFoot(K,Ray,Depth,B,true))
        {
            UE_LOG(LogTemp,Warning,TEXT("Deployment: no usable ground for slot %d below %s"),2*K,*Ray.ToString());
            return false;
        }
        Uneven|=B.Contoured || B.Normal.Z<.99999 || (B.Point-Ray).Size2D()>1. ||
            FMath::Abs(B.Point.Z-Goals[0].Point.Z)>.1;
    }
    FSample Landing=Start;
    for (int K=0;K<4;++K) Landing.Feet[K]=Goals[K];
    FVector LoadCenter=Center(Start);
    if (JumpStand)
    {
        // У вынесенной вперёд пары заметное плечо даже в покое.
        // В Landing нижние цепи ещё сложены: берём будущие центры
        // кистей из проверенных захватов, верхние остаются в гнёздах.
        const auto Ball=LoadCenter;
        for (int K=0;K<8;++K)
        {
            const auto Hand=K<4 ? Goals[K].Head() : HandAt(Start,K);
            LoadCenter+=(Hand-Ball)*(GaitDynamics::HeadMass/GaitDynamics::Mass);
        }
    }
    if (!Balance(Landing,LoadCenter,-1)) return false;
    for (int J=1;J<=Count;++J)
    {
        auto& S=Route.Add_GetRef(Start);
        S.OpenBeforeLoad=J==90;
        const double T=double(J)/Count;
        S.Seconds=2.25/(Count*(Assist ? 1. : Tempo));
        const double Bend=Smooth((T-.28)/.46);
        const double Open=Smooth((T-.38)/.36);
        const double Extend=Smooth(T/.81),Settle=Smooth((T-.76)/.24);
        for (int K=0;K<4;++K)
        {
            const int I=2*K;
            const auto Frame=Roots[I]*S.Body;
            const auto& A=Start.Feet[K];
            const auto& B=Goals[K];
            auto& P=S.Feet[K];
            P.Contoured=B.Contoured;
            const FVector Lift=B.Head()+B.Normal*13.;
            const FVector Straight=A.Head()+A.Rotation.GetAxisZ()*(Lift-A.Head()).Size();
            P.Point=FMath::Lerp(A.Head(),FMath::Lerp(Straight,Lift,Bend),Extend)-B.Normal*(13.*Settle);
            // Low sockets can sweep a partly opened digit through the
            // floor before the wrist has turned down. Bow upwards only
            // between straight extension and the final normal approach.
            const double Low=FMath::Clamp(105.-(Center(Start).Z-B.Point.Z),0.,48.);
            P.Point.Z+=.55*Low*Smooth((T-.28)/.18)*Smooth((.76-T)/.20);
            P.Rotation=FQuat::Slerp(A.Rotation,B.Rotation,Bend);
            P.Angles=Open<.001 ? FVector::ZeroVector : B.Angles*Open;
            if (J==Count) P=B;
            S.Last[I]=(Frame.GetRotation().Inverse()*P.Rotation).GetNormalized();
            const FVector EndPoint=Frame.InverseTransformPosition(P.Head());
            auto& Points=S.Points[I];
            if (JumpStand)
            {
                if (!CatChain(Points,EndPoint,S.Last[I].GetAxisZ(),Limits[I],Bend)) return false;
                continue;
            }
            const double Size=EndPoint.Size()/40.;
            const FVector StraightLink=Frame.InverseTransformVectorNoScale(A.Rotation.GetAxisZ())*Size;
            for (int L=1;L<=40;++L) Points[L]=StraightLink*L;
            if (Bend>0.)
            {
                const auto Seed=Points;
                if (!Arch(Seed,Seed.Last()-EndPoint,S.Last[I].GetAxisZ()*Size,
                    Frame.InverseTransformVectorNoScale(FVector::UpVector),Limits[I],Bend,0.,Points)) return false;
            }
            if (Size<=0. || Size>Limits[I]) return false;
        }
    }
    if (!Assist)
    {
        // Касание ещё не означает приём веса. Дать четырём лапам время
        // выйти из нуля, пока стартовый подвес постепенно разгружается.
        const double Rate=LegForceRate.GetValueOnGameThread();
        if (!(Rate>0.) || !FMath::IsFinite(Rate)) return false;
        auto Hold=Route.Last();
        Hold.Seconds=GaitDynamics::Weight/(4.*Rate*60.);
        for (int J=0;J<60;++J) Route.Add(Hold);
    }
    // PumpDemo/PumpNavigation publish after PostPhysics. Evaluate the
    // four walking heads after timers so the claws and lid use the same
    // angles as the mount, including on the way down. Keep the rig's
    // output prerequisite on its mesh; never run a second manual solve.
    for (int K=0;K<4;++K)
    {
        Rigs[K]->SetTickGroup(TG_PostUpdateWork);
        Meshes[K]->SetTickGroup(TG_PostUpdateWork);
        Meshes[K]->AddTickPrerequisiteComponent(Rigs[K]);
    }
    return true;
}

// A cycle has four lanes, not four fixed socket numbers. Use the same
// hind-before-fore order on either side of the tangent path even if the
// shell has just rolled over an edge. A mixed stance can reorder lifts
// when the remaining reactions cannot carry the next beat.
static bool StrideOrder(const FSample& Start,FVector Origin,FVector Travel,int (&Order)[4])
{
    const FVector Side=Start.Up()^Travel;
    int Count=0;
    for (int K=0;K<Start.Count();++K)
    {
        if (!Start.Loaded(K)) continue;
        if (Count==4) return false;
        Order[Count++]=K;
    }
    if (Count!=4) return false;
    auto Score=[&](int K)
    {
        const FVector R=Start.Foot(K).Point-Origin;
        return (R|Travel)+((R|Side)>0 ? 1000. : 0.)*Travel.Size();
    };
    for (int I=0;I<4;++I) for (int J=I+1;J<4;++J)
        if (Score(Order[J])<Score(Order[I])) Swap(Order[I],Order[J]);
    if (Start.Repeated(Order[0]))
    {
        Swap(Order[0],Order[2]);
        Swap(Order[1],Order[3]);
        if (Start.Repeated(Order[0])) Swap(Order[0],Order[1]);
    }
    return true;
}

#include "GaitFacing.inl"

static TAutoConsoleVariable<int32> TraceStride(TEXT("beholder.TraceStride"),0,
    TEXT("1: reasons for rejected cycles; 2: include the incoming pose."));

bool FPlan::Cycle(FVector Travel,double Speed,bool Telescopic,bool RoundStep,double Yaw,int OrderTrial)
{
    // During a stance change the outer eye can travel much farther than
    // the body. Keep the conservative swept spheres fine near the ground.
    double ReachSample=Travel.Size();
    if (Narrow || Yaw!=0.) for (int K=0;K<4;++K)
        ReachSample=FMath::Max(ReachSample,(Goals[K].Head()-Route[0].Feet[K].Head()).Size());
    const double Density=Narrow ? .45 : Yaw!=0. ? .36 : .31;
    const int Count=FMath::Clamp(FMath::CeilToInt(FMath::Max(ReachSample*Density,
        Travel.Size()*18./FMath::Min(Speed,GaitDrive::Speeds[Pace]))),12,Yaw!=0. ? 48 : 32);
    const double Run=Smooth((Speed-55.)/220.);
    const int Last=Count*4;
    Route.Reserve(Last+1);
    const auto& Start=Route[0];
    const FVector Origin=Center(Start);
    // Extra rise at the middle of the free span, in world centimetres.
    // Fade to the compact profile during steering and low-clearance steps.
    const FVector Incoming=Start.ExitVelocity.GetSafeNormal2D();
    const bool Stepping=Algo::AnyOf(StepClearance,[](double Lift){return Lift>0.;});
    const bool Straight=Yaw==0. && !LowPass() && !Narrow && Waypoints.IsEmpty() &&
        (Incoming.IsZero() || (Incoming|Travel.GetSafeNormal2D())>.995) && !Stepping;
    // Короткий шаг на открытом полу может стать входом в поворот
    // уже после отрыва. Оставить там профиль с запасом на смену курса.
    const bool LevelStroke=(LowPass() || Narrow || !Waypoints.IsEmpty()) &&
        Yaw==0. && !Assist && !Directed && !MovingDeck && !Stepping &&
        !Pivoting && OnFeet() && Traffic && Traffic->Moving.IsEmpty();
    const int Trace=TraceStride.GetValueOnGameThread();
    auto Reason=[&](const TCHAR* Why,int J=-1,int K=-1,int L=-1)
    {
        if (Trace)
            UE_LOG(LogTemp,Display,TEXT("Cycle reason %s interval %d foot %d link %d at %s length %.3f"),
                Why,J,K<0 ? -1 : FSample::Slot(K),L,*Origin.ToString(),Travel.Size());
        return false;
    };
    constexpr double StraightBow=14.;
    GaitDrive::FWave Waves[4];
    if (Telescopic) for (int K=0;K<4;++K)
    {
        const FTransform Frame=Roots[2*K]*Start.Body;
        if (!Waves[K].Prepare(Start.Points[2*K],Frame.InverseTransformVectorNoScale(Travel.GetSafeNormal()),
            Frame.InverseTransformVectorNoScale(FVector::UpVector),Frame.GetScale3D().X,
            Straight ? StraightBow : 0.)) return Reason(TEXT("prepare"),0,K);
    }
    int Order[4];
    if (!StrideOrder(Start,Origin,Travel,Order)) return false;
    if (Pivoting || OrderTrial || Straight || IsTelekinesisSuppressed(Host.Get()))
    {
        // Move opposite sockets consecutively. The other diagonal stays
        // intact across both flights and brackets the centre of pressure.
        auto Span=[&](int J){return FVector::DistSquared2D(Start.Feet[Order[0]].Point,Start.Feet[Order[J]].Point);};
        // Менять порядок один раз. В почти квадратной стойке промежуточный
        // обмен двух соседей зависел от округления длин сторон, хотя самая
        // дальняя лапа (диагональ) в обоих случаях была одной и той же.
        int Opposite=1;
        for (int J=2;J<4;++J) if (Span(J)>Span(Opposite)) Opposite=J;
        if (Opposite!=1) Swap(Order[1],Order[Opposite]);
        if (OrderTrial==1) Swap(Order[2],Order[3]);
        if (OrderTrial==2)
        {
            Swap(Order[0],Order[2]);
            Swap(Order[1],Order[3]);
            if (Start.Repeated(Order[0])) Swap(Order[0],Order[1]);
        }
    }

    if (Trace)
    {
        UE_LOG(LogTemp,Display,TEXT("Cycle try at %s length %.3f order %d%d%d%d straight %d wave %d speed %s entry %s previous %d/%d"),
            *Origin.ToString(),Travel.Size(),2*Order[0],2*Order[1],2*Order[2],2*Order[3],Straight,Telescopic,
            *Dynamics.Velocity.ToString(),*Start.ExitVelocity.ToString(),Start.LastLanding,Start.LastPartner);
        if (Trace>1)
        {
            UE_LOG(LogTemp,Display,TEXT("Cycle body %s rotation %s"),*Start.Body.ToString(),*Dynamics.Omega.ToString());
            for (int K=0;K<8;++K)
            {
                const int I=FSample::Slot(K);
                FString Points;
                for (const auto& V:Start.Points[I]) Points+=FString::Printf(TEXT(" %.12g,%.12g,%.12g"),V.X,V.Y,V.Z);
                UE_LOG(LogTemp,Display,TEXT("Cycle foot %d held %d hand %s velocity %s active %s points%s"),I,
                    K<Start.Count() && Start.Loaded(K),*HandAt(Start,K).ToString(),
                    *Effort.Hands.Velocity[K].ToString(),*Effort.Drive(K).ToString(),*Points);
            }
        }
    }
    TArray<GaitDrive::FSupport> Supports;
    Supports.SetNum(Last+1);
    for (int J=1;J<=Last;++J)
    {
        const int Phase=(J-1)/Count;
        const FSample& PriorPose=Route.Last();
        auto& S=Route.AddDefaulted_GetRef();
        S=PriorPose;
        auto& Support=Supports[J];
        const int K=Order[Phase];
        const double T=double(J-Phase*Count)/Count;
        S.Swing=Support.Swing=(J%Count) ? K : -1;
        S.OpenBeforeLoad=J-Phase*Count==FMath::CeilToInt(.76*Count);
        S.MidSwing=J-Phase*Count==Count/2;
        S.InCurl=T>=.25 && T<=.5;
        if (S.Swing<0)
        {
            S.Feet[K]=Goals[K];
            S.LastLanding=K;
            S.LastPartner=-1;
        }
        else
        {
            const double Arc=16.*T*T*(1.-T)*(1.-T);
            const auto& Old=Start.Feet[K];
            const auto& New=Goals[K];
            const FVector From=Old.Point,To=New.Point;
            auto& Foot=S.Feet[K];
            Foot.Tripod=false;
            const bool Step=StepClearance[K]>0. || !Old.Angles.Equals(New.Angles,.001);
            // Overlap lift and advance on shallow treads. A sharp corner in
            // the wrist path would otherwise slow all four feet to the
            // peak angular rate of a single compressed link.
            const bool Round=RoundStep && StepClearance[K]>0.;
            const double Lead=Round ? .08 : .25;
            // On long turning strokes lift the lid clear before building
            // lateral speed. Keep the same swept eye radius at both ends.
            const double Across=LevelStroke && !Step ? WristPhase(T) :
                Progress(Step ? FMath::Clamp((T-Lead)/(1.-2.*Lead),0.,1.) : T,
                Yaw!=0. && ReachSample>90. ? .28 : .15);
            Foot.Angles=FMath::Lerp(Old.Angles,New.Angles,Across);
            Foot.Offset=FMath::Lerp(Old.Offset,New.Offset,Across);
            // Head() subtracts 8 mm for an embedded tripod. Do not carry
            // the departure embed into an ordinary walking touchdown.
            if ((Old.Grip>0.)!=(New.Grip>0.))
            {
                Foot.Grip=Across==0. ? Old.Grip : Across==1. ? New.Grip : 0.;
                Foot.Offset+=FMath::Lerp(Old.Normal*(Old.Grip>0. ? .8 : 0.),
                    New.Normal*(New.Grip>0. ? .8 : 0.),Across)-Foot.Normal*(Foot.Grip>0. ? .8 : 0.);
            }
            Foot.Rotation=FQuat::Slerp(Old.Rotation,New.Rotation,Across);
            Foot.Point=FMath::Lerp(From,To,Across);
            if (Step)
            {
                const double W=FMath::Min(1.,FMath::Min(T,1.-T)/(Round ? .36 : .25));
                const double Blend=W*W*(3.-2.*W);
                Foot.Point.Z=FMath::Lerp(Foot.Point.Z,
                    FMath::Max(From.Z,To.Z)+FMath::Max(5.,StepClearance[K]),Blend);
            }
            else Foot.Point.Z+=(5.+Run)*(LevelStroke ? 64.*FMath::Pow(T*(1.-T),3.) : Arc);
            const double Lift=Foot.Point.Z-FMath::Lerp(From.Z,To.Z,Across);
            GaitClaws::Curl(Foot.Angles,T,Lift,LidScale,Run);
        }
        // Catch a close lip while we can still retry the vertical stroke.
        if (RoundStep && StepClearance[K]>0. && !ClawsClear(PriorPose.Feet[K],S.Feet[K])) return false;
        for (int I=0;I<4;++I) Support.Point[I]=I==S.Swing ? Start.Feet[I].Point : S.Feet[I].Point;
    }
    const FVector Entry=Start.ExitVelocity;
    // Detours already have a curvature-limited target. Never multiply
    // that limit (or the braking envelope) a second time.
    GaitDrive::FStride Stride{Entry,Speed,FMath::Max(Travel.Size(),FMath::Min(Remaining,BrakeDistance))};
    const double Exit=Pivoting ? 0. : Stride.Schedule(Travel.Size(),Supports);
    double Stretch=1.;
    if (Yaw!=0.)
    {
        // Bound both the angular rate and the farthest free wrist. A
        // standing turn has no translation with which to seed Schedule.
        const double Minimum=FMath::Max3(.55,FMath::Abs(Yaw)*1.875/1.55,
            4.*ReachSample/FMath::Clamp(1.5*Speed,95.,310.));
        double Scheduled=0.;
        for (const auto& Support:Supports) Scheduled+=Support.Seconds;
        Stretch=Pivoting ? 1. : FMath::Max(1.,Minimum/Scheduled);
        for (int J=1;J<=Last;++J)
            Supports[J].Seconds=Pivoting ? Minimum/Last : Supports[J].Seconds*Stretch;
    }
    TArray<FVector> StepPair;
    double Beat=1.;
    for (int J=1;J<=Last;++J) Beat=FMath::Min(Beat,Supports[J].Seconds*Count);
    // A small vertical yield at load transfer. Scale it by the shortest
    // time interval squared, so a fast cadence never multiplies acceleration.
    if (!LowPass() && !Narrow)
    {
        const double Yield=FMath::Min(.95,Beat*Beat*8.);
        for (int J=1;J<Last;++J)
        {
            const double U=double(J)/Count;
            Supports[J].Rise=-Yield*FMath::Square(FMath::Sin(.5*UE_DOUBLE_PI*U));
        }
    }
    if (DesiredDrop!=Start.Drop)
    {
        // Ease by elapsed time, independent of horizontal acceleration.
        // A quintic has peak |z''| < 6 |dz| / duration².
        double Total=0.,Elapsed=0.;
        for (const auto& Support:Supports) Total+=Support.Seconds;
        const double Dz=Start.Drop-DesiredDrop;
        Stretch=FMath::Max(1.,FMath::Sqrt(6.*FMath::Abs(Dz)/220.)/Total);
        for (int J=1;J<=Last;++J)
        {
            auto& S=Supports[J];
            Elapsed+=S.Seconds;
            const double T=Elapsed/Total;
            S.Rise=Dz*T*T*T*(10.+T*(-15.+6.*T));
            S.Seconds*=Stretch;
            Route[J].Drop=Start.Drop-S.Rise;
        }
        Route.Last().Drop=DesiredDrop;
    }
    {
        TArray<FVector> Centers;
        if (!GaitDrive::Preview(Origin,Travel,Entry,Supports,Centers,ExitTangent)) return Reason(TEXT("pressure"));
        double Duration=0.;
        TArray<FVector4d> Loads;
        Loads.Init(FVector4d(.25,.25,.25,.25),Last+1);
        for (int J=1;J<=Last;++J)
        {
            auto& S=Route[J];
            Duration+=S.Seconds=Supports[J].Seconds;
            S.Body=Start.Body;
            S.Body.AddToTranslation(Centers[J]-Origin);
            if (J<Last) S.Acceleration=GaitDrive::Acceleration(Centers[J-1],Centers[J],Centers[J+1],
                S.Seconds,Supports[J+1].Seconds);
            else if (MovingDeck) S.Acceleration=FVector::ZeroVector;
            TArray<FVector> Load;
            if (!Balance(S,Centers[J],S.Swing,&Load)) return Reason(TEXT("balance"),J,S.Swing);
            for (int K=0;K<4;++K) Loads[J][K]=Load[K].Z;
        }
        const FVector Forward=Travel.GetSafeNormal(),Lateral=(Start.Up()^Travel).GetSafeNormal();
        const double Steering=Entry.GetSafeNormal()|Lateral;
        FVector Lag=FVector::ZeroVector;
        double Elapsed=0.;
        for (int J=1;J<=Last;++J)
        {
            auto& S=Route[J];
            const double T=double(J)/Last;
            Elapsed+=S.Seconds;
            const double Envelope=16.*T*T*(1.-T)*(1.-T);
            // Anticipate the change in contact load, rather than snapping
            // the shell and all its sockets on the actual touchdown.
            FVector4d Load(0.,0.,0.,0.);
            const int Window=Count/2;
            for (int H=-Window;H<=Window;++H)
                Load+=Loads[FMath::Clamp(J+H,0,Last)]*double(Window+1-FMath::Abs(H));
            Load/=double((Window+1)*(Window+1));
            FVector Transfer=FVector::ZeroVector;
            for (int K=0;K<4;++K)
                Transfer+=(Start.Feet[K].Point-Origin).GetSafeNormal2D()*(Load[K]-.25);
            // Inertial lag follows elapsed stride time, not render frames.
            Lag+=(S.Acceleration.GetClampedToMaxSize(220.)-Lag)*(1.-FMath::Exp(-S.Seconds/.12));
            const FVector Tilt=(Transfer*(.075+.03*Run)-Lateral*(.085*Steering)-
                FVector(Lag.X,Lag.Y,0.)*.000075+
                Forward*(.024*(Exit-Entry.Size())/100.)).GetClampedToMaxSize(.095)*Envelope;
            const FQuat Lean=FQuat::FindBetweenNormals(FVector::UpVector,(FVector::UpVector+Tilt).GetSafeNormal());
            FQuat Heading=Start.Body.GetRotation();
            if (Yaw!=0.) Heading=FQuat(FVector::UpVector,Yaw*Smooth(Elapsed/Duration))*Heading;
            Orient(S,Lean*Heading,Centers[J]);
            for (int K=0;K<4;++K)
            {
                const int I=2*K;
                const auto Frame=Roots[I]*S.Body;
                const auto& Seed=Start.Points[I];
                const auto& Previous=Route[J-1].Points[I];
                const FVector Shift=Seed.Last()-Frame.InverseTransformPosition(S.Feet[K].Head());
                S.Last[I]=(Frame.GetRotation().Inverse()*S.Feet[K].Rotation).GetNormalized();
                const FVector Terminal=S.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
                const FVector Up=Frame.InverseTransformVectorNoScale(FVector::UpVector);
                const double Compression=FMath::Clamp((Seed.Last().Size()-(Seed.Last()-Shift).Size())/Limits[I],0.,1.);
                auto& P=S.Points[I];
                const double Blend=T*T*(3.-2.*T);
                // Yield under load, flatten near full extension. At a fast
                // cadence taper the response to preserve the link turn budget.
                const double Reach=(Seed.Last()-Shift).Size()*Frame.GetScale3D().X;
                const double Give=FMath::Clamp((140.-Reach)/50.,-1.,1.);
                const double Flex=Envelope*((Load[K]-.25)*(1.4-.4*Run)+
                    (Straight ? (.42-.24*Run)*Give : 0.));
                if (Telescopic)
                {
                    const FVector Delta=Seed.Last()-Shift-Terminal-Seed[39];
                    int Link=0;
                    if (!Waves[K].Fit(Seed,Delta,Blend,Limits[I],P,Trace ? &Link : nullptr))
                        return Reason(Link<0 ? TEXT("wave-compression") : Link ? TEXT("wave-length") :
                            TEXT("wave-closure"),J,K,FMath::Abs(Link));
                    P[40]=Seed.Last()-Shift;
                    for (int L=2;L<39;++L)
                    {
                        const double U=double(L-1)/38.;
                        P[L]+=Up*(Flex*16.*U*U*(1.-U)*(1.-U)*2./Frame.GetScale3D().X);
                    }
                }
                else if (!Arch(Seed,Shift,Terminal,Up,Limits[I],Blend,.2*Compression+Flex,P)) return Reason(TEXT("arch"),J,K);
                // A travelling bend starts near the root, catches up with the
                // eye during flight, and decays before the tripod bears weight.
                // Zero position and tangent at both ends preserve the mounts.
                if (S.Swing==K)
                {
                    const double Phase=double(J%Count)/Count;
                    const double Pulse=16.*FMath::Square(Phase*(1.-Phase));
                    // Short beats allow less change in link angle. Distribute
                    // the wave by arc length so a compressed link never has
                    // to turn faster just because it is shorter.
                    const double Height=FMath::Min(2.4+Run,Beat*14.)*Pulse/Frame.GetScale3D().X;
                    double Distance[40]={};
                    for (int L=2;L<=39;++L) Distance[L]=Distance[L-1]+(P[L]-P[L-1]).Size();
                    if (Distance[39]<=0.) return false;
                    for (int L=2;L<39;++L)
                    {
                        const double U=Distance[L]/Distance[39];
                        const double Ridge=FMath::Cos(UE_DOUBLE_PI*(U-.15-.7*Phase));
                        P[L]+=Up*(Height*16.*FMath::Square(U*(1.-U))*(.5+.5*Ridge));
                        if (Straight)
                        {
                            const FVector Across=Frame.InverseTransformVectorNoScale(Lateral);
                            P[L]+=Across*(Height*.24*16.*FMath::Square(U*(1.-U))*
                                FMath::Sin(2.*UE_DOUBLE_PI*(Phase-.65*U))*(K%2 ? -1. : 1.));
                        }
                    }
                }
                for (int L=1;L<41;++L)
                    if ((P[L]-P[L-1]).Size()>Limits[I]) return Reason(TEXT("length"),J,K,L);
                // A high toe lift compresses the swinging shaft. Ducking
                // also compresses planted shafts as the sockets descend.
                // Reject the shape while Cruise can try an arch or a
                // shorter stride from the same loaded stance.
                if (LowPass() || (Stepping && S.Swing==K))
                {
                    bool Safe;
                    double Turn;
                    GaitFilm::Evaluate(Previous,P,Widths[I],Safe,Turn,StepPair,true);
                    if (!Safe) return Reason(TEXT("self"),J,K);
                }
            }
        }
        Route.Last().ExitVelocity=(ExitTangent.IsZero() ? Forward : ExitTangent)*(Exit/Stretch);
        End=Route.Last().Body;
        // Сохраняем нижние границы времени ДО расчёта запасного торможения.
        // При сквозном ходе оставляем на следующем цикле место для остановки.
        StrideTimes.Reset();
        // В низком проходе и на прямых отрезках обхода можно передать
        // вес на ходу, пока высота стойки постоянна. Перестроенную
        // траекторию и торможение проверит MovingTransfers до замены.
        const bool Level=LevelStroke && Start.Drop==DesiredDrop;
        if ((!Directed || Yaw!=0.) && !MovingDeck && (Level || (!Narrow && !LowPass() && Waypoints.IsEmpty())) &&
            Traffic && Traffic->Moving.IsEmpty() && Travel.Size()>=12.)
        {
            const double SpeedLimit=FMath::Min(Speed,FMath::Sqrt(200.*Travel.Size()));
            StrideTimes.SetNum(Last+1);
            for (int J=1;J<=Last;++J)
                StrideTimes[J]=FMath::Max(Route[J].Seconds,(Centers[J]-Centers[J-1]).Size()/SpeedLimit);
        }
        UE_LOG(LogTemp,Verbose,TEXT("Drive mode %d stride %.2f duration %.4f target %.1f wave %d"),Pace,Travel.Size(),Duration,Speed,Telescopic);
        return true;
    }
}

// Test the full local corridor from normal ride height, including when
// already crouched. A wall or a passage too low goes to route search.
bool FPlan::Headroom(FVector Horizon,bool* LowAhead,double* StepRunway)
{
    if (LowAhead) *LowAhead=false;
    if (StepRunway) *StepRunway=0.;
    const auto& Start=Route[0];
    const FVector Up=FVector::UpVector;
    const FVector Nominal=Center(Start)+Up*Start.Drop;
    auto* World=Host->GetWorld();
    // A low transverse obstacle after a ceiling is a different manoeuvre.
    // Reserve the approach stance, then solve overhead clearance only up
    // to that boundary. Never clip the actual body or leg collision tests.
    FHitResult Face;
    const FVector Ray=Nominal-Up*93.;
    const FVector Direction=Horizon.GetSafeNormal();
    // The shell sweep reaches beyond its centre line by one radius.
    // Classify even a lip that only the end cap of the low sweep hits.
    const FVector RayEnd=Ray+Horizon+Direction*(Radius+3.);
    if (Horizon.Size()>148. && World->LineTraceSingleByChannel(Face,Ray,RayEnd,
        ECC_Visibility,ContactQuery) && Face.Distance>148. && (Face.ImpactNormal|Direction)<-.999)
    {
        FAnchor Top;
        const FVector Edge=Face.Location+Direction*2.;
        if (Probe(Edge+Up*55.,Edge,Top) && Top.Component.Get()==Face.GetComponent() &&
            Top.Normal.Z>.99999 && Top.Point.Z-Edge.Z<=53.)
        {
            Horizon=Direction*(Face.Distance-Radius-5.);
            BrakeDistance=Face.Distance-132.;
            if (StepRunway) *StepRunway=Face.Distance-StepSetback;
        }
    }
    const auto Envelope=FCollisionShape::MakeSphere(Radius+3.);
    auto Blocked=[&](double Drop,FHitResult& Hit)
    {
        const FVector From=Nominal-Up*Drop;
        if (World->OverlapBlockingTestByChannel(From,FQuat::Identity,ECC_Visibility,Envelope,ContactQuery))
        {
            Hit.Distance=0.;
            return true;
        }
        return !Horizon.IsNearlyZero() && World->SweepSingleByChannel(Hit,From,From+Horizon,
            FQuat::Identity,ECC_Visibility,Envelope,ContactQuery);
    };
    DesiredDrop=0.;
    FHitResult Hit;
    if (!Blocked(0.,Hit)) return true;
    const double Distance=Hit.Distance;
    // Leave at least 6 cm below the shell at the highest planted foot.
    // The final world sweeps still check every link and all eight eyes.
    double Floor=Start.Feet[0].Point.Z;
    for (const auto& Foot:Start.Feet) Floor=FMath::Max(Floor,Foot.Point.Z);
    const int MaxDrop=FMath::Min(45,FMath::FloorToInt(Nominal.Z-Floor-Radius-6.));
    int ClearDrop=MaxDrop;
    if (MaxDrop<1 || Blocked(MaxDrop,Hit))
    {
        DesiredDrop=Start.Drop;
        return false;
    }
    if (LowAhead)
    {
        // Предварительный запрос длинного шага: различить низкий проход
        // и сплошную стену. Высоту подберёт обычный шаг на подходе.
        *LowAhead=true;
        return true;
    }
    int BlockedDrop=0;
    while (ClearDrop-BlockedDrop>1)
    {
        const int Mid=(ClearDrop+BlockedDrop)/2;
        if (Blocked(Mid,Hit)) BlockedDrop=Mid;
        else ClearDrop=Mid;
    }
    if (Distance>125.)
    {
        // Aim for 30 cm/s around 75 cm before the inflated shell hits.
        BrakeDistance=FMath::Min(BrakeDistance,Distance-75.+30.*30./600.);
        return true;
    }
    DesiredDrop=Aligning ? double(ClearDrop) : FMath::Max(Start.Drop,double(ClearDrop));
    return true;
}

// If there is no room to lower while advancing, squat on all four feet.
// This also restores ride height for a goal just past the exit.
bool FPlan::AdjustHeight()
{
    const auto Start=Route[0];
    const double Rise=Start.Drop-DesiredDrop;
    if (FMath::Abs(Rise)<.001) return false;
    End=Start.Body;
    End.AddToTranslation(FVector::UpVector*Rise);
    for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
    const double Duration=FMath::Max(.6,FMath::Sqrt(6.*FMath::Abs(Rise)/220.));
    constexpr int Count=48;
    if (!AddPhase(-1,End,Count,Duration)) return false;
    if ((Aligning || Tempo>1.) && !SettleClock()) return false;
    for (int J=1;J<=Count;++J)
    {
        auto& S=Route[J];
        S.Drop=Start.Drop+Center(Start).Z-Center(S).Z;
        if (J<Count) S.Acceleration=GaitDrive::Acceleration(Center(Route[J-1]),Center(S),Center(Route[J+1]),
            S.Seconds,Route[J+1].Seconds);
        if (!Balance(S,Center(S),-1)) return false;
    }
    Route.Last().Drop=DesiredDrop;
    Pace=1;
    RequestedPace=IndexOf(Owner.Get(),"Pace");
    Flow=true;
    return true;
}

static constexpr double CruiseLengths[]={0.,32.,40.,48.,52.};

bool FPlan::Cruise(FVector Direction,double Range,double Limit,int Mode,bool LookAhead,double GoalYaw)
{
    if (!(Limit>0. && Limit<=80.) || (Limit<=20. && !LowPass() && !Assist) || Range<(LowPass() ? .1 : 1.) ||
        Mode<0 || Mode>4 || !Direction.IsUnit()) return false;
    if (!Assist && (Route[0].Up().Z<.99999 || FMath::Abs(Direction.Z)>.001)) return false;
    // Внутри прохода высота уже подобрана. Объединяем шаги только до
    // выхода из-под перекрытия, оставляя место на подъём в обычную стойку.
    if (Route[0].Drop>0. && DesiredDrop==Route[0].Drop && Range>=116. && Limit>=52. &&
        !MovingDeck && !Assist && !Directed && Waypoints.IsEmpty() && OnFeet() &&
        Traffic && Traffic->Moving.IsEmpty() && !FacingRequests.Contains(Host))
    {
        const auto Nominal=Center(Route[0])+FVector::UpVector*DesiredDrop;
        const auto Shape=FCollisionShape::MakeSphere(Radius+3.);
        double Exit=0.;
        bool Under=false;
        for (double X=0.;X<=FMath::Min(600.,Range-52.);X+=8.)
        {
            const bool Covered=Host->GetWorld()->OverlapBlockingTestByChannel(Nominal+Direction*X,
                FQuat::Identity,ECC_Visibility,Shape,ContactQuery);
            if (Under && !Covered) { Exit=X; break; }
            Under|=Covered;
        }
        if (Exit>=MinSquare && SquareRun(Direction,Exit,Mode)) return true;
    }
    if (!Assist && !MovingDeck && LowPass() && OnFeet() && !Route[0].Drop &&
        Dynamics.Velocity.IsNearlyZero() && Range>=12.)
    {
        const auto C=Center(Route[0]);
        if (Algo::AnyOf(Route[0].Feet,[&](const FAnchor& A){return (A.Point-C).Size2D()>120.;}))
        {
            auto Gather=Continuation(Route[0]);
            Gather->DesiredDrop=DesiredDrop;
            if (Gather->LocalStep(Direction*12.,82.))
            {
                *this=MoveTemp(*Gather);
                return true;
            }
        }
    }
    // The pressure wave runs in the level material frame, including
    // during recovery from a small residual lean of the shell.
    const FVector Up=Assist ? Route[0].Up() : FVector::UpVector;
    Remaining=FMath::Max(Range,RouteRemaining);
    RequestedPace=Mode;
    const int Requested=LowPass() ? 1 : Mode ? Mode : Range>40. ? 3 : 2;
    double Max=FMath::Min(Limit,CruiseLengths[Requested]);
    // At high cadence the three visible poses of each foot, rather than
    // the centre's speed limit, can dominate a cycle. Use the available
    // reach on long straight runs. Keep the normal footprint for turns
    // and moving traffic, and retry it if the longer fit fails.
    const double Ordinary=Max;
    const FVector Incoming=FVector::VectorPlaneProject(Route[0].ExitVelocity,Up).GetSafeNormal();
    const bool StraightRun=Waypoints.IsEmpty() && !MovingDeck && Traffic && Traffic->Moving.IsEmpty() &&
        (Incoming|Direction)>.999;
    const bool OpenRun=StraightRun && BrakeDistance>=Range;
    if (Tempo>1. && Requested>=3 && Range>3.*Limit && OpenRun)
        Max=FMath::Min(Limit,Max+FMath::Min(28.,10.*(Tempo-1.)));
    // Blend out of the tall stationary arch over a shorter first cycle.
    // Starting with the full running reach can compress an interior bank
    // before it is aligned, forcing every subsequent stride back to an arch.
    if (!Assist && Requested>=3 && Route[0].ExitVelocity.IsNearlyZero()) Max=FMath::Min(Max,32.);
    if (GoalYaw!=0.)
    {
        if (!Directed || Assist || MovingDeck || LowPass()) return false;
        Max=FMath::Min(Max,Range/TurnCount(GoalYaw,20.));
        if (Max<12.) return false;
    }
    else if (!Assist && Waypoints.IsEmpty() && !LowPass() && !MovingDeck)
    {
        const auto* Facing=FacingRequests.Find(Host);
        if (Facing && (Facing->Mode==EBeholderFacing::Travel ||
            (Facing->Mode==EBeholderFacing::Combat && Facing->Focus.IsValid())))
        {
            FVector Desired=Direction;
            if (Facing->Mode==EBeholderFacing::Combat)
            {
                FocusPoint=Facing->Focus->GetActorLocation();
                Desired=FocusPoint.GetValue()-Center(Route[0]);
                // Use the same bearing as the final landing. When the
                // target is beside that last step, aiming from the two
                // ends alternately could otherwise cause repeated pivots.
                if (Range<=FMath::Max(Max,Ordinary)) Desired-=Direction*Range;
            }
            const double Angle=HeadingError(Route[0].Body.GetRotation().GetAxisX(),Desired);
            // A tight reversal cannot support repeated tiny forward steps:
            // pressure transfer would push the centre backwards. Turn the
            // excess in place, then blend the rest into normal strides.
            const int Cycles=TurnCount(Angle,20.);
            if (Cycles>1 && (Range<24.*Cycles ||
                (Facing->Mode==EBeholderFacing::Combat && FMath::Abs(Angle)>UE_DOUBLE_HALF_PI)) &&
                Traffic && Traffic->Moving.IsEmpty() &&
                PivotStep(Angle,Mode)) return true;
            Max=FMath::Min(Max,FMath::Max(24.,Range/Cycles));
            if (Cycles>1) Max=FMath::Min(Max,Ordinary);
        }
    }
    // Share the last few centimetres over two cycles rather than handing
    // a sub-centimetre remainder back to the slow short-step planner.
    if (Range>Max && Range-Max<12. && Range<2.*Max) Max=Range*.5;
    const double Lift=Directed ? 12. : Scalar(Owner.Get(),"MaxLift");
    if (Waypoints.IsEmpty() && Range>2.*Max && !Incoming.IsZero())
    {
        // A retargeted open stretch can round the turn over multiple
        // cycles. Never cut a corner across an explicit route waypoint.
        const double Angle=FMath::Atan2((Incoming^Direction)|Up,Incoming|Direction);
        const double Turn=FMath::Clamp(Angle,-.42,.42);
        if (FMath::Abs(Angle)>.42 && FMath::Abs(Angle)<1.8)
            Direction=FQuat(Up,Turn).RotateVector(Incoming);
    }
    const auto* World=Host->GetWorld();
    // A low tread changes the wrist path, not necessarily the body pace.
    // Only carry speed on open, static ground with no other braking demand.
    const bool CarryPace=OpenRun && !Assist && !LowPass() && Requested>1;
    if (Assist && Spatial && EdgePass && !ChangingFeet && !Directed && !Prescribed &&
        !MovingDeck && Traffic && Traffic->Moving.IsEmpty() && OnFeet() && !Cursor &&
        Route.Num()==1 && Effort.Hands.Coupled && Effort.Impacts.IsEmpty() &&
        Route[0].SupportNormal.Z<-.999 && !Route[0].Missing)
    {
        const int Skip=FaceTrial ? FaceTrial->Skip : 0;
        FaceTrial=FFaceTrial{Direction,Range,Limit,Mode,Skip};
    }
    // Shorten the cycle before a narrowing, a tall step or a body obstruction.
    double NextLength=FMath::Min(Max,Range);
    while (NextLength>=FMath::Min3(12.,Range,Max))
    {
        const double Length=NextLength;
        NextLength=Length>Ordinary ? FMath::Max(Ordinary,Length-10.) : Length*.7;
        const auto& Start=Route[0];
        Pace=Requested;
        const FVector Travel=Direction*Length;
        const FVector C=Center(Start);
        bool Safe=!World->SweepTestByChannel(C,C+Travel,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(Radius+.5),ContactQuery);
        int Order[4];
        const FVector Tangent=FVector::VectorPlaneProject(Travel,Up);
        if (!StrideOrder(Start,C,Tangent,Order)) return false;
        FAnchor Sites[4];
        const double Level=Start.Foot(Order[0]).Point|Up;
        for (int J=0;Safe && J<4;++J)
        {
            const int K=Order[J],I=FSample::Slot(K);
            const auto& A=Start.Foot(K);
            const double H=A.Point|Up;
            if ((A.Normal|Up)<.999999 || FMath::Abs(H-Level)>6.01) return false;
            const auto Frame=Roots[I]*Start.Body;
            const FVector Root=Frame.GetLocation();
            FVector Advance=Tangent+A.Lag;
            // Под низким перекрытием у вытянутой вбок лапы не хватает
            // вертикальной тяги. Собирать стойку до входа в проход,
            // пока все четыре захвата ещё доступны для перестановки.
            if (LowPass() && OnFeet() && !Assist)
            {
                const FVector Offset=FVector::VectorPlaneProject(A.Point+A.Lag-C,Up);
                Advance+=Offset.GetClampedToMaxSize(119.)-Offset;
            }
            const double Reach=Limits[I]*40.*Frame.GetScale3D().X;
            if (FMath::Max((A.Head()-Root+Advance).Size(),(A.Head()-Root-Travel).Size())>.92*Reach)
            { Safe=false; break; }
            const FVector Look=A.Lag+FVector::VectorPlaneProject(Direction,Up)*FMath::Min(Range,Length+75.);
            if (World->SweepTestByChannel(A.Point+Up*52.,A.Point+Up*52.+Look,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(19.),ContactQuery))
            { Safe=false; break; }
            auto& B=Sites[J];
            const FVector To=A.Point+Advance;
            // Площадка меняет высоту относительно инерционного корпуса.
            // Ступень измеряем от текущей опоры, а не от стандартной стойки.
            const double RideHeight=MovingDeck ? (C|Up)-H : Directed ? (C|Up)-Level : 105.-Start.Drop;
            if (MovingDeck && !FMath::IsWithinInclusive(RideHeight,65.,155.)) return false;
            Safe=Probe(To+Up*Lift,To-Up*Lift,B) && (B.Normal|Up)>.999999 &&
                FMath::Abs((B.Point|Up)-H)<=6.01 &&
                (Assist ? FMath::IsWithinInclusive((C+Travel-B.Point)|Up,65.,155.) :
                    FMath::Abs(((B.Point-C)|Up)+RideHeight)<=6.01);
            if (!Safe) break;
            if (!Plant(A,B,Assist ? 12. : 0.) ||
                !Math::WalkingEyeClear(Host.Get(),B.Head(),Eyes[I],Ignore()))
            {
                // A single toe can just catch the riser. Back off the
                // whole footprint a few cm before cutting the stride by 30%.
                if (CarryPace && Length<=Ordinary && Length>32.)
                    NextLength=Length-4.;
                Safe=false;
                break;
            }
            // Compression uses the fast pressure-polygon wave. Suspended
            // stances carry the same target set through the full wrench solver.
            if (Assist) continue;
            Goals[K]=B;
            StepClearance[K]=0.;
            if (MovingDeck)
            {
                const auto Base=Start.Feet[K].Component;
                if (B.Component!=Base || Algo::AnyOf(B.Claws,[&](const FPatch& P){return P.Component!=Base;}))
                { Safe=false; break; }
            }
            const double Rise=FMath::Abs((B.Point-A.Point)|Up);
            if (Rise>.001 || World->SweepTestByChannel(A.Point+Up*2.,To+Up*2.,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(1.95f),ContactQuery))
            {
                if (Length>Ordinary && !CarryPace) { Safe=false; break; }
                const double Height=FMath::Min(H,B.Point|Up)+Lift;
                const FVector ATop=A.Point+Up*(Height-H),BTop=B.Point+Up*(Height-(B.Point|Up));
                if (Lift<Rise+2. || World->SweepTestByChannel(ATop,BTop,FQuat::Identity,
                    ECC_Visibility,FCollisionShape::MakeSphere(1.95f),ContactQuery))
                { Safe=false; break; }
                StepClearance[K]=Lift-Rise;
            }
        }
        if (Assist)
        {
            if (Safe && CarryStride(Order,Sites,Travel)) return true;
            continue;
        }
        if (!Safe)
        {
            if (TraceStride.GetValueOnGameThread())
                UE_LOG(LogTemp,Display,TEXT("Cycle site at %s length %.3f refused"),*C.ToString(),Length);
            continue;
        }
        const bool Step=Algo::AnyOf(StepClearance,[](double H){ return H>0.; });
        if (GoalYaw!=0.)
        {
            // У прямого желания задана ориентация корпуса. Направление
            // цели или режим навигатора не могут подменить этот угол.
            if (!Step && TurnStride(Travel,CruiseSpeed(Pace),GoalYaw,Length>=Range-.01)) return true;
            continue;
        }
        if (!Step && Steer(Travel,CruiseSpeed(Pace))) return true;
        if (Step && CarryPace)
        {
            if (Cycle(Travel,CruiseSpeed(Pace),true,true)) { Flow=true; return true; }
            Route.SetNum(1,EAllowShrinking::No);
            if (Length>Ordinary) continue;
            if (Cycle(Travel,CruiseSpeed(Pace),false,true)) { Flow=true; return true; }
            Route.SetNum(1,EAllowShrinking::No);
        }
        if (Step && !Mode) Pace=1;
        // При появлении перекрытия в дальнем обзоре уже нельзя обещать
        // два сквозных цикла. До начала приседания всё ещё можно проверить
        // иной порядок на тех же четырёх площадках с тем же торможением.
        const bool BeforeBrake=StraightRun && !LowPass() && BrakeDistance>=Length;
        const bool SwapLast=(CarryPace || BeforeBrake) && !Step && Pace>=3 && Length<=Ordinary && !Narrow &&
            !Directed && !Pivoting && !FacingRequests.Contains(Host);
        const bool Alternate=SwapLast && CarryPace && !OnFeet();
        if (TraceStride.GetValueOnGameThread() && Length==Ordinary)
            UE_LOG(LogTemp,Verbose,TEXT("Cycle limits at %.9f brake %.9g range %.9g open %d carry %d swap %d"),
                C.X,BrakeDistance,Range,OpenRun,CarryPace,SwapLast);
#if WITH_DEV_AUTOMATION_TESTS
        if (LookAhead && Alternate && Length>38. && TraceStride.GetValueOnGameThread()>1)
        {
            auto Short=Continuation(Route[0]);
            Short->Cruise(Direction,Range,38.,Mode,false);
        }
#endif
        // Парная диагональ остаётся первой. Если вторая задняя лапа
        // исчерпала ход секции, дать ей уйти до передней с другой стороны.
        // Посадки, начало волны, начальные скорости и нагрузки общие.
        const bool Original=Cycle(Travel,CruiseSpeed(Pace),true);
        if (Original)
        {
            if (LookAhead && Alternate && TraceStride.GetValueOnGameThread()>1)
            {
                auto Saved=MoveTemp(Route);
                const auto Times=StrideTimes;
                const auto ExitPose=End;
                Route.Add(Saved[0]);
                const bool Fits=Cycle(Travel,CruiseSpeed(Pace),true,false,0.,1);
                UE_LOG(LogTemp,Display,TEXT("Cycle alternate %.1f geometry %d"),Length,Fits);
                Route=MoveTemp(Saved);
                End=ExitPose;
                StrideTimes=Times;
            }
            Flow=true;
            return true;
        }
        Route.SetNum(1,EAllowShrinking::No);
        if (Length>Ordinary) continue;
        if (LookAhead && Alternate && Length==Ordinary && Length>38. && Range>=2.*Length+12.)
        {
            if (CompareCycles(Direction,Range,Length,Mode)) return true;
            NextLength=38.;
            continue;
        }
        // Без поля тоже проверять вторую очерёдность на тех же посадках
        // до сокращения шага. Сквозной стык двух циклов здесь не нужен.
        if (SwapLast && Length>38. && Cycle(Travel,CruiseSpeed(Pace),true,false,0.,1))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Cycle recovered %.1f at %s"),Length,*C.ToString());
            Flow=true;
            return true;
        }
        Route.SetNum(1,EAllowShrinking::No);
        // At full reach a telescoping bank may exceed the section limit.
        // A slightly shorter cycle keeps the bank aligned; falling back
        // immediately to the tall arch can throttle every following beat.
        if (Pace>=3 && Length>38. && !LowPass() && !Step)
        {
            NextLength=Alternate && Length==Ordinary ? (Length+38.)*.5 : 38.;
            continue;
        }
        if (Cycle(Travel,CruiseSpeed(Pace),false)) { Flow=true; return true; }
        Route.SetNum(1,EAllowShrinking::No);
    }
    return false;
}

// Broad phase at the actual scheduled times, followed by smaller swept
// boxes around the shell, groups of links, eyes and digits. Never use a
// negative prediction as a substitute for Clear() on the live world.
bool FPlan::Intercept(double Delay,double Horizon) const
{
    if (!Traffic || Traffic->Moving.IsEmpty() || Delay>=Horizon) return false;
    double T=Delay;
    for (int J=Cursor+1;J<Route.Num() && T<Horizon;++J)
    {
        const auto& A=Route[J-1];
        const auto& B=Route[J];
        const double Until=T+B.Seconds;
        const FVector From=Center(A),To=Center(B);
        for (const auto& O:Traffic->Moving)
        {
            if (MovingDeck && Algo::AnyOf(Goals,[&](const FAnchor& A){return A.Component==O.Component;})) continue;
            auto Touches=[&](FVector P,FVector Q,FVector Extent)
            {
                return O.Conflict(P,Q,Extent,T,Until)<=Horizon;
            };
            if (Touches(From,To,FVector(Radius))) return true;
            for (int I=0;I<8;++I)
            {
                const auto U=Roots[I]*A.Body,V=Roots[I]*B.Body;
                const double Reach=40.*Limits[I]*U.GetScale3D().X+Eyes[I]+25.;
                if (!Touches(U.GetLocation(),V.GetLocation(),FVector(Reach))) continue;
                if (Touches(U.TransformPosition(A.Points[I].Last()),V.TransformPosition(B.Points[I].Last()),
                    FVector(FMath::Max(Eyes[I],I%2 && !Assist ? 0. : 22.)))) return true;
                for (int L=0;L<40;L+=5)
                {
                    FBox X(ForceInit),Y(ForceInit);
                    for (int K=L;K<=L+5;++K)
                    {
                        X+=U.TransformPosition(A.Points[I][K]);
                        Y+=V.TransformPosition(B.Points[I][K]);
                    }
                    if (Touches(X.GetCenter(),Y.GetCenter(),
                        X.GetExtent().ComponentMax(Y.GetExtent())+FVector(Tubes[I]))) return true;
                }
            }
        }
        T=Until;
    }
    return false;
}

// Choose one cycle, not an open-loop five-second manoeuvre. Direction and
// speed alternatives are conditional on clear space *at arrival*. Only the
// short winner is expanded into the usual 8-chain / tripod plan.
bool FPlan::TimedCruise(FVector Direction,double Range,double Limit,int Mode,double Delay)
{
    using namespace GaitPrediction;
    if (!Traffic || Traffic->Moving.IsEmpty() || Delay>=5. || Range<1. || Limit<=20. ||
        LowPass() || Route.Num()!=1 || Route[0].Body.GetRotation().GetAxisZ().Z<.99999) return false;
    const FVector Origin=Center(Route[0]);
    PredictedStart=Traffic->Stamp+Delay;
    const double Entry=Route[0].ExitVelocity.Size();
    const int Normal=Mode ? Mode : Range>40. ? 3 : 2;
    const double TipReach=77.*LidScale+GaitClaws::Clearance;
    FVector Rest(Radius);
    for (const auto& Foot:Route[0].Feet)
        Rest=Rest.ComponentMax((Foot.Head()-Origin).GetAbs()+FVector(TipReach));
    // Include swing lead and tracking uncertainty. Avoid routing around
    // the *current* location of traffic that will clear before we arrive.
    const FVector Span=Rest+Direction.GetAbs()*25.+FVector(2.5);
    bool Occupied=false;
    for (const auto& O:Traffic->Moving)
        Occupied|=O.Conflict(Origin,Origin+Direction*FMath::Min(Range,650.),Span,0.,0.)==0.;
    auto Predict=[&](const FOption& Option,FDecision& Out,double TimeScale=1.,
        double RateLimit=BIG_NUMBER,double Dispatch=0.)
    {
        Out.Choice=Option.Choice;
        FTravel Travel{Range,FMath::Min(Entry,RateLimit),FMath::Min(CruiseSpeed(Option.Pace),RateLimit)};
        double First=BIG_NUMBER,Prior=0.;
        FVector From=Origin;
        for (double Time:Times)
        {
            // Short chords bound errors from acceleration even where
            // reporting checkpoints are a full second apart.
            while (Prior<Time)
            {
                const double Until=FMath::Min(Time,Prior+.125);
                const double Along=Travel.Advance(FMath::Max(0.,Until-Dispatch)/TimeScale);
                // Re-aim at the goal after each stride. Extrapolating
                // a single steering angle for five seconds overestimates
                // lateral escape and can leave us in the traffic lane.
                const double Lead=FMath::Min(Along,48.);
                const FVector CornerPoint=Origin+Option.Direction*Lead;
                const FVector Return=Origin+Direction*Range-CornerPoint;
                const FVector To=CornerPoint+Return.GetSafeNormal()*FMath::Min(Along-Lead,Return.Size());
                for (const auto& O:Traffic->Moving)
                    First=FMath::Min(First,O.Conflict(From,To,Span,Delay+Prior,Delay+Until));
                From=To;
                Prior=Until;
            }
            Out.Centers.Add(From);
            Out.Speeds.Add(Travel.Speed);
        }
        return First;
    };
    // A four-foot cycle publishes at least curl, spread and touchdown
    // for each foot. At a low frame rate we cannot spend movement credit
    // faster than that, even on a perfectly flat, unobstructed road.
    auto CadenceScale=[&](int Speed)
    {
        return 12.*Traffic->FrameSeconds*CruiseSpeed(Speed)/FMath::Min(Limit,CruiseLengths[Speed]);
    };
    const FOption Straight{Direction,Normal,EChoice::Continue,0.};
    FDecision Baseline;
    double Hit=Predict(Straight,Baseline);
    if (Hit>5. && CadenceScale(Normal)>1.)
    {
        FDecision Slower;
        Hit=Predict(Straight,Slower,CadenceScale(Normal));
    }
    if (Hit>5. && !Occupied)
    {
        Decision=MoveTemp(Baseline);
        return false;
    }
    TArray<FOption> Options;
    if (Hit>5.) Options.Add(Straight);
    else
    {
        // Manual pace is an upper bound. Automatic navigation may speed
        // up to get through a closing gap, subject to the real stride time.
        if (!Mode && Normal<4) Options.Add({Direction,Normal+1,EChoice::Accelerate,1.});
        for (int I=Normal-1;I>=1;--I) Options.Add({Direction,I,EChoice::Slow,1.5*(Normal-I)});
        if (Range>100.)
        {
            const FVector Side=FVector::UpVector^Direction;
            for (double Sign:{-1.,1.})
            {
                const FVector Turn=(Direction+Side*(Sign*.42)).GetSafeNormal();
                Options.Add({Turn,Normal,Sign<0 ? EChoice::Left : EChoice::Right,2.});
            }
        }
    }
    struct FCandidate { FOption Option; FDecision Path; };
    TArray<FCandidate> Candidates;
    for (const auto& Option:Options)
    {
        FDecision Path;
        if (Option.Choice==EChoice::Continue) Path=Baseline;
        else if (Predict(Option,Path)<=5.) continue;
        // Allow for time stretching by the joint solver and frame cadence
        // before committing to pass in front. A safe nominal arrival alone
        // is insufficient, especially for a long transverse crossing.
        if (Option.Choice==EChoice::Accelerate || Option.Choice==EChoice::Left ||
            Option.Choice==EChoice::Right)
        {
            FDecision Slower;
            if (Predict(Option,Slower,FMath::Max(1.2,CadenceScale(Option.Pace)))<=5.) continue;
        }
        const FVector Finish=Path.Centers.Last();
        const FVector Goal=Origin+Direction*Range;
        // Penalize sideways travel and failure to close on the goal.
        double Cost=Option.Cost+(Goal-Finish).Size()/200.;
        bool Fits=true;
        FSample Support;
        for (int K=0;K<4;++K) Support.Feet[K]=Route[0].Feet[K];
        for (int J=0;J<4 && Fits;++J)
        {
            const FVector Move=Path.Centers[J]-Origin;
            const double Previous=J ? Path.Speeds[J-1] : Entry;
            const double Dt=Times[J]-(J ? Times[J-1] : 0.);
            Support.Acceleration=Option.Direction*((Path.Speeds[J]-Previous)/Dt);
            for (int K=0;K<4;++K)
            {
                const auto& Foot=Route[0].Feet[K];
                auto& Future=Support.Feet[K];
                const FVector At=Foot.Point+Move,Up=FVector::UpVector*12.;
                const auto Frame=Roots[2*K]*Route[0].Body;
                if (!Probe(At+Up,At-Up,Future) || Future.Normal.Z<.99 ||
                    (Future.Head()-Frame.GetLocation()-Move).Size()>.92*40.*Limits[2*K]*Frame.GetScale3D().X)
                { Fits=false; break; }
                Cost+=.01*FMath::Abs(Future.Point.Z-Foot.Point.Z);
            }
            if (Fits && !Balance(Support,Origin+Move,-1)) Fits=false;
        }
        if (Fits)
        {
            auto& Item=Candidates.AddDefaulted_GetRef();
            Item.Option=Option;
            Item.Option.Cost=Cost;
            Item.Path=MoveTemp(Path);
        }
    }
    Candidates.Sort([](const FCandidate& A,const FCandidate& B){ return A.Option.Cost<B.Option.Cost; });
    for (auto& Candidate:Candidates)
    {
        const auto& Option=Candidate.Option;
        if (!Cruise(Option.Direction,Range,Limit,Option.Pace)) continue;
        double FinishTime=Delay;
        for (int J=1;J<Route.Num();++J) FinishTime+=Route[J].Seconds;
        bool Exposed=false;
        const FVector Stop=Center(Route.Last());
        bool Entering=false;
        for (const auto& O:Traffic->Moving)
            if (FinishTime<5. && O.Conflict(Stop,Stop,Rest,FinishTime,5.)<=5.)
            {
                if (Option.Choice==EChoice::Slow || Option.Choice==EChoice::Left || Option.Choice==EChoice::Right)
                    Exposed=true;
                if (O.Conflict(Origin,Origin,Rest,Delay,5.)>5.) Entering=true;
            }
        if (Entering && !Exposed)
        {
            // Cap the sustainable rate, not the whole acceleration curve:
            // the incoming velocity already includes joint stretching.
            // Reserve one dispatch delay at the safe boundary.
            const double Period=FMath::Max(FinishTime-Delay,12.*Traffic->FrameSeconds);
            const double RateLimit=(Stop-Origin).Size()/Period;
            FDecision Late;
            Exposed=Predict(Option,Late,1.,RateLimit,.08)<=5.;
        }
        if (!Exposed && !Intercept(Delay,5.))
        {
            RequestedPace=Mode;
            Decision=MoveTemp(Candidate.Path);
            Decision.NominalHit=Hit<=5. ? Hit-Delay : -1.;
            return true;
        }
        Flow=false;
        Route.SetNum(1,EAllowShrinking::No);
    }
    // On the way out of a crossing the coarse envelope (which includes
    // swing lead in both directions) can still straddle a lane behind us.
    // Do not choose to stand there if it would expose the rear tripod.
    // Require a checked stride to a safe stop, including dispatch slack.
    bool RearExposed=false;
    for (const auto& O:Traffic->Moving)
        if (((O.Center+O.Velocity*Delay-Origin)|Direction)<0. &&
            O.Conflict(Origin,Origin,Rest,Delay,5.)<=5.) RearExposed=true;
    if (RearExposed && Entry>0. && Delay+.08<5. && Cruise(Direction,Range,Limit,Mode))
    {
        const FVector Stop=Center(Route.Last());
        double Finish=Delay;
        for (int J=1;J<Route.Num();++J) Finish+=Route[J].Seconds;
        bool Safe=Finish+.08<5.;
        for (const auto& O:Traffic->Moving)
            if (Safe && O.Conflict(Stop,Stop,Rest,Finish,5.)<=5.) Safe=false;
        if (Safe && !Intercept(Delay,5.) && !Intercept(Delay+.08,5.))
        {
            Decision=MoveTemp(Baseline);
            Decision.NominalHit=Hit<=5. ? Hit-Delay : -1.;
            return true;
        }
        Flow=false;
        Route.SetNum(1,EAllowShrinking::No);
    }
    // Hold at a loaded boundary, with no accumulated movement credit.
    // Never install a speculative waiting plan in the rolling queue.
    Waiting=true;
    for (int K=0;K<4;++K) Goals[K]=Route[0].Feet[K];
    PreviewRevision=Traffic->Revision;
    RetryTime=Traffic->Stamp+.1;
    Route[0].ExitVelocity=FVector::ZeroVector;
    Decision.Choice=EChoice::Yield;
    Decision.NominalHit=Hit<=5. ? Hit-Delay : -1.;
    Decision.Centers.Init(Origin,UE_ARRAY_COUNT(Times));
    Decision.Speeds.Init(0.,UE_ARRAY_COUNT(Times));
    return false;
}

TSharedPtr<FPlan> FPlan::Continuation(const FSample& StancePose) const
{
    auto Next=MakeShared<FPlan>();
    Next->Dynamics=Dynamics;
    Next->PouncePreview=PouncePreview;
    Next->Dynamics.Center=Center(StancePose);
    Next->Dynamics.Orientation=StancePose.Body.GetRotation();
    if (&StancePose==&Route.Last() && Cursor+1<Route.Num())
    {
        const int J=TravelEnd();
        if (TimedThrough>=J && RatesOfBody.IsValidIndex(J))
        {
            Next->Dynamics.Velocity=RatesOfBody[J].Linear;
            Next->Dynamics.Omega=RatesOfBody[J].Angular;
        }
    }
    Next->Effort=Effort;
    Next->Simulated=Simulated;
    Next->Impulse=Impulse;
    Next->AngularImpulse=AngularImpulse;
    Next->CatWork=CatWork;
    Next->Tempo=GaitDrive::MovementRate(Host.Get(),Owner.Get());
    Next->Traffic=Traffic;
    Next->PreviewRevision=PreviewRevision;
    Next->Owner=Owner; Next->Target=Target; Next->Host=Host; Next->Intent=Intent;
    Next->Shell=Shell; Next->Radius=Radius; Next->LidScale=LidScale; Next->Excluded=Excluded;
    Next->ContactQuery=ContactQuery; Next->Tubes=Tubes; Next->Eyes=Eyes;
    Next->BoundsQuery=BoundsQuery;
    Next->ClawHulls=ClawHulls;
    for (int I=0;I<8;++I)
    {
        Next->Roots[I]=Roots[I]; Next->Drivers[I]=Drivers[I]; Next->Legs[I]=Legs[I];
        Next->Types[I]=Types[I]; Next->Widths[I]=Widths[I]; Next->Limits[I]=Limits[I];
        Next->Filters[I]=Filters[I];
        Next->Bends[I]=Bends[I];
    }
    Next->Route.Add(StancePose);
    return Next;
}

// После бокового обхода нельзя срезать наискосок длинную узкую опору
// ради далёкой проходной точки. Если и следующая цель лежит на том же
// курсе, берём её за ориентир до прямого подхода к текущей точке.
// Дальность поиска и условие прибытия относятся только к текущей цели.
static FVector ApproachDirection(const FPlan& P,FVector Delta)
{
    const FVector Direct=Delta.GetSafeNormal();
    if (Delta.SizeSquared2D()<FMath::Square(1600.)) return Direct;
    const auto* Goal=SurfaceTarget(P);
    const auto* Next=SurfaceTarget(P,true);
    if (!Goal || !Next || Goal->Velocity.IsNearlyZero()) return Direct;
    const FVector Beyond=Next->Center-Goal->Center;
    if (FMath::Abs(Beyond.Z)>.1 || (Beyond.GetSafeNormal()|Goal->Velocity.GetSafeNormal())<.9999 ||
        (Beyond.GetSafeNormal()|Direct)<.998) return Direct;
    return (Delta+Beyond).GetSafeNormal2D();
}

// Время на смену тяги с учётом её направления, затем на погашение
// поступательного и углового импульса. Это резерв для планировщика:
// разрешение на передачу даёт только интегрирование обоих участков.
double FPlan::BrakeReserve() const
{
    using namespace GaitDynamics;
    const auto& Here=Route[Cursor];
    int Held=0;
    for (int K=0;K<Here.Count();++K) Held+=Here.Loaded(K);
    const double Rate=FMath::Max(1.,ForceRate());
    double Change=0.;
    for (int K=0;K<8;++K)
    {
        const bool Stand=K<Here.Count() && Here.Loaded(K);
        const FVector Rest=Stand ? FVector::UpVector*(Weight/Held-HeadWeight) : FVector::ZeroVector;
        Change=FMath::Max(Change,(Rest-Effort.Drive(K)).Size()/Rate);
    }
    const double Momentum=Mass*Dynamics.Velocity.Size()*.01+Inertia*Dynamics.Omega.Size()/GaitDynamics::Radius;
    return Change+2.*FMath::Sqrt(Momentum/(FMath::Max(1,Held)*Rate));
}

int FPlan::ForecastDepth(double FrameSeconds)
{
    auto& History=Conditions.FindChecked(Host);
    const double Now=FPlatformTime::Seconds();
    if (Now>History.LastForecast && History.LastForecast>0.)
        History.WorldRate=FMath::Lerp(History.WorldRate,
            FMath::Clamp(FrameSeconds/(Now-History.LastForecast),.1,40.),.08);
    History.LastForecast=Now;
    const double Speed=Dynamics.Velocity.Size()+Radius*Dynamics.Omega.Size();
    const double Brake=BrakeReserve();
    // Видимая сложность: сетка ближайшего перехода и уже найденные
    // посадки, в том числе пока числовая геометрия строится в фоне.
    int Poses=0,Existing=0;
    for (auto* Step=Ahead.Get();Step;Step=Step->Ahead.Get())
    {
        ++Existing;
        Poses=FMath::Max(Poses,FMath::Max(Step->Route.Num()-1,Step->Landings.Num()*20));
        if (Step->Vault || Step->Survey) break;
    }
    // До границы желаний не видна стоимость ещё не построенной сетки.
    // Учитываем последний измеренный рельеф, если за сквозной точкой
    // предстоит длинная прямая. Повысить глубину ещё до последнего шага.
    const auto* Goal=SurfaceTarget(*this);
    const auto* Beyond=SurfaceTarget(*this,true);
    if (History.TerrainPoses && Goal && Beyond && !OnFeet() && !Goal->Velocity.IsNearlyZero() &&
        Traffic->Moving.IsEmpty() && (Beyond->Center-Goal->Center|Goal->Velocity.GetSafeNormal())>1600. &&
        FVector::Dist2D(Goal->Center,Dynamics.Center)<520.)
        Poses=FMath::Max(Poses,History.TerrainPoses);
    const bool Complex=ContinueGrade || !Waypoints.IsEmpty() || Narrow || Vault || Poses>256;
    Poses=FMath::Max(Poses,Complex ? 1024 : 96);
    const double Work=Poses*(History.SweepCost+History.ClockCost)*History.WorldRate;
    const double StepTime=FMath::Max(FrameSeconds,52./FMath::Max(1.,Speed));
    // Не отбрасывать готовую цепочку при замедлении в конце такта.
    // При движущихся препятствиях не продлевать прогноз за окно датчика.
    const int Want=1+int(Complex)+FMath::CeilToInt((Work+Brake+2.*FrameSeconds)/StepTime);
    const int Depth=FMath::Clamp(FMath::Max(Want,Existing),2,Traffic->Moving.IsEmpty() ? 10 : 3);
    if (Depth!=PreviewDepth)
        UE_LOG(LogTemp,Verbose,TEXT("Forecast depth %d speed %.3f poses %d work %.3f brake %.3f at %s"),
            Depth,Speed,Poses,Work,Brake,*Dynamics.Center.ToString());
    return PreviewDepth=Depth;
}

void FPlan::Forecast(double FrameSeconds,int Depth,double Delay)
{
    auto* Nav=Owner.Get();
    if (!Nav || !Flow || !Target.IsValid() || MovingDeck || Aligning || SearchPass) return;
    // Для проходной цели и подхода к уступу прогнозировать с последней
    // позы. В остальных длинных шагах возможна смена окна на ходу.
    if (!ReachLoads.IsEmpty() && !FinalSpeed && !StepApproach) { ForecastReach(); return; }
    if (Traffic && Traffic->Revision!=PreviewRevision)
    {
        PreviewRevision=Traffic->Revision;
        Ahead.Reset();
        Previewed=false;
    }
    if (Flag(Nav,"Pursuing") && !Target->GetActorTransform().Equals(Intent,.001))
    {
        Intent=Target->GetActorTransform();
        Waypoints.Reset();
        Ahead.Reset();
        Previewed=false;
    }
    if (!Target->GetActorTransform().Equals(Intent,.001)) return;
    if (Ahead && (!Ahead->FocusCurrent() || Ahead->RequestedPace!=IndexOf(Nav,"Pace") ||
        Ahead->Tempo!=GaitDrive::MovementRate(Host.Get(),Nav) ||
        !Ahead->SupportsCurrent(Ahead->Assist || Ahead->Survey ? &Ahead->Route[0] : nullptr)))
    {
        Ahead.Reset();
        Previewed=false;
    }
    if (Previewed && !Ahead) return;
    double RemainingSeconds=-Credit;
    if (!Previewed || !Vault || Ahead->Checked+1<Ahead->Route.Num() || (Traffic && !Traffic->Moving.IsEmpty()))
    {
        for (int J=Cursor+1;J<=TravelEnd();++J) RemainingSeconds+=Route[J].Seconds;
        Delay+=FMath::Max(0.,RemainingSeconds);
    }
    if (Ahead && Ahead->PredictedStart>=0. &&
        FMath::Abs(Traffic->Stamp+Delay-Ahead->PredictedStart)>.12)
    {
        Ahead.Reset();
        Previewed=false;
    }
    if (!Previewed)
    {
        Previewed=true;
        if (SurveyBeyond)
        {
            // После первого шага к следующей цели продолжать только
            // прямой подход к рельефу. Наклоны и посадки всё равно
            // проходят PreflightNext до расчёта длительностей с полем.
            const auto* Preview=SurfaceTarget(*this,true);
            if (!Preview || Vault || Assist || OnFeet() || !Traffic->Moving.IsEmpty() ||
                SurveyRevision!=Conditions.FindChecked(Host).LoadRevision) return;
            const FVector Delta=Preview->Center-Center(Route.Last());
            if (FMath::Abs(Delta.Z)>.1 || Delta.Size2D()<300.) return;
            auto Next=Continuation(Route.Last());
            const FVector Axis=Delta.GetSafeNormal2D();
            if (Next->NeedsBraces(Axis,Delta.Size2D()) ||
                !Next->Terrain(Axis,Delta.Size2D(),Scalar(Nav,"TravelLimit"),IndexOf(Nav,"Pace"))) return;
            Next->SurveyBeyond=true;
            Next->SurveyRevision=SurveyRevision;
            Ahead=Next;
            return;
        }
        if (Assist && Spatial)
        {
            // Forecast from the actual end contacts, including held rows.
            // A change of face needs a new live socket assignment at rest.
            const auto& Held=Route.Last();
            const auto Origin=Center(Held);
            int Count=Waypoints.Num();
            while (Count && (Waypoints[Count-1].Normal|Held.Up())>.999999 &&
                Waypoints[Count-1].Point.Equals(Origin,.01)) --Count;
            if (!Count || (Waypoints[Count-1].Normal|Held.Up())<.999999) return;
            const FVector Travel=Waypoints[Count-1].Point-Origin;
            auto Next=Continuation(Held);
            Next->Spatial=Next->Assist=Next->EdgePass=true;
            Next->Recent=Recent;
            RememberReleases(Route.Num()-1,Next->Recent);
            for (int K=0;K<Held.Count();++K) Next->Route[0].Foot(K).LandingIndex=INDEX_NONE;
            Next->Waypoints.Append(Waypoints.GetData(),Count);
            if (Next->Cruise(Travel.GetSafeNormal(),Travel.Size(),Scalar(Nav,"TravelLimit"),IndexOf(Nav,"Pace")))
                Ahead=Next;
            return;
        }
        const auto ToGoal=(Intent.GetLocation()-End.GetLocation())*FVector(1,1,0);
        if (Pivoting && FacingRequests.FindRef(Host).Mode==EBeholderFacing::TurnInPlace)
        {
            const double Angle=HeadingError(End.GetRotation().GetAxisX(),ToGoal);
            const int Mode=IndexOf(Nav,"Pace");
            if (FMath::Abs(Angle)<.005 || Mode<0 || Mode>4) return;
            auto Next=Continuation(Route.Last());
            if (Next->PivotStep(Angle,Mode)) Ahead=Next;
            return;
        }
        const double Available=ToGoal.Size()-Scalar(Nav,"AttackRange");
        // На проходной точке можно проверить первый шаг к следующей цели
        // заранее. Менять владельца и текущее желание по прогнозу нельзя.
        if (Available<.1 && FinalSpeed && !FinalSpeed->Linear.IsNearlyZero() &&
            Waypoints.IsEmpty() && !Assist && Handoff<0)
        {
            if (const auto* Preview=SurfaceTarget(*this,true))
            {
                const auto Travel=Preview->Center-Center(Route.Last());
                if (Travel.Size2D()>=360. && FMath::Abs(Travel.Z)<.1 && OnFeet() &&
                    TimedThrough+1!=Route.Num())
                {
                    Previewed=false;
                    return;
                }
                auto Next=Continuation(Route.Last());
                Next->Route[0].ExitVelocity=FinalSpeed->Linear;
                if (Travel.Size2D()>=360. && FMath::Abs(Travel.Z)<.1 && TimedThrough+1==Route.Num() &&
                    OnFeet() && Scalar(Nav,"TravelLimit")>=52.)
                {
                    Next->Dynamics=Dynamics;
                    int J=Cursor+1;
                    for (;J<Route.Num();++J) if (!Integrate(J,Next->Dynamics,Next->Effort)) break;
                    UE_LOG(LogTemp,Verbose,TEXT("Reach entry %d/%d v %s force %s"),J,Route.Num(),
                        *Next->Dynamics.Velocity.ToString(),*Next->Effort.Total.Force.ToString());
                    const auto Axis=Travel.GetSafeNormal2D();
                    const int Mode=IndexOf(Nav,"Pace");
                    const double Width=CatPath ? StrideWidth() : 105.;
                    if (Width<105. && (!Preview->Velocity.IsZero() || !Preview->AngularVelocity.IsZero() ||
                        Travel.Size2D()>BrakeDistance)) return;
                    const auto Arrival=Next->Dynamics;
                    const auto Loads=Next->Effort;
                    if (J==Route.Num() && (Width<105. ? Next->SquareRun(Axis,Travel.Size2D(),Mode,true,Width) :
                        Next->LongStride(Axis,Travel.Size2D(),Mode)))
                    {
                        Next->Previewed=true;
                        Ahead=Next;
                        return;
                    }
                    // Для узкой стойки нужен весь путь до остановки. Одиночный
                    // шаг может привести на кромку без следующей опоры.
                    if (Width<105. || (CatPath && J!=Route.Num())) return;
                    Next=Continuation(Route.Last());
                    if (CatPath)
                    {
                        Next->Dynamics=Arrival;
                        Next->Effort=Loads;
                    }
                    Next->Route[0].ExitVelocity=FinalSpeed->Linear;
                }
                if (FMath::Abs(Travel.Z)<.1 && Travel.Size2D()>100. &&
                    Next->Cruise(Travel.GetSafeNormal2D(),Travel.Size2D(),Scalar(Nav,"TravelLimit"),IndexOf(Nav,"Pace")))
                {
                    Next->SurveyBeyond=!OnFeet() && Traffic->Moving.IsEmpty() && !FacingRequests.Contains(Host) &&
                        Travel.Size2D()>1600. && (Travel.GetSafeNormal2D()|FinalSpeed->Linear.GetSafeNormal())>.9999;
                    if (Next->SurveyBeyond) Next->SurveyRevision=Conditions.FindChecked(Host).LoadRevision;
                    Next->Previewed=!Next->SurveyBeyond;
                    Ahead=Next;
                }
            }
            return;
        }
        if (Waypoints.IsEmpty() && (Available<1. ||
            (ToGoal.Size()<=800. && Intent.GetLocation().Z-End.GetLocation().Z-Route.Last().Drop>12.))) return;
        auto Next=Continuation(Route.Last());
        const FVector Direction=ApproachDirection(*this,ToGoal);
        const int Mode=IndexOf(Nav,"Pace");
        const double Limit=Scalar(Nav,"TravelLimit");
        if (!ContinueGrade && Waypoints.IsEmpty() && Next->NeedsBraces(Direction,Available)) return;
        if (StepApproach)
        {
            // Точное положение грани ещё раз измеряет Terrain из будущей
            // стойки. Допускать только подъём с проверкой сетки и входа.
            if (Mode==RequestedPace && Traffic->Moving.IsEmpty() && Limit>20. &&
                Next->Terrain(Direction,Available,Limit,Mode) && Next->Vault) Ahead=Next;
            return;
        }
        bool Spread=true;
        for (int K=0; K<4; ++K)
        {
            const FVector Axis=(Roots[2*K]*End).GetLocation()-End.GetLocation();
            const FVector Rest=End.GetLocation()+Axis.GetSafeNormal2D()*(105.*FMath::Sqrt(2.));
            if ((Route.Last().Feet[K].Point-Rest).Size2D()>1.) Spread=false;
        }
        if (Mode<0 || Mode>4) return;
        if (ContinueGrade)
        {
            const double Range=(ToGoal|GradeAxis)-Scalar(Nav,"AttackRange");
            if (Traffic && Traffic->Moving.IsEmpty()) Next->Survey=MakeShared<FScatterSurvey>();
            if (Next->Traverse(GradeAxis,Range,Mode))
            {
                Ahead=Next;
            }
            return;
        }
        if (!Waypoints.IsEmpty())
        {
            Next->Waypoints=Waypoints;
            if ((Next->Follow(Scalar(Nav,"MaxStep"),Mode) || Next->Reroute(Mode)) && Next->Flow)
            {
                Ahead=Next;
                return;
            }
            // At the last touchdown, preview the open road without waiting
            // for the navigator to release and reacquire the command.
            if (!Next->Waypoints.IsEmpty() || !Waypoints[0].HalfSpan ||
                !Waypoints[0].Point.Equals(Center(Route.Last()),.01) || Available<1.) return;
        }
        // После последнего уступа квадрат уже собран. Для короткого
        // выхода до покоя сначала снять остаточный момент с четырёх опор:
        // текущие реакции на спуске ещё не являются входом разгона.
        if (Spread && Vault && !Assist && OnFeet() && Limit>=52. && Available>=MinSquare &&
            Available<=280. && !FinalSpeed && Traffic->Moving.IsEmpty() &&
            (Mode==0 || Mode==3 || Mode==4) && !FacingRequests.Contains(Host))
        {
            const auto* LastGoal=SurfaceTarget(*this);
            if (!LastGoal || (LastGoal->Velocity.IsNearlyZero() && LastGoal->AngularVelocity.IsNearlyZero()))
                return;
        }
        if (Spread && Next->TimedCruise(Direction,Available,Limit,Mode,Delay))
        {
            Ahead=Next;
            return;
        }
        if (Next->Waiting) return;
        if (Spread && Limit>=52. && Handoff<0 && !Assist && !Vault && !FinalSpeed && OnFeet() &&
            Available>=360. && TimedThrough+1==Route.Num() && Traffic->Moving.IsEmpty())
        {
            // Передаём будущей длинной дуге именно выходное усилие, включая
            // ненулевую тормозную реакцию в конце короткого шага.
            auto Entry=Continuation(Route.Last());
            Entry->Dynamics=Dynamics;
            int J=Cursor+1;
            for (;J<Route.Num();++J) if (!Integrate(J,Entry->Dynamics,Entry->Effort)) break;
            if (J==Route.Num() && Entry->LongStride(Direction,Available,Mode))
            {
                Ahead=Entry;
                return;
            }
        }
        if (Spread && Limit>20. && Next->Terrain(Direction,Available,Limit,Mode))
        {
            Ahead=Next;
            return;
        }
        if (Next->Vault) return;
        const FVector Horizon=Direction*FMath::Min(Available,600.);
        if (!Next->Headroom(Horizon))
        {
            if (!Next->LowPass() && Next->FindRoute(End.GetLocation()+Horizon,FVector::UpVector,true) &&
                Next->Follow(Scalar(Nav,"MaxStep"),Mode) && Next->Flow) Ahead=Next;
            return;
        }
        if (Spread && (Next->Cruise(Direction,Available,Limit,Mode) ||
            (Next->LowPass() ? Next->AdjustHeight() : Next->Bridge(Direction,Available,Limit,Mode)))) Ahead=Next;
        else if (Narrow && !Spread && !Next->LowPass() && Available>=20. && Limit>20.)
        {
            // Вне целого проверенного коридора сохранять малый шаг:
            // иначе за передними захватами не успеют собраться задние.
            if (Next->Approach(Direction*20.,Scalar(Nav,"MaxLift"),Mode) && Next->Flow) Ahead=Next;
        }
        return;
    }
    if (!Ahead) return;
    if (Ahead->Survey)
    {
        const bool Valid=Ahead->Survey->Grade ?
            Ahead->Traverse(GradeAxis,Ahead->Remaining,Ahead->RequestedPace) :
            Ahead->Scattered(GradeAxis,Ahead->Remaining,Ahead->RequestedPace,Ahead->Survey->Edge);
        if (!Valid) Ahead.Reset();
        return;
    }
    if (Ahead->Baking.IsValid())
    {
        if (!Ahead->Baking.IsReady()) return;
        if (!Ahead->Collect()) { Ahead.Reset(); return; }
        if (Ahead->Baking.IsValid()) return;
    }
    // Plan the next route from the neutral endpoint, then overlay the
    // previous landing. A failed join leaves the verified stop available.
    if (Handoff>=0 && !Ahead->ArrivalEnd && !Ahead->CarryLanding(*this))
    {
        Ahead.Reset();
        return;
    }
    if (Ahead->ClockTask) Ahead->CopyTerrainSlice(FrameSeconds);
    // At most one generation or sweep batch per tick. Only extend a
    // completely checked prefix. Terrain crossings already span multiple cycles.
    if (Ahead->Checked+1>=Ahead->Route.Num())
    {
        if (Depth>1 && !Ahead->Vault) Ahead->Forecast(FrameSeconds,Depth-1,Delay);
        return;
    }
    // Spread sweeps over the remaining swing frames. A terrain crossing
    // can span thousands of poses. On a slow clock a fixed 2 ms slice
    // would leave almost all that work until the body was stationary.
    // У длинного участка после геометрии ещё предстоят интеграция до
    // стыка и подбор длительностей. Не растягивать первую стадию до
    // последнего взмаха, даже если запас пути исчисляется минутами.
    const int ProgressIndex=Ahead->Checked+Ahead->LeanTrial.Poses.Num();
    // Budget the zero-lean fallback in the next swing as well as a stop.
    const int Left=FMath::Max(Ahead->Route.Num()-1,Ahead->LeanTrial.Finish)-ProgressIndex;
    const bool Rolling=Ahead->Route.Last().Swing<0 && Ahead->Route.Last(1).Swing>=0;
    const int Pending=Rolling ? Left+Left/2+15 : Left;
    const bool Long=Ahead->Vault && !Ahead->Assist && Ahead->Route.Num()>256;
    auto& History=Conditions.FindChecked(Host);
    const double Reserve=BrakeReserve()+(Long && !Ahead->ClockTask ?
        History.WorldRate*History.ClockCost*(Ahead->Route.Num()-1) : 0.);
    const int Frames=FMath::Max(1,FMath::FloorToInt(((Ahead->Vault ? Delay : RemainingSeconds)-Reserve)/
        FMath::Max(1./60.,FrameSeconds))-2);
    const int Stages=Long ? 4 : Ahead->Vault ? 1 : Depth;
    const int Batch=FMath::Max(Long ? 64 : 1,FMath::DivideAndRoundUp(Pending,FMath::Max(1,Frames/Stages)));
    // Do not amplify a hitch by budgeting the next search from the hitch
    // duration. Throttled editor ticks still need a larger catch-up slice.
    const double Slice=FrameSeconds>.045 ? FMath::Min(.07,FrameSeconds*.22) : .0024;
    const double Budget=Ahead->Vault ? FMath::Clamp(Batch*History.SweepCost,.002,Slice) :
        (Traffic && !Traffic->Moving.IsEmpty() ? .004 : .002);
    const double Started=FPlatformTime::Seconds(),Until=Started+Budget;
    FSweepBatch Sweeps;
    int I=0;
    for (;I<Batch && Ahead->Checked+1<Ahead->Route.Num() && FPlatformTime::Seconds()<Until;++I)
    {
        if (!Ahead->PreflightNext(Sweeps))
        {
            if (!Ahead->RetryFace()) Ahead.Reset();
            break;
        }
    }
    if (I>=4)
        History.SweepCost=FMath::Lerp(History.SweepCost,FMath::Clamp((FPlatformTime::Seconds()-Started)/I,.00004,.001),.15);
    if (Depth==1 && Ahead && Ahead->Checked+1==Ahead->Route.Num())
        UE_LOG(LogTemp,Verbose,TEXT("Beholder third forecast ready at %s"),*End.GetLocation().ToString());
}

bool FPlan::Bridge(FVector Direction,double Range,double Limit,int Mode,bool Recover)
{
    if (Limit<=20. || Range<1. || Route.Num()!=1) return false;
    if (Route[0].Body.GetRotation().GetAxisZ().Z<.99999) return false;
    const auto IgnoreList=Ignore();
    const double Lift=Scalar(Owner.Get(),"MaxLift");
    const FVector Up=FVector::UpVector;
    // A replant may already be a full step ahead of the other feet.
    // Re-centre the footprint in one advancing stride if the bank permits.
    for (double Candidate:{64.,56.,48.,32.,16.})
    {
        if (!Recover && Candidate>32.) continue;
        const double Length=FMath::Min(Range,Candidate);
        if (Length>Limit) continue;
        const auto& Start=Route[0];
        bool Complete=true,Gap=Recover;
        const FVector Move=Direction*Length;
        for (int K=0;K<4;++K)
        {
            const auto& A=Start.Feet[K];
            const FVector Axis=(Roots[2*K]*Start.Body).GetLocation()-Center(Start);
            const FVector Rest=Center(Start)+Move+Axis.GetSafeNormal2D()*(105.*FMath::Sqrt(2.));
            const FVector Desired(Rest.X,Rest.Y,A.Point.Z);
            // A recovered foot can be below the walking plane. Look for
            // the way back up instead of cycling it on the same low patch.
            const double Floor=Rest.Z-105.+Start.Drop;
            const bool Below=Recover && Floor-A.Point.Z>6.01 && Floor-A.Point.Z<Lift;
            bool Found=false;
            for (int J=0;J<=30;++J)
            {
                // Search both lips independently. Retain the near lip for
                // another cycle if the opposite bank is still out of reach.
                const double D=((J+1)/2)*4.*(J%2 ? 1. : -1.);
                const FVector P=Desired+Direction*D;
                if ((P-A.Point).Size()>Limit || ((P-A.Point)|Direction)<(Recover ? 4. : -1.)) continue;
                FAnchor B;
                if (!Probe(P+Up*Lift,P-Up*Lift,B))
                {
                    if (J==0 && !Host->GetWorld()->LineTraceTestByChannel(P+Up*Lift,P-Up*Lift,
                        ECC_Visibility,ContactQuery)) Gap=true;
                    continue;
                }
                if (B.Normal.Z<.99999) continue;
                if (FMath::Abs(B.Point.Z-(Below ? Floor : A.Point.Z))>.1) continue;
                FAnchor Edge;
                if (!Probe(B.Point+Up+Direction*2.,B.Point-Up+Direction*2.,Edge) ||
                    !Probe(B.Point+Up-Direction*2.,B.Point-Up-Direction*2.,Edge)) continue;
                if (!Plant(A,B)) { Gap=true; continue; }
                if (!Math::WalkingEyeClear(Host.Get(),B.Head(),Eyes[2*K],IgnoreList)) continue;
                Goals[K]=B;
                Found=true;
                break;
            }
            if (!Found) { Complete=false; break; }
        }
        if (!Complete || !Gap) continue;
        for (double& Height:StepClearance) Height=FMath::Min(6.,Lift);
        Remaining=Range;
        Pace=1;
        RequestedPace=Mode;
        if (Cycle(Move,CruiseSpeed(1),false))
        {
            Flow=Narrow=BridgeStep=true;
            UE_LOG(LogTemp,Display,TEXT("Beholder gap at %s, stride %.1f"),*Center(Route[0]).ToString(),Length);
            return true;
        }
        Route.SetNum(1,EAllowShrinking::No);
        if (Length<=16.) break;
    }
    return false;
}

FVector FPlan::StanceOffset(int K,double HalfSpan) const
{
    const auto& Body=Route[0].Body;
    const FVector Radial=(Roots[2*K]*Body).GetLocation()-Body.GetLocation();
    return Radial.GetSafeNormal2D()*(FMath::Sqrt(2.)*HalfSpan);
}

bool FPlan::FindRoute(FVector Destination,FVector FinalNormal,bool OnGround,FVector Rejected,bool AllowPartial,
    FGroundSearch* Search)
{
    const auto& Start=Route[0];
    const FVector Origin=Center(Start),Up=Start.Up();
    auto* World=Host->GetWorld();
    double Width=OnGround ? 80. : 60.;
    const FVector Z=FVector::UpVector;
    const double Spread=GaitClaws::Tip(0,0.,LidScale).Z+.5;
    auto Stand=[&](FVector P,FVector N)
    {
        FAnchor Hit;
        if (!Probe(P,P-N*155.,Hit) || (Hit.Normal|N)<.995 ||
            (Hit.Point-P).Size()<65. || (OnGround && FMath::Abs(P.Z-Hit.Point.Z-105.)>6.1)) return false;
        if (!OnGround && N.Z>.9999 && FMath::Abs(P.Z-Hit.Point.Z-105.)>12.) return false;
        FVector U,V;
        N.FindBestAxisVectors(U,V);
        FSample StanceSample;
        int Contact=0;
        for (const auto& D:{U+V,U-V,V-U,-U-V})
        {
            const FVector Ray=P+(OnGround ? StanceOffset(Contact,Width) : D*Width);
            if (!Probe(Ray,Ray-N*155.,Hit) || (Hit.Normal|N)<.995 ||
                (Hit.Point-Ray).Size()<65.) return false;
            if (OnGround)
            {
                if (FMath::Abs(Ray.Z-Hit.Point.Z-105.)>1.) return false;
                // A ray through the middle can miss a road edge beneath
                // an outer toe. Reserve the whole footprint on this bank.
                for (FVector Axis:{U,-U,V,-V})
                {
                    FPatch Edge;
                    const FVector Toe=Hit.Point+Axis*Spread;
                    if (!Probe(Toe+Z*2.,Toe-Z*2.,Edge) || Edge.Normal.Z<.999 ||
                        FMath::Abs(Edge.Point.Z-Toe.Z)>1.) return false;
                }
            }
            StanceSample.Feet[Contact++]=Hit;
        }
        return Balance(StanceSample,P,-1);
    };
    auto Cross=[&](FVector A,FVector B)
    {
        if (OnGround && A.Equals(Origin,.01) && ((B-A).GetSafeNormal()|Rejected)>.99) return false;
        if (World->SweepTestByChannel(A,B,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(Radius+2.),ContactQuery)) return false;
        if (OnGround) for (int K=0;K<4;++K)
        {
            // Keep a turning margin at the outside of each raised tripod.
            // The exact animated chains are checked after selecting a route.
            const double Pad=Spread+12.;
            const FVector Offset=StanceOffset(K,Width);
            const FVector Raised=Offset-Z*(105.-Pad-2.);
            const FVector Mid=Offset*.65-Z*50.;
            if (World->SweepTestByChannel(A+Raised,B+Raised,FQuat::Identity,ECC_Visibility,
                    FCollisionShape::MakeSphere(Pad),ContactQuery) ||
                World->SweepTestByChannel(A+Mid,B+Mid,FQuat::Identity,ECC_Visibility,
                    FCollisionShape::MakeSphere(Eyes[2*K]+2.),ContactQuery)) return false;
        }
        return true;
    };
    Waypoints.Reset();
    // Каждая промежуточная точка стоит полного цикла четырёх лап.
    // На неподвижном полу проверить более длинные хорды вместе с
    // обеими полосами кистей. Закрытый срез не принимать по касательной.
    const double Stride=OnGround && OnFeet() && !Assist && !MovingDeck && Traffic && Traffic->Moving.IsEmpty() &&
        !FacingRequests.Contains(Host) ? FMath::Min(78.,Scalar(Owner.Get(),"TravelLimit")) : 0.;
    if (Search)
    {
        Width=Search->Width;
        if (!Search->Slices) Search->Stride=Stride;
        const double Begin=FPlatformTime::Seconds();
        auto Open=[&](FVector A,FVector B)
        {
            TGuardValue<double> Wide(Width,105.);
            return Cross(A,B) && Stand(B,Z);
        };
        const bool Found=Search->Advance(Stand,Cross,Open,Begin+.002);
        Search->PeakMs=FMath::Max(Search->PeakMs,(FPlatformTime::Seconds()-Begin)*1000.);
        if (Search->More) return false;
        UE_LOG(LogTemp,Display,TEXT("Ground survey %s to %s: %d cells, %d expanded, %d slices, peak %.3f ms, retries %d, waypoints %d cut %.1f"),
            Found ? TEXT("ready") : TEXT("exhausted"),*Destination.ToString(),Search->Grid.Num(),
            Search->Visited,Search->Slices,Search->PeakMs,Search->Retry,Search->Route.Num(),Search->Cut);
        if (!Found) return false;
        Waypoints=MoveTemp(Search->Route);
        return true;
    }
    TArray<FVector> Faces;
    if (!OnGround)
    {
        for (int J=0;J<=4;++J)
        for (int I=0;I<12;++I)
        {
            const FVector From=FMath::Lerp(Origin,Destination,J*.25);
            const FVector Dir=FQuat(Z,I*UE_DOUBLE_PI/6.).GetAxisX();
            FPatch Hit;
            if (Probe(From,From+Dir*220.,Hit) && Hit.Grip>0. && Hit.Normal.GetAbsMax()<.999 &&
                !Faces.ContainsByPredicate([&](FVector N){return (N|Hit.Normal)>.999;}))
                Faces.Add(Hit.Normal);
        }
    }
    // A frontier pass follows unsuccessful full searches at both widths.
    if (AllowPartial || !SearchFaces({Origin,Up},Destination,FinalNormal,OnGround,Stand,Cross,Waypoints,Faces))
    {
        if (!OnGround) return false;
        Width=64.;
        if (!SearchFaces({Origin,Up},Destination,FinalNormal,true,Stand,Cross,Waypoints,{},AllowPartial)) return false;
    }
    if (OnGround)
    {
        for (auto& W:Waypoints) W.HalfSpan=Width;
        const bool Partial=AllowPartial && !Waypoints[0].Point.Equals(Destination,.01);
        if (Partial) Destination=Waypoints[0].Point;
        RoundGroundPath(Origin,Width,Waypoints,Stand,Cross,134.,Stride);
        if (Partial) Waypoints[0].Curvature=BIG_NUMBER;
        // Sweep the *open* footprint too. Propagate the first tight
        // placement backwards through earlier swings, allowing at most
        // 12 cm per axis per cycle. Widen only on a verified clear exit.
        const double Compact=Width;
        Width=105.;
        int Entry=-1,Exit=Waypoints.Num();
        for (int I=0;I<Waypoints.Num();++I)
        {
            const auto& W=Waypoints[I];
            const FVector From=I+1<Waypoints.Num() ? Waypoints[I+1].Point : Origin;
            if (!Stand(W.Point,Z) || !Cross(From,W.Point))
            {
                Entry=I;
                Exit=FMath::Min(Exit,I);
            }
        }
        // Keep one compact stance between the first and last obstruction:
        // a brief opening between the leading and trailing feet isn't an exit.
        double Current=FMath::Abs((Start.Feet[0].Point-Origin)|StanceOffset(0,1.))*.5;
        for (int I=Waypoints.Num()-1;I>=0;--I)
        {
            auto& W=Waypoints[I];
            // Широкая полоса разрешает сменить стойку, но не гарантирует
            // тягу на длинной хорде у поворота. Дробление оставляем Follow.
            const double WantedSpan=I<Exit ? Width : Compact+12.*FMath::Max(0,I-Entry-1);
            W.TargetSpan=FMath::Clamp(WantedSpan,Compact,FMath::Min(Width,Current+12.));
            Current=W.TargetSpan;
        }
    }
    UE_LOG(LogTemp,Display,TEXT("Beholder route: %d waypoints from %s to %s"),Waypoints.Num(),
        *Origin.ToString(),*Destination.ToString());
    return true;
}

// The footprint belongs to the body sockets, not to the direction of a
// particular edge. Turning a corner must not expand a previously tucked leg.
bool FPlan::DetourStep(FVector Move,double HalfSpan,int Speed)
{
    const auto& S=Route[0];
    const FVector Up=FVector::UpVector;
    const auto IgnoreList=Ignore();
    const double Spread=GaitClaws::Tip(0,0.,LidScale).Z+.5;
    const FVector Raised=Up*(Spread+2.);
    for (int K=0;K<4;++K)
    {
        const auto& A=S.Feet[K];
        const FVector Offset=StanceOffset(K,HalfSpan)-(A.Point-Center(S));
        const FVector To=A.Point+Move+FVector(Offset.X,Offset.Y,0.).GetClampedToMaxSize(20.);
        auto& B=Goals[K];
        if (!Probe(To+Up*3.,To-Up*3.,B) || B.Normal.Z<.99999 ||
            FMath::Abs(B.Point.Z-A.Point.Z)>.01 || !Plant(A,B) ||
            !Math::WalkingEyeClear(Host.Get(),B.Head(),Eyes[2*K],IgnoreList) ||
            Host->GetWorld()->SweepTestByChannel(A.Point+Raised,B.Point+Raised,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(Spread),ContactQuery)) return false;
        StepClearance[K]=0.;
    }
    Narrow=true;
    Pace=Speed ? Speed : 3;
    RequestedPace=Speed;
    // A bend limits speed by v²/r, not by the fact this is a detour.
    // Convert each future speed bound to an equivalent stopping distance
    // using Schedule's deceleration (300 cm/s²). The minimum is a backward
    // braking envelope; past the apex it releases the straight immediately.
    double Desired=CruiseSpeed(Pace);
    const FVector Dir=Move.GetSafeNormal2D();
    FVector From=Center(S),Prior=Dir;
    double Along=0.;
    Remaining=BIG_NUMBER;
    ExitTangent=Dir;
    for (int J=Waypoints.Num()-1;J>=0;--J)
    {
        const auto& W=Waypoints[J];
        const FVector Leg=W.Point-From;
        Along+=Leg.Size2D();
        Prior=Leg.GetSafeNormal2D();
        const double AtCorner=W.Curvature>0. ? 210./W.Curvature : Desired*Desired;
        Remaining=FMath::Min(Remaining,Along+AtCorner/600.);
        if (J==Waypoints.Num()-1 && !W.Tangent.IsZero() && W.Curvature<BIG_NUMBER &&
            Along<=Move.Size()+.01)
        {
            ExitTangent=W.Tangent;
            if ((Dir|ExitTangent)<.99999) Desired=FMath::Min(Desired,FMath::Sqrt(AtCorner));
        }
        if (J>0 && W.Tangent.IsZero() && (Prior|(Waypoints[J-1].Point-W.Point).GetSafeNormal2D())<.99)
            Remaining=FMath::Min(Remaining,Along);
        From=W.Point;
    }
    const FVector Beyond=(Intent.GetLocation()-From)*FVector(1.,1.,0.);
    const double Runout=(Prior|Beyond.GetSafeNormal2D())>.98 ?
        FMath::Max(0.,Beyond.Size()-Scalar(Owner.Get(),"AttackRange")) : 0.;
    Remaining=FMath::Min(Remaining,Along+Runout);
    if (Steer(Move,Desired)) return true;
    // At a diagonal turn two telescoping banks may reverse. An arch can
    // avoid that reversal, but switching profiles also costs time on the
    // next straight. Require a substantial gain before changing shape.
    TArray<FSample> Wave;
    double Duration=0.;
    if (Cycle(Move,Desired,true))
    {
        for (int J=1;J<Route.Num();++J) Duration+=Route[J].Seconds;
        if ((Dir|ExitTangent)>.99999 || Duration*Desired<=2.*Move.Size())
        {
            Flow=true;
            return true;
        }
        Wave=MoveTemp(Route);
        Route.Add(Wave[0]);
    }
    Route.SetNum(1,EAllowShrinking::No);
    const bool Arched=Cycle(Move,Desired,false);
    if (!Wave.IsEmpty())
    {
        double ArchSeconds=0.;
        for (int J=1;J<Route.Num();++J) ArchSeconds+=Route[J].Seconds;
        if (!Arched || Duration<=1.5*ArchSeconds)
        {
            Route=MoveTemp(Wave);
            End=Route.Last().Body;
        }
    }
    else if (!Arched)
    {
        Route.SetNum(1,EAllowShrinking::No);
        return false;
    }
    Flow=true;
    return true;
}

// Reject the failed first direction and search from the last four-foot
// stance to the same local exit. Never redirect a partly executed swing.
bool FPlan::Reroute(int Speed)
{
    if (RetriedEdge || Waypoints.IsEmpty() || !Waypoints.Last().HalfSpan || Cursor || Route[0].Swing>=0) return false;
    const FVector Exit=Waypoints[0].Point;
    if ((Exit-Center(Route[0])).Size()>800.) return false;
    RetriedEdge=true;
    const FVector Blocked=(Waypoints.Last().Point-Center(Route[0])).GetSafeNormal2D();
    Route.SetNum(1,EAllowShrinking::No);
    Checked=0;
    LeanTrial={};
    LeanThrough=0;
    Handoff=-1;
    Flow=false;
    Previewed=false;
    Ahead.Reset();
    if (!FindRoute(Exit,FVector::UpVector,true,Blocked)) return false;
    UE_LOG(LogTemp,Display,TEXT("Beholder detour replanned at %s"),*Center(Route[0]).ToString());
    return Follow(Scalar(Owner.Get(),"MaxStep"),Speed);
}

bool FPlan::Follow(double Step,int Speed)
{
    const auto& Start=Route[0];
    const FVector Up=Start.Up();
    while (!Waypoints.IsEmpty())
    {
        const auto& W=Waypoints.Last();
        const FVector D=W.Point-Center(Start);
        if (D.Size()<.01 && (Up|W.Normal)>.999) { Waypoints.Pop(); continue; }
        const double Limit=Scalar(Owner.Get(),"TravelLimit");
        if (Limit>20. && !Assist && Up.Z>.99999 && W.Normal.Z>.99999 && FMath::Abs(D.Z)<.01)
        {
            const FVector Dir=D.GetSafeNormal2D();
            if (W.HalfSpan>0.)
            {
                // Дробить пролёт при раскрытии стойки, пока наружная
                // диагональ ещё смещена. После выхода на нужную ширину
                // можно занять весь проверяемый отрезок до поворота.
                const bool OpeningBank=OnFeet() && !W.OpenExit && W.TargetSpan>90.;
                double Bound=Limit;
                if (OpeningBank)
                {
                    Bound=FMath::Min(46.,Limit);
                    for (int K=0;K<4;++K)
                        if ((StanceOffset(K,W.TargetSpan)-(Start.Feet[K].Point-Center(Start))).Size2D()>1.)
                            Bound=FMath::Min(30.,Bound);
                }
                const double Length=OpeningBank ? D.Size2D()/FMath::CeilToInt(D.Size2D()/Bound) :
                    FMath::Min(D.Size2D(),Limit);
                // Begin pulling all four feet in on the approach, before
                // reaching the first turn. Recover over several landings
                // once the remaining corridor admits the wider tripods.
                if (W.TargetSpan>W.HalfSpan && DetourStep(Dir*Length,W.TargetSpan,Speed)) return true;
                if (DetourStep(Dir*Length,W.HalfSpan,Speed)) return true;
                return Length>Step && DetourStep(Dir*Step,W.HalfSpan,Speed);
            }
            RouteRemaining=D.Size2D();
            for (int I=Waypoints.Num()-1;I>0;--I)
            {
                const FVector Segment=Waypoints[I-1].Point-Waypoints[I].Point;
                if ((Segment.GetSafeNormal()|Dir)<.99) { RouteRemaining+=10.; break; }
                RouteRemaining+=Segment.Size();
            }
            if (Cruise(Dir,D.Size2D(),Limit,Speed)) return true;
            return Approach(Dir*FMath::Min(Step,D.Size2D()),Scalar(Owner.Get(),"MaxLift"),Speed);
        }
        // The face graph uses a stationary change of normal. Include the
        // first tangent stride in a steep handoff so the floor participates
        // in the push. Retain the next waypoint until actually reached.
        if (D.Size()<.01 && Waypoints.Num()>1 && (Up|W.Normal)<.999)
        {
            const auto& Next=Waypoints.Last(1);
            if ((Next.Normal|W.Normal)>.999 && NeedsExchange(Up,W.Normal))
            {
                if (LinkFaces(Limit,Speed)) return true;
                if (Surface(Start.Body.GetLocation()+Next.Point-Center(Start),W.Normal,Step))
                {
                    Waypoints.Pop();
                    return true;
                }
            }
        }
        return Surface(Start.Body.GetLocation()+D,W.Normal,Step);
    }
    return false;
}

bool FPlan::Ground(FVector Move,double Lift)
{
    const auto& Start=Route[0];
    auto* World=Drivers[0]->GetWorld();
    FCollisionQueryParams Q(SCENE_QUERY_STAT(BeholderLookahead),true);
    const auto IgnoreList=Ignore();
    Q.AddIgnoredActors(IgnoreList);
    const FVector Up=FVector::UpVector;
    const FVector Direction=Move.GetSafeNormal2D();
    const FVector Side=Up^Direction;
    const FVector Goal=Center(Start)+Move;
    double Height=0;
    for (int K=0; K<4; ++K)
    {
        const auto& A=Start.Feet[K];
        const FVector Radial=(Roots[2*K]*Start.Body).GetLocation()-Center(Start);
        const FVector Rest=Goal+Radial.GetSafeNormal2D()*(FMath::Sqrt(2.)*105.);
        const double Sign=((Rest-Goal)|Side)>0 ? 1. : -1.;
        double Best=BIG_NUMBER;
        // Look through four successive placements of this foot. Prefer the
        // least lateral change that still leaves a reachable next foothold.
        // Reserve a lane for the outer toe as well as the eye. A support
        // centre alone can fit beside a wall while one toe hits its edge.
        for (int J=0; J<=10; ++J)
        {
            const FVector Wanted=Rest-Side*(Sign*J*8.);
            const FVector XY=A.Point+Move+((Wanted-A.Point-Move)*FVector(1,1,0)).GetClampedToMaxSize(22.);
            FAnchor Hit;
            if (!Probe(XY+Up*Lift,XY-Up*Lift,Hit) || Hit.Normal.Z<.99 ||
                FMath::Abs(Hit.Point.Z-A.Point.Z)>Lift-2.) continue;
            if (!Plant(A,Hit)) continue;
            if (!Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],IgnoreList)) continue;
            const auto Spread=FCollisionShape::MakeSphere(GaitClaws::Tip(0,0.,LidScale).Z+.5);
            const FVector Raised=Up*(Spread.GetSphereRadius()+2.);
            if (World->SweepTestByChannel(A.Point+Raised,Hit.Point+Raised,FQuat::Identity,ECC_Visibility,Spread,Q)) continue;
            const auto Size=FCollisionShape::MakeSphere(Eyes[2*K]+.1);
            const FVector Raise=Up*FMath::Min(6.,Lift);
            if (World->SweepTestByChannel(A.Head()+Raise,Hit.Head()+Raise,FQuat::Identity,ECC_Visibility,Size,Q) ||
                World->SweepTestByChannel(A.Point+Raise,Hit.Point+Raise,FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(1.),Q)) continue;
            double Score=J+.08*(Hit.Point-A.Point-Move).Size()+.04*(Hit.Head()-Goal).Size();
            FVector Previous=Hit.Point;
            for (int H=1; H<=3; ++H)
            {
                // Continue the inward reach on future strides; a narrowing wider
                // than one lateral step otherwise penalizes every option equally.
                const FVector Future=Previous+Move+((Wanted+Move*H-Previous-Move)*FVector(1,1,0)).GetClampedToMaxSize(22.);
                FAnchor Next;
                if (!Probe(Future+Up*Lift,Future-Up*Lift,Next) || Next.Normal.Z<.99 ||
                    World->SweepTestByChannel(Previous+Raised,Future+Raised,FQuat::Identity,ECC_Visibility,Spread,Q) ||
                    World->SweepTestByChannel(Previous-Hit.Offset,Future-Hit.Offset,FQuat::Identity,ECC_Visibility,Size,Q))
                    Score+=64./H;
                Previous=Future;
            }
            if (Score<Best) { Best=Score; Goals[K]=Hit; }
        }
        if (Best>=BIG_NUMBER)
        {
            UE_LOG(LogTemp,Warning,TEXT("Surface slot %d cannot advance from %s"),K*2,*A.Point.ToString());
            return false;
        }
        Height+=Goals[K].Point.Z*.25;
    }
    End=Start.Body;
    End.AddToTranslation(Move+Up*FMath::Clamp(Height+105.-Goal.Z,-4.,4.));
    return true;
}

bool FPlan::Approach(FVector Move,double Lift,int Speed)
{
    for (double& Height:StepClearance) Height=0.;
    if (!Ground(Move,Lift)) return false;
    if (Scalar(Owner.Get(),"TravelLimit")<=20. || Move.Size()<=1.) return true;
    // Translate the shell along the route even as each foot independently
    // changes its lateral reach. Keep the slower static plan as a fallback.
    Pace=Speed ? Speed : 3;
    RequestedPace=Speed;
    Narrow=true;
    Remaining=(Intent.GetLocation()-Center(Route[0])).Size2D()-Scalar(Owner.Get(),"AttackRange");
    const FTransform Destination=End;
    if (Steer(Move,CruiseSpeed(Pace))) return true;
    if (Cycle(Move,CruiseSpeed(Pace),false))
    {
        Flow=true;
        return true;
    }
    End=Destination;
    Route.SetNum(1,EAllowShrinking::No);
    return true;
}

// A broken surface has no common sequence of left/right stations. Search
// around each socket's lane, then coordinate the four independent paths.
bool FPlan::Footholds(FVector Direction,double Range,int Mode,double Edge)
{
    using namespace GaitFootholds;
    const auto Start=Route[0];
    const FVector Origin=Center(Start),Up=FVector::UpVector,Side=Up^Direction;
    const double Floor=Start.Feet[0].Point.Z;
    const FVector Base(Origin.X,Origin.Y,Floor);
    auto Sample=[&](double X,double Y,FAnchor& A)
    {
        const FVector P=Base+Direction*X+Side*Y;
        return Probe(P+Up*76.,P-Up*36.,A) && A.Normal.Z>=.9 && A.Point.Z<=Floor+60.;
    };
    // Find an actual return to level ground, including the run-out for
    // the leading pair. An unseen exit is not an invitation to jump.
    TArray<FVector> Profile;
    double Exit=Edge;
    for (double X=Edge;X<=Edge+960. && X<Range+105.;X+=8.)
    {
        bool Level=true;
        double Peak=0.;
        for (double Y:{-105.,0.,105.,-75.,75.,-135.,135.})
        {
            FAnchor A;
            if (!Sample(X,Y,A)) { Level=false; continue; }
            Level&=FMath::Abs(A.Point.Z-Floor)<.1 && A.Normal.Z>.99999;
            Peak=FMath::Max(Peak,A.Point.Z-Floor);
        }
        Profile.Add(FVector(X,Peak,0.));
        if (!Level) Exit=X+4.;
        if (X>=Exit+112.) break;
    }
    if (Profile.IsEmpty() || Profile.Last().X<Exit+112. || Range<Exit+141.) return false;
    const auto IgnoreList=Ignore();
    TArray<FSite> Candidates[4];
    TArray<FAnchor> Contacts;
    int Slot[4]={-1,-1,-1,-1},Last=-1;
    for (int K=0;K<4;++K)
    {
        const auto& Foot=Start.Feet[K];
        const FVector Delta=Foot.Point-Base;
        const double Begin=Delta|Direction,Y=Delta|Side;
        const int Index=(Begin>0. ? 2 : 0)+(Y>0.);
        if (Slot[Index]>=0) return false;
        Slot[Index]=K;
        if (K==Start.LastLanding) Last=Index;
        auto& Sites=Candidates[Index];
        Sites.Add({FVector(Begin,Y,Delta.Z),0.,-1});
        const double EndX=Exit+(Index>=2 ? 246. : 36.);
        const double Lane=Y>0. ? 105. : -105.;
        for (double X=Begin+32.;X<EndX-31.;X+=6.)
        {
            // Keep the nearest sound patch on each side of the nominal
            // track. Prefer complete tripods with support beyond the toes.
            bool Left=false,Right=false;
            for (int J=0;J<=18;++J)
            {
                const double Offset=((J+1)/2)*(J%2 ? -6. : 6.);
                if (Offset<0. ? Left : Right) continue;
                FAnchor Hit;
                if (!Sample(X,Lane+Offset,Hit) || !Plant(Foot,Hit) ||
                    !Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],IgnoreList)) continue;
                double Penalty=FMath::Square(Offset/47.)+2.*(1.-Hit.Normal.Z);
                for (const auto& Tip:Hit.Claws)
                {
                    const FVector P=Tip.Point+(Tip.Point-Hit.Point).GetSafeNormal()*4.;
                    FPatch Margin;
                    if (!Probe(P+Tip.Normal,P-Tip.Normal,Margin) || Margin.Component!=Tip.Component) Penalty+=.18;
                }
                const FVector D=Hit.Point-Base;
                Sites.Add({FVector(D|Direction,D|Side,D.Z),Penalty,Contacts.Add(Hit)});
                Left|=Offset<=0.;
                Right|=Offset>=0.;
                if (Left && Right) break;
            }
        }
        FAnchor Hit;
        if (!Sample(EndX,Lane,Hit) || !Plant(Foot,Hit) || FMath::Abs(Hit.Point.Z-Floor)>.1 ||
            Hit.Normal.Z<.99999 || !Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],IgnoreList)) return false;
        Sites.Add({FVector(EndX,Lane,0.),0.,Contacts.Add(Hit)});
    }
    RequestedPace=Mode;
    for (double Stride:{91.,74.,108.})
    {
        TArray<FSite> Paths[4];
        bool Found=true;
        for (int I=0;I<4;++I)
        {
            Paths[I]=Candidates[I];
            if (!Select(Paths[I],Stride)) { Found=false; break; }
        }
        TArray<int> Order;
        if (!Found || !Sequence(Paths,Last,Order)) continue;
        int CursorByFoot[4]={};
        TArray<double> Heights;
        Landings.Reset();
        for (int& Index:Order)
        {
            const int K=Slot[Index];
            const auto& Path=Paths[Index];
            const auto& A=Path[CursorByFoot[Index]].P;
            const auto& B=Path[++CursorByFoot[Index]];
            double Peak=Floor+FMath::Max(A.Z,B.P.Z);
            const int Count=FMath::CeilToInt((B.P-A).Size2D()/5.);
            for (int J=0;J<=Count;++J)
            {
                const FVector P=FMath::Lerp(A,B.P,double(J)/Count);
                for (double Y:{-18.,-9.,0.,9.,18.})
                {
                    FAnchor Hit;
                    if (Sample(P.X,P.Y+Y,Hit)) Peak=FMath::Max(Peak,Hit.Point.Z);
                }
            }
            Heights.Add(Peak);
            Landings.Add(Contacts[B.Anchor]);
            Index=K;
        }
        Vault=Independent=true;
        Route.SetNum(1,EAllowShrinking::No);
        if (Synchronize(Order,Heights,Profile,Direction,Exit+141.,0.,false))
        {
            Flow=Narrow=true;
            Pace=1;
            UE_LOG(LogTemp,Display,TEXT("Beholder footholds: %d candidates %d landings %d poses at %s"),
                Contacts.Num(),Order.Num(),Route.Num(),*Origin.ToString());
            return true;
        }
    }
    return false;
}

// Discover connected bands of usable ground in the direction of travel.
// The centre trace estimates clearance; it never supplies a foot contact.
bool FPlan::Terrain(FVector Direction,double Range,double Limit,int Mode)
{
    using namespace GaitTerrain;
    if (Route.Num()!=1 || LowPass() || Range<300. || !Direction.IsUnit() ||
        FMath::Abs(Direction.Z)>.001 || Route[0].Body.GetRotation().GetAxisZ().Z<.99999) return false;
    const auto Start=Route[0];
    const FVector Origin=Center(Start),Up=FVector::UpVector,Side=Up^Direction;
    const double Floor=Start.Feet[0].Point.Z;
    if (FMath::Abs(Origin.Z-Floor-105.)>.1) return false;
    const FVector Base(Origin.X,Origin.Y,Floor);
    const FVector Ray=Base+Up*12.;
    auto* World=Host->GetWorld();
    double Entry=BIG_NUMBER;
    for (double Y:{0.,-105.,105.})
    {
        const FVector From=Ray+Side*Y;
        FHitResult Hit;
        if (!World->LineTraceSingleByChannel(Hit,From,From+Direction*FMath::Min(650.,Range),
            ECC_Visibility,ContactQuery) || Hit.bStartPenetrating) continue;
        const double Facing=-(Hit.ImpactNormal|Direction);
        if (Facing>=.08) Entry=FMath::Min(Entry,Hit.Distance-12.*FMath::Max(0.,Hit.ImpactNormal.Z)/Facing);
    }
    int Feet[2][2]={{-1,-1},{-1,-1}};
    for (int K=0;K<4;++K)
    {
        const auto& A=Start.Feet[K];
        const double X=(A.Point-Origin)|Direction,Y=(A.Point-Origin)|Side;
        if (!A.Tripod || A.Normal.Z<.99999 || FMath::Abs(A.Point.Z-Floor)>.1 ||
            FMath::Abs(FMath::Abs(X)-105.)>8. || FMath::Abs(FMath::Abs(Y)-105.)>8.) return false;
        int& Slot=Feet[X>0.][Y>0.];
        if (Slot!=-1) return false;
        Slot=K;
    }
    // Horizontal obstacle rays cannot see missing floor. Stop the ordinary
    // approach while all four feet are still on the entrance bank.
    for (double X=125.;X<=205. && X<Entry;X+=8.)
    {
        bool Broken=false;
        for (double Y:{-105.,105.})
        {
            const FVector P=Base+Direction*X+Side*Y;
            FHitResult A;
            if (!World->LineTraceSingleByChannel(A,P+Up*8.,P-Up*5.,ECC_Visibility,ContactQuery) ||
                (!A.bStartPenetrating && A.Location.Z<Floor-1.)) Broken=true;
        }
        if (Broken)
        {
            if (X>158.) return Cruise(Direction,X-143.,Limit,Mode);
            if (Footholds(Direction,Range,Mode,X)) return true;
            if (Vault || Route.Num()!=1) return false;
            return Traverse(Direction,Range,Mode);
        }
    }
    if (Entry<125. || Entry>650.) return false;
    double Ceiling=146.;
    auto Sample=[&](double X,double Y,FAnchor& A)
    {
        const FVector P=Base+Direction*X+Side*Y;
        return Probe(P+Up*Ceiling,P-Up*5.,A) && A.Normal.Z>=.85 && A.Point.Z-Floor<=Ceiling-6.;
    };
    double Lateral=0.,AlignAt=0.;
    auto PathY=[&](double X)
    {
        return AlignAt>0. ? Lateral*Smooth((X-105.)/(AlignAt-105.)) : 0.;
    };
    // A seam can put the low horizontal hit and the vertical hit on
    // different components. Use the highest traced lane for clearance.
    auto Envelope=[&](double X,FAnchor& Result)
    {
        bool Found=false;
        for (double Y:{0.,-105.,105.})
        {
            FAnchor A;
            if (!Sample(X,PathY(X)+Y,A)) continue;
            if (!Found || A.Point.Z>Result.Point.Z) Result=A;
            Found=true;
        }
        return Found;
    };
    FAnchor First;
    if (!Envelope(Entry+2.,First) || First.Point.Z<Floor+.1) return false;
    if (Entry>StepSetback+StepSlack)
    {
        const double Runway=Entry-StepSetback;
        if (World->SweepTestByChannel(Origin,Origin+Direction*Runway,FQuat::Identity,
            ECC_Visibility,FCollisionShape::MakeSphere(Radius+3.),ContactQuery)) return false;
        // A distant obstacle must not bypass the overhead-clearance planner.
        // Long climbs need more sweep time than a short ledge. Approach
        // at walking pace so those checks run while the body is moving.
        const bool Climb=(First.Normal|Direction)<-.08 && Runway<205.;
        const bool Ready=Cruise(Direction,Runway,Limit,Climb ? 1 : Mode);
        RequestedPace=Mode;
        return Ready;
    }

    // Look for a pair of opposing crossfalls beyond the ascent. Shift
    // the approach gradually to straddle the seam with level left/right
    // loads. A single bank or an empty run-out is not a continuation.
    if ((First.Normal|Direction)<-.08)
    {
        // Distinguish an extended ascent from a short ramp followed by
        // crossfalls. Look along the face, not down from the start height.
        const double Slope=-(First.Normal|Direction)/First.Normal.Z;
        FAnchor Far;
        const FVector AheadPoint=First.Point+Direction*400.+Up*(400.*Slope);
        if (FMath::Abs(First.Normal|Side)<.015 && Probe(AheadPoint+Up*8.,AheadPoint-Up*8.,Far) &&
            (Far.Normal|First.Normal)>.9999 && FMath::Abs(Far.Point.Z-AheadPoint.Z)<2.)
            return Traverse(Direction,Range,Mode,Entry,FMath::Atan(Slope));
        Ceiling=234.;
        for (double X=Entry+32.;X<Entry+800. && X<Range;X+=24.)
        {
            FAnchor Mid;
            if (!Sample(X,0.,Mid) || FMath::Abs(Mid.Normal|Side)<.08) continue;
            double Best=BIG_NUMBER;
            for (double Y=-100.;Y<=100.;Y+=5.)
            {
                FAnchor A,B;
                if (!Sample(X,Y-105.,A) || !Sample(X,Y+105.,B) ||
                    (A.Normal|Side)*(B.Normal|Side)>-.01) continue;
                const double Error=FMath::Abs(A.Point.Z-B.Point.Z);
                if (Error>12. || Error+.01*FMath::Abs(Y)>=Best) continue;
                Best=Error+.01*FMath::Abs(Y);
                Lateral=Y;
                AlignAt=X;
            }
            if (AlignAt>0.) break;
        }
        if (AlignAt==0.) Ceiling=146.;
    }
    const bool Joined=AlignAt>0.;
    const double MaxRun=Joined ? 4000. : 720.;
    // X, height and local pitch, in the travel frame. Split at normal
    // changes and discontinuities, not at object or material boundaries.
    TArray<FVector> Profile;
    struct FBand { double Begin,End; };
    TArray<FBand> Bands;
    double Exit=Entry;
    for (double X=Entry+2.;X<Entry+MaxRun+120.;X+=4.)
    {
        FAnchor A;
        if (!Envelope(X,A))
        {
            // A bevel or the exposed end face of an inclined plate can
            // block a downward ray without being a foothold. Only bridge
            // a short, descending continuation of the last solid.
            FHitResult Edge;
            const FVector P=Base+Direction*X+Side*PathY(X);
            if (Profile.IsEmpty() || X-Exit>16. ||
                !World->LineTraceSingleByChannel(Edge,P+Up*Ceiling,P-Up*5.,ECC_Visibility,ContactQuery) ||
                Edge.bStartPenetrating || (Edge.ImpactNormal|Direction)<=0. ||
                Edge.Location.Z>Floor+Profile.Last().Y+1.) return false;
            continue;
        }
        const double H=A.Point.Z-Floor;
        if (FMath::Abs(H)<.1 && A.Normal.Z>.99999)
        {
            if (X-Exit>=96.) break;
            continue;
        }
        const double Pitch=FMath::Atan2(-(A.Normal|Direction),A.Normal.Z);
        if (Profile.IsEmpty() || X-Profile.Last().X>5. || FMath::Abs(Pitch-Profile.Last().Z)>.08 ||
            FMath::Abs(H-Profile.Last().Y-4.*FMath::Tan(Pitch))>3.)
            Bands.Add({X-2.,X+2.});
        Exit=Bands.Last().End=X+2.;
        Profile.Add(FVector(X,H,Pitch));
    }
    if (Profile.IsEmpty() || Exit-Entry>MaxRun || Range<Exit+141.) return false;
    // A long downward reach needs an unobstructed run-out. Do not commit
    // to a high drop into a second obstacle or an unobserved landing.
    for (int I=1;I<Profile.Num();++I)
        if (Profile[I].X-Profile[I-1].X>5. && Profile[I-1].Y>80. &&
            (!Joined || Profile[I].X-Profile[I-1].X>48. ||
             FMath::Abs(Profile[I].Y-Profile[I-1].Y)>60.))
        {
            UE_LOG(LogTemp,Warning,TEXT("Terrain gap at %s -> %s"),*Profile[I-1].ToString(),*Profile[I].ToString());
            return false;
        }

    TArray<FStation> Sites={{-105.,0.,-1,true,false}};
    struct FOptions { FAnchor Feet[4]; };
    TArray<FOptions> Options;
    Options.SetNum(1);
    auto Add=[&](double X,int Patch,bool Rear,bool Front)
    {
        FOptions Choice;
        double Z=0.;
        for (int Lane=0;Lane<2;++Lane)
        {
            FAnchor A;
            if (!Sample(X,PathY(X)+(Lane ? 105. : -105.),A)) return;
            Z+=.5*(A.Point.Z-Floor);
            for (int Row=0;Row<2;++Row)
            {
                bool& Allowed=Row ? Front : Rear;
                if (!Allowed) continue;
                const int K=Feet[Row][Lane];
                auto& Hit=Choice.Feet[K];
                Hit=A;
                Allowed=Plant(Start.Feet[K],Hit) &&
                    Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],Ignore());
            }
        }
        if (!Rear && !Front) return;
        Sites.Add({X,Z,Patch,Rear,Front,PathY(X)});
        Options.Add(MoveTemp(Choice));
    };
    // The initial front site is already occupied. Intermediate approach
    // stations are for the trailing sockets only.
    Add(Entry-144.,-1,true,false);
    Add(Entry-68.,-1,true,false);
    const int FrontStart=Sites.Add({105.,0.,-1,false,false});
    Options.AddDefaulted();
    for (int I=0;I<Bands.Num();++I)
    {
        const auto& Band=Bands[I];
        const double Width=Band.End-Band.Begin;
        if (Width<52.) continue;
        const double Inset=FMath::Min(Joined ? 39. : 32.,Width*.22);
        const double Length=Width-2.*Inset;
        const int Subdivisions=Length<48. ? 0 : FMath::CeilToInt(Length/(Joined && Width>500. ? 110. : 86.));
        // A wide penultimate interval leaves the rear feet too far back
        // to lower a front tripod to the road. Redistribute the last two
        // intervals without leaving a long bypass edge in the graph.
        const bool Lip=Joined && Exit-Band.End<24. && Subdivisions>=3 && Length/Subdivisions>90.;
        const double Run=Lip ? Length-72. : Length;
        const int Count=Lip ? FMath::CeilToInt(Run/110.) : Subdivisions;
        for (int J=0;J<=Count;++J)
            Add(Band.Begin+Inset+Run*(Count ? double(J)/Count : .5),
                Subdivisions ? I : -1,true,true);
        if (Lip) Add(Band.End-Inset,I,true,true);
    }
    // Leave room between the leading and trailing sockets at the exit.
    const int RearEnd=Sites.Num();
    Add(Exit+36.,-1,true,Joined);
    if (Sites.Num()==RearEnd)
    {
        UE_LOG(LogTemp,Warning,TEXT("Terrain missing rear exit %.1f"),Exit);
        return false;
    }
    Add(Exit+(Joined ? 96. : 76.),-1,false,true);
    Add(Exit+156.,-1,false,true);
    const int Before=Sites.Num();
    Add(Exit+246.,-1,false,true);
    if (Sites.Num()==Before) return false;
    TArray<FMove> Moves;
    RequestedPace=Mode;
    const bool AlongBand=Joined && OnFeet() && Mode!=1 && !ShortCrossing;
    for (double Span:{0.,Joined ? 125. : 150.,Joined ? 150. : 125.,180.})
    {
        if (!Span && !AlongBand) continue;
        if (!Search(Sites,FrontStart,RearEnd,Span ? Span : 145.,Joined ? 114. : 155.,Moves,
            !Span || (!Joined && OnFeet() && Bands.Num()==1),Span ? 0. : 170.))
        {
            if (Joined) UE_LOG(LogTemp,Warning,TEXT("Terrain search refused: %d sites, %d bands, offset %.1f"),Sites.Num(),Bands.Num(),Lateral);
            continue;
        }
        TArray<int> Order;
        TArray<double> Heights;
        Landings.Reset();
        int Lane=0,Previous=Start.LastLanding;
        for (const auto& Move:Moves)
        {
            if (Feet[Move.Row][Lane]==Previous) Lane^=1;
            for (int Pass=0;Pass<2;++Pass)
            {
                const int K=Feet[Move.Row][Lane^Pass];
                const auto& Goal=Options[Move.Station].Feet[K];
                double Peak=Floor;
                const auto& Source=Goals[K];
                const double X=((Order.Contains(K) ? Source : Start.Feet[K]).Point-Origin)|Direction;
                const double To=Sites[Move.Station].X;
                for (const auto& P:Profile)
                {
                    if (P.X<X-18. || P.X>To+18.) continue;
                    if (Joined)
                    {
                        // A ridge between the feet is not in either swing
                        // path. Sample the swept lane, including toe spread.
                        const FVector From=(Order.Contains(K) ? Source : Start.Feet[K]).Point;
                        const double Y=(FMath::Lerp(From,Goal.Point,FMath::Clamp((P.X-X)/(To-X),0.,1.))-Origin)|Side;
                        for (double Offset:{-18.,0.,18.})
                        {
                            FAnchor A;
                            if (Sample(P.X,Y+Offset,A)) Peak=FMath::Max(Peak,A.Point.Z);
                        }
                    }
                    else Peak=FMath::Max(Peak,Floor+P.Y);
                }
                Heights.Add(Peak);
                Landings.Add(Goal);
                Goals[K]=Goal;
                Order.Add(K);
                Previous=K;
            }
            Lane^=1;
        }
        Vault=true;
        Route.SetNum(1,EAllowShrinking::No);
        if (Synchronize(Order,Heights,Profile,Direction,Exit+141.,Lateral,Joined))
        {
            if (!Span && Baking.IsValid())
                ShortCrossing=[Direction,Range,Limit,Mode](FPlan& P)
                {
                    return P.Terrain(Direction,Range,Limit,Mode);
                };
            Flow=Narrow=true;
            Pace=1;
            UE_LOG(LogTemp,Display,TEXT("Beholder terrain: %d bands %d sites %d landings %d poses at %s"),
                Bands.Num(),Sites.Num(),Order.Num(),Route.Num(),*Origin.ToString());
            return true;
        }
        UE_LOG(LogTemp,Warning,TEXT("Terrain solve refused at %d, %d sites, %d steps"),Route.Num(),Sites.Num(),Order.Num());
    }
    return false;
}

// Trace a bounded window in the frame of the last verified stance. A
// window ends on a single grade, with the next two lanes already probed.
// The length and total rise of the sequence are not tied to a trace cap.
bool FPlan::Traverse(FVector Direction,double Range,int Mode,double Entry,double Pitch)
{
    using namespace GaitTerrain;
    Vault=true;
    if (Route.Num()!=1 || Range<280. || !Direction.IsUnit() || FMath::Abs(Direction.Z)>.001) return false;
    const auto Start=Route[0];
    const FVector Origin=Center(Start),Up=FVector::UpVector,Side=Up^Direction;
    const double Floor=Origin.Z-105.;
    int Feet[2][2]={{-1,-1},{-1,-1}};
    double Half=0.;
    for (int K=0;K<4;++K)
    {
        const FVector P=Start.Feet[K].Point-Origin;
        const double X=P|Direction,Y=P|Side;
        if (!Start.Feet[K].Tripod || FMath::Abs(FMath::Abs(X)-105.)>2. ||
            FMath::Abs(Y)<12. || Feet[X>0.][Y>0.]!=-1) return false;
        Feet[X>0.][Y>0.]=K;
        Half+=.25*FMath::Abs(Y);
    }
    using FStrip=FGradeSurvey::FStrip;
    using FOptions=FGradeSurvey::FOptions;
    const double Until=FPlatformTime::Seconds()+.008;
    if (Survey && !Survey->Grade)
    {
        Survey->Grade.Emplace();
        Remaining=Range;
        RequestedPace=Mode;
        for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
    }
    FGradeSurvey ImmediateGrade;
    auto& Draft=Survey ? Survey->Grade.GetValue() : ImmediateGrade;
    auto& Strips=Draft.Strips;
    if (Strips.IsEmpty())
    {
        const FVector Normal=Start.Feet[0].Normal;
        Strips.Add({-105.,0.,Half,-(Normal|Direction)/Normal.Z,0.,
            Half<56. || FMath::Abs(Normal|Side)>.02});
        if (Entry>0.) Strips.Add({Entry,0.,Half,FMath::Tan(Pitch),-Entry*FMath::Tan(Pitch)});
        Draft.Scan=FMath::Max(111.,Entry+6.);
    }
    auto Point=[&](double X,double Y,double Z){ return Origin+Direction*X+Side*Y+Up*(Z-105.); };
    auto Trace=[&](const FStrip& Strip,double X,double Y,FAnchor& A)
    {
        const FVector P=Point(X,Y,Strip.Height(X));
        return Probe(P+Up*8.,P-Up*8.,A) && A.Normal.Z>=.85 &&
            FMath::Abs(A.Point.Z-P.Z)<4. && (Strip.Contour || FMath::Abs(A.Normal|Side)<.02) &&
            FMath::Abs((A.Normal|Direction)/A.Normal.Z+Strip.Slope)<.02;
    };
    // Find the next walkable cross-section. A deck can be offset from
    // both incoming tracks; the space between two rails can be empty.
    auto FindDeck=[&](double Edge,FStrip& Next,TArray<FAnchor>& Surface)
    {
        const auto& Last=Strips.Last();
        const double X=Edge+70.;
        struct FRun { double Lo,Hi,H,Slope; };
        TArray<FRun> Runs;
        for (double Y=Last.Y-440.;Y<=Last.Y+440.;Y+=2.)
        {
            const FVector P=Point(X,Y,Last.Height(Edge));
            FAnchor A;
            if (!Probe(P+Up*44.,P-Up*58.,A) || A.Normal.Z<.85) continue;
            if (A.Normal.Z>=.92) Surface.Add(A);
            if (FMath::Abs(A.Normal|Side)>.015) continue;
            const double H=A.Point.Z-Floor,Slope=-(A.Normal|Direction)/A.Normal.Z;
            if (!Runs.IsEmpty() && Y-Runs.Last().Hi<2.1 && FMath::Abs(H-Runs.Last().H)<1. &&
                FMath::Abs(Slope-Runs.Last().Slope)<.01) Runs.Last().Hi=Y;
            else Runs.Add({Y,Y,H,Slope});
        }
        double Best=BIG_NUMBER;
        auto Offer=[&](double Y,double Width,const FRun& R)
        {
            const double Cost=FMath::Abs(Y-Last.Y)+.7*(105.-Width)+FMath::Abs(R.H-Last.Height(Edge));
            if (Cost>=Best || FMath::Abs(Y-Last.Y)>260.) return;
            Best=Cost;
            Next={Edge,Y,Width,R.Slope,R.H-R.Slope*X};
        };
        for (int I=0;I<Runs.Num();++I)
        {
            const auto& A=Runs[I];
            const double W=A.Hi-A.Lo;
            if (W>=186.)
            {
                const double Width=FMath::Min(105.,W*.5-36.);
                Offer(FMath::Clamp(Last.Y,A.Lo+Width+36.,A.Hi-Width-36.),Width,A);
            }
            if (W<22.) continue;
            for (int J=I+1;J<Runs.Num();++J)
            {
                const auto& B=Runs[J];
                if (B.Hi-B.Lo<22. || FMath::Abs(A.H-B.H)>4. || FMath::Abs(A.Slope-B.Slope)>.01) continue;
                const double L=(A.Lo+A.Hi)*.5,R=(B.Lo+B.Hi)*.5;
                if (R-L>=124. && R-L<=216.) Offer((L+R)*.5,(R-L)*.5,A);
            }
        }
        return Best<BIG_NUMBER;
    };
    auto FindStrip=[&](double Edge,FStrip& Next)
    {
        const auto& Last=Strips.Last();
        if (!Draft.Cross)
        {
            auto& Cross=Draft.Cross.Emplace();
            if (FindDeck(Edge,Next,Cross.Surface))
            {
                Draft.Cross.Reset();
                return true;
            }
            Cross.Tested.Init(0,Cross.Surface.Num());
            Cross.Valid.Init(0,Cross.Surface.Num());
            Cross.Lift.Init(FVector2D::ZeroVector,Cross.Surface.Num());
        }
        auto& Cross=Draft.Cross.GetValue();
        const auto& Surface=Cross.Surface;
        auto& Tested=Cross.Tested;
        auto& Valid=Cross.Valid;
        auto& Lift=Cross.Lift;
        auto& Best=Cross.Cost;
        // No nominal deck or flat tracks. Search the sampled surface for
        // pairs with actual support for both the front and rear sockets.
        // Vertices can be on one crown, two banks or unrelated pieces.
        auto Supports=[&](int I,int Lane)
        {
            const uint8 Bit=1<<Lane;
            if (!(Tested[I]&Bit))
            {
                Tested[I]|=Bit;
                for (int Row=0;Row<2;++Row)
                {
                    const int K=Feet[Row][Lane];
                    auto A=Surface[I];
                    if (!FitGround(Start.Feet[K],A,K,true,true)) return false;
                    // Price the higher of the two mounts. A wide lane
                    // can force just one socket to fold on the flank.
                    const double Height=(A.Head()-Surface[I].Point)|Surface[I].Normal;
                    Lift[I][Lane]=FMath::Max(Lift[I][Lane],Height);
                }
                Valid[I]|=Bit;
            }
            return (Valid[I]&Bit)!=0;
        };
        for (int& I=Cross.Left;I<Surface.Num();++I,Cross.Right=I+1)
        for (int& J=Cross.Right;J<Surface.Num();++J)
        {
            if (Survey && FPlatformTime::Seconds()>=Until) return false;
            const auto& A=Surface[I];
            const auto& B=Surface[J];
            const double Width=.5*((B.Point-A.Point)|Side);
            if (Width<16.) continue;
            if (Width>105.) break;
            const double Y=((A.Point+B.Point)*.5-Origin)|Side;
            const double H=.5*(A.Point.Z+B.Point.Z)-Floor;
            const double Left=-(A.Normal|Direction)/A.Normal.Z,Right=-(B.Normal|Direction)/B.Normal.Z;
            if (FMath::Abs(A.Point.Z-B.Point.Z)>7. || FMath::Abs(Left-Right)>.02 ||
                FMath::Abs(Y-Last.Y)>160.) continue;
            double Cost=FMath::Abs(Y-Last.Y)+.7*(105.-Width)+
                72.*(2.-A.Normal.Z-B.Normal.Z)+FMath::Abs(H-Last.Height(Edge));
            if (Cost>=Best || !Supports(I,0) || !Supports(J,1)) continue;
            // The inventory uses coarse height bands. Prefer a nearby
            // pair of tracks that admits open tripods on both sides.
            const double OpenBand=FMath::Max(38.*LidScale,GaitClaws::LidRadius*LidScale+GaitClaws::Clearance)+.01;
            Cost+=2.*FMath::Max(0.,FMath::Max(Lift[I].X,Lift[J].Y)-OpenBand);
            if (Cost>=Best) continue;
            const double Slope=.5*(Left+Right);
            Best=Cost;
            Cross.Best={Edge,Y,Width,Slope,H-Slope*(Edge+70.),true};
        }
        const bool Found=Best<BIG_NUMBER;
        if (Found) Next=Cross.Best;
        Draft.Cross.Reset();
        return Found;
    };
    auto& Distance=Draft.Distance;
    for (double& X=Draft.Scan;!Distance && X<=2600.;X+=6.)
    {
        if (Survey && FPlatformTime::Seconds()>=Until) return true;
        const auto& Strip=Strips.Last();
        FAnchor A,B;
        if (Draft.Cross || !Trace(Strip,X,Strip.Y-Strip.Half,A) || !Trace(Strip,X,Strip.Y+Strip.Half,B))
        {
            const double Edge=X-3.;
            FStrip Next{};
            if (Strips.Num()>=5 || Edge-Strip.Begin<175. || !FindStrip(Edge,Next))
            {
                if (Draft.Cross) return true;
                UE_LOG(LogTemp,Display,TEXT("Contour stop edge %.2f after %.2f from %s"),Edge,Strip.Begin,*Origin.ToString());
                if (Edge<470.)
                {
                    if (Survey) Survey->Grade.Reset();
                    return Scattered(Direction,Range,Mode,Edge);
                }
                Distance=Edge-170.;
                ContinueGrade=true;
                break;
            }
            // Staggered ends can leave one old track exposed after the
            // other changes grade. Centre the crossing on the full seam.
            double First=Edge+70.;
            for (double T=Edge+70.;T>=Edge;T-=3.)
            {
                if (!Trace(Next,T,Next.Y-Next.Half,A) || !Trace(Next,T,Next.Y+Next.Half,B)) break;
                First=T;
            }
            if (First>Edge+6.) Next.Begin=.5*(Edge+First);
            Strips.Add(Next);
            X=Edge+69.;
            continue;
        }
        const bool Level=FMath::Abs(Strip.Slope)<.001;
        const bool Land=Level && !Strip.Contour && Strips.Num()>1 && X-Strip.Begin>=420.;
        if (X>=Range+130. || Land || (X>=1460. && X-Strip.Begin>660.))
        {
            // Leave a runway for an offset crest just outside the scan.
            // A full lateral transfer needs several steps before the seam.
            const double Reserve=Strip.Slope>.001 && X<Range+130. ? 710. : 130.;
            Distance=FMath::Min(Range,X-Reserve);
            ContinueGrade=Distance<Range-.1 && (Strip.Contour || !Level || Strip.Half<104.);
            break;
        }
    }
    if (Distance<260. || Distance>Range || Distance-Strips.Last().Begin<145.)
    {
        UE_LOG(LogTemp,Display,TEXT("Contour no exit %.2f at %.2f"),Distance,Strips.Last().Begin);
        return false;
    }
    GradeAxis=Direction;
    RequestedPace=Mode;
    auto IndexAt=[&](double X)
    {
        int I=Strips.Num()-1;
        while (I && Strips[I].Begin>X) --I;
        return I;
    };
    TArray<FVector> Profile;
    for (double X=-105.;X<Distance+131.;X+=5.)
    {
        const auto& Strip=Strips[IndexAt(X)];
        Profile.Add({X,Strip.Height(X),FMath::Atan(Strip.Slope)});
    }
    auto& Sites=Draft.Sites;
    auto& Options=Draft.Options;
    auto Add=[&](double X,bool Rear,bool Front)
    {
        const int I=IndexAt(X);
        const auto& Strip=Strips[I];
        double Y=Strip.Y,Width=Strip.Half;
        if (I+1<Strips.Num() && !Strip.Contour)
        {
            const auto& Next=Strips[I+1];
            const double Run=FMath::Min(690.,Next.Begin-FMath::Max(105.,Strip.Begin+35.)-35.);
            const double T=Run>0. ? Smooth(1.-(Next.Begin-X-35.)/Run) : 0.;
            Y=FMath::Lerp(Y,Next.Y,T);
            // Do not spread beyond the edge of an outgoing narrow rail.
            Width=FMath::Lerp(Width,FMath::Min(Width,Next.Half),T);
        }
        FOptions Option;
        double Z=0.;
        for (int Lane=0;Lane<2;++Lane)
        {
            const double Track=Y+(Lane ? Width : -Width);
            FAnchor A;
            if (!Trace(Strip,X,Track,A))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Contour trace refused %.2f %.2f"),X,Track);
                return false;
            }
            Z+=.5*(A.Point.Z-Floor);
            for (int Row=0;Row<2;++Row)
            {
                if (!(Row ? Front : Rear)) continue;
                const int K=Feet[Row][Lane];
                auto& Hit=Option.Feet[K];
                Hit=A;
                if (!FitGround(Start.Feet[K],Hit,K,Strip.Contour))
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Contour fit refused %.2f %.2f slot %d"),X,Track,2*K);
                    return false;
                }
            }
        }
        Sites.Add({X,Z,I,Rear,Front,Y});
        Options.Add(MoveTemp(Option));
        return true;
    };
    const double Seam=Strips.Num()>1 ? Strips[1].Begin : BIG_NUMBER;
    if (Sites.IsEmpty())
    {
        Sites.Add({-105.,Start.Feet[Feet[0][0]].Point.Z-Floor,-1,true,false});
        Options.SetNum(1);
        Add(-4.,true,false);
        Add(Seam<160. ? Seam-66. : 68.,true,false);
        Draft.FrontStart=Sites.Add({105.,Start.Feet[Feet[1][0]].Point.Z-Floor,0,false,false});
        Options.AddDefaulted();
    }
    const int FrontStart=Draft.FrontStart;
    int Site=0;
    for (int I=0;I<Strips.Num();++I)
    {
        const double From=I ? Strips[I].Begin+38. : FMath::Min(176.,Seam-38.);
        const double To=I+1<Strips.Num() ? Strips[I+1].Begin-38. : Distance-105.;
        if (To<From || From<=105.) continue;
        const int N=To==From ? 0 : FMath::Max(1,FMath::CeilToInt((To-From)/83.));
        for (int J=0;J<=N;++J)
        {
            const double X=N ? FMath::Lerp(From,To,double(J)/N) : From;
            if (N && X>=Distance-112.) continue;
            if (Site++<Draft.NextSite) continue;
            if (Survey && FPlatformTime::Seconds()>=Until) return true;
            Add(X,true,true);
            ++Draft.NextSite;
        }
    }
    const int RearEnd=Sites.Num();
    if (Survey && FPlatformTime::Seconds()>=Until) return true;
    if (!Add(Distance-105.,true,true) || !Add(Distance-32.,false,true) ||
        !Add(Distance+38.,false,true) || !Add(Distance+105.,false,true)) return false;
    TArray<FMove> Moves;
    const bool Contoured=Strips.ContainsByPredicate([](const FStrip& S){return S.Contour;});
    for (double Span:{0.,145.,125.,165.})
    {
        if (!Span && (Contoured || !OnFeet() || Mode==1 || ShortCrossing)) continue;
        if (!Search(Sites,FrontStart,RearEnd,Span ? Span : 145.,119.,Moves,!Span,Span ? 0. : 166.)) continue;
        TArray<int> Order;
        TArray<double> Heights;
        Landings.Reset();
        int Lane=0,Previous=Start.LastLanding;
        for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
        for (const auto& M:Moves)
        {
            if (Feet[M.Row][Lane]==Previous) Lane^=1;
            else if (Contoured && Feet[M.Row][Lane^1]!=Previous)
            {
                // When either order is legal, unload the less stable
                // tripod first and keep the better one through transfer.
                auto Priority=[&](int L)
                {
                    const int K=Feet[M.Row][L];
                    return GripRisk(Goals[K])-GripRisk(Options[M.Station].Feet[K]);
                };
                if (Priority(Lane^1)>Priority(Lane)+.12) Lane^=1;
            }
            for (int Pass=0;Pass<2;++Pass)
            {
                const int K=Feet[M.Row][Lane^Pass];
                const auto& B=Options[M.Station].Feet[K];
                const auto& A=Goals[K];
                double Peak=FMath::Max(A.Point.Z,B.Point.Z);
                for (const auto& P:Profile)
                    if (P.X>=((A.Point-Origin)|Direction)-19. && P.X<=Sites[M.Station].X+19.)
                        Peak=FMath::Max(Peak,Floor+P.Y);
                // A compact tripod extends farther below the eye. Keep
                // the entire curled orbit above the lip during translation.
                const double Reach=77.*LidScale;
                if (A.Contoured || B.Contoured)
                {
                    // A ridge or the high corner of an overlapping support
                    // can lie above both centres. Sweep the horizontal
                    // footprint of the entire orbit down over the corridor;
                    // the final trajectory still gets the exact claw sweeps.
                    const FVector From=A.Head(),To=B.Head();
                    const int Count=FMath::Max(1,FMath::CeilToInt((To-From).Size2D()/12.));
                    const auto Shape=FCollisionShape::MakeBox(FVector(Reach+6.,Reach+6.,1.));
                    const double Base=Peak;
                    for (int J=0;J<=Count;++J)
                    {
                        FVector P=FMath::Lerp(From,To,double(J)/Count);
                        P.Z=Base;
                        FHitResult Hit;
                        if (Host->GetWorld()->SweepSingleByChannel(Hit,P+Up*34.,P-Up*2.,FQuat::Identity,
                            ECC_Visibility,Shape,ContactQuery) && !Hit.bStartPenetrating)
                            Peak=FMath::Max(Peak,Hit.Location.Z);
                    }
                    Peak+=FMath::Max(0.,Reach-12.);
                }
                else if (A.Offset.Size()>.7*Reach || B.Offset.Size()>.7*Reach)
                    Peak+=FMath::Max(0.,Reach-14.);
                Heights.Add(Peak);
                Landings.Add(B);
                Goals[K]=B;
                Order.Add(K);
                Previous=K;
            }
            Lane^=1;
        }
        Route.SetNum(1,EAllowShrinking::No);
        Independent=Contoured;
        if (!Synchronize(Order,Heights,Profile,Direction,Distance,Strips.Last().Y,true)) continue;
        if (!Span && Baking.IsValid())
            ShortCrossing=[Direction,Range,Mode,Entry,Pitch](FPlan& P)
            {
                return P.Traverse(Direction,Range,Mode,Entry,Pitch);
            };
        End=Route.Last().Body;
        Flow=Narrow=true;
        Pace=1;
        UE_LOG(LogTemp,Display,TEXT("Beholder grade: %d strips %d transfers %d poses %s -> %s"),
            Strips.Num(),Order.Num(),Route.Num(),*Origin.ToString(),*Center(Route.Last()).ToString());
        Survey.Reset();
        return true;
    }
    UE_LOG(LogTemp,Warning,TEXT("Grade refused: %d strips %d sites %d transfers %d poses at %s"),
        Strips.Num(),Sites.Num(),Moves.Num(),Route.Num(),*Origin.ToString());
    return false;
}

// На отдельных опорах центр может быть внутри треугольника кистей, но
// вне допустимого коридора сил в гнёздах. Подбираем общий наклон на весь
// перенос, пока четыре лапы ещё позволяют повернуться перед отрывом.
bool FPlan::FitTripod(int Swing,const FAnchor& Arrival,double Apex,FVector Direction,double InitialPitch,
    GaitTerrain::FKnot& Lift,GaitTerrain::FKnot& Land) const
{
    const auto& Start=Route[0];
    const auto Side=FVector::UpVector^Direction;
    FSample Test=Start;
    Test.Swing=Swing;
    for (int K=0;K<4;++K) Test.Feet[K]=Goals[K];
    auto Fits=[&](double Pitch,double Roll,double Reserve,double Clearance)
    {
        const FQuat Rotation=FQuat(FVector::UpVector,Lift.Yaw)*FQuat(Side,InitialPitch-Pitch)*
            FQuat(Direction,Roll)*Start.Body.GetRotation();
        const auto Up=Rotation.GetAxisZ();
        double Raise=0.;
        // На спуске корпус остаётся наверху до начала снижения кисти.
        // Оцениваем сжатие на горизонтальном участке её траектории.
        if (Land.LowerAt>0. && Clearance>0.)
        {
            Orient(Test,Rotation,Lift.Center);
            const FVector Socket=(Roots[2*Swing]*Test.Body).GetLocation();
            FVector A=Goals[Swing].Head(),B=Arrival.Head();
            A.Z=B.Z=Apex;
            const double Span=FMath::PointDistToSegment(Socket,A,B);
            if (Span<Clearance && Socket.Z>A.Z)
                Raise=FMath::Sqrt(Clearance*Clearance-Span*Span+FMath::Square(Socket.Z-A.Z))-(Socket.Z-A.Z);
        }
        Raise=FMath::Min(Raise,22.);
        for (bool EndPoint:{false,true})
        {
            const FVector C=EndPoint ? Land.Center : Lift.Center+FVector::UpVector*Raise;
            Orient(Test,Rotation,C);
            for (int K=0;K<4;++K)
            {
                const int I=2*K;
                const auto Frame=Roots[I]*Test.Body;
                const auto& A=K==Swing && EndPoint ? Arrival : Goals[K];
                const auto& Seed=Start.Points[I];
                const auto Out=FVector::VectorPlaneProject(Frame.GetLocation()-C,Up).GetSafeNormal();
                const auto Bow=Frame.InverseTransformVectorNoScale(Up+Out*.95);
                const auto Tip=Frame.InverseTransformPosition(A.Head());
                const auto Terminal=Frame.InverseTransformVectorNoScale(A.Rotation.GetAxisZ())*(Seed[40]-Seed[39]).Size();
                const double Pulse=.25*FMath::Clamp((140.-(Frame.GetLocation()-A.Head()).Size())/55.,-1.,1.);
                if (!Arch(Seed,Seed.Last()-Tip,Terminal,Bow,Limits[I],1.,Pulse,Test.Points[I],true)) return false;
            }
            GaitDynamics::FForces Forces;
            // Свободная кисть создаёт момент относительно центра шара
            // даже при нулевой скорости. В конце она ещё не опора.
            GaitDynamics::FHands Hands;
            Hands.Coupled=true;
            if (!Coupled(Test,Test,{FVector::UpVector*(GaitDynamics::Weight*Reserve)},Hands,Forces,0,nullptr)) return false;
        }
        Lift.Pitch=Land.Pitch=Pitch;
        Lift.Roll=Land.Roll=Roll;
        Lift.Center.Z+=Raise;
        return true;
    };
    // Запас на ускорение — предпочтение при поиске. Окончательный расчёт
    // использует реальные скорости, все промежуточные позы и обе полуволны.
    for (double Reserve:{1.08,1.02,1.})
    for (double Clearance:{72.,52.,0.})
    {
        if (!Clearance && !Land.LowerAt) continue;
        if (Fits(Lift.Pitch,0.,Reserve,Clearance)) return true;
        for (int Ring=1;Ring<=10;++Ring)
        for (int J=0;J<16;++J)
        {
            const double Angle=J*(UE_DOUBLE_PI/8.);
            const double Pitch=Lift.Pitch+.08*Ring*FMath::Cos(Angle);
            const double Roll=.08*Ring*FMath::Sin(Angle);
            if (Fits(Pitch,Roll,Reserve,Clearance)) return true;
        }
    }
    return false;
}

static double MaterialLoad(const FPlan& P,const FAnchor& A);

bool FPlan::Scattered(FVector Direction,double Range,int Mode,double Edge,FVector ScanOffset)
{
    using namespace GaitScatter;
    using GaitTerrain::FKnot;
    FScatterSurvey ImmediateSearch;
    auto& Draft=Survey ? *Survey : ImmediateSearch;
    using FRun=FScatterSurvey::FRun;
    const double Until=FPlatformTime::Seconds()+.004;
    const FSample Start=Route[0];
    const FVector Origin=Center(Start),Up=FVector::UpVector,Side=Up^Direction;
    auto Local=[&](FVector P){ P-=Origin; return FVector(P|Direction,P|Side,P.Z); };
    auto World=[&](FVector P){ return Origin+Direction*P.X+Side*P.Y+Up*P.Z; };
    auto& Sites=Draft.Sites;
    auto& Anchors=Draft.Anchors;
    int Slots[4]={-1,-1,-1,-1},Last=-1;
    FVector Sockets[4];
    if (!Draft.Started)
    {
        Draft.Started=true;
        Draft.Edge=Edge;
        Draft.X=FMath::Fmod(ScanOffset|Direction,10.);
        Sites.SetNum(4);
        if (Survey)
        {
            Remaining=Range;
            RequestedPace=Mode;
            for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
        }
    }
    if ((Draft.Search.IsValid() && !Draft.Search.IsReady()) || (Draft.Fit.IsValid() && !Draft.Fit.IsReady()))
        return true;
    for (int K=0;K<4;++K)
    {
        const FVector R=Local((Roots[2*K]*Start.Body).GetLocation());
        const int I=(R.X>0. ? 2 : 0)+(R.Y>0.);
        if (Slots[I]!=-1) return false;
        Slots[I]=K;
        Sockets[I]=R;
        Sites[I].P=Local(Start.Feet[K].Point);
        Sites[I].Head[I]=Local(Start.Feet[K].Head());
        Sites[I].Risk[I]=GripRisk(Start.Feet[K]);
        if (K==Start.LastLanding) Last=I;
    }
    // Inventory visible, loadable patches. Bounds are only probe seeds;
    // neither a component name nor an analytic primitive grants support.
    auto& Runs=Draft.Runs;
    auto Cast=[&](double X,double Y,FAnchor& A)
    {
        return Probe(World({X,Y,0.}),World({X,Y,-540.}),A) && A.Normal.Z>.9;
    };
    const double Horizon=FMath::Min(2350.,Range+105.);
    // Preserve the sampling lattice when branching from a later stance.
    // The shell may already be on the far side of the original lane.
    const double SideOffset=ScanOffset|Side;
    while (Draft.X<Horizon)
    {
        const double X=Draft.X;
        for (double Y=-240.;Y<=240.;Y+=10.)
        {
            FAnchor A;
            if (!Cast(X,Y+SideOffset,A)) continue;
            auto* Run=Runs.FindByPredicate([&](const FRun& B){return B.Best.Component==A.Component;});
            if (!Run) Runs.Add({A,X,X});
            else
            {
                if (A.Normal.Z>Run->Best.Normal.Z) Run->Best=A;
                Run->End=X;
            }
        }
        Draft.X+=10.;
        if (Survey && FPlatformTime::Seconds()>=Until) return true;
    }
    if (Runs.Num()<3 || Runs.Num()>96) return false;
    double FarEdge=Edge;
    FRun* Ground=nullptr;
    for (auto& R:Runs)
    {
        if (!R.Best.Component.IsValid() || !R.Best.Component->GetComponentTransform().Equals(R.Best.Frame,1.e-6))
            return false;
        if (R.End>=Horizon-11. && R.Best.Normal.Z>.9999 && R.End-R.First>365.)
        {
            if (!Ground || R.Best.Point.Z>Ground->Best.Point.Z) Ground=&R;
        }
        else FarEdge=FMath::Max(FarEdge,R.End);
    }
    if (!Ground || FarEdge+415.>=Horizon || FarEdge<Edge+100.) return false;
    auto Offer=[&](double X,double Y,int Only=-1,bool Flat=false)
    {
        FAnchor Hit;
        if (!Cast(X,Y,Hit)) return false;
        FSite Site{};
        Site.P=Local(Hit.Point);
        bool Valid=false;
        for (int I=0;I<4;++I)
        {
            if (Only>=0 && Only!=I) continue;
            const int K=Slots[I];
            auto A=Hit;
            if (!FitGround(Start.Feet[K],A,K,!Flat)) continue;
            Site.Anchor[I]=Anchors.Add(A);
            Site.Head[I]=Local(A.Head());
            Site.Risk[I]=GripRisk(A);
            Valid=true;
        }
        if (Valid) Sites.Add(Site);
        return Valid;
    };
    while (Draft.Offered<Runs.Num())
    {
        if (Survey && FPlatformTime::Seconds()>=Until) return true;
        const auto& R=Runs[Draft.Offered++];
        if (&R==Ground) continue;
        const auto C=Local(R.Best.Component->Bounds.Origin);
        if (R.End-R.First<65.)
        {
            const FVector P=Local(R.Best.Point);
            const bool Far=!Runs.ContainsByPredicate([&](const FRun& Other)
            {
                return Other.First>R.End && Other.First-R.End<155.;
            });
            // The last patch before a drop may need a longer forward
            // reach now that the eye sits lower. Keep both approaches.
            if (Far) Offer(C.X+10.,C.Y);
            if (Far && Offer(C.X+6.,C.Y)) continue;
            if (!Offer(C.X,C.Y)) Offer(P.X,P.Y);
            continue;
        }
        double A=R.First<1. ? 0. : R.First+6.;
        const double B=R.End-12.;
        if (A>0.)
        {
            FAnchor ProbeHit;
            double Lip=R.First;
            while (Lip>R.First-18. && Cast(Lip-1.,C.Y,ProbeHit) && ProbeHit.Component==R.Best.Component) --Lip;
            A=Lip+7.;
        }
        const int Count=FMath::Max(1,FMath::RoundToInt((B-A)/74.));
        for (int J=0;J<=Count;++J)
        {
            if (!J && A>0.)
            {
                Offer(A-3.,C.Y);
                if (Offer(A,C.Y)) continue;
            }
            Offer(FMath::Lerp(A,B,double(J)/Count),C.Y);
        }
        if (R.End>FarEdge-25.) { Draft.Lane+=C.Y; ++Draft.Exits; }
    }
    const double Lane=Draft.Exits ? Draft.Lane/Draft.Exits : 0.;
    const double Distance=FarEdge+310.;
    if (!Draft.Complete)
    {
        for (int J=0;J<5;++J)
        for (int Sign:{-1,1}) Offer(FarEdge+50.+J*72.,Lane+Sign*105.,-1,true);
        for (int I=0;I<4;++I)
            if (!Offer(Distance+(I>=2 ? 105. : -105.),Lane+(I%2 ? 105. : -105.),I,true)) return false;
        Draft.Complete=true;
        UE_LOG(LogTemp,Display,TEXT("Scatter %d runs %d sites edge %.1f end %.1f"),Runs.Num(),Sites.Num(),Edge,FarEdge);
    }
    auto& Moves=Draft.Moves;
    auto& Rejected=Draft.Rejected;
    double Reach=BIG_NUMBER;
    for (int K=0;K<4;++K)
        Reach=FMath::Min(Reach,37.92*Limits[2*K]*(Roots[2*K]*Start.Body).GetScale3D().X);
    const double SwingSpeed=Mode==1 ? 90. : 135.;
    auto Dispatch=[&]()
    {
        // Копия содержит координаты площадок и индексы, а не ссылки на мир.
        Draft.Search=Async(EAsyncExecution::ThreadPool,[Sites,Last,Sockets,Reach,SwingSpeed,Rejected]()
        {
            TArray<FTransfer> Path;
            if (!Search(Sites,Last,Sockets,Reach,Path,SwingSpeed,Rejected)) Path.Reset();
            return Path;
        });
    };
    if (Survey && !Draft.Fit.IsValid())
    {
        if (!Draft.Search.IsValid()) { Dispatch(); return true; }
        Moves=Draft.Search.Get();
        Draft.Search={};
    }
    if (Survey ? Moves.IsEmpty() : !Search(Sites,Last,Sockets,Reach,Moves,SwingSpeed))
    {
        if (Draft.Expanded || !Rejected.IsEmpty()) return false;
        Draft.Expanded=true;
        // Losing the centre of a lane can make the remaining crown centres
        // too far apart. Probe offsets on the measured surfaces themselves.
        // Preserve the terminal four sites and the search's byte index cap.
        TArray<FSite,TInlineAllocator<4>> Exit;
        Exit.Append(Sites.GetData()+Sites.Num()-4,4);
        Sites.SetNum(Sites.Num()-4,EAllowShrinking::No);
        for (const auto& R:Runs)
        {
            if (&R==Ground || R.End-R.First>=65.) continue;
            const FVector C=Local(R.Best.Component->Bounds.Origin);
            for (double Sign:{-1.,1.})
            {
                if (Sites.Num()<240) Offer(C.X,C.Y+Sign*8.);
                if (Sites.Num()<240) Offer(C.X+Sign*8.,C.Y);
            }
        }
        Sites.Append(Exit);
        if (Survey) { Dispatch(); return true; }
        if (!Search(Sites,Last,Sockets,Reach,Moves,SwingSpeed)) return false;
    }
    TArray<FKnot> Knots;
    const FVector InitialUp=Start.Body.GetRotation().GetAxisZ();
    Knots.Add({Origin,FMath::Atan2(-(InitialUp|Direction),InitialUp.Z),0.});
    const bool FitLoads=IsTelekinesisSuppressed(Host.Get());
    auto& Order=Draft.Order;
    auto& Peaks=Draft.Peaks;
    auto Knot=[&](FVector P,double Pitch,double Duration)
    {
        const FVector C=World(P);
        const double Travel=(C-Knots.Last().Center).Size();
        Knots.Add({C,Pitch,FMath::Max3(Duration,Travel/65.,FMath::Sqrt(Travel/32.))});
    };
    const bool Returning=Draft.Fit.IsValid();
    if (Returning)
    {
        auto Fit=Draft.Fit.Get();
        Draft.Fit={};
        if (Fit.Failed>=0)
        {
            if (Rejected.Num()>=3) return false;
            Rejected.Add(Moves[Fit.Failed].Transition);
            Landings.Reset();
            Order.Reset();
            Peaks.Reset();
            for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
            Dispatch();
            return true;
        }
        Knots=MoveTemp(Fit.Knots);
    }
    else for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
    for (int Step=0;!Returning && Step<Moves.Num();)
    {
        auto M=Moves[Step];
        const int K=Slots[M.Foot];
        const auto& A=Goals[K];
        const auto& B=Anchors[Sites[M.Site].Anchor[M.Foot]];
        const FVector From=A.Head(),To=B.Head();
        const double Peak=FMath::Max(From.Z,To.Z);
        const double Span=(To-From).Size2D();
        double Extra=11.;
        const int Samples=FMath::CeilToInt(Span/5.);
        for (int J=0;J<=Samples;++J)
        {
            const FVector P=FMath::Lerp(From,To,double(J)/Samples);
            FAnchor Surface;
            if (Probe({P.X,P.Y,Peak+145.},{P.X,P.Y,Peak-32.},Surface))
                Extra=FMath::Max(Extra,Surface.Point.Z+82.*LidScale-Peak-8.);
        }
        Peaks.Add(Extra);
        const double Length=Span+2.*Peak-From.Z-To.Z+16.+2.*Extra;
        // If the flying eye passes under the shell, stand taller during
        // the crossing. Lower back into reach while the eye descends.
        // Ease the lateral reversal toward the line between adjacent
        // stances. Stay inside the common lift and landing corridor and
        // retain the original solution near a reach limit or a drop.
        const FQuat Q=FQuat(Up,M.Yaw)*FQuat(Side,-M.Pitch);
        FVector2D Hull[4];
        int Held=0;
        for (int I=0;I<4;++I)
            if (I!=M.Foot) Hull[Held++]=FVector2D(Local(Goals[Slots[I]].Point));
        auto EaseSide=[&]()
        {
            double L=-BIG_NUMBER,H=BIG_NUMBER;
            if (!GaitTerrain::SupportBand(MakeConstArrayView(Hull,3),M.Center.X,.12,L,H)) return;
            for (const auto& P:{A.Point,B.Point})
            {
                Hull[3]=FVector2D(Local(P));
                if (!GaitTerrain::SupportBand(MakeConstArrayView(Hull,4),M.Center.X,.08,L,H)) return;
            }
            if (M.Center.Y<L || M.Center.Y>H) return;
            const double Previous=Step ? Moves[Step-1].Center.Y : 0.;
            const double Next=Step+1<Moves.Num() ? Moves[Step+1].Center.Y : Lane;
            const double Y=FMath::Lerp(M.Center.Y,FMath::Clamp(.5*(Previous+Next),L,H),.4);
            const FVector C=World({M.Center.X,Y,M.Center.Z});
            for (int I=0;I<5;++I)
            {
                const FVector Eye=I==4 ? To : Goals[Slots[I]].Head();
                const auto& Socket=Sockets[I==4 ? M.Foot : I];
                const double D=(C+Q.RotateVector(World(Socket)-Origin)-Eye).Size();
                if (D<60. || D>Reach-12. || FMath::Abs(Eye.Z-Peak)>65.) return;
            }
            M.Center.Y=Y;
        };
        EaseSide();
        const FVector Mid=World(M.Center);
        const double Across=FMath::PointDistToSegment(Mid,{From.X,From.Y,Mid.Z},{To.X,To.Y,Mid.Z});
        const double Rise=FMath::Max(0.,Peak+8.+Extra+FMath::Sqrt(FMath::Max(0.,
            FMath::Square(Radius+Eyes[2*K]+10.)-Across*Across))-Mid.Z);
        double Reserve=0.,Room=40.,Top=To.Z,Bottom=To.Z;
        FVector Delta[5];
        for (int I=0;I<=4;++I)
        {
            const int Socket=I==4 ? M.Foot : I;
            const FVector Root=(Roots[2*Slots[Socket]]*Start.Body).GetLocation()-Origin;
            Delta[I]=Mid+Q.RotateVector(Root)-(I==4 ? To : Goals[Slots[I]].Head());
            if (I<4)
            {
                Top=FMath::Max(Top,Goals[Slots[I]].Head().Z);
                Bottom=FMath::Min(Bottom,Goals[Slots[I]].Head().Z);
            }
            Reserve=FMath::Max(Reserve,54.-Delta[I].Size());
            Room=FMath::Min(Room,FMath::Sqrt(FMath::Max(0.,Reach*Reach-Delta[I].SizeSquared2D()))-Delta[I].Z);
        }
        const double Lift=FMath::Clamp(Reserve,0.,FMath::Max(0.,Room-1.));
        const double Entry=FMath::Max(0.,Rise-Lift)*FMath::Clamp((From.Z-To.Z)/80.,0.,1.);
        // Solve lift-off and touchdown separately: the descending foot
        // doesn't need to reach the low landing from the high entry pose.
        // Leave at least a third of each interval for four-foot transfer.
        auto Advance=[&](double Sign,double Space,double Height)
        {
            Hull[3]=FVector2D(Local(Sign<0. ? A.Point : B.Point));
            double Travel=FMath::Min(.33*Space,Height>0. ? 6. : 18.);
            for (int I=0;I<5;++I)
            {
                if (I==(Sign<0. ? 4 : M.Foot)) continue;
                const FVector D=Delta[I]+Up*Height;
                const double Along=(D|Direction)*Sign;
                const double RoomSq=FMath::Square(Reach-1.)-D.SizeSquared()+Along*Along;
                Travel=FMath::Min(Travel,FMath::Sqrt(FMath::Max(0.,RoomSq))-Along);
            }
            for (;Travel>.35;Travel*=.75)
            {
                const double X=M.Center.X+Sign*Travel;
                double L=M.Center.Y,H=L;
                if (GaitTerrain::SupportBand(MakeConstArrayView(Hull,3),X,.06,L,H) &&
                    GaitTerrain::SupportBand(MakeConstArrayView(Hull,4),X,.05,L,H)) break;
            }
            return FMath::Max(.35,Travel);
        };
        const double Before=M.Center.X-(Step ? Moves[Step-1].Center.X : 0.);
        const double After=(Step+1<Moves.Num() ? Moves[Step+1].Center.X : Distance)-M.Center.X;
        double In=Advance(-1.,Before,Entry+Lift),Out=Advance(1.,After,Lift);
        // When straddling a tall edge the shaft can strike the lip even
        // with a reachable eye. Keep the entire descent inside the smaller
        // of the two corridors and leave room for the vertical release.
        if (Top-Bottom>78.)
        {
            double SpanLimit=FMath::Min(12.,.22*FMath::Min(Before,After));
            for (const FVector& D:Delta) SpanLimit=FMath::Min(SpanLimit,Reach-D.Size()-1.);
            In=Out=Lift+Entry>0. ? .35 : FMath::Max(.35,FMath::Min3(In,Out,SpanLimit));
        }
        // Carry part of the lateral shift through the swing. Both ends
        // must stay inside the tripod, so its convex chord is supported.
        auto Carry=[&](double X,double NearY,bool Landing)
        {
            if (Top-Bottom>78. || Lift+Entry>0.) return 0.;
            double L=-BIG_NUMBER,H=BIG_NUMBER;
            Hull[3]=FVector2D(Local(Landing ? B.Point : A.Point));
            if (!GaitTerrain::SupportBand(MakeConstArrayView(Hull,3),X,.085,L,H) ||
                !GaitTerrain::SupportBand(MakeConstArrayView(Hull,4),X,.065,L,H) ||
                M.Center.Y<L || M.Center.Y>H) return 0.;
            double Y=FMath::Clamp(.36*(NearY-M.Center.Y),-28.,28.);
            Y=FMath::Clamp(Y,.85*(L-M.Center.Y),.85*(H-M.Center.Y));
            for (int I=0;I<5;++I)
            {
                if (I==(Landing ? M.Foot : 4)) continue;
                const FVector D=Delta[I]+Direction*(X-M.Center.X)+Side*Y;
                if (D.SizeSquared()>FMath::Square(Reach-2.) || D.SizeSquared()<54.*54.) return 0.;
            }
            return Y;
        };
        const double Into=Carry(M.Center.X-In,Step ? Moves[Step-1].Center.Y : 0.,false);
        const double Away=Carry(M.Center.X+Out,Step+1<Moves.Num() ? Moves[Step+1].Center.Y : Lane,true);
        Knot(M.Center+FVector(-In,Into,Entry+Lift),M.Pitch,.38);
        Knots.Last().Yaw=M.Yaw;
        // Match the nominal clock to the body chord rather than
        // forcing a long traversal of the free foot to slow all three
        // supporting legs at both ends of a short body transfer.
        const double Flight=Mode==1 ? Length/SwingSpeed : FMath::Max(.42,Length/185.);
        Knot(M.Center+FVector(Out,Away,Lift),M.Pitch,Flight);
        Knots.Last().Count=FMath::CeilToInt((FitLoads ? 80. : 124.)*Length/SwingSpeed);
        Knots.Last().Yaw=M.Yaw;
        if (Entry>0.) Knots.Last().LowerAt=1.-(Peak+8.+Extra-To.Z)/Length;
        if (FitLoads && !Survey && !FitTripod(K,B,Peak+8.+Extra,Direction,Knots[0].Pitch,Knots.Last(1),Knots.Last()))
        {
            // В этой тройке нет допустимого отрыва. Повторяем поиск до
            // запуска фонового расчёта, не оставляя пробных посадок.
            for (int I=0;I<4;++I) Goals[I]=Start.Feet[I];
            Landings.Reset();
            if (Rejected.Num()>=3) return false;
            Rejected.Add(M.Transition);
            if (!Search(Sites,Last,Sockets,Reach,Moves,SwingSpeed,Rejected)) return false;
            Knots.SetNum(1,EAllowShrinking::No);
            Peaks.Reset();
            Order.Reset();
            Step=0;
            continue;
        }
        Order.Add(K);
        Landings.Add(B);
        Goals[K]=B;
        ++Step;
    }
    if (Survey && !SupportsCurrent(&Start)) return false;
    if (Survey && FitLoads && !Returning)
    {
        // Высоты препятствий уже измерены. FitTripod меняет наклон и
        // подъём в начале пары, но не положение на выходе из неё.
        auto Work=MakeShared<FPlan>();
        Work->Route.Add(Start);
        Work->Shell=Shell;
        Work->Landings=Landings;
        Work->Frozen=FClockInput{ForceRate(),SpinLimit(),{},true};
        const auto& Status=Conditions.FindChecked(Host);
        for (int I=0;I<8;++I)
        {
            Work->Frozen->Health[I]=Status.Health[I];
            Work->Roots[I]=Roots[I];
            Work->Limits[I]=Limits[I];
        }
        for (int K=0;K<4;++K)
        {
            Work->Goals[K]=Start.Feet[K];
            Work->Goals[K].ForecastLimit=MaterialLoad(*this,Start.Feet[K]);
        }
        for (auto& A:Work->Landings) A.ForecastLimit=MaterialLoad(*this,A);
        Draft.Fit=Async(EAsyncExecution::ThreadPool,[Work,Order,Peaks,Direction,Path=MoveTemp(Knots)]() mutable
        {
            FScatterSurvey::FFit Result;
            for (int J=0;J<Order.Num();++J)
            {
                const int K=Order[J];
                const auto& B=Work->Landings[J];
                const double Peak=FMath::Max(Work->Goals[K].Head().Z,B.Head().Z);
                if (!Work->FitTripod(K,B,Peak+8.+Peaks[J],Direction,Path[0].Pitch,Path[2*J+1],Path[2*J+2]))
                {
                    Result.Failed=J;
                    return Result;
                }
                Work->Goals[K]=B;
            }
            Result.Knots=MoveTemp(Path);
            return Result;
        });
        return true;
    }
    Knot({Distance,Lane,Ground->Best.Point.Z+105.-Origin.Z},0.,.45);
    ScatteredRoute=true;
    Independent=true;
    GradeAxis=Direction;
    RequestedPace=Mode;
    for (int J=1;J+1<Knots.Num();++J) Knots[J].Join(Knots[J-1],Knots[J+1]);
    for (int J=1;J<Knots.Num();++J)
        Knots[J].Count=FMath::Clamp(FMath::Max(Knots[J].Count,
            FMath::CeilToInt((FitLoads ? 80. : 124.)*Knots[J].Seconds)),48,480);
    End=Start.Body;
    if (!Bake(MoveTemp(Knots),MoveTemp(Order),MoveTemp(Peaks))) return false;
    if (!Baking.IsValid()) End=Route.Last().Body;
    Flow=Narrow=true;
    Pace=1;
    UE_LOG(LogTemp,Display,TEXT("Scatter accepted %d transfers %d poses"),Moves.Num(),Route.Num());
    Survey.Reset();
    return true;
}

// Keep a checked runway up to a four-foot stop. Only the replacement
// beyond that stop is speculative; it must pass the entire preflight.
bool FPlan::ReplaceCrossing()
{
    if (!ScatteredRoute || Checked+1!=Route.Num() || !Target.IsValid() ||
        !Target->GetActorTransform().Equals(Intent,.001)) return false;
    const auto& Held=Route[Cursor];
    for (int K=0;K<4;++K)
        if (K!=Held.Swing && !Current(Held.Feet[K])) return false;
    int Lost=CompletedLandings;
    while (Lost<Landings.Num() && Current(Landings[Lost])) ++Lost;
    if (Lost==Landings.Num()) return false;

    // Find the last slow station before the missing landing, keeping
    // several swings of useful work but leaving room to change lanes.
    int Cut=-1,Keep=CompletedLandings,Count=CompletedLandings;
    for (int J=Cursor+1;J+1<Route.Num();++J)
    {
        if (Route[J].Swing>=0) continue;
        if (Route[J-1].Swing>=0) ++Count;
        if (Count>Lost || Count>CompletedLandings+4) break;
        if (Route[J+1].Swing<0 || J<Cursor+3) continue;
        const auto& S=Route[J];
        if (S.Body.GetRotation().GetAxisZ().Z<.9999 ||
            (Center(S)-Center(Route[J-1])).Size()>18.*S.Seconds) continue;
        Cut=J;
        Keep=Count;
    }
    if (Cut<0) return false;
    auto Next=Continuation(Route[Cut]);
    auto& Base=Next->Route[0];
    Base.Acceleration=FVector::ZeroVector;
    if (!Balance(Base,Center(Base),-1)) return false;
    for (auto& Foot:Base.Feet) Foot.LandingIndex=-1;
    const double Range=((Intent.GetLocation()-Center(Base))|GradeAxis)-Scalar(Owner.Get(),"AttackRange");
    Next->Vault=true;
    Next->Immediate=true; // the splice needs its first two samples now
    if (Range<280. || !Next->Scattered(GradeAxis,Range,RequestedPace,0.,Center(Route[0])-Center(Base)) ||
        !Next->SupportsCurrent(nullptr)) return false;

    // Slow the last part of the verified approach to rest. Longer
    // durations can only reduce joint rates, but the pressure distribution
    // changes. Validate all affected accelerations before splicing.
    int First=Cut;
    TArray<double> Seconds;
    TArray<FVector> Loads;
    // Work backwards from rest. With fixed outgoing time, find the
    // fastest incoming interval that still leaves every claw loaded.
    // Equal scaling of both intervals reduces acceleration quadratically.
    double Scale=1.;
    for (;First>Cursor && Route[First].Swing<0;--First)
    {
        FSample Test=Route[First];
        const FVector P=Center(Test),A=Center(Route[First-1]);
        const FVector B=First==Cut ? P : Center(Route[First+1]);
        auto CanStop=[&](double Rate)
        {
            const double Dt=Test.Seconds/Rate;
            Test.Acceleration=GaitDrive::Acceleration(A,P,B,Dt,First==Cut ? Dt : Seconds.Last());
            return Test.Acceleration.Size()<=StrideComfort && Balance(Test,P,-1);
        };
        if (CanStop(1.)) Scale=1.;
        else
        {
            if (First==Cut) Scale=.02;
            if (!CanStop(Scale)) return false;
            double Hi=1.;
            for (int Iter=0;Iter<12;++Iter)
            {
                const double Mid=.5*(Scale+Hi);
                if (CanStop(Mid)) Scale=Mid;
                else Hi=Mid;
            }
            if (!CanStop(Scale)) return false;
        }
        Seconds.Add(Test.Seconds/Scale);
        Loads.Add(Test.Acceleration);
        if (Scale==1.) break;
    }
    if (Scale!=1.) return false;
    // Insert the zero-velocity interval used in the braking calculation.
    // Check the acceleration out of rest on the replacement as well.
    FSample Rest=Route[Cut];
    Rest.Seconds=Seconds[0];
    const FVector StopPoint=Center(Rest);
    Rest.Acceleration=GaitDrive::Acceleration(StopPoint,StopPoint,Center(Next->Route[1]),Rest.Seconds,Next->Route[1].Seconds);
    if (Rest.Acceleration.Size()>StrideComfort || !Balance(Rest,StopPoint,-1)) return false;
    for (int J=First;J<=Cut;++J)
    {
        Route[J].Seconds=Seconds[Cut-J];
        Route[J].Acceleration=Loads[Cut-J];
    }
    Route.SetNum(Cut+1,EAllowShrinking::No);
    Route.Add(MoveTemp(Rest));
    Landings.SetNum(Keep,EAllowShrinking::No);
    Landings.Append(Next->Landings);
    for (int J=1;J<Next->Route.Num();++J)
    {
        auto& S=Next->Route[J];
        for (auto& A:S.Feet) if (A.LandingIndex>=0) A.LandingIndex+=Keep;
        Route.Add(MoveTemp(S));
    }
    for (int K=0;K<4;++K) Goals[K]=Route.Last().Feet[K];
    End=Next->End;
    Checked=CheckedRunway=LeanThrough=Cut;
    LeanTrial={};
    Ahead.Reset();
    Previewed=false;
    UE_LOG(LogTemp,Display,TEXT("Scatter replaced future landing %d at cursor %d, checked through %d, %d new transfers"),
        Lost,Cursor,Cut,Next->Landings.Num());
    return true;
}

bool FPlan::Synchronize(const TArray<int>& Order,const TArray<double>& Heights,
    const TArray<FVector>& Profile,FVector Direction,double Distance,double Lateral,bool Joined)
{
    using namespace GaitTerrain;
    const auto Start=Route[0];
    const FVector Origin=Center(Start),Side=FVector::UpVector^Direction;
    const int Steps=Order.Num();
    struct FBeat
    {
        FVector Mate,Across,Third,Before,After;
        int MateIndex,AcrossIndex,ThirdIndex;
        double X,Duration,Extra;
    };
    TArray<FBeat> Beats;
    auto Stance=Start;
    for (int J=0;J<Steps;++J)
    {
        const int K=Order[J];
        const FVector Radial=(Roots[2*K]*Start.Body).GetLocation()-Origin;
        FBeat Beat{};
        Beat.Before=Stance.Feet[K].Point;
        Beat.After=Landings[J].Point;
        for (int I=0;I<4;++I) if (I!=K)
        {
            const FVector Offset=(Roots[2*I]*Start.Body).GetLocation()-Origin;
            const FVector P=Stance.Feet[I].Point;
            if ((Offset|Direction)*(Radial|Direction)>0.) { Beat.Mate=P; Beat.MateIndex=I; }
            else if ((Offset|Side)*(Radial|Side)>0.) { Beat.Across=P; Beat.AcrossIndex=I; }
            else { Beat.Third=P; Beat.ThirdIndex=I; }
        }
        Beat.X=((Beat.Mate+Beat.Across)*.5-Origin)|Direction;
        const FVector A=Stance.Feet[K].Head(),B=Landings[J].Head();
        Beat.Extra=FMath::Max(0.,Heights[J]+7.-FMath::Max(A.Z,B.Z));
        const double Length=(B-A).Size2D()+FMath::Abs(B.Z-A.Z)+16.+2.*Beat.Extra;
        Beat.Duration=FMath::Max(.50,Length/(RequestedPace==1 ? 90. : 135.));
        Beats.Add(Beat);
        Stance.Feet[K]=Landings[J];
    }

    // Plan a corridor through the shrinking support triangles. Offset
    // along the diagonal while keeping a positive share on the third foot.
    // Adjacent triangles can share a diagonal; split that abscissa across
    // the two swings so there is still forward travel through touchdown.
    TArray<FKnot> Knots;
    const bool Grade=!GradeAxis.IsZero();
    const bool LevelSockets=Joined && IsTelekinesisSuppressed(Host.Get());
    const FVector StartUp=Start.Body.GetRotation().GetAxisZ();
    Knots.Add({Origin,Grade ? FMath::Atan2(-(StartUp|Direction),StartUp.Z) : 0.,0.});
    auto Pose=[&](double X,double Y,double Seconds)
    {
        double Rise=0.,Pitch=0.,Closest=BIG_NUMBER;
        double PitchSum=0.,Weights=0.;
        for (const FVector& P:Profile)
        {
            const double D=FMath::Abs(P.X-X);
            if (D>134.) continue;
            const double Weight=Smooth(1.-D/104.);
            PitchSum+=P.Z*Weight;
            Weights+=Weight;
            // A rounded upper envelope of the measured ground keeps room
            // for the shell and for the flexing legs across discontinuities.
            const double Slope=FMath::Tan(P.Z);
            const double Z=P.Y+Slope*(X-P.X);
            if (Grade)
            {
                Rise+=Weight*Z;
                continue;
            }
            const double Level=FMath::Abs(Slope)<.02 ? P.Y :
                FMath::Clamp(Z,P.Y-32.,P.Y+4.);
            Rise=FMath::Max(Rise,Level*Smooth((134.-D)/102.));
            if (D<Closest) { Closest=D; Pitch=P.Z; }
        }
        if (Grade)
        {
            // Heights here are relative to the current window, including
            // negative heights on a descent. Smooth over the grade break,
            // without scaling the accumulated elevation by an edge fade.
            Pitch=Weights>0. ? PitchSum/Weights : 0.;
            if (Weights>0.) Rise/=Weights;
        }
        else
        {
            const double Begin=Profile[0].X,Last=Profile.Last().X;
            if (Joined && Weights>0.) Pitch=PitchSum/Weights;
            const double Crest=Joined ? Smooth((X-Last+169.)/155.) : Smooth((X-Last+135.)/125.);
            Pitch*=Smooth((X-Begin+102.)/204.)*(1.-Crest);
            if (Profile.Last().Y>75.)
            {
                const double Down=Smooth((X-Last-16.)/122.);
                Pitch-=.18*Crest*(1.-Down);
                Rise=FMath::Lerp(Rise,Profile.Last().Y*.74*(1.-Down),Crest);
            }
        }
        // На стыке склонов при отрыве одной лапы вся нагрузка её ряда
        // ложится на соседнее гнездо. Без поля не наклонять плоскость
        // гнёзд на весь угол склона: оставить запас для разгона.
        if (LevelSockets) Pitch=FMath::Clamp(Pitch,-.085,.085);
        FVector C=Origin+Direction*X+Side*Y;
        C.Z+=Rise;
        const double Travel=(C-Knots.Last().Center).Size();
        Knots.Add({C,Pitch,FMath::Max3(Seconds,Travel/65.,FMath::Sqrt(Travel/32.))});
    };
    for (int J=0;J<Steps;++J)
    {
        const auto& B=Beats[J];
        const double Span=(B.Mate-B.Across)|Direction;
        if (FMath::Abs(Span)<45.) return false;
        const double Before=J ? Beats[J-1].X : 0.;
        const double After=J+1<Steps ? Beats[J+1].X : Distance;
        for (int Edge=0;Edge<2;++Edge)
        {
            const double Gap=Edge ? After-B.X : B.X-Before;
            const double Sign=Edge ? 1. : -1.;
            const double DX=Gap<1. ? -Sign*.45 : Sign*FMath::Min(.38*Gap,
                FMath::Abs(Span)*(Sign*Span>0. ? .022 : .14));
            if (Independent)
            {
                // Solve the actual three-foot barycentric section at a
                // forward-moving X. The third foot need not line up with
                // either end of the diagonal. Keep reserve on all three.
                const double X=FMath::Max(((Knots.Last().Center-Origin)|Direction)+.45,B.X+DX);
                double Reserve=Grade ? .15 : .105;
                const double Ratio=((B.Third-B.Across)|Direction)/Span;
                double W=.5+(X-B.X)/Span-Reserve*Ratio;
                double Y=(B.Mate*W+B.Third*Reserve+B.Across*(1.-W-Reserve)-Origin)|Side;
                if (Grade)
                {
                    auto XY=[&](FVector P){ return FVector2D((P-Origin)|Direction,(P-Origin)|Side); };
                    const FVector2D Support[]={XY(B.Mate),XY(B.Across),XY(B.Third),XY(Edge ? B.After : B.Before)};
                    double Lo=0.,Hi=0.;
                    // The larger planning margin may be infeasible on a
                    // tight transfer. The actual per-digit constraints are
                    // enforced in Balance at every sample in all cases.
                    bool Found=false;
                    for (double Margin:{.058,.05,.042,.036})
                    {
                        Lo=-BIG_NUMBER;
                        Hi=BIG_NUMBER;
                        if (SupportBand(MakeConstArrayView(Support,3),X,Margin*1.2,Lo,Hi) &&
                            SupportBand(MakeConstArrayView(Support,4),X,Margin,Lo,Hi))
                        {
                            Found=true;
                            break;
                        }
                    }
                    if (!Found) return false;
                    // Leave room for acceleration, especially when changing
                    // from one narrow ridge to widely separated banks.
                    // On a wide deck avoid chasing the midpoint of the
                    // entire support interval from side to side. Aim at
                    // the walking line, retaining a buffer for inertia.
                    const double Line=((B.Mate+B.Across)*.5-Origin)|Side;
                    const double Buffer=FMath::Min(.23*(Hi-Lo),9.);
                    const double Aim=FMath::Clamp(FMath::Lerp(Y,Line,.65),Lo+Buffer,Hi-Buffer);
                    const double Arm=((B.Third-B.Across)-(B.Mate-B.Across)*Ratio)|Side;
                    if (FMath::Abs(Arm)<.01) return false;
                    Reserve+=(Aim-Y)/Arm;
                    W=.5+(X-B.X)/Span-Reserve*Ratio;
                    Y=Aim;
                }
                else if (W<.09 || W+Reserve>.91) return false;
                Pose(X,Y,Edge ? B.Duration : .32);
                auto& Knot=Knots.Last();
                Knot.Shares=FVector4d(0.,0.,0.,0.);
                Knot.Shares[B.MateIndex]=W;
                Knot.Shares[B.ThirdIndex]=Reserve;
                Knot.Shares[B.AcrossIndex]=1.-W-Reserve;
                if (Grade) continue;
                FVector Normal=((B.Mate-B.Third)^(B.Across-B.Third)).GetSafeNormal();
                if (Normal.Z<0.) Normal=-Normal;
                Knot.Pitch=FMath::Clamp(-.55*(Normal|Direction),-.17,.17);
                Knot.Roll=FMath::Clamp(-.55*(Normal|Side)-Y*.0015,-.16,.16);
                continue;
            }
            const double Weight=.5+DX/Span;
            const double Reserve=FMath::Max(.072,.54-Weight);
            const FVector Aim=B.Mate*Weight+B.Third*Reserve+B.Across*(1.-Weight-Reserve);
            const double X=FMath::Max(((Knots.Last().Center-Origin)|Direction)+.35,(Aim-Origin)|Direction);
            Pose(X,(Aim-Origin)|Side,Edge ? B.Duration : .32);
        }
    }
    // На трёх нижних гнёздах вертикаль через центр неподвижного шара
    // проходит по диагонали. Заранее повернуть корпус к третьей опоре:
    // тогда и во время отрыва она принимает часть веса свободной кисти.
    if (OnFeet())
        for (int J=0;J<Steps;++J)
        {
            const FVector Free=((Roots[2*Order[J]]*Start.Body).GetLocation()-Origin).GetSafeNormal2D();
            for (int Edge=1;Edge<=2;++Edge)
            {
                auto& Knot=Knots[2*J+Edge];
                const auto& Beat=Beats[J];
                const double Reach=FMath::Max3((Knot.Center-Beat.Mate).Size(),(Knot.Center-Beat.Across).Size(),
                    FMath::Max((Knot.Center-Beat.Third).Size(),(Knot.Center-(Edge==1 ? Beat.Before : Beat.After)).Size()));
                // На узкой опоре кисть проходит под гнездом. В этом
                // случае сохранить наклон вдоль склона и место для сгиба.
                const double Width=FMath::Abs((Beat.Mate-Beat.Across)|Side);
                const double Blend=Smooth((266.-Reach)/30.)*Smooth((Width-112.)/62.);
                Knot.Pitch=FMath::Lerp(Knot.Pitch,.22*(Free|Direction),Blend);
                Knot.Roll=FMath::Lerp(Knot.Roll,.22*(Free|Side),Blend);
            }
        }
    Pose(Distance,Lateral,.45);
    End=Start.Body;
    End.AddToTranslation(Direction*Distance+Side*Lateral);
    if (!Grade)
    {
        Knots.Last().Center=Origin+Direction*Distance+Side*Lateral;
        Knots.Last().Pitch=0.;
    }
    if (((Knots.Last().Center-Knots.Last(1).Center)|Direction)<=0.) return false;
    // На обычных террасах оценка времени уже учитывает длину пути
    // кисти со спуском и подъёмом. Не уплотнять прямую передачу веса
    // до частоты проверки сгибов над раздельными сферами и рельсами.
    const bool Walking=OnFeet();
    const double Density=Walking ? 38. : 124.;
    for (int J=1;J<Knots.Num();++J)
    {
        auto& Knot=Knots[J];
        if (J+1<Knots.Num()) Knot.Join(Knots[J-1],Knots[J+1]);
        const int Minimum=Walking ? (J%2 ? 24 : 48) : (J%2 ? 32 : 60);
        Knot.Count=FMath::Clamp(FMath::CeilToInt(Density*Knot.Seconds),Minimum,320);
    }
    TArray<double> Peaks;
    for (const auto& Beat:Beats) Peaks.Add(Beat.Extra);
    return Bake(MoveTemp(Knots),Order,MoveTemp(Peaks));
}

// The worker owns a private numeric snapshot. It never resolves weak handles,
// touches the world or writes into a live plan. An abandoned job just expires.
bool FPlan::Bake(TArray<GaitTerrain::FKnot> Knots,TArray<int> Order,TArray<double> Peaks)
{
    if (Immediate || Order.Num()<8)
    {
        TGuardValue<bool> Bare(FootDrive,OnFeet());
        return Expand(Knots,Order,Peaks);
    }
    auto Work=MakeShared<FPlan>();
    Work->Route.Add(Route[0]);
    for (int J=0;J<Order.Num();++J) Goals[Order[J]]=Landings[J];
    for (int K=0;K<4;++K) Work->Goals[K]=Goals[K];
    Work->Landings=Landings;
    Work->Shell=Shell;
    Work->LidScale=LidScale;
    Work->GradeAxis=GradeAxis;
    Work->Independent=Independent;
    Work->ScatteredRoute=ScatteredRoute;
    Work->RequestedPace=RequestedPace;
    Work->Tempo=Tempo;
    Work->Vault=Vault;
    Work->FootDrive=OnFeet();
    Work->End=End;
    for (int I=0;I<8;++I)
    {
        Work->Roots[I]=Roots[I];
        Work->Limits[I]=Limits[I];
        Work->Widths[I]=Widths[I];
        Work->Bends[I]=Bends[I];
    }
    Baking=Async(EAsyncExecution::ThreadPool,
        [Work,K=MoveTemp(Knots),O=MoveTemp(Order),P=MoveTemp(Peaks)]() -> TSharedPtr<FPlan>
        {
            if (!Work->Expand(K,O,P)) return nullptr;
            return Work;
        });
    return true;
}

bool FPlan::Collect()
{
    auto Work=Baking.Get();
    Baking={};
    if (Cursor || Checked || !SupportsCurrent(&Route[0])) return false;
    if (!Work)
    {
        // Search проверил расстановку рядов, но только Expand проверяет
        // все промежуточные сгибы. До начала движения один раз переснять
        // рельеф из той же стойки и заново проверить более частые посадки.
        if (!ShortCrossing || Route.Num()!=1 || !OnFeet()) return false;
        UE_LOG(LogTemp,Display,TEXT("Terrain retry short at %s after %d landings proposed"),
            *Center(Route[0]).ToString(),Landings.Num());
        Landings.Reset();
        for (int K=0;K<4;++K) Goals[K]=Route[0].Feet[K];
        const bool Started=ShortCrossing(*this);
        ShortCrossing=nullptr;
        return Started && Baking.IsValid() && SupportsCurrent(&Route[0]);
    }
    ShortCrossing=nullptr;
    Route=MoveTemp(Work->Route);
    End=Route.Last().Body;
    for (int K=0;K<4;++K) Goals[K]=Work->Goals[K];
    UE_LOG(LogTemp,Display,TEXT("Beholder background: %d poses, %d transfers"),Route.Num(),Landings.Num());
    return true;
}

bool FPlan::Expand(const TArray<GaitTerrain::FKnot>& Knots,const TArray<int>& Order,const TArray<double>& Peaks)
{
    int Total=1;
    for (int J=1;J<Knots.Num();++J) Total+=Knots[J].Count;
    Route.Reserve(Total);
    for (int J=1;J<Knots.Num();++J)
    {
        const int Index=J/2-1;
        const int K=J%2 ? -1 : Order[Index];
        if (K>=0)
        {
            Goals[K]=Landings[Index];
            Goals[K].LandingIndex=Index;
            CrossHeight=Peaks[Index];
        }
        if (!AddPhase(K,End,Knots[J].Count,Knots[J].Seconds,MakeConstArrayView(&Knots[J-1],2))) return false;
    }
    if (ScatteredRoute)
        for (int I=0;I<8;I+=2)
            if (!FitFolds(I)) return false;
    return Retiming();
}

// Straddling a drop can put a planted eye directly under its socket. Try
// one bow amplitude for the entire compressed interval, never a different
// solution at a single frame. Retiming and world preflight follow the fit.
bool FPlan::FitFolds(int I)
{
    TArray<FVector> Pair;
    auto ClearShaft=[&](const TArray<FVector>& A,const TArray<FVector>& B)
    {
        bool Safe;
        double Turn;
        GaitFilm::Evaluate(A,B,Widths[I],Safe,Turn,Pair,true);
        return Safe;
    };
    const double Capacity=38.*Limits[I];
    const double MinDot=FMath::Cos(FMath::DegreesToRadians(Bends[I]));
    auto Span=[&](int J)
    {
        const auto& P=Route[J].Points[I];
        return (P[39]-P[1]).Size()/Capacity;
    };
    // Начать отвод до того, как поджатая кисть пройдёт под гнездом,
    // и сохранить его, пока не разойдутся последние секции у навершия.
    constexpr double FoldEnd=.55;
    for (int J=1;J<Route.Num();)
    {
        if (Span(J)>=FoldEnd) { ++J; continue; }
        const int First=J;
        while (J<Route.Num() && Span(J)<FoldEnd) ++J;
        const int Last=FMath::Min(J,Route.Num()-1);
        bool Valid=true;
        for (int N=First;N<=Last && Valid;++N)
            Valid=ClearShaft(Route[N-1].Points[I],Route[N].Points[I]);
        if (Valid) continue;

        TArray<TArray<FVector>> Trial;
        Trial.SetNum(J-First);
        // Если в одной плоскости секции сближаются при любом вылете,
        // проверить боковой изгиб в обе стороны. Выбор делаем на всём
        // интервале до проверки соседних лап, рельефа и доступных усилий.
        auto Fit=[&](double Scale,double Turn)
        {
            const auto* Prev=&Route[First-1].Points[I];
            for (int N=First;N<J;++N)
            {
                const auto& S=Route[N];
                const auto& P=S.Points[I];
                const auto Frame=Roots[I]*S.Body;
                const FVector Up=S.Body.GetRotation().GetAxisZ();
                const FVector Out=FVector::VectorPlaneProject(Frame.GetLocation()-Center(S),Up);
                const FVector Lift=Frame.InverseTransformVectorNoScale(Up+Out.GetSafeNormal()*.95);
                auto& Q=Trial[N-First];
                const double Weight=1.-FMath::SmoothStep(.38,FoldEnd,Span(N));
                if (!Arch(P,FVector::ZeroVector,P[40]-P[39],Lift,Limits[I],Weight,0.,Q,true,Scale,Turn)
                    || !ClearShaft(*Prev,Q)) return false;
                for (int K=2;K<=40;++K)
                    if (((Q[K]-Q[K-1]).GetSafeNormal()|(Q[K-1]-Q[K-2]).GetSafeNormal())<MinDot) return false;
                Prev=&Q;
            }
            if (J<Route.Num() && !ClearShaft(*Prev,Route[J].Points[I])) return false;
            for (int N=First;N<J;++N) Route[N].Points[I]=MoveTemp(Trial[N-First]);
            UE_LOG(LogTemp,Display,TEXT("Beholder fold slot %d: %d..%d scale %.3f turn %.2f"),I,First,J-1,Scale,Turn);
            return true;
        };
        constexpr double Turns[]={0.,.15,-.15,.35,-.35,.6,-.6,.85,-.85,1.1,-1.1,1.35,-1.35};
        for (double Turn:Turns)
        {
            for (double Scale:{.75,.5,.25,1.25,1.5,.875,.625,1.125,1.75,2.,2.5,3.})
                if (Fit(Scale,Turn)) { Valid=true; break; }
            if (Valid) break;
        }
        // При проходе кисти под гнездом слишком большой вынос загибает
        // последние секции обратно. Только после отказа основной сетки
        // уточнить малые выносы, сохраняя один изгиб на весь интервал.
        if (!Valid)
        {
            for (double Turn:Turns)
            {
                for (double Scale:{.375,.125,.3125,.1875})
                    if (Fit(Scale,Turn)) { Valid=true; break; }
                if (Valid) break;
            }
        }
        if (!Valid)
        {
            UE_LOG(LogTemp,Warning,TEXT("Beholder fold refused slot %d: %d..%d"),I,First,J-1);
            return false;
        }
    }
    return true;
}

// Если между двумя переносами только касание, в его входном интервале
// новая лапа ещё в воздухе. Для передачи веса нужен отдельный интервал
// на общих захватах. Вставляем до наклона и проверки пути.
void FPlan::AllowTransfers()
{
    if (Cursor || Prescribed || !RollPath.IsEmpty() || Deploying || Opening) return;
    if (StrideSpeed>0.) return;
    if (Flow && !StrideTimes.IsEmpty() && !ArrivalEnd && !Assist && !Vault && !Directed &&
        !MovingDeck && !Spatial && !Pivoting &&
        StrideTimes.Num()==Route.Num() && !Route[0].Missing && Route[0].Upper.IsEmpty() &&
        Traffic && Traffic->Moving.IsEmpty())
    {
        MovingTransfers();
        if (StrideSpeed>0.) return;
        if (LowPass() || Narrow || !Waypoints.IsEmpty())
        {
            // Отказ от сквозного расписания не отменяет отрыв. Сохранить
            // признак на самой позе: её же получит фоновый расчёт времени.
            if (Narrow && !LowPass() && OnFeet())
                for (int J=1;J<Route.Num();++J)
                    Route[J].GuardDeparture=Route[J-1].Swing<0 && Route[J].Swing>=0;
            StrideTimes.Reset();
        }
    }
    for (int J=Route.Num()-1;J>0;--J)
    {
        const int K=Route[J].Swing;
        if (Route[J].Sling || K<0 || Route[J-1].Swing>=0 || !Route[J-1].Loaded(K)) continue;
        if (J>1 && Route[J-2].Swing<0)
        {
            // У местного шага вся дуга к треугольнику проходит на четырёх
            // кистях. Начать разгрузку сразу после предыдущего касания,
            // а не переносить вес за последний интервал перед отрывом.
            if (!Vault && OnFeet() && !Assist && !Spatial && !Directed && !MovingDeck &&
                StrideTimes.IsEmpty() && !Route[J-1].Missing && Route[J-1].Count()==4)
            {
                int First=J-1;
                while (First>1 && Route[First-1].Swing<0 && !Route[First-1].Missing &&
                    Route[First-1].Count()==4 && Route[First-1].Loaded(K)) --First;
                if (First>1) ++First;
                if (J-First>=8)
                {
                    for (int L=First;L<J;++L)
                    {
                        Route[L].RelayLeft=J-1-L;
                        Route[L].Unload=K;
                        Route[L].Transfer=double(L+1-First)/(J-First);
                    }
                    continue;
                }
            }
            if (Vault && OnFeet() && !Assist && !Directed && Route[J-1].TerrainDt>0. &&
                Route[J-1].Unload==K && Route[J-1].Transfer==1.)
            {
                int First=J-1;
                while (First>1 && Route[First-1].Swing<0 && Route[First-1].Unload==K) --First;
                if (J-First>=8 && First>1)
                {
                    // Использовать всю уже построенную дугу между взмахами.
                    // Не включать само касание: у него ещё три несущие лапы.
                    for (int L=First+1;L<J;++L) Route[L].RelayLeft=J-1-L;
                    continue;
                }
            }
            // На рельефе фаза на четырёх кистях может целиком уйти на
            // движение корпуса. Оставить время на разгрузку после него.
            if (!Vault || !OnFeet() || Route[J-2].Body.Equals(Route[J-1].Body,1.e-8)) continue;
        }
        FSample Hold=Route[J-1];
        Hold.Seconds=.05;
        Hold.OpenBeforeLoad=Hold.MidSwing=false;
        Hold.Unload=K;
        Hold.Transfer=1.;
        Hold.PushFeet=0;
        if (StrideTimes.IsValidIndex(J)) StrideTimes.Insert(Hold.Seconds,J);
        if (ArrivalEnd>=J) ++ArrivalEnd;
        Route.Insert(MoveTemp(Hold),J);
        if ((OnFeet() || !StrideTimes.IsEmpty()) && (J>1 ||
            (Dynamics.Velocity.IsNearlyZero() && Dynamics.Omega.IsNearlyZero())))
        {
            // После торможения реакция ещё содержит тормозное усилие.
            // Сначала выйти на статический баланс, иначе при дроблении
            // весь этот скачок придётся на первый кадр передачи веса.
            auto Rest=Route[J-1];
            Rest.Seconds=.04;
            Rest.MidSwing=Rest.OpenBeforeLoad=false;
            Rest.Unload=-1;
            Rest.Transfer=0.;
            Rest.PushFeet=0;
            if (StrideTimes.IsValidIndex(J)) StrideTimes.Insert(Rest.Seconds,J);
            if (ArrivalEnd>=J) ++ArrivalEnd;
            Route.Insert(MoveTemp(Rest),J);
        }
    }
}

bool FPlan::Retiming()
{
    for (int J=1;J<Route.Num();++J) Route[J].TerrainDt=Route[J].Seconds;
    // Mark the four-foot intervals between swings, including the
    // touchdown sample itself. Solve their reactions with the same
    // transfer phase in planning, preflight and live publication.
    for (int Lift=1;Lift<Route.Num();++Lift)
    {
        if (Route[Lift].Swing<0 || Route[Lift-1].Swing>=0) continue;
        int Begin=Lift-1;
        while (Begin>0 && Route[Begin-1].Swing<0) --Begin;
        for (int J=FMath::Max(1,Begin);J<Lift;++J)
        {
            Route[J].Unload=Route[Lift].Swing;
            Route[J].Transfer=Smooth(double(J-Begin)/FMath::Max(1,Lift-1-Begin));
        }
    }
    const bool Grade=!GradeAxis.IsZero();
    // Сохраняем геометрию и ограничиваем темп по ускорению корпуса.
    TArray<double> Rate;
    Rate.Init(Tempo*(RequestedPace==1 ? 1.38 : ScatteredRoute ? 5. : Grade ? 3. : 2.25),Route.Num());
    TArray<double> Ramp;
    Ramp.Init(.85,Route.Num());
    if (Grade)
    {
        // A slow-moving mass centre leaves more acceleration for changing
        // the phase clock. Still solve for the actual inertial load below.
        for (int J=1;J<Route.Num();++J)
        {
            const double Speed=(Center(Route[J])-Center(Route[J-1])).Size()/Route[J].Seconds;
            Ramp[J]=ScatteredRoute ? FMath::Clamp(88./FMath::Max(1.,Speed),.85,9.) :
                FMath::Clamp(31./FMath::Max(1.,Speed),.65,3.5);
        }
    }
    // Only read immutable chain coordinates on workers. Physics queries,
    // input guards and all pose publication remain on the game thread.
    TArray<FVector> Centers;
    Centers.SetNumUninitialized(Route.Num());
    for (int J=0;J<Route.Num();++J) Centers[J]=Center(Route[J]);
    if (Rate.ContainsByPredicate([](double R){return !(R>0.);})) return false;
    TArray<double> Ceiling;
    if ((ScatteredRoute && RequestedPace!=1) || Tempo>1.) Ceiling=Rate;
    TArray<double> Previous;
    TArray<uint8> Unsafe;
    Unsafe.SetNumZeroed(Route.Num());
    const int Attempts=Grade ? 80 : 32;
    for (int Pass=0;Pass<Attempts;++Pass)
    {
        for (int J=Route.Num()-2;J>0;--J)
            Rate[J]=FMath::Min(Rate[J],Rate[J+1]+Ramp[J]*Route[J].Seconds);
        for (int J=2;J<Route.Num();++J)
            Rate[J]=FMath::Min(Rate[J],Rate[J-1]+Ramp[J]*Route[J].Seconds);
        bool Stable=true;
        // A sample's inertial load depends only on the two neighbouring
        // intervals. Do not re-solve it when neither clock has changed.
        ParallelFor(TEXT("BeholderLoadBounds"),Route.Num()-2,256,[&](int Index)
        {
            const int J=Index+1;
            if (Pass && Previous[J]==Rate[J] && Previous[J+1]==Rate[J+1]) return;
            auto& S=Route[J];
            S.Acceleration=GaitDrive::Acceleration(Centers[J-1],Centers[J],Centers[J+1],
                S.Seconds/Rate[J],Route[J+1].Seconds/Rate[J+1]);
            Unsafe[J]=S.Acceleration.Size()>StrideComfort || !Balance(S,Centers[J],S.Swing);
        });
        Previous=Rate;
        for (int J=1;J+1<Route.Num();++J)
        {
            if (Unsafe[J])
            {
                Stable=false;
                if (Pass+1==Attempts || Previous[J]<.06)
                {
                    const auto& S=Route[J];
                    UE_LOG(LogTemp,Warning,TEXT("Terrain balance at %d swing %d body %s acc %s"),J,S.Swing,*Center(S).ToString(),*S.Acceleration.ToString());
                    return false;
                }
                for (int I=J;I<=J+1;++I) Rate[I]=Previous[I]*.86;
            }
        }
        if (Stable)
        {
            // Recover speed lost by braking *both* adjacent intervals.
            // Start at their turn ceilings, then propagate a local load
            // limit in both directions. The stable clock remains a lower
            // bound and a fallback for coupled constraints at a corner.
            if (!Ceiling.IsEmpty())
            {
                TArray<FVector> Loads;
                Loads.SetNumUninitialized(Route.Num());
                if (Tempo>1.)
                {
                    // Reserve acceleration before testing reactions. Never
                    // go below the feasible clock, even on a tight bend.
                    for (int Dir:{1,-1})
                    {
                        double Speed=0.,Dt=0.;
                        for (int I=1;I<Route.Num();++I)
                        {
                            const int J=Dir>0 ? I : Route.Num()-I;
                            const double D=FVector::Distance(Centers[J],Centers[J-1]);
                            const double MinDt=MinimumInterval(D,Speed,Dt,225.);
                            if (MinDt>0.) Ceiling[J]=FMath::Clamp(Route[J].Seconds/MinDt,Rate[J],Ceiling[J]);
                            Dt=Route[J].Seconds/Ceiling[J];
                            Speed=D/Dt;
                        }
                    }
                }
                else for (int J=1;J<Route.Num();++J) Ceiling[J]=FMath::Min(Ceiling[J],Rate[J]*2.15);
                auto Fits=[&](int J,double Before,double After)
                {
                    auto& S=Route[J];
                    Loads[J]=GaitDrive::Acceleration(Centers[J-1],Centers[J],Centers[J+1],
                        S.Seconds/Before,Route[J+1].Seconds/After);
                    if (Loads[J].Size()>StrideComfort) return false;
                    Swap(S.Acceleration,Loads[J]);
                    const bool Ok=Balance(S,Centers[J],S.Swing);
                    Swap(S.Acceleration,Loads[J]);
                    return Ok;
                };
                for (int Sweep=0;Sweep<10;++Sweep)
                {
                    bool Changed=false;
                    for (int I=1;I+1<Route.Num();++I)
                    {
                        const int J=Sweep%2 ? Route.Num()-1-I : I;
                        auto& S=Route[J];
                        const double A=Ceiling[J],B=Ceiling[J+1];
                        if (Fits(J,A,B)) continue;
                        Changed=true;
                        if (Sweep>=6)
                        {
                            Ceiling[J]=Rate[J];
                            Ceiling[J+1]=Rate[J+1];
                            continue;
                        }
                        double LowA=Rate[J],LowB=Rate[J+1];
                        // Match tangential velocity first. Reducing just
                        // one side avoids making an entire swing slower.
                        const FVector V=(Centers[J]-Centers[J-1])*(A/S.Seconds);
                        const FVector W=(Centers[J+1]-Centers[J])*(B/Route[J+1].Seconds);
                        if (V.SizeSquared()>W.SizeSquared())
                        {
                            const double Match=FMath::Max(LowA,A*(V|W)/V.SizeSquared());
                            if (Fits(J,Match,B)) { LowA=Match; LowB=B; }
                        }
                        else if (W.SizeSquared()>0.)
                        {
                            const double Match=FMath::Max(LowB,B*(V|W)/W.SizeSquared());
                            if (Fits(J,A,Match)) { LowA=A; LowB=Match; }
                        }
                        double Lo=0.,Hi=1.;
                        for (int Iter=0;Iter<7;++Iter)
                        {
                            const double T=.5*(Lo+Hi);
                            if (Fits(J,FMath::Lerp(LowA,A,T),FMath::Lerp(LowB,B,T))) Lo=T;
                            else Hi=T;
                        }
                        Ceiling[J]=FMath::Lerp(LowA,A,Lo);
                        Ceiling[J+1]=FMath::Lerp(LowB,B,Lo);
                    }
                    if (Changed && Sweep==9 && Tempo>1.)
                    {
                        // A late correction at one joint used to discard
                        // the speed gains of an entire multi-metre window.
                        // Restore the connected unsafe intervals only.
                        int J=1;
                        while (J+1<Route.Num())
                        {
                            auto& S=Route[J];
                            if (Ceiling[J]==Rate[J] && Ceiling[J+1]==Rate[J+1])
                            {
                                Loads[J++]=S.Acceleration;
                                continue;
                            }
                            if (Fits(J,Ceiling[J],Ceiling[J+1])) { ++J; continue; }
                            Ceiling[J]=Rate[J];
                            Ceiling[J+1]=Rate[J+1];
                            J=FMath::Max(1,J-1);
                        }
                        Changed=false;
                    }
                    if (!Changed)
                    {
                        UE_LOG(LogTemp,Verbose,TEXT("Scatter speed recovery in %d sweeps"),Sweep+1);
                        for (int J=1;J+1<Route.Num();++J) Route[J].Acceleration=Loads[J];
                        Rate=MoveTemp(Ceiling);
                        break;
                    }
                }
            }
            if (Grade && RequestedPace!=1)
            {
                // Filter short acceleration reversals. Smooth the clock,
                // never the already fitted contacts. Restore the feasible
                // rates locally wherever the new inertial load fails.
                TArray<double> Filtered=Rate;
                TArray<FVector> Loads;
                Loads.SetNumUninitialized(Route.Num());
                for (int J=1;J<Route.Num();++J)
                {
                    double Sum=0.,Weight=0.;
                    const double Window=ScatteredRoute ? .04 : .125;
                    const int RadiusSamples=FMath::Clamp(FMath::RoundToInt(Window*Rate[J]/Route[J].Seconds),3,54);
                    for (int I=FMath::Max(1,J-RadiusSamples);I<=FMath::Min(Route.Num()-1,J+RadiusSamples);++I)
                    {
                        const double W=RadiusSamples+1-FMath::Abs(I-J);
                        Sum+=W*Rate[I];
                        Weight+=W;
                    }
                    Filtered[J]=FMath::Min(Rate[J],Sum/Weight);
                }
                for (int Iter=0;Iter<16;++Iter)
                {
                    bool Valid=true;
                    for (int J=1;J+1<Route.Num();++J)
                    {
                        auto& S=Route[J];
                        if (Filtered[J]==Rate[J] && Filtered[J+1]==Rate[J+1])
                        {
                            Loads[J]=S.Acceleration;
                            continue;
                        }
                        Loads[J]=GaitDrive::Acceleration(Centers[J-1],Centers[J],Centers[J+1],
                            S.Seconds/Filtered[J],Route[J+1].Seconds/Filtered[J+1]);
                        Swap(S.Acceleration,Loads[J]);
                        const bool Ok=S.Acceleration.Size()<=StrideComfort && Balance(S,Centers[J],S.Swing);
                        Swap(S.Acceleration,Loads[J]);
                        if (!Ok)
                        {
                            Valid=false;
                            // Avoid creating a clock discontinuity at the
                            // limit by fading back over neighbouring poses.
                            for (int I=FMath::Max(1,J-20);I<=FMath::Min(Route.Num()-1,J+21);++I)
                                Filtered[I]=FMath::Lerp(Filtered[I],Rate[I],Smooth(1.-FMath::Max(0.,FMath::Abs(I-J-.5)-.5)/20.));
                        }
                    }
                    if (Valid)
                    {
                        for (int J=1;J+1<Route.Num();++J) Route[J].Acceleration=Loads[J];
                        Rate=MoveTemp(Filtered);
                        break;
                    }
                }
            }
            for (int J=1;J<Route.Num();++J) Route[J].Seconds/=Rate[J];
            return Balance(Route.Last(),Center(Route.Last()),-1);
        }
    }
    return false;
}

// Scan from the predicted body position. The ray supplies a candidate
// normal only: every claw must subsequently find its own load-bearing patch.
bool FPlan::SelectFace(double Step,bool SeekClimb)
{
    const auto& S=Route[0];
    const FVector Delta=Intent.GetLocation()-S.Body.GetLocation();
    const FVector Direction=Delta.GetSafeNormal();
    const FVector Origin=Center(S)+Delta.GetClampedToMaxSize(Step);
    const FVector Up=S.Up();
    TArray<FVector> Candidates;
    for (int X=-1; X<=1; ++X)
    for (int Y=-1; Y<=1; ++Y)
    for (int Z=-1; Z<=1; ++Z)
    {
        if (!X && !Y && !Z) continue;
        const FVector Ray=S.Body.GetRotation().RotateVector(FVector(X,Y,Z).GetSafeNormal());
        FAnchor Hit;
        if (!Probe(Origin,Origin+Ray*210.,Hit) || (Hit.Normal|Up)<-.999 ||
            Candidates.ContainsByPredicate([&](FVector N){ return (N|Hit.Normal)>.999; })) continue;
        Candidates.Add(Hit.Normal);
    }
    struct FFace { double Cost; FVector Normal; };
    TArray<FFace> Faces;
    for (const FVector& N:Candidates)
    {
        if (SeekClimb && N.Z>.85) continue;
        FAnchor Face;
        if (!Probe(Origin,Origin-N*155.,Face) || (Face.Normal|N)<.995) continue;
        const double Clearance=(Origin-Face.Point)|N;
        if (Clearance<65.) continue;
        // Prefer travel tangent to a surface, with working room for
        // retraction. Hysteresis avoids switching faces at every corner.
        const double Cost=FMath::Abs(Clearance-105.)+40.*FMath::Abs(N|Direction)+5.*(1.-(N|Up));
        Faces.Add({Cost,N});
    }
    Faces.Sort([](const FFace& A,const FFace& B){ return A.Cost<B.Cost; });
    for (const auto& Face:Faces)
    {
        if (Surface(Intent.GetLocation(),Face.Normal,Step)) return true;
    }
    return false;
}

bool FPlan::NeedsExchange(FVector Up,FVector Normal) const
{
    const auto* Setting=Field<FDoubleProperty>(Host.Get(),"MaxStepAngle");
    const double Degrees=Setting ? Setting->GetPropertyValue_InContainer(Host.Get()) : 70.;
    const double Phi=FMath::IsFinite(Degrees) ? FMath::Clamp(Degrees,0.,90.) : 70.;
    return (Up|Normal)<FMath::Cos(FMath::DegreesToRadians(Phi))-1.e-8;
}

bool FPlan::Surface(FVector Destination,FVector Normal,double Step)
{
    const auto& S=Route[0];
    const FVector Up=S.Up();
    const FVector Delta=Destination-S.Body.GetLocation();
    if ((Up|Normal)<-.999) return false; // route an inversion through a side face
    const bool Exchange=NeedsExchange(Up,Normal);
    const bool Along=(Up|Normal)>.999999 && !Delta.IsNearlyZero();
    if (Along && !Exchange && S.SupportNormal.IsZero() && Up.Z>.99999 &&
        Cruise(Delta.GetSafeNormal(),Delta.Size(),Scalar(Owner.Get(),"TravelLimit"),IndexOf(Owner.Get(),"Pace")))
        return true;
    if (Exchange || !Route[0].SupportNormal.IsZero() || (Along && Up.Z<.99999))
        return FaceStride(Along ? Delta : Delta.GetClampedToMaxSize(Step),Normal,Exchange);
    Corner=(Up|Normal)<.99;
    Spatial=Corner || Up.Z<.99;
    const FQuat Turn=FQuat::FindBetweenNormals(Up,Normal);
    End=Route[0].Body;
    End.SetRotation((Turn*Route[0].Body.GetRotation()).GetNormalized());
    End.AddToTranslation(Delta.GetClampedToMaxSize(Step));
    const FVector CenterGoal=Center(Route[0])+End.GetLocation()-Route[0].Body.GetLocation();
    for (int K=0; K<4; ++K)
    {
        const auto& A=Route[0].Feet[K];
        const FVector RadiusVector=(Roots[2*K]*End).GetLocation()-End.GetLocation();
        const FVector Tangent=FVector::VectorPlaneProject(RadiusVector,Normal).GetSafeNormal();
        bool Found=false;
        for (double Reach:{108.,95.,82.,70.})
        {
            const FVector Ray=CenterGoal+Tangent*Reach;
            FAnchor Hit;
            if (!Probe(Ray,Ray-Normal*155.,Hit) || (Hit.Normal|Normal)<.995 ||
                (Hit.Point-Ray).Size()<65.) continue;
            if (!Plant(A,Hit,16.)) continue;
            if (!Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],Ignore())) continue;
            Goals[K]=Hit;
            Found=true;
            break;
        }
        if (!Found) return false;
    }
    return true;
}

bool FPlan::AddPhase(int Foot,const FTransform& Destination,int Count,double Duration,
    TConstArrayView<GaitTerrain::FKnot> Segment)
{
    const bool Coupled=Segment.Num()==2;
    const int Base=Route.Num()-1;
    if (Route[Base].Repeated(Foot)) return false;
    const FTransform Origin=Route[Base].Body;
    // SceneComponent ignores a translation below its equality tolerance.
    // For a short settling shift choose a cubic ease with larger first and
    // last increments. Both curves still have zero endpoint velocity.
    const bool Short=Foot<0 && (Destination.GetLocation()-Origin.GetLocation()).GetAbsMax()<2.;
    // Смена плеча веса навершия требует времени даже при нулевой
    // скорости кисти. Выделить ей начало фазы, вместо растяжения всех
    // соседних отрезков над гранью. Корпус идёт по той же кривой времени.
    const bool Shoulder=Coupled && FootDrive && Vault && !ScatteredRoute && Count>=24 &&
        (Foot>=0 ? !Route[Base].Feet[Foot].Grip && !Goals[Foot].Grip : Base>0);
    const double Entry=Shoulder ? FMath::Min(.17,.14/Duration) : 0.;
    Route.AddDefaulted(Count);
    auto BuildPose=[&](int J)
    {
        auto& S=Route[Base+J];
        const auto& A=Route[Base];
        const double U=Shoulder ? double(J-1)/(Count-1.) : 0.;
        const double T=Shoulder ? FMath::Lerp(Entry,1.,U) : double(J)/Count;
        const double W=Short ? T*T*(3.-2.*T) : T*T*T*(10.+T*(-15.+6.*T));
        S.Seconds=Shoulder ? Duration*(J==1 ? Entry : (1.-Entry)/(Count-1.)) : Duration/Count;
        S.AdaptiveLoads=!GradeAxis.IsZero();
        if (Coupled)
        {
            FVector C;
            double Angle;
            Segment[1].Evaluate(Segment[0],T,C,Angle);
            if (Segment[1].LowerAt>0.)
                C.Z=FMath::Lerp(Segment[0].Center.Z,Segment[1].Center.Z,
                    Smooth((T-Segment[1].LowerAt)/(1.-Segment[1].LowerAt)));
            S.Body=Route[0].Body;
            const FVector Axis=FVector::UpVector^(GradeAxis.IsZero() ?
                (Destination.GetLocation()-S.Body.GetLocation()).GetSafeNormal2D() : GradeAxis);
            if (!GradeAxis.IsZero())
            {
                const FVector StartUp=S.Body.GetRotation().GetAxisZ();
                Angle-=FMath::Atan2(-(StartUp|GradeAxis),StartUp.Z);
            }
            const double Roll=FMath::Lerp(Segment[0].Roll,Segment[1].Roll,W);
            const FVector Forward=Axis^FVector::UpVector;
            const double Yaw=FMath::Lerp(Segment[0].Yaw,Segment[1].Yaw,W);
            Orient(S,FQuat(FVector::UpVector,Yaw)*FQuat(Axis,-Angle)*FQuat(Forward,Roll)*S.Body.GetRotation(),C);
        }
        else if (Foot>=0 && !Spatial) S.Body=Origin;
        else S.Body.Blend(Origin,Destination,W);
        S.Swing=J==Count ? -1 : Foot;
        S.LastLanding=J==Count && Foot>=0 ? Foot : A.LastLanding;
        S.LastPartner=J==Count && Foot>=0 ? -1 : A.LastPartner;
        S.OpenBeforeLoad=Foot>=0 && J==FMath::CeilToInt(.85*Count);
        S.MidSwing=Foot>=0 && J==Count/2;
        S.InCurl=Foot>=0 && T>=.25 && T<=.5;
        for (int K=0; K<4; ++K)
        {
            S.Feet[K]=A.Feet[K];
            if (K==Foot)
            {
                if (J==Count) S.Feet[K]=Goals[K];
                else
                {
                    auto& P=S.Feet[K];
                    const auto& B=Goals[K];
                    // Withdraw along the old normal, insert along the new one.
                    // Keep both ends of a corner transfer outside the solid.
                    const double Arc=16.*T*T*(1.-T)*(1.-T);
                    const auto& Old=A.Feet[K];
                    const FVector N=FMath::Lerp(Old.Normal,B.Normal,W).GetSafeNormal();
                    P.Tripod=false;
                    P.Contoured=Old.Contoured || B.Contoured;
                    P.Offset=FVector::ZeroVector;
                    P.Grip=0.;
                    P.Normal=N;
                    double PoseBlend=W;
                    if (Opening)
                    {
                        // Unload and withdraw before turning the end link.
                        // Finish spreading before the vertical descent.
                        PoseBlend=Progress(FMath::Clamp((T-.25)*2.,0.,1.));
                        const double Rise=Progress(FMath::Min(T*4.,1.));
                        const double Fall=Progress(FMath::Max(0.,T*4.-3.));
                        const FVector From=Old.Head(),To=B.Head();
                        const double Apex=FMath::Max(From.Z,To.Z)+13.;
                        P.Point=FMath::Lerp(From,To,PoseBlend);
                        P.Point.Z=From.Z+(Apex-From.Z)*Rise-(Apex-To.Z)*Fall;
                    }
                    else if (Vault || SearchPass)
                    {
                        const FVector From=Old.Head(),To=B.Head();
                        const double Apex=FMath::Max(From.Z,To.Z)+8.+CrossHeight;
                        // Снимок Bake не обращается к игровому миру на рабочем потоке.
                        const bool Soft=Coupled && FootDrive;
                        // У раздельных площадок LowerAt согласован с общей
                        // длиной трёх отрезков ещё в момент выбора захвата.
                        auto Part=[Round=Soft && !ScatteredRoute](double D) { return Round ? FMath::Sqrt(D) : D; };
                        const double Rise=Part(Apex-From.Z),Fall=Part(Apex-To.Z);
                        const double Length=Rise+Part((To-From).Size2D())+Fall;
                        const double Lift=Rise/Length,Lower=Fall/Length;
                        auto Ease=[Soft](double X){ return Soft ? WristPhase(X) : Progress(FMath::Clamp(X,0.,1.)); };
                        const double Travel=1.-Lift-Lower;
                        if (Travel<=UE_SMALL_NUMBER) return false;
                        // На открытой грани можно начинать вынос на подъёме
                        // и тормозить уже на спуске. Пока коготь внедрён,
                        // горизонтального хода нет. На раздельных площадках
                        // сохранить согласованную с корпусом точку LowerAt.
                        const bool Round=Soft && !ScatteredRoute && !Old.Grip && !B.Grip;
                        const double Lead=Round ? .45*FMath::Min(Lift,Travel) : 0.;
                        const double Tail=Round ? .45*FMath::Min(Lower,Travel) : 0.;
                        const double Phase=Shoulder ? U : T;
                        const double Across=Ease((Phase-Lift+Lead)/(Travel+Lead+Tail));
                        // Turn the whole mount while clear of both edges.
                        // Finish before the last quarter of horizontal
                        // travel even when a tall descent follows.
                        PoseBlend=Ease((Phase-Lift)/(.75*Travel));
                        S.InCurl=PoseBlend>=.25 && PoseBlend<=.55;
                        const int Begin=Shoulder ? 1 : 0;
                        S.MidSwing=J==Begin+FMath::RoundToInt((Count-Begin)*(Lift+.33*Travel));
                        S.OpenBeforeLoad=J==Begin+FMath::CeilToInt((Count-Begin)*(Lift+.75*Travel));
                        P.Normal=FMath::Lerp(Old.Normal,B.Normal,PoseBlend).GetSafeNormal();
                        P.Point=FMath::Lerp(From,To,Across);
                        P.Point.Z=From.Z+(Apex-From.Z)*Ease(Phase/Lift)-(Apex-To.Z)*Ease((Phase-1.+Lower)/Lower);
                        // An embedded claw stays in its own puncture only
                        // during the vertical extraction or insertion.
                        P.Grip=T<Lift ? Old.Grip : T>1.-Lower ? B.Grip : 0.;
                        if (P.Grip>0.) P.Offset=-P.Normal*.8;
                    }
                    else if (Old.Grip>0. || B.Grip>0.)
                    {
                        // Extract and insert along the normal. While any part
                        // is embedded neither the spread nor the roll changes.
                        PoseBlend=Progress(FMath::Clamp((T-.15)/.7,0.,1.));
                        const double Lift=Progress(FMath::Clamp(FMath::Min(T,1.-T)/.15,0.,1.));
                        const FVector Axis=FMath::Lerp(Old.Normal,B.Normal,PoseBlend).GetSafeNormal();
                        P.Point=FMath::Lerp(Old.Head(),B.Head(),PoseBlend)+Axis*(2.*Lift+Arc*(Corner ? 18. : 6.));
                        if (Corner)
                        {
                            // On an oblique inside corner an outer toe can
                            // reach the next face before the eye turns. Bias
                            // the arc away from both planes while withdrawn.
                            auto Margin=[](const FAnchor& Wall,FVector Eye)
                            {
                                if (Wall.Normal.GetAbsMax()>.999) return 0.;
                                return FMath::Clamp(32.-((Eye-Wall.Point)|Wall.Normal),0.,15.);
                            };
                            P.Point+=Lift*(B.Normal*Margin(B,Old.Head())*(1.-PoseBlend)+
                                Old.Normal*Margin(Old,B.Head())*PoseBlend);
                        }
                        P.Normal=Axis;
                        P.Grip=T<.15 ? Old.Grip : T>.85 ? B.Grip : 0.;
                        P.Offset=P.Grip>0. ? -Axis*.8 : FVector::ZeroVector;
                    }
                    else P.Point=FMath::Lerp(Old.Head(),B.Head(),W)+N*(Arc*(Corner ? 18. : 6.));
                    P.Rotation=FQuat::Slerp(P.Rotation,B.Rotation,PoseBlend);
                    const double Spread=(Opening || Old.Grip>0. || B.Grip>0.) ? PoseBlend :
                        (Vault || SearchPass) ? Smooth(PoseBlend) : Smooth((T-.1)/.65);
                    P.Angles=FMath::Lerp(P.Angles,B.Angles,Spread);
                    if (Vault || SearchPass)
                        GaitClaws::Curl(P.Angles,PoseBlend,P.Point.Z-FMath::Max(Old.Head().Z,B.Head().Z),LidScale,0.);
                    else if (Spatial && (Old.Grip>0. || B.Grip>0.))
                        GaitClaws::Curl(P.Angles,PoseBlend,6.*Arc,LidScale,0.);
                    else if (!Opening && Old.Grip==0. && B.Grip==0.)
                        GaitClaws::Curl(P.Angles,T,6.*Arc,LidScale,0.);
                }
            }
        }
        if (!Coupled && (!Balance(S,Center(S),Foot) ||
            (Foot>=0 && J==Count && !Balance(S,Center(S),-1)))) return false;
        for (int I=0; I<8; ++I)
        {
            const auto& Seed=A.Points[I];
            if (I%2 || (!Coupled && !Spatial && Foot>=0 && I/2!=Foot))
            {
                S.Points[I]=Seed;
                S.Last[I]=A.Last[I];
                continue;
            }
            const auto& P=S.Feet[I/2];
            const auto Frame=Roots[I]*S.Body;
            S.Last[I]=(Frame.GetRotation().Inverse()*P.Rotation).GetNormalized();
            const FVector Terminal=S.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
            const FVector Shift=Seed.Last()-Frame.InverseTransformPosition(P.Head());
            FVector LiftAxis=S.Body.GetRotation().GetAxisZ();
            if (Independent && !GradeAxis.IsZero())
            {
                // When the foot passes under its socket, projecting just
                // "up" onto the arch plane can flip the bow by 180 degrees.
                // Bias to the fixed socket side, including during transfer.
                const FVector Out=FVector::VectorPlaneProject(Frame.GetLocation()-Center(S),LiftAxis);
                LiftAxis+=Out.GetSafeNormal()*.95;
            }
            const FVector Up=Frame.InverseTransformVectorNoScale(LiftAxis);
            double Pulse=Coupled && I/2==Foot ? 16.*FMath::Square(T*(1.-T)) : 0.;
            if (Independent && Coupled)
            {
                const double Load=FMath::Lerp(Segment[0].Shares[I/2],Segment[1].Shares[I/2],W);
                const double Reach=(Frame.GetLocation()-P.Head()).Size();
                const double Speed=(Segment[1].Center-Segment[0].Center).Size()/Duration;
                Pulse*=.8+.2*Smooth(Speed/45.);
                Pulse+=.7*(Load-.25)+.25*FMath::Clamp((140.-Reach)/55.,-1.,1.);
            }
            if (!Arch(Seed,Shift,Terminal,Up,Limits[I],(Vault || Opening) && Base>0 ? 1. : W,Pulse,S.Points[I],ScatteredRoute))
            {
                if (Vault) UE_LOG(LogTemp,Warning,TEXT("Terrain arch slot %d at %s, head %s"),I,*Center(S).ToString(),*P.Head().ToString());
                return false;
            }
        }
        return true;
    };
    if ((Coupled || Spatial) && Count>=64)
    {
        // All samples in a phase use the same immutable entry stance.
        TArray<uint8,TInlineAllocator<480>> Built;
        Built.SetNumUninitialized(Count);
        ParallelFor(TEXT("BeholderPhase"),Count,24,[&](int I){ Built[I]=BuildPose(I+1); });
        if (!Built.Contains(0)) return true;
    }
    else
    {
        int J=1;
        while (J<=Count && BuildPose(J)) ++J;
        if (J>Count) return true;
    }
    Route.SetNum(Base+1,EAllowShrinking::No);
    return false;
}

bool FPlan::Build(double Seconds)
{
    const FTransform Start=Route[0].Body;
    const FVector Forward=-End.GetRotation().GetAxisZ();
    bool Used[4]={};
    // Re-evaluate each support triangle after the preceding independent landing.
    for (int Step=0; Step<4; ++Step)
    {
        const auto& A=Route.Last();
        FTransform Next;
        Next.Blend(Start,End,(Step+.5)/4.);
        double Best=BIG_NUMBER;
        FTransform Shift;
        int Foot=-1;
        for (int K=0; K<4; ++K)
        {
            if (Used[K] || A.Repeated(K)) continue;
            FVector Total=FVector::ZeroVector;
            for (int L=0; L<4; ++L) if (L!=K) Total+=A.Feet[L].Point;
            const FVector Desired=(Shell*Next).GetLocation();
            FVector Toward=Total/3.-Desired;
            Toward.Z=0;
            for (double F:{0.,.10,.20,.30,.45,.6,.8})
            {
                const FVector Offset=Toward*F;
                if (Offset.Size()>34. || !Balance(A,Desired+Offset,K)) continue;
                const double Priority=Corner ? -((A.Feet[K].Point-Center(A))|Forward) : 0.;
                const double Score=Priority+Offset.Size()+.25*(Desired+Offset-Center(A)).Size()
                    -.08*(A.Feet[K].Point-Desired).Size();
                if (Score<Best)
                {
                    Best=Score;
                    Shift=Next;
                    Shift.AddToTranslation(Offset);
                    Foot=K;
                }
                break;
            }
        }
        if (Foot<0) return false;
        Used[Foot]=true;
        const double Travel=(Goals[Foot].Head()-A.Feet[Foot].Head()).Size();
        const double Transfer=FMath::Max(Seconds,(Shift.GetLocation()-A.Body.GetLocation()).Size()/45.);
        // Keep turning through the reach. Rotate about the shell, preserving
        // the validated support triangle and every loaded world position.
        FTransform Entry=Shift,Exit=Shift;
        if (Spatial)
        {
            const auto Pivot=(Shell*Shift).GetLocation();
            auto Rotate=[&](FTransform& Pose,double Alpha)
            {
                Pose.SetRotation(FQuat::Slerp(Start.GetRotation(),End.GetRotation(),Alpha));
                Pose.AddToTranslation(Pivot-(Shell*Pose).GetLocation());
            };
            Rotate(Entry,(Step+.23)/4.);
            Rotate(Exit,(Step+.77)/4.);
            // Carry the shell along a wall during the reach as well as
            // during handoff. At corners only rotate about the tested pivot.
            if (!Corner)
            {
                const FVector Along=(End.GetLocation()-Start.GetLocation())*(.27/4.);
                Entry.AddToTranslation(-Along);
                Exit.AddToTranslation(Along);
            }
        }
        if (!AddPhase(-1,Entry,32,Spatial ? FMath::Max(.38,Transfer*.60) : Transfer)) return false;
        if (!AddPhase(Foot,Exit,96,Spatial ? FMath::Max(Seconds,Travel/85.) :
            FMath::Max(Seconds*2.,Travel/48.))) return false;
    }
    if (!AddPhase(-1,End,32,Seconds)) return false;
    if (Tempo>1.) return SettleClock();
    return true;
}

bool FPlan::SpreadClaws()
{
    End=Route[0].Body;
    for (int K=0;K<4;++K)
    {
        const auto& A=Route[0].Feet[K];
        Goals[K]=A;
        if (!Plant(A,Goals[K],20.)) return false;
    }
    Opening=Flow=Narrow=true;
    Pace=1;
    Route.Reserve(545);
    return Build(.45);
}

bool FPlan::ClawsClear(const FAnchor& A,const FAnchor& B) const
{
    using namespace GaitClaws;
    const FVector From=A.Head(),To=B.Head();
    auto* World=Host->GetWorld();
    const auto Limit=FCollisionShape::MakeSphere(LidRadius*LidScale+Clearance);
    if (World->OverlapBlockingTestByChannel(To,FQuat::Identity,ECC_Visibility,Limit,ContactQuery)) return false;
    const bool Still=From.Equals(To,.00001) && A.Angles==B.Angles && A.Rotation.Equals(B.Rotation,.000001);
    if (!Still && World->SweepTestByChannel(From,To,FQuat::Identity,ECC_Visibility,Limit,ContactQuery)) return false;
    for (int I=0;I<3;++I)
    {
        const FVector Q=To+B.Rotation.RotateVector(Tip(I,B.Angles[I],LidScale));
        // The last 8 mm may enter only the intended pierced patch.
        const FVector V=Q+B.Normal*(B.Grip>0. ? .81 : .01);
        if (!Still)
        {
            const FVector P=From+A.Rotation.RotateVector(Tip(I,A.Angles[I],LidScale));
            const FVector U=P+A.Normal*(A.Grip>0. ? .81 : .01);
            if (World->LineTraceTestByChannel(U,V,ECC_Visibility,ContactQuery)) return false;
        }
        if (World->LineTraceTestByChannel(To,V,ECC_Visibility,ContactQuery)) return false;
        if (A.Contoured || B.Contoured)
        {
            FVector Corners[4]={V};
            for (int J=1;J<4;++J)
            {
                Corners[J]=To+B.Rotation.RotateVector(Vertex(I,J,B.Angles[I],LidScale))+B.Normal*.01;
                for (int L=0;L<J;++L)
                    if (World->LineTraceTestByChannel(Corners[L],Corners[J],ECC_Visibility,ContactQuery)) return false;
                if (!Still)
                {
                    const FVector U=From+A.Rotation.RotateVector(Vertex(I,J,A.Angles[I],LidScale))+A.Normal*.01;
                    if (World->LineTraceTestByChannel(U,Corners[J],ECC_Visibility,ContactQuery)) return false;
                }
            }
        }
    }
    return true;
}

bool FPlan::Incline(FSample& S,int Foot,double Degrees) const
{
    if (Degrees<=0. && S.SettlingFoot<0) return true;
    const FTransform Base=S.Body;
    const FVector Pivot=Center(S);
    // Compose in socket order, then compensate each chain only once.
    // The incoming weight also attenuates the next swing during compression.
    auto Tilt=[&](int K,double Angle)
    {
        if (Angle<=0.) return true;
        const FVector Socket=(Roots[2*K]*S.Body).GetLocation();
        const FQuat Q=S.Body.GetRotation();
        const FVector Axis=(Q.GetAxisZ()^(Socket-Pivot)).GetSafeNormal();
        if (Axis.IsZero()) return false;
        Orient(S,FQuat(Axis,FMath::DegreesToRadians(Angle))*Q,Pivot);
        return true;
    };
    if (!Tilt(S.SettlingFoot,S.SettlingDegrees) || !Tilt(Foot,Degrees*(1.-S.RecoveryWeight))) return false;
    S.SettlingFoot=INDEX_NONE;
    S.SettlingDegrees=S.RecoveryWeight=0.;
    for (int I=0;I<8;I+=2)
    {
        const FTransform Old=Roots[I]*Base,Frame=Roots[I]*S.Body;
        auto& P=S.Points[I];
        // Keep the first link fixed at the socket. Blend the inverse body
        // motion by arc length so zero-length links stay closed and the
        // terminal link recovers its full world orientation.
        double Arc[40]={};
        for (int J=2;J<=39;++J) Arc[J]=Arc[J-1]+(P[J]-P[J-1]).Size();
        if (Arc[39]<=UE_SMALL_NUMBER) return false;
        for (int J=2;J<=40;++J)
        {
            const double U=Arc[FMath::Min(J,39)]/Arc[39];
            const FVector Fixed=Frame.InverseTransformPosition(Old.TransformPosition(P[J]));
            P[J]=FMath::Lerp(P[J],Fixed,U*U*(3.-2.*U));
            if ((P[J]-P[J-1]).Size()>Limits[I]) return false;
        }
        S.Last[I]=(Frame.GetRotation().Inverse()*S.Feet[I/2].Rotation).GetNormalized();
    }
    return true;
}

// Monotone Hermite segments: 0, 65%, 90%, 100% at lift, halfway,
// final approach and touchdown. Continue down into the compression.
static double SwingWeight(double T,double EndSlope)
{
    if (T<.5) return FMath::CubicInterp(0.,0.,.65,.5,2.*T);
    if (T<.8) return FMath::CubicInterp(.65,.3,.9,.18,(T-.5)/.3);
    return FMath::CubicInterp(.9,.12,1.,EndSlope*.2,(T-.8)/.2);
}

// Use the existing transfer interval, borrowing at most the first half
// of the next swing. Never move that foot's touchdown to make room.
int FPlan::RecoveryEnd(int Land,double& Seconds) const
{
    double Available=0.;
    int J=Land+1;
    while (J<Route.Num() && Route[J].Swing<0 && Available<Seconds)
        Available+=Route[J++].Seconds;
    if (J<Route.Num() && Available<Seconds)
    {
        while (J<Route.Num() && Route[J].Swing>=0) Available+=.5*Route[J++].Seconds;
        if (J<Route.Num()) Available+=.5*Route[J].Seconds;
    }
    Seconds=FMath::Min(Seconds,Available);
    double T=0.;
    int Last=Land;
    while (Last+1<Route.Num() && T<Seconds) T+=Route[++Last].Seconds;
    return Last;
}

bool FPlan::Recover(FSample& S,int Foot,double Degrees,double Phase) const
{
    if (Phase>=1.) return true;
    // The initial quadratic has slope 0.5 in recovery time and reaches
    // 105% at 20%. Ease out to zero with zero velocity at both ends.
    const double Weight=Phase<.2 ? 1.05-.05*FMath::Square(1.-5.*Phase) :
        1.05*(1.-Smooth((Phase-.2)/.8));
    S.SettlingFoot=Foot;
    S.SettlingDegrees=FMath::Min(5.,Degrees*Weight);
    S.RecoveryWeight=Weight/1.05;
    return S.Swing>=0 || Incline(S,INDEX_NONE,0.);
}

bool FPlan::CarryLanding(const FPlan& Previous)
{
    if (Route.Num()<2 || Checked || Cursor) return false;
    const auto& Contact=Previous.Route[Previous.Handoff];
    double Duration=Previous.ExitRecovery;
    ArrivalEnd=RecoveryEnd(0,Duration);
    if (!ArrivalEnd || Duration<=0.) return false;
    Route[0]=Contact;
    double Time=0.;
    for (int J=1;J<ArrivalEnd;++J)
    {
        Time+=Route[J].Seconds;
        if (!Recover(Route[J],Contact.LastLanding,Previous.ExitLean,Time/Duration)) return false;
    }
    return true;
}

// Длинный переход иногда ещё проверяется в момент приёма веса.
// Входить в ожидание можно только из покоя. До первого отрыва есть
// проверенный ход на четырёх лапах; если его не хватает, у предыдущего
// плана остаётся собственная проверенная амортизация.
bool FPlan::PrepareEntry()
{
    if (!Vault || Checked+1==Route.Num() ||
        (Dynamics.Velocity.IsNearlyZero() && Dynamics.Omega.IsNearlyZero())) return true;
    while (EntryBrake<Checked && EntryBrake<ArrivalEnd)
    {
        const auto& S=Route[EntryBrake+1];
        if (S.Swing>=0 || S.Partner>=0 || S.Missing || !S.Upper.IsEmpty()) break;
        ++EntryBrake;
    }
    if (!EntryBrake || !PrepareDynamics(EntryBrake,true)) return false;
    GaitDynamics::FForces Hold;
    return Resolve(Route[EntryBrake],nullptr,{FVector::UpVector*GaitDynamics::Weight,FVector::ZeroVector},Hold);
}

bool FPlan::PreflightNext(FSweepBatch& Batch)
{
    if (!Checked && !TimedThrough && !LeanTrial.Landing && !ClockTask) AllowTransfers();
    Batch.Obstruction=nullptr;
    auto& Trial=LeanTrial;
    const int First=Checked+1;
    const int Foot=Route[First].Swing;
    if (!Checked && !FinalSpeed)
        if (const auto* Goal=SurfaceTarget(*this); Goal && Center(Route.Last()).Equals(Goal->Center,.1))
            FinalSpeed=GaitDynamics::FSpeed{Goal->Velocity,Goal->AngularVelocity};
    if (Assist)
    {
        if (!Clear(Route[Checked],Route[First],Batch)) return false;
        ++Checked;
        return true;
    }
    // Без поля на трёх захватах нагрузка переходит между диагоналями.
    // Не добавлять к этому повороту декоративный наклон и обратный рывок.
    if (!Trial.Landing && First>LeanThrough && Foot>=0 && !Opening && Route[Checked].Swing<0 &&
        StrideTimes.IsEmpty() && !IsTelekinesisSuppressed(Host.Get()))
    {
        // Use final sample times, including acceleration, turn and balance
        // dilation. Neither tick rate nor time spent planning affects lean.
        int Land=First;
        double Seconds=0.;
        while (Land<Route.Num() && Route[Land].Swing==Foot) Seconds+=Route[Land++].Seconds;
        if (Land>=Route.Num() || Route[Land].Swing>=0) return false;
        Seconds+=Route[Land].Seconds;
        const double Full=SwingLeanSeconds.GetValueOnGameThread();
        const double MaxDegrees=SwingLeanDegrees.GetValueOnGameThread();
        // У проходной точки нет неподвижного хвоста для погашения наклона.
        const bool Through=Land+1==Route.Num() && FinalSpeed && !FinalSpeed->Linear.IsNearlyZero();
        if (Seconds>0. && Full>0. && MaxDegrees>0. && !Through)
        {
            const double K=FMath::Min(Seconds/Full,1.);
            Trial.Degrees=FMath::Min(MaxDegrees,5.)*K*K*(3.-2.*K);
            Trial.Duration=Seconds;
            Trial.Landing=Land;
            Trial.Recovery=GradeAxis.IsZero() ? FMath::Min(.30,.5*Seconds) :
                FMath::Min(.46,.78*Seconds);
            // A rolling cycle can end exactly at touchdown. Preflight a
            // stationary return too, in case no next cycle is available.
            // Resolve the peak at one fifth of recovery even for the
            // shortest beats. Long returns get up to 15 transitions.
            const int Samples=5*FMath::Clamp(FMath::CeilToInt(Trial.Recovery/.1),1,3);
            Trial.Finish=Land+1==Route.Num() ? Land+Samples : RecoveryEnd(Land,Trial.Recovery);
            Trial.Poses.Reserve(Trial.Finish-First+1);
        }
    }
    if (!Trial.Landing)
    {
        // Disabled or exhausted swing lean still owes the incoming recovery.
        if (!Incline(Route[First],INDEX_NONE,0.) || !Clear(Route[Checked],Route[First],Batch)) return false;
        ++Checked;
        return true;
    }

    const int J=First+Trial.Poses.Num();
    const auto& Prev=Trial.Poses.IsEmpty() ? Route[Checked] : Trial.Poses.Last();
    const bool Stop=J>=Route.Num();
    auto& Pose=Trial.Poses.Add_GetRef(Stop ? Route.Last() : Route[J]);
    bool Valid;
    if (J<=Trial.Landing)
    {
        Trial.Elapsed+=Pose.Seconds;
        const double Slope=FMath::Min(1.,.5*Trial.Duration/Trial.Recovery);
        const double Weight=SwingWeight(Trial.Elapsed/Trial.Duration,Slope);
        Valid=Incline(Pose,Foot,Trial.Degrees*Weight);
        if (J==Trial.Landing) Trial.Elapsed=0.;
    }
    else
    {
        if (Stop)
        {
            Pose.Seconds=Trial.Recovery/(Trial.Finish-Trial.Landing);
            Pose.Acceleration=FVector::ZeroVector;
            if (J!=Trial.Finish) Pose.ExitVelocity=FVector::ZeroVector;
        }
        Trial.Elapsed+=Pose.Seconds;
        Valid=J==Trial.Finish || Recover(Pose,Foot,Trial.Degrees,Trial.Elapsed/Trial.Recovery);
        // The outgoing tilt alone must be safe before accepting this
        // amplitude. A later foot cannot fix an excessive residual turn.
        if (Valid && Pose.Swing>=0) Valid=Incline(Pose,INDEX_NONE,0.);
    }
    if (Valid && (!Stop || Balance(Pose,Center(Pose),-1)) && Clear(Prev,Pose,Batch,true))
    {
        if (J<Trial.Finish) return true;
        UE_LOG(LogTemp,Verbose,TEXT("Swing lean slot %d duration %.6f contact %.6f recovery %.6f attempt %d"),
            2*Foot,Trial.Duration,Trial.Degrees,Trial.Recovery,Trial.Attempt);
        if (Stop)
        {
            Handoff=Trial.Landing;
            ExitLean=Trial.Degrees;
            ExitRecovery=Trial.Recovery;
            Route.SetNum(J+1);
        }
        Checked=Stop ? J : Trial.Landing;
        while (Checked<J && Route[Checked+1].Swing<0) ++Checked;
        for (int I=First;I<=Checked;++I) Route[I]=MoveTemp(Trial.Poses[I-First]);
        // Keep the original chains for the overlap, not the fallback's
        // already deformed ones. Compensate the composed rotation once.
        double Time=0.;
        for (int I=Trial.Landing+1;I<J && Checked<J;++I)
        {
            Time+=Route[I].Seconds;
            if (I>Checked && !Recover(Route[I],Foot,Trial.Degrees,Time/Trial.Recovery)) return false;
        }
        LeanThrough=Trial.Landing;
        Trial={};
        return true;
    }
    // Retry from the same unmodified stance. Never slow a step to make
    // room for a secondary motion or splice different amplitudes mid-air.
    Trial.Poses.Reset();
    Trial.Elapsed=0.;
    Trial.Degrees*=.5;
    if (++Trial.Attempt==3)
    {
        LeanThrough=Trial.Landing;
        Trial={};
    }
    return true;
}

bool FPlan::Clear(const FSample& A,const FSample& B,FSweepBatch& Batch,bool Trial,bool Prechecked) const
{
    if (!B.Arrest && (A.Repeated(B.Swing) || A.Repeated(B.Partner)))
        return Batch.Block(TEXT("Повторный шаг одной лапой"));
    auto* Driver=Drivers[0].Get();
    if (!Driver) return false;
    for (int K=0;K<B.Count();++K)
    {
        auto& Tested=Batch.Tips[K];
        if (Tested && Tested->Matches(A.Foot(K)) && Tested->Matches(B.Foot(K))) continue;
        if (!ClawsClear(A.Foot(K),B.Foot(K)))
        {
            if (!Trial) UE_LOG(LogTemp,Warning,TEXT("Claw sweep refused slot %d at %s"),FSample::Slot(K),*B.Foot(K).Head().ToString());
            return Batch.Block(TEXT("нет зазора для века или когтя"),FSample::Slot(K));
        }
        const auto& Foot=B.Foot(K);
        Tested=FSweepBatch::FTipPose{Foot.Head(),Foot.Angles,Foot.Normal,Foot.Rotation,Foot.Grip>0.,Foot.Contoured};
    }
    const FVector Start=Center(A),EndCenter=Center(B);
    // The assist preflight walks an immutable route in order. Within one
    // game-thread batch the previous endpoint is already clear. Still feed
    // stationary limbs to the peer test against all moving ones.
    const bool Reuse=Assist && !Trial && RollPath.IsEmpty();
    const bool SameFrame=(Prechecked || Reuse) && Batch.LastChecked==&A && A.Body.Equals(B.Body,0.);
    Batch.LastChecked=nullptr;
    if (!RollPath.IsEmpty() || Directed)
    {
        if (!RollPath.IsEmpty() && !RollContact(B)) return Batch.Block(TEXT("Потерян контакт с дорожкой"));
        // The midpoint bound grows through the floor during tangent travel.
        // Sweep the actual sphere instead; keep the deck in the query.
        const double Distance=(EndCenter-Start).Size();
        auto* World=Driver->GetWorld();
        // После удара остаточный перенос бывает меньше точности sweep.
        // Проверить весь короткий отрезок охватывающим шаром. Запас на
        // округление радиуса при переходе FCollisionShape к float.
        const auto Ball=FCollisionShape::MakeSphere(Radius+.05);
        const bool Blocked=Distance<.001 ?
            World->OverlapAnyTestByObjectType((Start+EndCenter)*.5,FQuat::Identity,Filters[0],
                FCollisionShape::MakeSphere(Radius+.05001+.5*Distance),BoundsQuery) :
            World->OverlapAnyTestByObjectType(EndCenter,FQuat::Identity,Filters[0],Ball,BoundsQuery) ||
            World->SweepTestByObjectType(Start,EndCenter,FQuat::Identity,Filters[0],Ball,BoundsQuery);
        if (Blocked)
            return Batch.Block(TEXT("Препятствие на дорожке"));
    }
    else if (!SameFrame && Driver->GetWorld()->OverlapAnyTestByObjectType((Start+EndCenter)*.5,FQuat::Identity,Filters[0],
        FCollisionShape::MakeSphere(Radius+.05+.5*(Start-EndCenter).Size()),BoundsQuery))
        return Batch.Block(TEXT("Препятствие на пути корпуса"));
    auto& Before=Batch.Before;
    auto& After=Batch.After;
    auto& From=Batch.From;
    auto& To=Batch.To;
    auto& Pair=Batch.Pair;
    auto& IgnoreList=Batch.Ignored;
    Before.Reset(328);
    After.Reset(328);
    GaitFilm::FSweep Sweeps[8];
    for (int I=0; I<8; ++I)
    {
        auto* D=Drivers[I].Get();
        if (!D) return false;
        // Only within this uninterrupted commit: the preceding enclosing
        // sweep already covered its endpoint, which did not move.
        const auto FrameA=Roots[I]*A.Body, FrameB=Roots[I]*B.Body;
        const auto& P=B.Points[I];
        if (SameFrame && P==A.Points[I])
        {
            if (!Prechecked)
            {
                const int Base=Before.Num();
                for (const auto& Point:P) Before.Add(FrameB.TransformPosition(Point));
                After.Append(Before.GetData()+Base,P.Num());
                Sweeps[I].Build(Before.GetData()+Base,After.GetData()+Base,Widths[I],FrameB.GetScale3D().X);
            }
            continue;
        }
        // With both endpoints folded at the socket all tube lengths,
        // bends and angular changes are zero. Its eye still sweeps the
        // world, and the peer test still gets the complete 41-point pose.
        if ((I%2 || Assist || Directed) && P.Num()==41 && A.Points[I].Num()==41 &&
            !P.ContainsByPredicate([](const FVector& V){return !V.IsZero();}) &&
            !A.Points[I].ContainsByPredicate([](const FVector& V){return !V.IsZero();}))
        {
            const FVector U=FrameA.GetLocation(), V=FrameB.GetLocation();
            const auto Bound=FCollisionShape::MakeSphere(Eyes[I]+.06+.5*(U-V).Size());
            if (D->GetWorld()->OverlapAnyTestByObjectType((U+V)*.5,FQuat::Identity,Filters[I],Bound,BoundsQuery))
            {
                From.Init(U,41);
                To.Init(V,41);
                if (IgnoreList.IsEmpty()) IgnoreList=Ignore();
                if (!Math::GaitWorldFree(D,From,To,Tubes[I],Eyes[I],Types[I],IgnoreList))
                    return Batch.Block(TEXT("препятствие у крепления"),I);
            }
            if (!Prechecked) for (int J=0;J<41;++J) { Before.Add(U); After.Add(V); }
            continue;
        }
        bool Safe=Prechecked;
        double Turn=0;
        if (!Prechecked) GaitFilm::Evaluate(A.Points[I],P,Widths[I],Safe,Turn,Pair,true);
        if (!Safe)
        {
            if (!Trial) UE_LOG(LogTemp,Warning,TEXT("Surface self slot %d swing %d center %s link %s to %s"),
                I,B.Swing,*EndCenter.ToString(),*A.Points[I].Last().ToString(),*P.Last().ToString());
            return Batch.Block(TEXT("пересечение секций"),I);
        }
        From.Reset(41);
        To.Reset(41);
        FVector PreviousAxis=FVector::ZeroVector;
        for (int J=0; J<41; ++J)
        {
            if (!Prechecked && J>0)
            {
                // Как при публикации, короткая ненулевая секция задаёт ось.
                const auto Link=P[J]-P[J-1];
                const double Length=Link.Size();
                const auto Axis=Length>0. ? Link/Length : FVector::ZeroVector;
                if (!PreviousAxis.IsZero() && !Axis.IsZero() && FMath::RadiansToDegrees(FMath::Acos(PreviousAxis|Axis))>Bends[I])
                {
                    if (!Trial) UE_LOG(LogTemp,Warning,TEXT("Surface bend refused slot %d at link %d"),I,J);
                    return Batch.Block(TEXT("превышен угол изгиба"),I);
                }
                PreviousAxis=Axis;
            }
            From.Add(FrameA.TransformPosition(A.Points[I][J]));
            To.Add(FrameB.TransformPosition(P[J]));
        }
        // One empty object-query box proves all 40 swept capsules and
        // the eye sphere empty. Any overlap retains the exact narrow phase.
        Sweeps[I].Build(From.GetData(),To.GetData(),Widths[I],FrameA.GetScale3D().X);
        FBox Parts[5]={FBox(ForceInit),FBox(ForceInit),FBox(ForceInit),FBox(ForceInit),FBox(ForceInit)};
        for (int J=0;J<=40;++J)
        {
            const int K=FMath::Min(40,J+1);
            const double Motion=FMath::Max((To[J]-From[J]).Size(),(To[K]-From[K]).Size());
            const FVector Pad((J==40 ? Eyes[I] : Sweeps[I].Link[J])+.06+.5*Motion);
            const FVector U=(From[J]+To[J])*.5,V=(From[K]+To[K])*.5;
            Parts[J/10]+=U.ComponentMin(V)-Pad;
            Parts[J/10]+=U.ComponentMax(V)+Pad;
        }
        FBox Bounds=Parts[0];
        for (int J=1;J<5;++J) Bounds+=Parts[J];
        auto Overlaps=[&](const FBox& Box)
        {
            return D->GetWorld()->OverlapAnyTestByObjectType(Box.GetCenter(),FQuat::Identity,Filters[I],
                FCollisionShape::MakeBox(Box.GetExtent()),BoundsQuery);
        };
        // Separate the large eye and four spans before falling back to
        // the capsule tests, particularly along a sloping floor.
        if (Overlaps(Bounds))
        {
            // Keep the same enclosing midpoint capsules as GaitWorldFree.
            // Only test groups whose own box overlaps, reuse the host
            // exclusion filter and stop at the first blocking object.
            for (int Part=0;Part<5;++Part)
            {
                if (!Overlaps(Parts[Part])) continue;
                for (int J=Part*10;J<FMath::Min(41,Part*10+10);++J)
                {
                    const int K=FMath::Min(J+1,40);
                    if (J<40 && From[J]==From[K] && To[J]==To[K]) continue;
                    const double RadiusHere=(J==40 ? Eyes[I] : Sweeps[I].Link[J])+.05;
                    const double Drift=.5*FMath::Max((From[J]-To[J]).Size(),(From[K]-To[K]).Size());
                    auto BlockedSpan=[&](auto&& Self,double T,double Half,int Depth)->bool
                    {
                        const auto U=FMath::Lerp(From[J],To[J],T),V=FMath::Lerp(From[K],To[K],T);
                        const double R=RadiusHere+2.*Half*Drift;
                        const auto Shape=J==40 ? FCollisionShape::MakeSphere(R) :
                            FCollisionShape::MakeCapsule(R,R+.5*(V-U).Size());
                        const FQuat Q=J==40 || U==V ? FQuat::Identity : FRotationMatrix::MakeFromZ(V-U).ToQuat();
                        if (!D->GetWorld()->OverlapAnyTestByObjectType((U+V)*.5,Q,Filters[I],Shape,BoundsQuery)) return false;
                        if (!Depth || Half*Drift<.00001) return true;
                        Half*=.5;
                        return Self(Self,T-Half,Half,Depth-1) || Self(Self,T+Half,Half,Depth-1);
                    };
                    // При длинном взмахе охватывающая капсула может войти
                    // в пол из-за горизонтального хода. Проверить обе половины
                    // с тем же физическим радиусом и меньшей добавкой за ход.
                    const bool ReachSwing=!ReachAxis.IsZero() &&
                        ((A.Swing>=0 && FSample::Slot(A.Swing)==I) || (B.Swing>=0 && FSample::Slot(B.Swing)==I));
                    if (BlockedSpan(BlockedSpan,.5,.5,(Emergency || A.Guided || B.Guided || ReachSwing || !BoundWindows.IsEmpty()) ? 6 : 0))
                    {
                        if (Emergency) UE_LOG(LogTemp,Verbose,TEXT("Drift world %d.%d to %s radius %.3f"),I,J,*To[J].ToString(),RadiusHere);
                        if (!Trial) UE_LOG(LogTemp,Warning,TEXT("Surface world slot %d at %s link %d from %s to %s radius %.3f"),
                            I,*To.Last().ToString(),J,*To[J].ToString(),*To[K].ToString(),RadiusHere);
                        return Batch.Block(TEXT("препятствие на пути лапы"),I);
                    }
                }
            }
        }
        if (!Prechecked) { Before.Append(From); After.Append(To); }
    }
    if (Prechecked) { Batch.LastChecked=&B; return true; }
    int Conflict=0;
    if (GaitFilm::ClearPeers(Before,After,Tubes,Eyes,Sweeps,Conflict))
    {
        if (Reuse) Batch.LastChecked=&B;
        return true;
    }
    if (A.Guided || B.Guided || Emergency || !BoundWindows.IsEmpty())
    {
        // Одна широкая капсула при распрямлении может захватить глаз,
        // от которого секция уходит. Доказывать зазор на всём интервале
        // меньшими капсулами с прежней верхней границей радиуса.
        auto Refine=[&](auto&& Self,const TArray<FVector>& X,const TArray<FVector>& Y,int Depth)->bool
        {
            TArray<FVector> Mid;
            Mid.Reserve(X.Num());
            for (int J=0;J<X.Num();++J) Mid.Add((X[J]+Y[J])*.5);
            for (int Side=0;Side<2;++Side)
            {
                const auto& U=Side ? Mid : X;
                const auto& V=Side ? Y : Mid;
                if (GaitFilm::ClearPeers(U,V,Tubes,Eyes,Sweeps,Conflict)) continue;
                if (!Depth || !Self(Self,U,V,Depth-1)) return false;
            }
            return true;
        };
        if (Refine(Refine,Before,After,5)) return true;
    }
    if (!Trial) UE_LOG(LogTemp,Warning,TEXT("Surface peer refusal swing %d center %s"),B.Swing,*EndCenter.ToString());
    return Batch.Block(TEXT("Пересечение лап"),INDEX_NONE,Conflict);
}

#include "GaitBracing.inl"
#include "GaitResponse.inl"
#include "GaitChoice.inl"
#include "GaitEdges.inl"
#include "GaitFaceStride.inl"
#include "GaitArrest.inl"
#include "GaitMelee.inl"
#include "GaitExecution.inl"
#include "GaitBank.inl"
#include "GaitRollClock.inl"
#include "GaitRoll.inl"
#include "GaitPacing.inl"
#include "GaitRecoil.inl"
#include "GaitSlew.inl"
#include "GaitReach.inl"
// Компенсация поля в покое одинакова на конце прогноза и при передаче
// управления. Не менять активную тягу, импульс и скорости кистей.
void FPlan::BalanceField(const FSample& Pose,GaitDynamics::FForces& F) const
{
    const auto Gravity=FVector::UpVector*GaitDynamics::Weight;
    auto Force=F.Field.Applied.Force+Gravity-F.Total.Force;
    if (F.Hands.Coupled)
    {
        Force=FVector::UpVector*(GaitDynamics::BodyMass*GaitDynamics::Gravity)-F.Contact.Force;
        for (int K=0;K<8;++K)
        {
            if (Pose.Points[FSample::Slot(K)].Last().IsZero())
            {
                F.Hands.Seat[K]+=F.Hands.Inertial[K];
                F.Hands.Inertial[K]=FVector::ZeroVector;
            }
            Force-=F.Drive(K)+F.Hands.Seat[K]+F.Hands.Passive[K];
        }
    }
    const auto Torque=F.Field.Applied.Torque-F.Total.Torque;
    GaitDynamics::FField Hold;
    Hold.Supply(Force,Torque,GaitDynamics::FieldLimit);
    if (Hold.Applied.Force.Equals(Force,1.e-6) && Hold.Applied.Torque.Equals(Torque,1.e-7))
    {
        F.Field=Hold;
        F.Total={Gravity};
    }
}
#include "GaitVines.inl"

// Replace an invalidated landing, not a second voluntary stride. Even
// the foot that just touched down can lose its floor under load.
bool FPlan::Replant(int Lost)
{
    const auto& Held=Route[Cursor];
    if (Held.Swing>=0 || Held.Falling || Held.Missing || MovingDeck || !Held.Upper.IsEmpty()) return false;
    // Здесь кисть меняет опору при неподвижном корпусе. На ходу нельзя
    // задавать нулевой путь за первый интервал: для остановки с возвратом
    // в ту же точку пришлось бы сначала разогнаться назад. Передаём срыв
    // в CatchMotion: выбег на уцелевших захватах, затем амортизация.
    if (!Dynamics.Velocity.IsNearlyZero() || !Dynamics.Omega.IsNearlyZero()) return false;
    FSample Base=Held;
    Base.Swing=Lost;
    if (Base.LastLanding==Lost) Base.LastLanding=-1;
    if (Base.LastPartner==Lost) Base.LastPartner=-1;
    Base.Unload=Base.SettlingFoot=-1;
    Base.Transfer=Base.SettlingDegrees=Base.RecoveryWeight=0.;
    // Check both the incoming inertial load and the stationary hold.
    // Never borrow support from the replacement before touchdown.
    if (!Balance(Base,Center(Base),Lost)) return false;
    Base.Acceleration=Base.ExitVelocity=FVector::ZeroVector;
    if (!Balance(Base,Center(Base),Lost)) return false;
    const auto& Old=Base.Feet[Lost];
    FVector U,V;
    Old.Normal.FindBestAxisVectors(U,V);
    const auto IgnoreList=Ignore();
    auto Plan=Continuation(Base);
    auto& Repair=*Plan;
    Repair.Serial=Serial;
    Repair.Running=true;
    Repair.Pace=Pace;
    Repair.LastTime=LastTime;
    Repair.Credit=Credit;
    auto Safe=[&]()
    {
        if (!Repair.Live(Host.Get())) return false;
        FSweepBatch Sweeps;
        for (int J=1;J<Repair.Route.Num();++J)
            if (!Repair.Clear(Repair.Route[J-1],Repair.Route[J],Sweeps,true)) return false;
        Repair.End=Repair.Route.Last().Body;
        Repair.Checked=Repair.Route.Num()-1;
        // Снятие запрета на повтор действует только внутри аварийного
        // возврата. Следующий шаг сравнивается с последним плановым.
        Repair.Route.Last().LastLanding=Held.LastLanding;
        Repair.Route.Last().LastPartner=Held.LastPartner;
        return true;
    };
    // Restore the upright walking frame after the new tripod takes load.
    auto Level=Base.Body;
    if (Base.Up().Z>.99)
    {
        Level.SetRotation((FQuat::FindBetweenNormals(Base.Up(),FVector::UpVector)*Level.GetRotation()).GetNormalized());
        Level.AddToTranslation(Center(Base)-(Shell*Level).GetLocation());
    }
    for (int K=0;K<4;++K) Repair.Goals[K]=Base.Feet[K];
    for (double D:{0.,4.,8.,12.,16.,24.,36.,48.,64.,80.})
    for (FVector Direction:{U,-U,V,-V})
    {
        if (!D && Direction!=U) continue;
        const FVector P=Old.Point+Direction*D;
        auto& Patch=Repair.Goals[Lost];
        Patch=FAnchor();
        if (!Probe(P+Old.Normal*4.,P-Old.Normal*24.,Patch) ||
            !Patch.Normal.Equals(Old.Normal,1.e-5) || Patch.Grip<Old.Grip) continue;
        if (!Plant(Old,Patch)) continue;
        if (!Math::WalkingEyeClear(Host.Get(),Patch.Head(),Eyes[2*Lost],IgnoreList)) continue;
        Repair.Route.SetNum(1,EAllowShrinking::No);
        if (!Repair.AddPhase(Lost,Base.Body,96,1.)) continue;
        if (!Level.Equals(Base.Body) && !Repair.AddPhase(-1,Level,32,.36)) continue;
        if (!Repair.SettleClock() || !Safe()) continue;
        Repair.Replanted=true;
        UE_LOG(LogTemp,Display,TEXT("Beholder replanted slot %d by %.1f cm"),2*Lost,(Patch.Point-Old.Point).Size());
        *this=MoveTemp(Repair);
        return Stance(Host.Get());
    }
    // No local floor. A hook cannot bear weight while extending: the
    // verified three-foot stance must last until actual penetration.
    if (Base.Up().Z<.99 || !PrepareUpperRigs()) return false;
    Base.Swing=-1;
    Base.Missing=1<<Lost;
    Base.Upper.SetNum(4);
    Repair.Assist=true;
    for (int K=4;K<8;++K)
    {
        const int I=FSample::Slot(K);
        auto* Last=ActorAt(Legs[I].Get(),"Sections",40,39);
        const auto* Rotation=ValueOf<FRotator>(Last,"LastRotation");
        if (!Rotation || !Base.Points[I].Last().IsZero()) return false;
        Base.Last[I]=Rotation->Quaternion();
        const auto Frame=Roots[I]*Base.Body;
        Base.Foot(K).Point=Frame.GetLocation();
        Base.Foot(K).Rotation=Frame.GetRotation()*Base.Last[I];
    }
    const auto Dir=(Intent.GetLocation()-Center(Base)).GetSafeNormal2D();
    for (int J=0;J<4;++J)
    {
        const int K=4+(Lost+J)%4;
        FAnchor Hook;
        // A rescue hook must be rated for at least the same minimum
        // share as a supporting foot, after the grip safety margin.
        if (!BraceSite(Base,K,FVector::ZeroVector,Dir,Hook,true) || Hook.Grip<=0.) continue;
        Repair.Route.Reset();
        Repair.Landings.Reset();
        Repair.Route.Add(Base);
        if (!Repair.ChangeBrace(K,Hook) || !Repair.ChangeBrace(Lost,FAnchor())) continue;
        // A zero-length section retains the last *published* orientation.
        // Show the final wrist alignment before coalescing the fold.
        Repair.Route.Last(1).OpenBeforeLoad=true;
        if (!Level.Equals(Base.Body) &&
            !FaceStride::FPlanner(Repair).Beat(-1,FAnchor(),Center(Base),Level.GetRotation())) continue;
        if (!Safe()) continue;
        UE_LOG(LogTemp,Display,TEXT("Beholder reflex slot %d covers %d"),FSample::Slot(K),2*Lost);
        *this=MoveTemp(Repair);
        return Stance(Host.Get());
    }
    return false;
}

// Re-route a free foot, or hold still on three feet if possible. Losses
// outside that envelope are handled separately by CatchMotion.
bool FPlan::RedirectLanding()
{
    if (Cursor+1>=Route.Num() || !Host.IsValid()) return false;
    const auto& Held=Route[Cursor];
    if (Held.Arrest || Held.Falling) return false;
    int K=-1,Lost=-1;
    for (int I=0;I<4;++I)
    {
        if (I!=Held.Swing && !Current(Held.Feet[I]))
        {
            if (Lost>=0) return false;
            Lost=I;
        }
        if (!Current(Goals[I]))
        {
            if (K>=0) return false;
            K=I;
        }
    }
    if (Lost>=0) return Replant(Lost);
    if (K<0) return false;
    int First=Cursor+1;
    while (First<Route.Num() && Route[First].Swing!=K) ++First;
    if (Held.Swing==K) First=Cursor+1;
    int Land=First;
    while (Land<Route.Num() && Route[Land].Swing==K) ++Land;
    if (Land>=Route.Num() || Land-First<2) return false;
    const auto& Goal=Goals[K];
    FVector U,V;
    Goal.Normal.FindBestAxisVectors(U,V);
    const auto IgnoreList=Ignore();
    for (double Distance:{4.,8.,12.,16.,24.})
    for (const FVector& Axis:{U,-U,V,-V})
    {
        const FVector P=Goal.Point+Axis*Distance;
        FAnchor Patch;
        if (!Probe(P+Goal.Normal*3.,P-Goal.Normal*3.,Patch) ||
            !Patch.Normal.Equals(Goal.Normal,1.e-5) || Patch.Grip<Goal.Grip) continue;
        if (!Plant(Goal,Patch) || !Patch.Angles.Equals(Goal.Angles,.001) ||
            !Patch.Rotation.Equals(Goal.Rotation,.00001)) continue;
        if (!Math::WalkingEyeClear(Host.Get(),Patch.Head(),Eyes[2*K],IgnoreList)) continue;
        TArray<FSample> Revised=Route;
        FSweepBatch Sweeps;
        bool Valid=true;
        for (int J=First;J<Revised.Num();++J)
        {
            auto& S=Revised[J];
            const FVector Original=S.Feet[K].Head();
            if (J>=Land) S.Feet[K]=Patch;
            else
            {
                const double T=double(J-First+1)/(Land-First+1);
                S.Feet[K].Point+=(Patch.Head()-Goal.Head())*(T*T*(3.-2.*T));
            }
            const int I=2*K;
            const auto Frame=Roots[I]*S.Body;
            const FVector Offset=Frame.InverseTransformVector(S.Feet[K].Head()-Original);
            auto& Points=S.Points[I];
            for (int L=2;L<=40;++L)
            {
                const double T=FMath::Min(1.,double(L-1)/38.);
                Points[L]+=Offset*(T*T*(3.-2.*T));
                if ((Points[L]-Points[L-1]).Size()>Limits[I]) Valid=false;
            }
            if (!Valid || !Balance(S,Center(S),S.Swing) || !Clear(Revised[J-1],S,Sweeps))
            { Valid=false; break; }
        }
        if (!Valid) continue;
        Goals[K]=Patch;
        Route=MoveTemp(Revised);
        TimedThrough=0;
        LeanTrial={};
        Ahead.Reset();
        Previewed=false;
        Checked=Cursor;
        UE_LOG(LogTemp,Display,TEXT("Beholder replaced landing %d by %.1f cm"),2*K,Distance);
        return true;
    }
    return false;
}

static bool PublishClaws(AActor* Driver,const FVector& Angles)
{
    UFunction* Fn=Driver->FindFunction("PublishLeg7Lid");
    auto* Input=Fn ? FindFProperty<FStructProperty>(Fn,"Angles") : nullptr;
    auto* Goal=Field<FStructProperty>(Driver,"Leg7ZLidGoal");
    auto* Captured=Field<FStructProperty>(Driver,"WalkAngles");
    if (!Input || Input->Struct!=TBaseStructure<FVector>::Get() || !Goal || !Captured ||
        Goal->Struct!=Input->Struct || Captured->Struct!=Input->Struct) return false;
    FStructOnScope Args(Fn);
    *Input->ContainerPtrToValuePtr<FVector>(Args.GetStructMemory())=Angles;
    Driver->ProcessEvent(Fn,Args.GetStructMemory());
    const auto* Applied=ValueOf<FVector>(Driver,"Leg7ZLidCurrent");
    if (!Applied || !Applied->Equals(Angles,1.e-6)) return false;
    *Goal->ContainerPtrToValuePtr<FVector>(Driver)=Angles;
    *Captured->ContainerPtrToValuePtr<FVector>(Driver)=Angles;
    return true;
}

void YieldSeat(AActor* Body,int Slot)
{
    if (auto* Status=Conditions.Find(Body)) Status->Lookout[Slot]=0.;
}

bool WatchFromSeat(AActor* Body,int Slot,double Dt)
{
    auto* D=DriverAt(Body,Slot);
    auto* Leg=ObjectField<AActor>(D,"Leg7ZLeg");
    auto* Head=ObjectField<USceneComponent>(Leg,"HeadMount");
    const auto* Current=ValueOf<FVector>(D,"Leg7ZLidCurrent");
    const auto* Goal=ValueOf<FVector>(D,"Leg7ZLidGoal");
    if (!Current || !Goal || !Head || Flag(D,"FootLocked") || Flag(D,"Leg7ZRunning") ||
        Flag(D,"Leg7ZContactLatched") || Flag(D,"Leg7ZMeleeActive") || Flag(Body,"BodyShiftSaved")) return false;
    const auto P=Plans.FindRef(Body);
    if (P)
    {
        if (P->Deploying || P->Drivers[Slot]!=D || !P->Route.IsValidIndex(P->Cursor) ||
            !P->Route[P->Cursor].FreeSeat(Slot) || (P->Running && (!P->RollPath.IsEmpty() || P->StrikeSlot==Slot))) return false;
        if (P->Running && P->Route.IsValidIndex(P->Cursor+1) && !P->Route[P->Cursor+1].FreeSeat(Slot))
            return false;
    }
    else
    {
        const auto* Points=Chain(Leg);
        if (!Points || Flag(D,"ClockOwned") || Flag(D,"WalkGuardActive") || Flag(Body,"GaitActive") ||
            Body->GetGameTimeSinceCreation()<1. || Points->ContainsByPredicate([](FVector V){return !V.IsZero();})) return false;
    }
    double& Angle=Conditions.FindOrAdd(Body).Lookout[Slot];
    if (!Current->Equals(FVector(Angle),1.e-6) || *Goal!=*Current) return false;
    // At 66 degrees even the rear edges of all three claw bases stay
    // outside the equatorial plane of the socket.
    constexpr double Open=66.;
    if (Angle==Open) return true;
    // Reserve the whole tip orbit, not just the line along the socket.
    FCollisionQueryParams Query(SCENE_QUERY_STAT(DetectAperture),false,Body);
    TArray<AActor*> Children;
    Body->GetAllChildActors(Children,true);
    Query.AddIgnoredActors(Children);
    const auto Limit=FCollisionShape::MakeSphere(77.*Head->GetComponentScale().GetMax()+GaitClaws::Clearance);
    if (Body->GetWorld()->OverlapBlockingTestByChannel(Head->GetComponentLocation(),FQuat::Identity,
        ECC_Visibility,Limit,Query)) return false;
    const double Next=FMath::Min(Open,Angle+225.*Dt);
    if (!PublishClaws(D,FVector(Next))) return false;
    Angle=Next;
    return true;
}

bool FPlan::Live(AActor* Body,bool CheckContacts) const
{
    const auto& S=Route[Cursor];
    auto* Shape=ObjectField<USceneComponent>(Body,"Shell");
    // Validate the body against the plan and mounts against that measured
    // body. A tiny rotation retained by SceneComponent at the end of a
    // recovery otherwise becomes apparent translation at offset sockets.
    const FTransform Actual=Body->GetActorTransform();
    if (!Shape || !Actual.Equals(S.Body,1.e-6) || !Actual.GetRotation().Equals(S.Body.GetRotation(),1.e-7) ||
        !Shape->GetComponentTransform().Equals(Shell*S.Body,1.e-6) ||
        !Flag(Body,"GaitActive") || IndexOf(Body,"GaitCommandSerial")!=Serial ||
        Flag(Body,"BodyShiftSaved") || (!Directed && (!Target.IsValid() ||
        (!Flag(Owner.Get(),"Pursuing") && !Target->GetActorTransform().Equals(Intent,.001))))) return false;
    for (int I=0; I<8; ++I)
    {
        auto* D=Drivers[I].Get();
        auto* Leg=Legs[I].Get();
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        const auto* Points=Chain(Leg);
        if (!Root || !Points || *Points!=S.Points[I] || DriverAt(Body,I)!=D ||
            !Root->GetComponentTransform().Equals(Roots[I]*Actual,1.e-6) ||
            ObjectField<AActor>(D,"Leg7ZLeg")!=Leg || !Flag(D,"ClockOwned") ||
            (!Directed && !Query(D,"WalkCommandCurrent"))) return false;
        if (I%2 && !Assist) continue;
        const auto& A=S.Foot(I/2+(I%2)*4);
        const auto* Applied=ValueOf<FVector>(D,"Leg7ZLidCurrent");
        const auto* Condition=Conditions.Find(Body);
        const double Lookout=Condition ? Condition->Lookout[I] : 0.;
        if (Lookout>0. && !S.FreeSeat(I)) return false;
        if (!Applied || !Applied->Equals(Lookout>0. ? FVector(Lookout) : A.Angles,.00001)) return false;
        auto* Head=ObjectField<USceneComponent>(Leg,"HeadMount");
        if (!Head || !Head->GetComponentLocation().Equals(A.Head(),.001) ||
            !Head->GetComponentQuat().Equals(A.Rotation,.00001)) return false;
    }
    if (!CheckContacts) return true;
    if (!RollPath.IsEmpty()) return RollContact(S);
    if (!Directed) return SupportsCurrent(&S);
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K) && !Current(S.Foot(K))) return false;
    return true;
}

bool FPlan::CanSubstep(double Dt) const
{
    if (!(Dt>0.) || !CanSplitDrive() || Opening ||
        Checked+1!=Route.Num() || !Route.IsValidIndex(Cursor+1) || Route[Cursor].Arrest ||
        (Route[Cursor].Falling && BoundWindows.IsEmpty())) return false;
    const auto& Next=Route[Cursor+1];
    return !ReachLoads.IsEmpty() || !StrideTimes.IsEmpty() || Dt<=.100001 || Next.Seconds>Dt;
}

double FPlan::FrameBudget(double Dt,int Through) const
{
    if (CanSubstep(Dt))
    {
        // У длинного шага расстояние между промежуточными позами задано
        // геометрией. Передача веса не требует отдельного кадра для каждой
        // такой позы. После обязательных фаз взмаха догоняем часы на опорах.
        if (!ReachLoads.IsEmpty()) return FMath::Min(Credit,1.4*Dt);
        // На обычном шаге распределяем время сразу до касания. В середине
        // переноса важна фаза, а не точное совпадение с узлом кривой.
        // После раскрытия оставляем хотя бы один кадр без нагрузки.
        if (StrideTimes.IsValidIndex(Cursor+1))
        {
            double Beat=0.,Open=-1.;
            for (int J=Cursor+1;J<=Through;++J)
            {
                Beat+=Route[J].Seconds;
                if (Route[J].OpenBeforeLoad) Open=Beat;
                if (Route[J].Swing>=0) continue;
                // Rest и Hold на тех же четырёх опорах имеют два разных
                // расчёта усилий, но одну видимую позу. Дать им общий
                // бюджет кадра. Касание и следующий отрыв остаются границами.
                if (Route[J-1].Swing<0 && J<Through && Route[J+1].Swing<0 &&
                    Route[J].Unload<0 && Route[J+1].Unload>=0 && Route[J+1].Transfer==1. &&
                    Route[J].Body.Equals(Route[J+1].Body,1.e-8)) continue;
                if (Open<0. || Beat-Open>=1.25*Dt)
                {
                    // Длительность текущего кадра уже известна. Для остальных
                    // берём среднюю из Observe: один короткий кадр не должен
                    // делить остаток шага пополам прямо перед касанием.
                    const double Period=FMath::Clamp(Traffic->FrameSeconds,.5*Dt,2.*Dt);
                    const double Backlog=FMath::Max(0.,Credit-Dt-Period);
                    const double Rate=1.+FMath::Min(.1,Backlog/.5);
                    const int64 Wanted=FMath::RoundToInt((Beat/Rate-Dt)/Period);
                    // Не занимать время будущих кадров. Оставляем запас под
                    // раскрытие; из накопленного времени берём до 25% сверх Dt.
                    const double Tail=FMath::Max(Beat-Credit,Beat/1.25-Dt);
                    const int64 Future=FMath::Max3<int64>(0,Wanted,FMath::CeilToInt(Tail/Period-1.e-6));
                    return FMath::Min(Credit,Beat*Dt/(Dt+Future*Period)+1.e-10);
                }
                break;
            }
        }
        // Для коротких и специальных переносов сохраняем точные границы
        // фаз. Окно до следующей границы уменьшается с каждым кадром.
        const double Ideal=Dt+.25*FMath::Clamp(Credit-Dt,0.,Dt);
        double Span=0.;
        for (int J=Cursor+1;J<=Through && Span<6.*Dt;++J)
        {
            const auto& S=Route[J];
            Span+=S.Seconds;
            if (S.OpenBeforeLoad || (S.MidSwing && !Route[Cursor].InCurl) ||
                (S.Swing<0 && (Route[J-1].Swing>=0 || J==Through || Route[J+1].Swing>=0)))
            {
                const int Frames=FMath::Max(1,FMath::Max(FMath::RoundToInt(Span/Ideal),
                    1+FMath::CeilToInt((Span-Credit)/Dt-1.e-6)));
                return FMath::Min(Credit,Span/Frames+1.e-10);
            }
        }
        return FMath::Min(Credit,Ideal);
    }
    if ((!Vault && !Spatial && !Assist) || Dt<=0. || Dt>.1 || Cursor>=Through) return Credit;
    double Time=0.;
    for (int J=Cursor+1;J<=Through && J<=Cursor+128;++J)
    {
        const auto& S=Route[J];
        Time+=S.Seconds;
        if (Time>Credit+4.*Dt) break;
        if ((EdgePass && S.MidSwing) || S.OpenBeforeLoad || (S.Swing<0 && (Route[J-1].Swing>=0 ||
            J==Through || Route[J+1].Swing>=0)))
        {
            if (Time<=Credit) return Credit;
            const int Frames=1+FMath::CeilToInt((Time-Credit)/Dt);
            return FMath::Min(Credit,Time/Frames+.5*Route[Cursor+1].Seconds);
        }
    }
    return FMath::Min(Credit,Dt+.25*FMath::Max(0.,Credit-Dt)+.5*Route[Cursor+1].Seconds);
}

// Called after Live() in the same game-thread dispatch. No guard result
// survives a pose publication, including multiple commits in a slow tick.
// Одна и та же интегральная кривая для прогноза и для дробления кадра.
bool FPlan::PrepareSpan(int J,const GaitDynamics::FState& State,const GaitDynamics::FForces& Prior,
    FForceSpan& Span,bool Exact,bool RequireMiddle) const
{
    const auto& A=Route[J-1];
    const auto& B=Route[J];
    if (!Prior.Hands.Coupled || Coasting || (B.Ballistic && BoundWindows.IsEmpty()) || B.VerticalThrust) return false;
    Span.Index=J;
    Span.Ramp=!ReachLoads.IsEmpty() && A.Swing<0 && B.Swing<0;
    Span.ExactDrive=Exact;
    Span.Start=Span.Finish=State;
    Span.Duration=B.Seconds;
    Span.Entry=Span.End=Prior;
    for (int K=0;K<8;++K)
    {
        Span.Wrist[K]=HandAt(A,K);
        if (A.FreeSeat(FSample::Slot(K))) Span.FromSeat|=1<<K;
    }
    if (!Integrate(J,Span.Finish,Span.End,&Span.Mid) || !Span.Mid.Hands.Coupled || !Span.End.Hands.Coupled) return false;
    Span.UniformReach=!ReachLoads.IsEmpty() && !Span.Ramp && !ReachRecoil(State,B,RatesOfBody[J]);
    if (J==PounceAt && PounceTail>0.) Span.InitialShape=MakeShared<FSample>(A);
    // При изгибе на полпути предел может быть ниже, чем в B. Согласовать
    // распор до первого разреза, пока ещё есть время на перераспределение.
    if (OnFeet() && B.Swing>=0 && !B.PushFeet && !B.RimPivot)
    {
        const double H=.5*Span.Duration;
        FSample Middle;
        auto Cut=State;
        auto Fit=Prior;
        GaitDynamics::FForces Left;
        if (FrameSample(J,H,Middle,Cut,Left,Fit,&Span) && LimitEffort(B,Prior,Fit,H))
        {
            for (int K=0;K<B.Count();++K) Span.Mid.Feet[K]=Fit.Feet[K];
        }
        else if (RequireMiddle) return false;
    }
    return true;
}

bool FPlan::CommitChecked(AActor* Body,int Next,const FPlan* StaticWorld,double Partial)
{
    Obstructed=INDEX_NONE;
    // Validate every intervening swept pose even when only one mesh upload
    // is visible this frame. Never coalesce across a contact boundary.
    FSweepBatch Sweeps;
    // Self, peer and bend tests depend solely on the immutable preflight
    // pair. Re-query the world for every slice; Live verified its input.
    if (Next<Cursor || (Next==Cursor && Partial<=0.) || Next>Checked || !Route.IsValidIndex(Next)) return false;
    if (Partial>0. && (Next>=Checked || StaticWorld || !CanSplitDrive())) return false;
    // Только Ride передаёт отдельный фильтр неподвижных препятствий.
    // За время привязки невесомых лап нельзя второй раз учесть dt кадра.
    if (StaticWorld)
    {
        if (Next!=Cursor+1 || Route[Next].Seconds!=0. || !Route[Next].Body.Equals(Route[Cursor].Body,0.)) return false;
    }
    else if (!PrepareDynamics(Checked)) return false;
    // Вызов восприимчивой поверхности может разрушить её. Не объединять
    // следующий интервал с таким контактом или с первым касанием материала.
    auto Boundary=[Body](const FPatch& Tip,bool New)
    {
        auto* C=Tip.Component.Get();
        auto* Actor=C ? C->GetOwner() : nullptr;
        return Actor && (Actor->Implements<UBeholderContactReceiver>() ||
            (New && !Math::KnowsSupport(Body,Actor)));
    };
    for (int J=Cursor+1;J<Next || (J==Next && Partial>0.);++J)
    {
        const auto& S=Route[J];
        bool Split=RollPath.IsValidIndex(J) && Boundary(RollPath[J].Pivot,true);
        for (int K=0;!Split && K<S.Count();++K)
        {
            if (!S.Loaded(K)) continue;
            const bool New=!Route[J-1].Loaded(K);
            Split=Algo::AnyOf(S.Foot(K).Claws,[&](const FPatch& Tip){return Boundary(Tip,New);});
        }
        if (Split)
        {
            Partial=0.;
            while (Next>J) Credit+=Route[Next--].Seconds;
        }
    }
    auto Actual=Dynamics;
    TArray<GaitDynamics::FForces,TInlineAllocator<16>> Steps;
    Steps.SetNum(2*(Next-Cursor));
    {
        GaitMeter::FSample Timer(GaitMeter::World);
        const FPlan& World=StaticWorld ? *StaticWorld : *this;
        for (int J=Cursor;J<Next;++J)
        {
            const int Index=2*(J-Cursor);
            if (StaticWorld)
            {
                // Реакция площадки уже пересчитана Ride. Не менять тягу
                // приводов и не интегрировать движение корпуса второй раз.
                Steps[Index+1]=Effort;
                if (!LimitEffort(Route[Next],Effort,Steps[Index+1],0.)) return false;
                for (int K=0;K<4;++K)
                    if (Route[Next].Loaded(K) && Effort.Feet[K].Size()>MaterialLoad(*this,Route[Next].Foot(K)))
                        return false;
            }
            else
            {
                Steps[Index+1]=Index ? Steps[Index-1] : Effort;
                if (!Integrate(J+1,Actual,Steps[Index+1],&Steps[Index]))
                {
                    UE_LOG(LogTemp,Display,TEXT("Dynamics changed at %d/%d dt %.8f after partial %d"),
                        J+1,TimedThrough,Route[J+1].Seconds,BetweenSamples);
                    return false;
                }
            }
            if (!World.Clear(Route[J],Route[J+1],Sweeps,false,!MovingDeck && !StaticWorld))
            {
                Obstructed=Sweeps.Slot;
                return false;
            }
            // У свободной кисти и шара контакт может возникнуть только
            // при интеграции. Дать поверхности принять удар до расчёта
            // следующего интервала, как при постановке опорной кисти.
            if ((J+1<Next || Partial>0.) && Steps[Index+1].Impacts.ContainsByPredicate(
                [&](const GaitDynamics::FForces::FImpact& Hit)
                {
                    FPatch Patch;
                    Patch.Component=Hit.Component;
                    return Boundary(Patch,true);
                }))
            {
                Partial=0.;
                while (Next>J+1) Credit+=Route[Next--].Seconds;
                Steps.SetNum(Index+2,EAllowShrinking::No);
            }
        }
    }
    TOptional<FSample> Frame;
    TSharedPtr<const FForceSpan> Pending;
    if (Partial>0.)
    {
        GaitDynamics::FForces First,Last;
        // Не оставлять интегратору хвост короче 0,2 мс. Если ровно
        // на границе сил проба не удалась, можно сделать меньший шаг
        // вместо целого неподвижного кадра. Все проверки повторяются.
        Partial=FMath::Min(Partial,Route[Next+1].Seconds-.00021);
        auto TryPart=[&](double Time)
        {
            if (Route[Next+1].Sling || (SpanInProgress && Next==Cursor) || !BoundWindows.IsEmpty()) return false;
            Last=Steps.IsEmpty() ? Effort : Steps.Last();
            if (!FrameSample(Next+1,Time,Frame.Emplace(),Actual,First,Last))
            {
                if (Next!=Cursor || Time!=Partial) return false;
                Last=Effort;
                if (!RecoilCut(*this,Next+1,Time,Frame.Emplace(),Actual,First,Last) &&
                    !SlewCut(*this,Next+1,Time,Frame.Emplace(),Actual,First,Last)) return false;
            }
            Partial=Frame->Seconds;
            return true;
        };
        // С момента начала интеграции до стыка с длинным рельефом
        // сохранять и конечную тягу, и моменты смены ускорений. Иначе
        // разрез меняет вход уже запущенного расчёта длительностей.
        // Без поля распор на потолке зависит от предыдущих полушагов.
        // Сохранить их с начала подхода, а не только при втягивании пары:
        // на коротком остатке пересчёт тяги теряет точность входа в дугу.
        const bool Ceiling=VineForecast && VineForecast->Distance>0.;
        bool KeepApproach=Ceiling && OnFeet();
#if WITH_DEV_AUTOMATION_TESTS
        if (KeepApproach && Vines::ReintegrateApproach.GetValueOnGameThread()) KeepApproach=false;
#endif
        // Если разрез пришёл после нескольких целых интервалов, сохранять
        // исходные полушаги с первого разреза. Иначе на следующем кадре
        // перенос уже начался с другой границы ускорения кисти.
        const bool GroundStroke=OnFeet() && Flow && !Assist && !Vault && !Directed && !MovingDeck &&
            Route[Next].Count()==4 && Route[Next+1].Count()==4 &&
            Route[Next].Partner<0 && Route[Next+1].Partner<0;
        const bool Exact=SettlingLoads || LaunchBalance==Next+1 || !BoundWindows.IsEmpty() || ExactApproach || KeepApproach || GroundStroke || PounceAt>Next ||
            (ChangingFeet && Route[Next].Count()==8 && (EdgePass || FirstBrace || ShoreStep)) ||
            (Vault && !Assist && Route.Num()>256) || NextEdge || (Ahead && Ahead->TerrainArrival.IsSet());
        auto ContinueSpan=[&](bool RequireMiddle)
        {
            const int J=Next+1;
            const auto& Prior=Steps.IsEmpty() ? Effort : Steps.Last();
            if (Route[J].Sling)
            {
                Last=Prior;
                return AdvanceSling(J,Partial,Actual,Last,&First,&Frame.Emplace());
            }
            if (CatPath)
            {
                if (Partial<=0.) return false;
                Last=Prior;
                return CatAdvance(J,Partial,Actual,Last,&First,&Frame.Emplace());
            }
            if (Next==Cursor) Pending=SpanInProgress;
            if (!Pending)
            {
                auto Span=MakeShared<FForceSpan>();
                if (!PrepareSpan(J,Actual,Prior,*Span,Exact,RequireMiddle)) return false;
                Pending=Span;
            }
            if (Pending->Index!=J) return false;
            for (double Factor:{1.,.75,.5,.25,.1})
            {
                Last=Prior;
                if (!FrameSample(J,Partial*Factor,Frame.Emplace(),Actual,First,Last,Pending.Get())) continue;
                Partial=Frame->Seconds;
                return true;
            }
            Pending.Reset();
            return false;
        };
        // На трёх опорах повторное решение по укороченной хорде
        // сдвигает смену ускорения и может исчерпать запас dF/dt.
        // Сохраняем обе половины сразу, пока есть время на перераспределение.
        const auto& FromPose=Route[Next];
        const auto& ToPose=Route[Next+1];
        const bool CarrySwing=GroundStroke && ReachLoads.IsEmpty() && ToPose.Swing>=0 &&
            (FromPose.Swing<0 || (Next==Cursor && !SpanInProgress && FromPose.Swing==ToPose.Swing));
        // При передаче в перехват с полем не вычислять усилие повторно
        // по разности мировых координат на долях миллисекунды. Сохранить
        // оба полушага конечного интервала до первого разреза.
        const bool Approach=Next+2==Route.Num() && Ceiling && !OnFeet();
        // На границе полушагов меняется ускорение. Разрез точно на ней
        // не смешивает разные усилия при повторном интегрировании.
        const double Half=.5*Route[Next+1].Seconds;
        // На кромке и при подготовке следующей расстановки сохранить
        // оба полушага: повторное решение на укороченной хорде меняет
        // внутренний распор в конце шага даже при той же скорости.
        if (((Approach || Exact) && ContinueSpan(CarrySwing)) || TryPart(Partial) || (Half<Partial && TryPart(Half)) ||
            (Next==Cursor && (TryPart(.8*FMath::Min(Partial,Half)) ||
                TryPart(.4*FMath::Min(Partial,Half)) || TryPart(.1*FMath::Min(Partial,Half)) ||
                (!Approach && !Exact && ContinueSpan(false)))))
        {
            if (Exact && !Pending && (NextEdge || (Ahead && Ahead->TerrainArrival)))
                UE_LOG(LogTemp,Verbose,TEXT("Forecast split recomputed %d/%d"),Next+1,Route.Num()-1);
            Steps.Add(First);
            Steps.Add(Last);
        }
        else
        {
            Frame.Reset();
            if (Next==Cursor)
            {
                const auto& From=Route[Cursor];
                const auto& To=Route[Cursor+1];
                UE_LOG(LogTemp,Display,TEXT("Frame split refused %d swing %d to %d dt %.6f of %.6f mask %d/%d push %d/%d pivot %d/%d count %d/%d span %d"),
                    Cursor,From.Swing,To.Swing,Partial,To.Seconds,From.Missing,To.Missing,From.PushFeet,To.PushFeet,
                    From.RimPivot,To.RimPivot,From.Count(),To.Count(),Pending.IsValid());
                return false;
            }
        }
    }
    const auto& B=Frame ? Frame.GetValue() : Route[Next];
    // Hand a seat back before its first planned movement. Retain the
    // aperture only when the full orbit fits along the swept socket path.
    if (auto* Condition=Conditions.Find(Body))
        for (int I=0;I<8;++I)
        {
            double& Angle=Condition->Lookout[I];
            if (Angle<=0.) continue;
            const auto* Applied=ValueOf<FVector>(Drivers[I].Get(),"Leg7ZLidCurrent");
            if (!Applied || !Applied->Equals(FVector(Angle),1.e-6) || !Route[Cursor].FreeSeat(I)) return false;
            bool Keep=RollPath.IsEmpty() && I!=StrikeSlot;
            const auto Limit=FCollisionShape::MakeSphere(77.*LidScale+GaitClaws::Clearance);
            for (int J=Cursor;Keep && (J<Next || (J==Next && Frame));++J)
            {
                const FVector APos=(Roots[I]*Route[J].Body).GetLocation();
                const auto& To=J==Next ? B : Route[J+1];
                const FVector BPos=(Roots[I]*To.Body).GetLocation();
                Keep=To.FreeSeat(I) && !Body->GetWorld()->SweepTestByChannel(
                    APos,BPos,FQuat::Identity,ECC_Visibility,Limit,ContactQuery);
            }
            if (Keep) continue;
            if (!PublishClaws(Drivers[I].Get(),FVector::ZeroVector)) return false;
            Angle=0.;
        }
    if (!Query(Body,"CaptureBodyShiftState"))
    {
        UE_LOG(LogTemp,Warning,TEXT("Surface capture refused"));
        return false;
    }
    if (Assist)
        if (auto* EyesControl=Body->FindComponentByClass<UBeholderEyeControl>(); EyesControl && EyesControl->ChargingCount())
            for (int K=4;K<B.Count();++K)
            {
                const int I=FSample::Slot(K);
                if (B.Loaded(K) || B.Points[I]!=Route[Cursor].Points[I]) ClaimForMotion(Body,*EyesControl,I);
            }
    bool Ok=true;
    for (int I=0; I<8; ++I)
        if (!Math::VerifyGaitSections(Drivers[I].Get(),false))
        {
            UE_LOG(LogTemp,Warning,TEXT("Surface snapshot mismatch slot %d"),I);
            Ok=false;
        }
    // В UE публикуется только проинтегрированное состояние. Если сил не
    // хватило, до публикации опор и отправки импульсов дело не доходит.
    if (Ok) Ok=Apply(Body,PublishedPose(B,Actual),B.Points,B.Last);
    if (!Ok) UE_LOG(LogTemp,Warning,TEXT("Surface pose refused"));
    int Changed=-1;
    for (int K=0;Ok && K<B.Count();++K)
    {
        if (B.Foot(K).Angles==Route[Cursor].Foot(K).Angles) continue;
        Changed=K;
        Ok=PublishClaws(Drivers[FSample::Slot(K)].Get(),B.Foot(K).Angles);
        if (!Ok) UE_LOG(LogTemp,Warning,TEXT("Claw publication refused slot %d"),FSample::Slot(K));
    }
    for (int I=0; Ok && I<8; ++I)
    {
        auto* Leg=Legs[I].Get();
        auto* Mount=ObjectField<USceneComponent>(Leg,"HeadMount");
        const auto* Points=Chain(Leg);
        Ok=Points && *Points==B.Points[I] && Mount;
        if (Ok && (!(I%2) || Assist))
        {
            const auto& Foot=B.Foot(I/2+(I%2)*4);
            auto* Last=ActorAt(Leg,"Sections",40,39);
            const auto* R=ValueOf<FRotator>(Last,"LastRotation");
            Ok=R && R->Quaternion().Equals(B.Last[I],1.e-6) &&
                Mount->GetComponentQuat().Equals(Foot.Rotation,.00001) &&
                Mount->GetComponentLocation().Equals(Foot.Head(),.001);
        }
        const auto& A=Route[Cursor];
        const bool ChangedChain=A.Points[I]!=B.Points[I];
        // A fully folded chain has no shaft section. Its socket and eye
        // inherit the body transform without a skin rebuild or upload.
        if (Ok && (ChangedChain || (!A.Body.Equals(B.Body,0.) &&
            ((!(I%2) && RollPath.IsEmpty()) || !B.Points[I].Last().IsZero()))))
            Ok=Math::PublishGaitSkin(Drivers[I].Get());
        if (!Ok)
        {
            const int K=I/2+4*(I%2);
            const auto* Foot=K<B.Count() ? &B.Foot(K) : nullptr;
            UE_LOG(LogTemp,Warning,TEXT("Surface readback slot %d drift %.8f angle %.8f"),I,
                Mount && Foot ? (Mount->GetComponentLocation()-Foot->Head()).Size() : -1.,
                Mount && Foot ? Mount->GetComponentQuat().AngularDistance(Foot->Rotation) : -1.);
        }
    }
    if (!Ok)
    {
        for (int K=0;K<=Changed;++K)
            if (B.Foot(K).Angles!=Route[Cursor].Foot(K).Angles &&
                !PublishClaws(Drivers[FSample::Slot(K)].Get(),Route[Cursor].Foot(K).Angles))
                UE_LOG(LogTemp,Error,TEXT("Claw rollback refused slot %d"),FSample::Slot(K));
        if (!Query(Body,"RestoreBodyShiftState")) UE_LOG(LogTemp,Error,TEXT("Surface gait rollback refused"));
        return false;
    }
    for (auto D:Drivers)
    {
        SetFlag(D.Get(),"ShiftSaved",false);
        SetFlag(D.Get(),"Leg7ZOwnsPose",true);
    }
    SetFlag(Body,"BodyShiftSaved",false);
    if (PivotInsteadOfStride && Pivoting)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Facing: отдельный разворот перед последним шагом"));
        PivotInsteadOfStride=false;
    }
    if ((EdgePass || !VineAxis.IsZero()) && B.Swing<0 && Route[Cursor].Swing>=0)
        for (int K:{B.LastLanding,B.LastPartner})
            if (K>=0 && K<B.Count() && B.Loaded(K))
                CompletedLandings=FMath::Max(CompletedLandings,B.Foot(K).LandingIndex+1);
    if ((ScatteredRoute || !ReachLoads.IsEmpty()) && B.Swing<0 && Route[Cursor].Swing>=0) ++CompletedLandings;
    if (CatPath)
    {
        // При линейной тяге и вращающемся плече квадратура двух
        // полушагов неточна. Берём интеграл, включая импульс подхвата.
        Impulse+=(Actual.Velocity-Dynamics.Velocity)*(.01*GaitDynamics::BodyMass);
        AngularImpulse+=(Actual.Omega-Dynamics.Omega)*GaitDynamics::Inertia;
    }
    Dynamics=Actual;
    Effort=Steps.Last();
    if (CatPath)
    {
        // При редком кадре подхват мог прийтись на первый из нескольких
        // подшагов. Передать импульс один раз за всю публикацию.
        for (int I=1;I+1<Steps.Num();I+=2)
            for (int K=0;K<4;++K) Effort.Hands.Tension[K]+=Steps[I].Hands.Tension[K];
        const int J=Next+(Frame ? 1 : 0);
        const auto Slice=CatPath->Slices[J];
        const auto& Step=CatPath->Steps[Slice.Step];
        const double U=Slice.Until-(Frame ? (Route[J].Seconds-Partial)/Step.Dt : 0.);
        CatWork=Step.Ledger(Step.At(U),U);
    }
    const int Previous=Cursor;
    // Разрез в начале взмаха перезапишет последний узел с нагруженной
    // кистью. Запомнить освобождение сейчас, после успешной публикации.
    // В оставшейся части интервала кисть уже не нагружена.
    if (Assist) RememberReleases(Next+(Frame ? 1 : 0),Recent);
    Cursor=Next;
    for (int J=Previous+1;!StaticWorld && J<=Next;++J)
    {
        const int Index=2*(J-Previous-1);
        React(J,Route[J].Seconds,Steps[Index],Steps[Index+1],SpanInProgress && SpanInProgress->Index==J ? SpanInProgress.Get() : nullptr);
    }
    BetweenSamples=Frame.IsSet();
    SpanInProgress=Pending;
    if (Frame)
    {
        // Переиспользуем только израсходованный узел. Индексы всех
        // предстоящих посадок, границ проверок и передачи плана сохраняются.
        Route[Next]=MoveTemp(Frame.GetValue());
        Route[Next+1].Seconds-=Partial;
        Credit-=Partial;
        React(Next,Route[Next].Seconds,Steps.Last(1),Steps.Last(),Pending.Get(),Route[Next+1].Seconds);
    }
    return PlacingFeet() || Stance(Body);
}

bool FPlan::Stance(AActor* Body)
{
    const auto& S=Route[Cursor];
    if (!RollPath.IsEmpty() && RollPath[Cursor].ShellShare<0. &&
        (RollPath[Cursor].ProtectEye || Prescribed)) return RollSupport(Body);
    auto* P=Field<FArrayProperty>(Body,"FootShares");
    auto* Shape=ObjectField<USceneComponent>(Body,"Shell");
    if (!P || !CastField<FDoubleProperty>(P->Inner) || !Shape) return false;
    auto& Shares=*P->ContainerPtrToValuePtr<TArray<double>>(Body);
    Shares.Init(0.,8);
    const bool RollStance=!RollPath.IsEmpty() && RollPath[Cursor].ShellShare<0.;
    bool Valid=!S.Falling && (!Deploying || RollStance || S.Feet[0].Tripod) && Body->GetActorTransform().Equals(S.Body,.00001);
    int Planted=0;
    for (int K=0; K<S.Count(); ++K)
    {
        if (K==S.Swing || K==S.Partner || (S.Missing&(1<<K)) || !Valid || ((Directed || Assist || RollStance) && !S.Loaded(K))) continue;
        ++Planted;
        const int I=FSample::Slot(K);
        auto* Head=ObjectField<USceneComponent>(Legs[I].Get(),"HeadMount");
        const auto& A=S.Foot(K);
        const auto* Angles=ValueOf<FVector>(Drivers[I].Get(),"Leg7ZLidCurrent");
        if (!Head || !Head->GetComponentLocation().Equals(A.Head(),.001) ||
            !Head->GetComponentQuat().Equals(A.Rotation,.00001) ||
            !Angles || !Angles->Equals(A.Angles,.00001) ||
            !Current(A) || !ClawsClear(A,A)) Valid=false;
    }
    Reactions.Init(FVector::ZeroVector,S.Count());
    if (Valid)
    {
        // Публикация стойки не расходует времени. Не заменять интегрированные
        // реакции статическим решением или усилием из следующего полушага.
        Valid=!RollStance || Planted==4;
        for (int K=0;K<S.Count();++K)
            if (!S.Loaded(K) && !Effort.Feet[K].IsZero())
            {
                const auto Arm=((Roots[FSample::Slot(K)]*S.Body).GetLocation()-Center(S))*.01;
                Effort.LoseGrip(K,Arm,(HandAt(S,K)-Center(S))*.01);
            }
        // Поле может сразу погасить остаток ускорения в конечной позе,
        // не меняя усилия лап и уже полученный корпусом импульс.
        if (Valid && (!Running || Cursor+1==Route.Num()) && Dynamics.Velocity.IsNearlyZero() &&
            Dynamics.Omega.IsNearlyZero() && !IsTelekinesisSuppressed(Body))
        {
            BalanceField(S,Effort);
        }
        if (Valid)
            for (int K=0;K<S.Count();++K) Reactions[K]=Effort.Feet[K]/GaitDynamics::Weight;
    }
    double Sum=0;
    for (auto F:Reactions) Sum+=F.Size();
    for (int K=0; K<S.Count(); ++K)
    {
        const int I=FSample::Slot(K);
        if (Valid && Sum>0.) Shares[I]=Reactions[K].Size()/Sum;
        SetFlag(Drivers[I].Get(),"FootLocked",Shares[I]>0);
        SetFlag(Drivers[I].Get(),"Leg7ZCarrying",Shares[I]>0);
    }
    SetFlag(Body,"StanceValid",Valid && Planted>0);
    if (S.Falling) return Running && (Directed || S.Missing==15) && Body->GetActorTransform().Equals(S.Body,.00001);
    return Valid;
}

void FPlan::RememberReleases(int Through,TArray<FRelease>& History) const
{
    for (int J=Cursor+1;J<=Through;++J)
    {
        const auto& Before=Route[J-1];
        for (int K:{Route[J].Swing,Route[J].Partner})
        {
            if (K<0 || K>=Before.Count() || !Before.Loaded(K)) continue;
            const auto& A=Before.Foot(K);
            if (History.Num()==4) History.RemoveAt(0);
            History.Add({A.Component,A.Frame.InverseTransformPosition(A.Point)});
        }
    }
}

void FPlan::Stop(AActor* Body,int Outcome)
{
    if (!Running) return;
    Running=false;
    if (IsValid(Body) && IndexOf(Body,"GaitCommandSerial")==Serial)
    {
        if (Outcome<0 && !Refusals.Contains(Body) && !Body->GetWorld()->bIsTearingDown)
            Refuse(Body,Outcome==-1 ? TEXT("Изменилась опора, поза или команда") :
                Outcome==-2 ? TEXT("Потеря равновесия") : TEXT("Путь или движение лапы небезопасны"));
        for (auto D:Drivers)
        {
            SetFlag(D.Get(),"ClockOwned",false);
            SetFlag(D.Get(),"WalkGuardActive",false);
        }
        SetFlag(Body,"GaitActive",false);
        SetIndex(Body,"GaitResult",Outcome);
        Stance(Body);
    }
    Ahead.Reset();
    if (Outcome!=2)
    {
        NextEdge.Reset();
        ShoreStep.Reset();
    }
    Baking={};
    ShortCrossing=nullptr;
    ClockTask.Reset();
    // A halted mid-swing keeps the exact accepted support set, not the
    // predicted landing. Drop the rest of the preflight at once.
    FSample Held=MoveTemp(Route[Cursor]);
    SpanInProgress.Reset();
    Held.TailHands.Reset();
    Held.RollIndex=INDEX_NONE;
    RollPath.Reset();
    if (Assist && Outcome==2 && Held.Swing<0 && Held.SupportNormal.IsZero() && !Held.Upper.IsEmpty() &&
        !Held.Upper.ContainsByPredicate([](const FAnchor& A){return A.Tripod;}))
    {
        // Retire geometry, not the contact history. Init copies both
        // indices even when the next command selects another planner.
        Held.Upper.Reset();
        Held.Missing&=15;
        Assist=false;
        Reactions.SetNum(4);
    }
    if (Route.Num()>1024)
    {
        // Retire only numeric data. Destroying eight arrays per pose at
        // once can otherwise stall the game thread on long crossings.
        Async(EAsyncExecution::ThreadPool,[Retired=MoveTemp(Route)]() mutable { Retired.Empty(); });
    }
    else Route.Empty();
    Route.Add(MoveTemp(Held));
    Cursor=0;
    TimedThrough=0;
    RatesOfBody.Reset();
}
#include "GaitMotions.inl"
bool PounceReady(AActor* Body,const FBeholderMotionGoal& Goal)
{
    const auto Plan=Plans.FindRef(Body);
    return !Plan || Motion::Leap::Cat::Ready(*Plan,Goal);
}
bool PounceFromWalkReady(AActor* Body,const FBeholderMotionGoal& Walk,const FBeholderMotionGoal& Jump,
    FVector Gate,FVector Along)
{
    const auto P=Plans.FindRef(Body);
    if (!P || !P->PouncePreview || P->PouncePreview->Estimates.IsEmpty()) return true;
    auto& Pending=P->PouncePreview->Walk;
    if (!Pending)
    {
        Pending=MakeShared<Motion::Leap::Cat::FWalkPreview>();
        Pending->Start(*P,Walk,Jump,Gate,Along);
    }
    return Pending->Advance();
}
#if WITH_DEV_AUTOMATION_TESTS
#include "GaitGroundPairs.inl"
#endif
#include "GaitSurfaceOrders.inl"
}

int32 UBeholderGaitMathLibrary::PreviewStrideBrake(AActor* Body,FVector Center)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || Center.ContainsNaN()) return -1;
    const auto Live=Plans.FindRef(Body);
    const auto* Status=Conditions.Find(Body);
    if (!Live || !Live->Running || !Live->CatPath || Live->CatPath->Pace.IsEmpty() ||
        !Status || !Status->Order || Status->Order->Reached || Status->Neutralized()) return -1;
    auto Goal=Status->Order->Target;
    Goal.Center=Center;
    return Motion::Leap::Cat::FBrakePreview::PrepareNext(*Live,Goal);
}

bool UBeholderGaitMathLibrary::RequestGaitMotion(AActor* Body,const TArray<FBeholderMotionGoal>& Goals)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || Goals.IsEmpty() || !Body->GetWorld() ||
        !Body->GetWorld()->IsGameWorld() || Flag(Body,"BodyShiftSaved")) return false;
    const auto Current=Plans.FindRef(Body);
    if (!Current || Current->Route.IsEmpty() || (Current->Deploying && Current->RollPath.IsEmpty()) ||
        !Body->GetActorTransform().Equals(Current->Route[Current->Cursor].Body,1.e-6)) return false;
    auto Order=MakeShared<FMotionOrder>();
    Order->Started=Current->Simulated;
    for (int I=0;I<Goals.Num();++I)
    {
        const auto& Goal=Goals[I];
        if ((Goal.Pounce ? !GaitPounce::Supported(Goal.Bounds) : Goal.Bounds<0 || Goal.Bounds>8) ||
            !FMath::IsFinite(Goal.CruiseSpeed) || Goal.CruiseSpeed<0. ||
            (Goal.CruiseSpeed>0. && (Goal.Jump || Goal.Drop)) ||
            (Goal.Bounds && (!Goal.Jump || Goal.Drop)) ||
            (Goal.WalkApproach!=0. && (!Goal.Pounce || Goal.Bounds!=1 || !(Goal.WalkApproach>=180. && Goal.WalkApproach<=220.))) ||
            (Goal.WalkAfter!=0. && (!Goal.Pounce || Goal.Bounds!=1 || !(Goal.WalkAfter>=80. && Goal.WalkAfter<=220.))) ||
            (Goal.LastFlightDistance!=0. && (!Goal.Pounce || Goal.Bounds!=3)) ||
            (!Goal.Pounce && (!Goal.FlightDirections.IsEmpty() || Goal.FlightHeight!=0. || Goal.FlightDistance!=0.)) ||
            !FMath::IsFinite(Goal.Seconds) || Goal.Seconds<=0. || Goal.Center.ContainsNaN() ||
            Goal.Orientation.ContainsNaN() || Goal.Velocity.ContainsNaN() || Goal.AngularVelocity.ContainsNaN() ||
            Goal.AngularVelocity.Size()>MaxAngularSpeed.GetValueOnGameThread() ||
            (Goal.Reference && (!IsValid(Goal.Reference) || Goal.Reference==Body ||
            Goal.Reference->GetWorld()!=Body->GetWorld()))) continue;
        auto& Item=Order->Goals.AddDefaulted_GetRef();
        Item.Value=Goal;
        Item.Index=I;
        Item.Reference=Goal.Reference.Get();
        Item.Relative=Goal.Reference!=nullptr;
        Item.Value.Reference=nullptr;
    }
    if (Order->Goals.IsEmpty()) return false;
    if (Current->Running && Current->StrikeSlot>=0)
    {
        Remind(Body,EMoveLimit::Role,TEXT("занята начатым ударом. Новое движение отклонено"),Current->StrikeSlot);
        return false;
    }
    Order->Goals.StableSort([](const auto& A,const auto& B){return A.Value.Priority>B.Value.Priority;});
    Conditions.FindOrAdd(Body);
    TSharedPtr<FPlan> Next;
    if (!Motion::Select(*Current,*Order,Next))
    {
        if (Current->Running && !Conditions.FindChecked(Body).Neutralized())
            Remind(Body,EMoveLimit::NewGoal,TEXT("Нет перехода к новому желанию. Сохранена текущая команда"));
        return false;
    }
    Motion::Install(Body,Next,Order);
    return true;
}

bool UBeholderGaitMathLibrary::SetGaitLegHealth(AActor* Body,int32 Slot,double Fraction)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || Slot<0 || Slot>=8 || !Body->GetWorld() ||
        !Body->GetWorld()->IsGameWorld() || !DriverAt(Body,Slot) || !FMath::IsFinite(Fraction) ||
        Fraction<0. || Fraction>1.) return false;
    auto& Status=Conditions.FindOrAdd(Body);
    if (Status.Health[Slot]==Fraction) return true;
    Status.Health[Slot]=Fraction;
    ++Status.LoadRevision;
    if (auto P=Plans.FindRef(Body))
    {
        P->SpanInProgress.Reset();
        P->TimedThrough=0;
        P->Ahead.Reset();
        P->Previewed=false;
        if (!Fraction)
        {
            if (auto* Eyes=Body->FindComponentByClass<UBeholderEyeControl>()) Eyes->ReleaseEye(Slot);
            auto& Pose=P->Route[P->Cursor];
            const int K=Slot/2+4*(Slot%2);
            if (K<Pose.Count()) Pose.Missing|=1<<K;
            // При отказе уже втянутой лапы её массу держит защёлка.
            // Суммарная реакция гнезда и обе скорости остаются прежними.
            if (P->Effort.Hands.Coupled && Pose.FreeSeat(Slot))
            {
                P->Effort.Hands.Seat[K]+=P->Effort.Drive(K);
                P->Effort.Limits[K]=0.;
            }
        }
        const auto* Actual=Chain(P->Legs[Slot].Get());
        const bool Withdraw=!Fraction && Actual && !Actual->IsEmpty() && !Actual->Last().IsZero();
        if (!P->Stance(Body) || Withdraw || Status.Neutralized() ||
            (P->Running && !P->PrepareDynamics(P->Checked)))
            if (!Motion::Recover(Body,*P)) P->Stop(Body,-2);
    }
    return true;
}

double UBeholderGaitMathLibrary::GaitForceLimit(const TArray<FVector>& Chain,double SectionLimit,FVector Direction)
{
    return GaitDynamics::Capacity(Chain,SectionLimit*(Chain.Num()-1),Direction);
}

ABeholderInertialRig* ABeholderInertialRig::FromStance(AActor* Body)
{
    using namespace GaitSurface;
    using namespace GaitDynamics;
    if (!IsInGameThread() || !IsValid(Body) || !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() ||
        Body->GetWorld()->bIsTearingDown || !Flag(Body,"StanceValid") || Flag(Body,"GaitActive")) return nullptr;
    const auto P=Plans.FindRef(Body);
    const auto* Status=Conditions.Find(Body);
    if (!P || !Status || P->Running || !P->Route.IsValidIndex(P->Cursor) ||
        !P->Dynamics.Velocity.IsNearlyZero() || !P->Dynamics.Omega.IsNearlyZero()) return nullptr;
    const auto& S=P->Route[P->Cursor];
    if (!Body->GetActorTransform().Equals(S.Body,.00001) || S.Swing>=0 || !P->RollPath.IsEmpty()) return nullptr;
    const auto Origin=P->Center(S);
    const auto Q=S.Body.GetRotation();
    FSupport Supports[8];
    FBeholderInertialHand Initial[8];
    FWrench Required{FVector::UpVector*(BodyMass*Gravity)};
    for (int I=0;I<8;++I)
    {
        const int K=I/2+4*(I%2);
        auto& H=Initial[I];
        const auto Frame=P->Roots[I]*S.Body;
        const auto& Points=S.Points[I];
        if (Points.Num()<2 || !Points[0].IsNearlyZero() || !(P->Limits[I]>0.)) return nullptr;
        H.Socket=Frame.GetLocation();
        H.Position=Frame.TransformPosition(Points.Last());
        H.Reach=(Points.Num()-1)*P->Limits[I]*Frame.GetScale3D().X;
        H.Anchored=K<S.Count() && S.Loaded(K);
        auto& Leg=Supports[I];
        Leg.Arm=(H.Socket-Origin)*.01;
        Leg.Socket=Frame.GetRotation();
        Leg.Points=Points;
        Leg.Length=(Points.Num()-1)*P->Limits[I];
        Leg.Health=Status->Health[I];
        Leg.Material=LegLimit;
        if (H.Anchored)
        {
            if (!P->Current(S.Foot(K))) return nullptr;
            Leg.Share=Leg.Health;
            Leg.Material=FMath::Max(0.,MaterialLoad(*P,S.Foot(K))-HeadMass*Gravity);
        }
        else
        {
            // Свободную кисть в покое поддерживает лапа, а не внешняя опора.
            H.Drive=-FVector::UpVector*(HeadMass*Gravity);
            if (Leg.Limit(H.Drive)<H.Drive.Size()) return nullptr;
            Required.Add((H.Position-Origin)*.01,-H.Drive);
        }
    }
    FForces Loads;
    if (!Allocate(Supports,Required,0.,Loads)) return nullptr;
    FActorSpawnParameters Params;
    Params.ObjectFlags|=RF_Transient;
    Params.Owner=Body;
    auto* Rig=Body->GetWorld()->SpawnActor<ABeholderInertialRig>(Origin,Q.Rotator(),Params);
    if (!Rig) return nullptr;
    Rig->Source=Body;
    Rig->Center=Origin;
    Rig->Rotation=Q;
    for (int I=0;I<8;++I)
    {
        auto& H=Rig->Hands.Add_GetRef(Initial[I]);
        auto& Limb=Rig->Limbs[I];
        if (H.Anchored) H.Drive=Loads.Feet[I];
        Limb.Mount=Q.UnrotateVector(H.Socket-Origin);
        Limb.Health=Supports[I].Health;
        Limb.Target=H.Drive;
        H.DriveLimit=Supports[I].Limit(H.Drive);
        const auto Frame=P->Roots[I]*S.Body;
        const auto& Points=S.Points[I];
        for (int J=0;J<Points.Num();++J)
        {
            const auto Line=FMath::Lerp(H.Socket,H.Position,double(J)/(Points.Num()-1));
            Limb.Bow.Add(Q.UnrotateVector(Frame.TransformPosition(Points[J])-Line));
        }
        Limb.Points.SetNum(Points.Num());
        Rig->Shape(I);
    }
    return Rig;
}

FBeholderMotionState UBeholderGaitMathLibrary::GaitMotion(AActor* Body)
{
    using namespace GaitSurface;
    FBeholderMotionState Out;
    if (!IsInGameThread() || !IsValid(Body)) return Out;
    const auto P=Plans.FindRef(Body);
    if (const auto* Status=Conditions.Find(Body))
    {
        Out.Suppressed=Status->Suppressed;
        Out.FieldImpulse=Status->FieldImpulse;
        Out.Neutralized=Status->Neutralized();
        if (Status->Order)
        {
            Out.Method=Status->Order->Method;
            // Способ восстановления меняется, но прерванное навигационное
            // желание по-прежнему принадлежит тому же исполнителю.
            const auto& Interrupted=Status->Order->Interrupted;
            Out.SelectedGoal=Interrupted ? Interrupted->Selected : Status->Order->Selected;
            Out.ScheduledSeconds=Status->Order->Scheduled;
            Out.Reached=Status->Order->Reached && !Interrupted && !Status->Order->Unreachable;
        }
    }
    if (!P) return Out;
    if (P->CatPath && Out.Method=="Bound" && P->CatPath->WalkingOut(P->Cursor))
        Out.Method="Walk";
    if (P->CatPath && Out.Method=="Stride")
    {
        const int Step=P->CatPath->Slices[P->Cursor+P->BetweenSamples].Step;
        static const FName Names[]={"Walk","FastWalk","Trot","Run","Gallop"};
        Out.Method=Names[Step<0 ? 0 : int(P->CatPath->Pace[Step])];
    }
    if (Out.Method.IsNone())
        Out.Method=P->Route[P->Cursor].Falling ? "Fall" : P->RollPath.IsEmpty() ? "Walk" : "Roll";
    if (P->Running && !P->VineAxis.IsZero()) Out.Method="Brachiation";
    Out.Velocity=P->Dynamics.Velocity;
    Out.AngularVelocity=P->Dynamics.Omega;
    Out.FieldForce=P->Effort.Field.Applied.Force;
    Out.FieldTorque=P->Effort.Field.Applied.Torque;
    Out.FieldArm=P->Effort.Field.Arm;
    Out.FieldPositive=P->Effort.Field.Positive;
    Out.FieldNegative=P->Effort.Field.Negative;
    Out.FieldSpent=P->Effort.Field.Spent;
    Out.ContactForce=P->Effort.Contact.Force;
    Out.ContactTorque=P->Effort.Contact.Torque;
    Out.Elapsed=P->Simulated;
    Out.LinearImpulse=P->Impulse;
    Out.AngularImpulse=P->AngularImpulse;
    Out.LegLimits.SetNum(8);
    Out.SocketForces.SetNum(8);
    Out.SupportForces.SetNum(8);
    Out.HandVelocities.SetNum(8);
    Out.SeatForces.SetNum(8);
    Out.TetherForces.SetNum(8);
    Out.SuspensionForces.SetNum(8);
    Out.CompressionCm=P->CatWork.Compression*100.;
    Out.StoredJoules=P->CatWork.Stored;
    Out.StrokePeakJoules=P->CatWork.StrokePeak;
    Out.ReturnedJoules=P->CatWork.Returned;
    Out.DissipatedJoules=P->CatWork.Lost;
    Out.TensionImpulses.SetNum(8);
    Out.CoupledHands=P->Effort.Hands.Coupled;
    Out.SystemCenter=P->Dynamics.Center;
    Out.SystemVelocity=P->Dynamics.Velocity;
    const auto& Pose=P->Route[P->Cursor];
    for (int K=0;K<Pose.Count();++K)
        if (Pose.Loaded(K)) Out.PlantedSlots.Add(FSample::Slot(K));
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        Out.SupportForces[I]=P->Effort.Feet[K];
        Out.SeatForces[I]=P->Effort.Hands.Seat[K];
        Out.TetherForces[I]=P->Effort.Hands.Passive[K];
        Out.SuspensionForces[I]=P->Effort.Hands.Suspension[K];
        Out.TensionImpulses[I]=P->Effort.Hands.Tension[K];
        Out.SocketForces[I]=Out.CoupledHands ? P->Effort.Drive(K) : P->Effort.Feet[K];
        Out.LegLimits[I]=P->Effort.Limits[K];
        if (Pose.Points[I].Num()<2) continue;
        const auto Frame=P->Roots[I]*Pose.Body;
        const auto R=Frame.TransformPosition(Pose.Points[I].Last())-P->Dynamics.Center;
        Out.HandVelocities[I]=Out.CoupledHands ? P->Effort.Hands.Velocity[K] :
            K<Pose.Count() && Pose.Loaded(K) ? FVector::ZeroVector : Out.Velocity+(Out.AngularVelocity^R);
        Out.SystemCenter+=R*(GaitDynamics::HeadMass/GaitDynamics::Mass);
        Out.SystemVelocity+=(Out.HandVelocities[I]-Out.Velocity)*(GaitDynamics::HeadMass/GaitDynamics::Mass);
        if (Out.CoupledHands)
            Out.LegLimits[I]=GaitDynamics::Capacity(Pose.Points[I],(Pose.Points[I].Num()-1)*P->Limits[I],
                Frame.GetRotation().UnrotateVector(Out.SocketForces[I]))*Conditions.FindChecked(Body).Health[I];
    }
    return Out;
}

bool UBeholderGaitMathLibrary::KnowsSupport(AActor* Body,AActor* Surface)
{
    if (!IsInGameThread() || !IsValid(Body) || !IsValid(Surface)) return false;
    const auto* Condition=GaitSurface::Conditions.Find(Body);
    return Surface->ActorHasTag("BeholderKnown") || (Condition && Condition->Known.Contains(Surface));
}

bool UBeholderGaitMathLibrary::SuppressTelekinesis(AActor* Body,bool Suppressed)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() ||
        !DriverAt(Body,0)) return false;
    auto& Condition=Conditions.FindOrAdd(Body);
    if (Condition.Suppressed==Suppressed) return true;
    Condition.Suppressed=Suppressed;
    ++Condition.LoadRevision;
    if (auto P=Plans.FindRef(Body))
    {
        P->SpanInProgress.Reset();
        P->TimedThrough=0;
        P->Ahead.Reset();
        P->Previewed=false;
        if (!P->Deploying || !P->RollPath.IsEmpty())
        {
            const auto& Held=P->Route[P->Cursor];
            const bool InAir=!Motion::Holds(Held) && !P->OnTrack();
            if (Suppressed)
            {
                const double Ratio=P->Effort.Hands.Coupled ? GaitDynamics::Mass/GaitDynamics::BodyMass : 1.;
                P->Effort.Total.Force-=P->Effort.Field.Applied.Force*Ratio;
                P->Effort.Total.Torque-=P->Effort.Field.Applied.Torque;
                P->Effort.Field={};
            }
            if (InAir && P->JumpWindow && Condition.Order && Condition.Order->Method=="Jump" &&
                Motion::Leap::Landing(*P,*Condition.Order,true)) return true;
            if (((!P->Running || P->Cursor+1==P->Route.Num() || P->Waiting) && Motion::InMotion(*P)) ||
                !P->Suspension.IsEmpty() ||
                (Suppressed && P->EdgePass && !InAir &&
                    (Motion::Holds(Held)<=2 || Motion::Suspension::AcrossRim(Held))) ||
                (InAir && (Suppressed || Held.Falling)) || !P->Stance(Body) ||
                (P->Running && !(Suppressed ? Motion::ResumeWithoutField(*P) : P->PrepareDynamics(P->Checked))))
            {
                if (!Motion::Recover(Body,*P)) P->Stop(Body,-2);
            }
        }
    }
    return true;
}

bool UBeholderGaitMathLibrary::SetGaitFacing(AActor* Body,EBeholderFacing Mode,AActor* Focus)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() ||
        Mode>EBeholderFacing::Combat || !DriverAt(Body,0)) return false;
    if (Mode==EBeholderFacing::Combat &&
        (!IsValid(Focus) || Focus==Body || Focus->GetWorld()!=Body->GetWorld())) return false;
    auto P=Plans.FindRef(Body);
    if (Flag(Body,"GaitActive"))
    {
        const auto Previous=FacingRequests.FindRef(Body);
        const bool Same=Previous.Mode==Mode && (Mode!=EBeholderFacing::Combat || Previous.Focus.Get()==Focus);
        if (Same) return true;
        // У навигатора ориентация относится к следующему окну. Продолжаем
        // текущий взмах на тех же реакциях. Выданную сквозную скорость
        // можно менять только вместе с проверкой торможения.
        if (!P || !P->Running || !P->Flow || P->Directed || P->Opening || P->Deploying ||
            P->Assist || P->Vault || P->Spatial || P->MovingDeck || P->StrikeSlot>=0 ||
            !P->ReachLoads.IsEmpty() || P->Pivoting || Mode==EBeholderFacing::TurnInPlace ||
            P->Cursor+1>=P->TravelEnd() || !P->Live(Body) || !P->Target.IsValid() ||
            !P->Owner.IsValid() || !P->Traffic || !P->Traffic->Moving.IsEmpty())
        {
            UE_LOG(LogTemp,Verbose,TEXT("Facing retained: mode %d requested %d"),int(Previous.Mode),int(Mode));
            return false;
        }
    }
    else P.Reset();
    if (Mode==EBeholderFacing::Fixed) FacingRequests.Remove(Body);
    else
    {
        auto* Eyes=EyeControl(Body);
        if (!Eyes || !Eyes->SetMainEye(0,1.)) return false;
        FacingRequests.Add(Body,FFacingRequest{Mode,Focus});
    }
    if (P)
    {
        // Если уже начат переход между двумя окнами, сохранить его конец
        // и перепланировать со следующего. Нельзя оборвать принятую дугу.
        auto& Tail=P->JoinedStride && P->Ahead ? *P->Ahead : *P;
        Tail.Ahead.Reset();
        Tail.Previewed=Tail.TriedJoin=false;
        UE_LOG(LogTemp,Verbose,TEXT("Facing change at %s mode %d committed %d"),
            *P->Dynamics.Center.ToString(),int(Mode),P->JoinedStride);
    }
    return true;
}

bool UBeholderGaitMathLibrary::PushGaitBody(AActor* Body,FVector DeltaVelocity)
{
    if (!IsInGameThread() || !IsValid(Body)) return false;
    auto Plan=GaitSurface::Plans.FindRef(Body);
    return Plan && (Plan->Dynamics.Velocity+DeltaVelocity).Size()<=GaitDrive::Speeds[4] &&
        !Plan->Route[Plan->Cursor].Arrest && (Plan->Deflect(DeltaVelocity) ||
        (!DeltaVelocity.ContainsNaN() && DeltaVelocity.Size()>=1. && DeltaVelocity.Size()<=90. &&
         Plan->CatchMotion(DeltaVelocity)));
}

int32 UBeholderGaitMathLibrary::RefreshSurfaceStance(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body)) return 0;
    auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan) return -1;
    if (Plan->Running && !Plan->Owner.IsValid()) Plan->Stop(Body,-1);
    return Plan->Stance(Body) && !Plan->Route[Plan->Cursor].Falling ? 1 : 0;
}

FVector UBeholderGaitMathLibrary::DriveAcceleration(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body)) return FVector::ZeroVector;
    const auto Plan=GaitSurface::Plans.FindRef(Body);
    return Plan ? (Plan->Effort.Total.Force/GaitDynamics::Weight-FVector::UpVector)*980. : FVector::ZeroVector;
}

FVector UBeholderGaitMathLibrary::DriveMoment(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body)) return FVector::ZeroVector;
    const auto Plan=GaitSurface::Plans.FindRef(Body);
    return Plan ? Plan->Effort.Total.Torque*(100./GaitDynamics::Weight) : FVector::ZeroVector;
}

void UBeholderGaitMathLibrary::TravelForecast(AActor* Body,int32& Choice,double& NominalHit,
    TArray<double>& Seconds,TArray<FVector>& Centers,TArray<double>& Speeds)
{
    Choice=-1;
    NominalHit=-1.;
    Seconds.Reset(); Centers.Reset(); Speeds.Reset();
    if (!IsInGameThread() || !IsValid(Body)) return;
    const auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan || !Plan->Running) return;
    const auto& D=Plan->Decision;
    if (D.Centers.IsEmpty())
    {
        // On an incline or a detour report the actual curved trajectory,
        // not a straight extrapolation through a wall. Do not invent a
        // continuation past the last fully swept transition.
        double T=0.;
        int N=0;
        for (auto P=Plan;P;P=P->Ahead)
        {
            for (int J=P->Cursor+1;J<=FMath::Min(P->Checked,P->TravelEnd());++J)
            {
                const double Dt=P->Route[J].Seconds;
                if (!(Dt>0.)) return;
                while (GaitPrediction::Times[N]<=T+Dt)
                {
                    const double Time=GaitPrediction::Times[N++];
                    const FVector A=P->Center(P->Route[J-1]),B=P->Center(P->Route[J]);
                    Seconds.Add(Time);
                    Centers.Add(FMath::Lerp(A,B,(Time-T)/Dt));
                    Speeds.Add((B-A).Size()/Dt);
                    Choice=6;
                    if (N==UE_ARRAY_COUNT(GaitPrediction::Times)) return;
                }
                T+=Dt;
            }
            if (P->Checked+1<P->Route.Num()) break;
        }
        return;
    }
    Choice=int32(D.Choice);
    NominalHit=D.NominalHit;
    for (double Time:GaitPrediction::Times) Seconds.Add(Time);
    Centers=D.Centers;
    Speeds=D.Speeds;
}

TArray<int32> UBeholderGaitMathLibrary::SwingSlots(AActor* Body)
{
    TArray<int32> Result;
    if (!IsInGameThread() || !IsValid(Body)) return Result;
    if (const auto Plan=GaitSurface::Plans.FindRef(Body))
    {
        const auto& S=Plan->Route[Plan->Cursor];
        if (Plan->CatPath)
        {
            for (int K=0;K<4;++K) if (!S.Loaded(K)) Result.Add(GaitSurface::FSample::Slot(K));
            return Result;
        }
        if (S.Falling && !Plan->BoundWindows.IsEmpty())
        {
            for (int K=0;K<S.Count();++K)
                if (!S.Loaded(K)) Result.Add(GaitSurface::FSample::Slot(K));
            return Result;
        }
        if (S.Arrest)
        {
            for (int K=0;K<S.Count();++K) if (S.Missing&(1<<K)) Result.Add(GaitSurface::FSample::Slot(K));
            return Result;
        }
        if (S.Sling)
        {
            for (int K=0;K<S.Count();++K) if (S.Airborne&(1<<K)) Result.Add(GaitSurface::FSample::Slot(K));
            return Result;
        }
        for (const int K:{S.Swing,S.Partner})
            if (K>=0) Result.Add(GaitSurface::FSample::Slot(K));
    }
    return Result;
}

bool UBeholderGaitMathLibrary::RollMotion(AActor* Body,FVector& Velocity,FVector& AngularVelocity,
    double& Slip,int32& Pushes)
{
    Velocity=AngularVelocity=FVector::ZeroVector;
    Slip=0.;
    Pushes=0;
    if (!IsInGameThread() || !IsValid(Body)) return false;
    const auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan || !Plan->Running || !Plan->RollPath.IsValidIndex(Plan->Cursor)) return false;
    const auto& Slice=Plan->RollPath[Plan->Cursor];
    Velocity=Plan->Dynamics.Velocity;
    AngularVelocity=Plan->Dynamics.Omega;
    Slip=Slice.Slip;
    Pushes=Slice.Pushes;
    return Slice.ProtectEye;
}

void UBeholderGaitMathLibrary::ClawContacts(AActor* Body,TArray<int32>& Slots,TArray<FVector>& Points,
    TArray<FVector>& Normals,TArray<FVector>& Forces)
{
    Slots.Reset(); Points.Reset(); Normals.Reset(); Forces.Reset();
    if (!IsInGameThread() || !IsValid(Body)) return;
    const auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan || Plan->Reactions.Num()!=Plan->Route[Plan->Cursor].Count()) return;
    const auto& S=Plan->Route[Plan->Cursor];
    for (int K=0;K<S.Count();++K)
    {
        const bool Striding=Plan->CatPath && Plan->CatPath->Pace.Num();
        if (!S.Loaded(K) || (!Striding && !S.Sling && Plan->Reactions[K].IsZero())) continue;
        GaitSurface::FStrideContact Tips;
        if (S.Sling)
        {
            if (!GaitSurface::Edge::Reactions(*Plan,S,K,Plan->Effort,Tips)) return;
        }
        else if (Striding)
        {
            const auto& Path=*Plan->CatPath;
            const int J=Plan->Cursor+Plan->BetweenSamples;
            const auto Slice=Path.Slices[J];
            const auto& Step=Path.Steps[FMath::Max(0,Slice.Step)];
            const double U=Slice.Until-(Plan->BetweenSamples ? Plan->Route[J].Seconds/Step.Dt : 0.);
            if (!Step.Held(K))
            {
                for (auto& Force:Tips.Forces) Force=FVector::ZeroVector;
            }
            else if (!Tips.Resolve(Path,Step,S.Foot(K),K,U)) return;
        }
        for (int I=0;I<3;++I)
        {
            const auto& Patch=S.Foot(K).Claws[I];
            Slots.Add(GaitSurface::FSample::Slot(K));
            Points.Add(Patch.Point);
            Normals.Add(Patch.Normal);
            Forces.Add(Striding || S.Sling ? Tips.Forces[I]/GaitDynamics::Weight : Plan->Reactions[K]/3.);
        }
    }
}

void UBeholderGaitMathLibrary::SurfaceContacts(AActor* Body,TArray<FVector>& Contacts,
    TArray<FVector>& Normals,TArray<FVector>& Reactions,int32& MovingSlot,int32& Cursor)
{
    Contacts.Reset(); Normals.Reset(); Reactions.Reset();
    MovingSlot=Cursor=-1;
    if (!IsInGameThread() || !IsValid(Body)) return;
    auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan) return;
    const auto& S=Plan->Route[Plan->Cursor];
    for (int K=0;K<S.Count();++K) { Contacts.Add(S.Foot(K).Point); Normals.Add(S.Foot(K).Normal); }
    Reactions=Plan->Reactions;
    if (S.Swing>=0) MovingSlot=GaitSurface::FSample::Slot(S.Swing);
    Cursor=Plan->Cursor;
}

void UBeholderGaitMathLibrary::EndSurfaceGait(AActor* Navigator)
{
    if (!IsInGameThread() || !IsValid(Navigator)) return;
    for (auto& It:GaitSurface::Plans)
        if (!It.Value->Directed && It.Value->Owner.Get()==Navigator) It.Value->Stop(It.Key.Get(),-1);
}

int32 UBeholderGaitMathLibrary::AdvanceGaitDeployment(AActor* Controller,AActor* Body,const TArray<AActor*>& Goals)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || !IsValid(Controller) ||
        !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() || Controller->GetWorld()!=Body->GetWorld() ||
        ObjectField<AActor>(Controller,"DemoHost")!=Body) return -1;
    const int32 State=DeployStand(Controller,Body);
    if (State==1)
        if (auto* Goal=ObjectField<AActor>(Controller,"DemoDestination"); Goal && Goal->ActorHasTag("BeholderCombatDummy"))
        {
            auto* Dummy=Goal->FindComponentByClass<UBeholderCombatDummy>();
            if (!Dummy) return Refuse(Body,TEXT("Манекен недоступен"));
            Dummy->TrainingController=Controller;
            if (MeleeDemo.GetValueOnGameThread() && !FacingRequests.Contains(Body))
                SetGaitFacing(Body,EBeholderFacing::Combat,Goal);
        }
    return State;
}

int32 GaitSurface::DeployStand(AActor* Controller,AActor* Body,FVector* RollFinish,AActor* EdgeNavigator)
{
    const double Now=Body->GetWorld()->GetTimeSeconds();
    auto Plan=Plans.FindRef(Body);
    if (!Plan)
    {
        Refusals.Remove(Body);
        if (auto* Nav=ObjectField<AActor>(Controller,"DemoNavigator")) GaitDrive::Track(Nav,Body);
        if (Flag(Body,"BodyShiftSaved") || Flag(Body,"StanceValid") || Flag(Body,"GaitActive") ||
            Flag(Body,"WalkActive") || Flag(Body,"BalanceActive") || Flag(Body,"NudgeActive")) return -1;
        Plan=MakeShared<FPlan>();
        auto& P=*Plan;
        P.Owner=P.Target=Controller;
        P.Intent=Controller->GetActorTransform();
        P.Deploying=true;
        P.Assist=Body->ActorHasTag("BeholderRollStand");
        if (!P.Init(Body,nullptr) || !P.Deploy() || (P.Assist && !P.BuildRoll()))
        {
            UE_LOG(LogTemp,Warning,TEXT("Deployment refused at sample %d"),P.Route.Num());
            return Refuse(Body,TEXT("Нет устойчивой стартовой постановки лап"));
        }
        if (RollFinish && !P.RollPath.IsEmpty()) *RollFinish=P.Center(P.Route.Last());
        P.Serial=IndexOf(Body,"GaitCommandSerial")+1;
        SetIndex(Body,"GaitCommandSerial",P.Serial);
        SetIndex(Body,"GaitResult",1);
        SetFlag(Body,"GaitActive",true);
        P.Running=true;
        Plans.Add(Body,Plan);
        for (auto D:P.Drivers)
        {
            SetFlag(D.Get(),"ClockOwned",true);
            if (!Invoke(D.Get(),"CaptureWalkCommand")) { P.Stop(Body,-1); return -1; }
        }
    }
    auto& P=*Plan;
    if (P.Directed)
    {
        const auto Order=Conditions.FindChecked(Body).Order;
        return P.Running && !(Order && Order->Recovering && Order->Reached) ? 0 : -1;
    }
    if (!P.Deploying || P.Owner.Get()!=Controller || !P.Running) return -1;
    auto Reject=[&]()
    {
        UE_LOG(LogTemp,Warning,TEXT("Deployment guard refused: checked %d cursor %d"),P.Checked,P.Cursor);
        if (!Refusals.Contains(Body)) Refuse(Body,TEXT("Старт: опора потеряна или путь лапы небезопасен"));
        P.Stop(Body,-4);
        return -1;
    };
    if (!P.Live(Body))
    {
        if (!P.RollPath.IsEmpty() && P.Live(Body,false) && Motion::Recover(Body,P)) return 0;
        return Reject();
    }
    const bool Obstacle=Motion::RollBlocked(P);
    if (Obstacle && Motion::Recover(Body,P)) return 0;
    if (P.LastTime==Now) return 0;
    const double Dt=Now-P.LastTime;
    P.LastTime=Now;
    if (P.Checked+1<P.Route.Num())
    {
        // The longer rolling lane has thousands of swept samples. Spend
        // a little more of a slow frame on preflight, never on pose skips.
        const double Budget=P.RollPath.IsEmpty() ? .004 : FMath::Clamp(.20*Dt,.004,.025);
        const double Until=FPlatformTime::Seconds()+Budget;
        FSweepBatch Sweeps;
        do
        {
            if (!P.Clear(P.Route[P.Checked],P.Route[P.Checked+1],Sweeps))
            {
                if (Sweeps.Obstruction) Refuse(Body,Sweeps.Obstruction,Sweeps.Slot);
                return Reject();
            }
            ++P.Checked;
        } while (P.Checked+1<P.Route.Num() && FPlatformTime::Seconds()<Until);
        return 0;
    }
    if (!P.PrepareDynamics(P.Checked)) return Reject();
    if (EdgeNavigator && P.RollPath.IsEmpty())
        ForecastEdge(P,nullptr,INDEX_NONE,EdgeNavigator,&P.Intent);
    P.Credit+=Dt;
    const double Available=P.Credit,Before=P.Simulated;
    double Allowance=P.RollPath.IsEmpty() ? P.Credit : P.FrameBudget(Dt,P.Checked);
    if (Obstacle) Allowance=FMath::Min(Allowance,Motion::BrakeWindow);
    int Next=P.Cursor;
    while (Next+1<P.Route.Num() && Allowance>=P.Route[Next+1].Seconds)
    {
        const double Seconds=P.Route[++Next].Seconds;
        Allowance-=Seconds;
        P.Credit-=Seconds;
        if (P.Route[Next].OpenBeforeLoad) break;
    }
    if (Next>P.Cursor)
    {
        UBeholderEyeControl* Control=nullptr;
        bool Release=false;
        if (!P.RollPath.IsEmpty())
        {
            Control=Body->FindComponentByClass<UBeholderEyeControl>();
            if (!Control) { P.Credit=Available; return Reject(); }
            const auto& A=P.RollPath[P.Cursor];
            const auto& B=P.RollPath[Next];
            if (!A.ProtectEye && B.ProtectEye && !Control->BeginRoll(P.End.GetLocation()-P.Center(P.Route[P.Cursor])))
            {
                P.Credit=Available;
                return Reject();
            }
            Release=A.ProtectEye && !B.ProtectEye;
            // До закрытия века допустимо ждать только в равновесии.
            // После снятия защиты начинается подъём на четырёх опорах.
            // Остаток округления от последнего импульса торможения
            // не должен снова требовать закрытия уже открывающегося глаза.
            if ((Release || (B.ProtectEye && !B.Omega.IsNearlyZero(1.e-10))) && !Control->RollReady())
            {
                P.Credit=Available;
                if (Control->ProtectingEye() && Control->IsComponentTickEnabled() && Motion::HoldBalance(P)) return 0;
                return Motion::Recover(Body,P) ? 0 : Reject();
            }
        }
        if (!P.CommitChecked(Body,Next))
        {
            P.Credit=FMath::Max(0.,Available-(P.Simulated-Before));
            if (!P.RollPath.IsEmpty() && P.Live(Body,false) && Motion::Recover(Body,P)) return 0;
            return Reject();
        }
        if (Control && Control->ProtectingEye()) Control->TrackRoll(P.Dynamics.Velocity);
        if (Release && P.Cursor==Next) Control->FinishRoll();
    }
    if (P.Cursor+1<P.Route.Num()) return 0;
    P.Stop(Body,2);
    P.Deploying=false;
    P.NewStance=true;
    return 1;
}

int32 UBeholderGaitMathLibrary::AdvanceSurfaceGait(AActor* Navigator,AActor* Body,AActor* Goal)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || !IsValid(Goal) || !Flag(Navigator,"Active") ||
        !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() || Goal->GetWorld()!=Body->GetWorld() ||
        ObjectField<AActor>(Navigator,"CommandHost")!=Body || ObjectField<AActor>(Navigator,"CommandGoal")!=Goal ||
        IndexOf(Navigator,"Phase")!=0) return -1;
    const auto Old=Plans.FindRef(Body);
    if (Old && Old->Directed && !Motion::HandBack(Body,Navigator,Goal,*Old))
    {
        const auto* Status=Conditions.Find(Body);
        const auto Order=Status ? Status->Order : nullptr;
        // Отказ маршрута сообщаем после торможения, чтобы остановка
        // навигатора не оборвала манёвр вместе с ненулевой скоростью.
        return Old->Running && !(Order && Order->Recovering && Order->Reached &&
            Order->Navigator==Navigator && Old->Target==Goal) ? 1 : -1;
    }
    if (const auto* Status=Conditions.Find(Body); Status && Status->Neutralized()) return -1;
    GaitDrive::Track(Navigator,Body);
    const double Time=Body->GetWorld()->GetTimeSeconds();
    UBeholderCombatDummy* Dummy=nullptr;
    if (Goal->ActorHasTag("BeholderCombatDummy"))
    {
        Dummy=Goal->FindComponentByClass<UBeholderCombatDummy>();
        auto* Demo=Dummy ? Dummy->TrainingController.Get() : nullptr;
        if (!Demo || ObjectField<AActor>(Demo,"DemoHost")!=Body || ObjectField<AActor>(Demo,"DemoNavigator")!=Navigator ||
            ObjectField<AActor>(Demo,"DemoDestination")!=Goal || IndexOf(Demo,"DemoPhase")!=4) return -1;
        if (!MeleeDemo.GetValueOnGameThread() && Old && !Old->Running)
            return Old->Stance(Body) ? 3 : -1;
        if (!Flag(Navigator,"Pursuing"))
        {
            // The placed demo issues RequestNavigate after engaging its stance.
            auto* RangeField=Field<FDoubleProperty>(Navigator,"AttackRange");
            if (!RangeField) return -1;
            RangeField->SetPropertyValue_InContainer(Navigator,StrikeDistance);
            SetFlag(Navigator,"Pursuing",true);
        }
        // AdvanceNavigation counts each change to the target's root as
        // a redirect. The mannequin's root is its simulating mesh: while
        // down it is deliberately not pursued, even at high frame rates.
        if (Dummy->bFallen) SetIndex(Navigator,"Redirects",0);
    }
    if (Old && Old->Running)
    {
        if (Old->Owner.Get()!=Navigator || Old->Target.Get()!=Goal) return -1;
        auto& P=*Old;
        if (P.LastTime==Time) return 1;
        if (P.StrikeSlot>=0) return P.AdvanceStrike(Body,Dummy,Time);
#if WITH_DEV_AUTOMATION_TESTS
        if (Motion::BypassForecast.GetValueOnGameThread()==2 && P.Live(Body) && Motion::Recover(Body,P)) return 1;
#endif
        GaitMeter::FSample Timer(GaitMeter::Surface);
        auto Unstable=[&]()
        {
            if (Motion::Recover(Body,P)) return 1;
            P.Stop(Body,-2);
            return -1;
        };
        auto Wait=[&]() { return Motion::HoldUntil(P,Time) ? 1 : Unstable(); };
        // На стыке скорость может быть нулевой, а усилия ещё тормозными.
        // В таком состоянии нельзя ждать проверки следующего шага.
        // Без проверенного торможения замена требуется в этом же тике.
        auto ReplaceBeforeDrift=[&]()
        {
            if (!Motion::InMotion(P) || !Motion::Still(P) || P.Cursor || P.BetweenSamples ||
                !P.OnFeet() || P.FinalSpeed || P.EdgePass || P.Pivoting ||
                (!BrakeBeforeSearch(P) && !P.Reposition(true))) return false;
            SetIndex(Navigator,"ActivePace",P.Pace);
            return true;
        };
        P.Traffic->Observe(Body->GetWorld(),P.Center(P.Route[P.Cursor]),P.BoundsQuery);
        if (P.MovingDeck && !P.Ride(Body,Time-P.LastTime))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Carrier binding refused at %d"),P.Cursor);
            if (Motion::Recover(Body,P)) return 1;
            P.Stop(Body,-2);
            return -1;
        }
        if (P.ClockTask && P.ClockTask->Stroke.IsValid())
        {
            // Сетка до подгонки содержит лишь ориентиры. До получения
            // результата не передавать её проверке движения или исполнителю.
            if (!P.Live(Body))
            {
                if (P.Live(Body,false)) return Unstable();
                P.Stop(Body,-1);
                return -1;
            }
            if (Motion::InMotion(P)) return Unstable();
            if (!P.ClockTask->Stroke.IsReady()) return Wait();
            auto Task=MoveTemp(P.ClockTask);
            if (!Task->Current(P) || P.RequestedPace!=IndexOf(Navigator,"Pace") ||
                P.Tempo!=GaitDrive::MovementRate(Body,Navigator))
            {
                // Даже при неизменном положении тела могло измениться поле.
                // Начать новый поиск из сохранённой стойки.
                if (!Motion::HoldUntil(P,Time)) return Unstable();
                P.Stop(Body,2);
                return 1;
            }
            if (!TakeStroke(P,*Task))
            {
                if ((Task->ShortExchange && P.OverlapSheet(P.Intent.GetLocation(),P.EdgeRetryNormal)) ||
                    P.RetryEdge()) return Wait();
                P.Stop(Body,-4);
                return -1;
            }
            SetIndex(Navigator,"ActivePace",P.Pace);
        }
        if (P.Baking.IsValid())
        {
            if (!P.Live(Body))
            {
                if (P.Live(Body,false) && Motion::Recover(Body,P)) return 1;
                P.Stop(Body,-1);
                return -1;
            }
            if (!P.Baking.IsReady()) return Wait();
            if (!P.Collect())
            {
                if (Motion::InMotion(P) && Motion::Recover(Body,P)) return 1;
                P.Stop(Body,-4);
                return -1;
            }
            if (P.Baking.IsValid()) return Wait();
            if (!Motion::InMotion(P) && !Motion::HoldUntil(P,Time)) return Unstable();
        }
        if (!P.Live(Body))
        {
            if (!P.Live(Body,false)) { P.Stop(Body,-1); return -1; }
            if (P.Opening)
            {
                if (Motion::Recover(Body,P)) return 1;
                P.Stop(Body,-1);
                return -1;
            }
#if WITH_DEV_AUTOMATION_TESTS
            // Предварительно рассчитанный CatchBank иначе перехватит
            // провал раньше, чем диагностика дойдёт до отказа прогнозов.
            if (Motion::BypassForecast.GetValueOnGameThread() && Motion::Recover(Body,P)) return 1;
#endif
            const bool Repaired=!P.ReachLoads.IsEmpty() ? false : P.EdgePass ? P.CatchEdge() : P.Assist ? P.Rescue() : P.Vault ?
                P.ReplaceCrossing() : (P.RedirectLanding() || P.CatchDrop() || P.CatchMotion());
            if (!Repaired || !P.Live(Body))
            {
                if (Motion::Recover(Body,P)) return 1;
                P.Stop(Body,-1);
                return -1;
            }
            P.SpanInProgress.Reset();
            P.Route[P.Cursor].TailHands.Reset();
            P.ClockTask.Reset();
            P.TimedThrough=0;
            P.VineForecast.Reset();
            P.FirstBrace.Reset();
            P.ShoreStep.Reset();
        }
        if (P.Waiting)
        {
            if (!Motion::HoldUntil(P,Time)) return Unstable();
            if (Time<P.RetryTime && P.PreviewRevision==P.Traffic->Revision) return 1;
            // Retain ownership and all contact/command guards during a
            // prolonged yield. Only issue a fresh command at a new goal.
            const FVector Delta=(Goal->GetActorLocation()-Body->GetActorLocation())*FVector(1,1,0);
            const int Mode=IndexOf(Navigator,"Pace");
            P.Waiting=false;
            P.Tempo=GaitDrive::MovementRate(Body,Navigator);
            if (Mode>=0 && Mode<=4 && Goal->GetActorTransform().Equals(P.Intent,.001) &&
                P.TimedCruise(Delta.GetSafeNormal(),Delta.Size()-Scalar(Navigator,"AttackRange"),
                    Scalar(Navigator,"TravelLimit"),Mode,0.))
            {
                SetIndex(Navigator,"ActivePace",P.Pace);
                return 1;
            }
            if (!P.Waiting) P.Stop(Body,2);
            return 1;
        }
        if (P.Intercept(0.,.5))
        {
            if (!Motion::HoldUntil(P,Time)) return Unstable();
            P.Ahead.Reset();
            P.Previewed=false;
            if (!P.Cursor && P.Route[0].Swing<0 && !P.Assist && !P.MovingDeck &&
                !P.ArrivalEnd && !P.Vault && !P.Opening && P.Waypoints.IsEmpty())
            {
                P.Route[0].ExitVelocity=FVector::ZeroVector;
                P.Stop(Body,2);
            }
            return 1;
        }
        if (P.ClockTask) P.CopyTerrainSlice(Time-P.LastTime);
        if (P.Checked+1<P.Route.Num() && P.Cursor>=P.EntryBrake)
        {
            // Complete the remaining checks before the first lift. Count
            // no time spent here as motion credit or skipped transitions.
            const double DeltaTime=Time-P.LastTime;
            const double Budget=(P.Vault || P.Assist || P.Spatial) && DeltaTime>.045 ? FMath::Min(DeltaTime*.22,.07) : .0025;
            const double Until=FPlatformTime::Seconds()+Budget;
            FSweepBatch Sweeps;
            do
            {
                if (!P.PreflightNext(Sweeps))
                {
                    P.ClockTask.Reset();
                    if (ReplaceBeforeDrift()) break;
                    if (Motion::InMotion(P)) return Unstable();
                    if (P.RetryLink() || P.RetryFace() || P.RetryEdge())
                    {
                        SetIndex(Navigator,"ActivePace",P.Pace);
                        return Wait();
                    }
                    // A turn target is only a bearing, never a destination
                    // for the translational recovery planner.
                    if (!P.Pivoting && (P.Reroute(IndexOf(Navigator,"Pace")) ||
                        (P.ApproachTrial && RetryApproach(P)) || P.Reposition()))
                    {
                        SetIndex(Navigator,"ActivePace",P.Pace);
                        return Wait();
                    }
                    UE_LOG(LogTemp,Warning,TEXT("Surface preflight refused at %d"),P.Checked+1);
                    if (Sweeps.Obstruction) Refuse(Body,Sweeps.Obstruction,Sweeps.Slot);
                    P.Stop(Body,-4);
                    return -1;
                }
                // На входе без прогноза тоже совмещаем проверку мира с
                // подбором времени. Дожидаемся окончательной геометрии
                // амортизации. До полной проверки Take запрещён.
                if (!P.ClockTask && P.Checked==(P.Assist ? 1 : FMath::Max(1,P.ArrivalEnd)) &&
                    (P.Assist || (P.Vault && !P.CheckedRunway)) &&
                    FClockTask::Eligible(P) && !Motion::InMotion(P))
                    P.ClockTask=MakeShared<FClockTask>(P,false);
            } while (P.Checked+1<P.Route.Num() && (FPlatformTime::Seconds()<Until ||
                (P.Cursor>=P.CheckedRunway && Motion::InMotion(P))));
            if (P.Checked+1<P.Route.Num() && P.Cursor>=P.CheckedRunway) return Wait();
        }
        const double Dt=Time-P.LastTime;
        bool Timed=false,Attempted=false;
        // После последнего касания скорость может уже погаснуть, а тяга
        // ещё тормозит. Не перебирать до 36 подгонок с этой реакцией
        // в одном тике. Сначала физически закончить передачу веса, затем
        // вернуть проверенную сетку через штатный стык с Ahead.
        if ((P.BridgeStep || (P.LowPass() && P.Checked>256)) && P.OnFeet() &&
            !P.Cursor && !P.FinalSpeed && !P.ClockTask && !P.EdgePass && !P.ArrivalEnd &&
            FClockTask::Eligible(P) && Motion::Still(P) && !Motion::Balanced(P))
            BrakeBeforeSearch(P,true);
        if (P.Checked+1==P.Route.Num() && FClockTask::Eligible(P))
        {
            const bool CanWait=!Motion::InMotion(P);
            if (P.ClockTask && !P.ClockTask->Current(P))
            {
                if (P.ClockTask->Terrain)
                    UE_LOG(LogTemp,Verbose,TEXT("Terrain clock stale at %s"),*P.Dynamics.Center.ToString());
                P.ClockTask.Reset();
            }
            if (CanWait && !P.ClockTask) P.ClockTask=MakeShared<FClockTask>(P,false);
            if (CanWait && P.ClockTask->Waiting()) return Wait();
            if (P.ClockTask && !P.ClockTask->Waiting())
            {
                Attempted=P.ClockTask->Job.IsValid();
                Timed=P.ClockTask->Take(P);
                if (FClockTask::GroundTurn(P))
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Detour clock at %s intervals %d accepted %d balanced %d"),
                        *P.Dynamics.Center.ToString(),P.Checked,Timed,Motion::Balanced(P));
                }
                else if (FClockTask::NarrowStep(P))
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Narrow clock at %s intervals %d accepted %d balanced %d"),
                        *P.Dynamics.Center.ToString(),P.Checked,Timed,Motion::Balanced(P));
                }
                else if (P.BridgeStep || (P.LowPass() && P.Checked>256))
                    UE_LOG(LogTemp,Verbose,TEXT("Local clock at %s intervals %d accepted %d balanced %d"),
                        *P.Dynamics.Center.ToString(),P.Checked,Timed,Motion::Balanced(P));
            }
            if (FClockTask::LongTerrain(P) || (P.ClockTask && P.ClockTask->Terrain))
                UE_LOG(LogTemp,Verbose,TEXT("Terrain clock at %s intervals %d accepted %d still %d balanced %d speed %s"),
                    *P.Dynamics.Center.ToString(),P.Checked-P.Cursor,Timed,Motion::Still(P),Motion::Balanced(P),
                    *P.Dynamics.Velocity.ToString());
        }
        P.ClockTask.Reset();
        if (!(Attempted ? Timed : P.PrepareDynamics(P.Checked)) && !ReplaceBeforeDrift())
        {
            const bool Resting=!Motion::InMotion(P);
            const bool Local=Resting && !P.Cursor && !P.BetweenSamples && P.OnFeet() && !P.FinalSpeed && !P.EdgePass;
            const bool Narrow=Local && (P.ApproachTrial || (Attempted && FClockTask::NarrowStep(P)));
            if (Resting && (P.RetryLink() || P.RetryFace() || P.RetryEdge() ||
                (Narrow && RetryApproach(P)) || (Local && P.Reposition())))
            {
                SetIndex(Navigator,"ActivePace",P.Pace);
                return Wait();
            }
            // Если не построен даже первый местный шаг, SearchPass ещё
            // нулевой. Возврат той же стойки запустил бы тот же поиск.
            if ((P.SearchPass || Narrow) && !P.Cursor && !P.BetweenSamples && SurfaceTarget(P) &&
                P.Effort.Hands.Coupled && Motion::Still(P) && Motion::Balanced(P) &&
                P.Live(Body) && P.Stance(Body) && Motion::HoldUntil(P,Time))
            {
                Conditions.FindChecked(Body).Order->Unreachable=true;
                Refuse(Body,TEXT("Для следующего шага не хватает тяги. Стойка сохранена"));
                UE_LOG(LogTemp,Display,TEXT("Surface search exhausted at %s after %d narrow %d"),
                    *P.Dynamics.Center.ToString(),P.SearchPass,Narrow);
                P.Stop(Body,-2);
                return -1;
            }
            if (Motion::Recover(Body,P)) return 1;
            Refuse(Body,TEXT("Недостаточно силы или момента для движения"));
            P.Stop(Body,-2);
            return -1;
        }
        P.FaceTrial.Reset();
        P.LinkWaypoints.Reset();
        {
            GaitMeter::FSample ForecastTime(GaitMeter::Forecast);
            Vines::Prepare(P,Dt);
            ForecastBrace(P);
            ForecastEdge(P);
            ForecastGround(P);
        }
        P.LastTime=Time;
        // На редких кадрах обязательные позы взмаха не должны съедать
        // остаток времени передачи веса. Возвращаем его на четырёх опорах.
        const double CarryLimit=P.ReachJoin>=0 ? FMath::Clamp(3.*Dt,.35,1.) : .35;
        const double CreditLimit=P.Cursor+1<P.Route.Num() ? FMath::Max(CarryLimit,P.Route[P.Cursor+1].Seconds) : CarryLimit;
        P.Credit+=FMath::Max(0.,Dt);
        if (P.Flow || P.Spatial || P.Assist || (P.Tempo>1. && !P.Route[0].Falling))
        {
            const bool Settling=P.Handoff>=0 && P.Cursor>=P.Handoff;
            int Through=P.Cursor<P.EntryBrake ? P.EntryBrake :
                P.Checked+1<P.Route.Num() ? P.CheckedRunway : P.Route.Num()-1;
            // Pose samples have their own physical durations. Keep the
            // speculative planner at up to 60 Hz regardless of render rate.
            // Live contact, impact and traffic checks still run every tick.
            if (P.Flow && !P.Opening && !P.Prescribed && !Settling && Through+1==P.Route.Num())
            {
                const auto Continuation=P.Ahead;
                P.PreviewSeconds+=Dt;
                if (!P.Previewed || P.PreviewSeconds>=1./60.-1.e-6 || P.PreviewRevision!=P.Traffic->Revision)
                {
                    GaitMeter::FSample ForecastTime(GaitMeter::Forecast);
                    P.Forecast(P.PreviewSeconds,P.ForecastDepth(P.PreviewSeconds));
                    P.PreviewSeconds=0.;
                }
                if (P.JoinedStride && Continuation!=P.Ahead)
                {
                    // Цель, темп или будущая опора изменились. До движения
                    // пересчитать остановку из фактической скорости.
                    P.TimedThrough=0;
                    if (!P.PrepareDynamics(Through))
                    {
                        if (Motion::Recover(Body,P)) return 1;
                        P.Stop(Body,-2);
                        return -1;
                    }
                }
                if (P.ReachJoin>P.Cursor && P.Ahead) Through=P.ReachJoin;
                if (P.ReachLoads.IsEmpty() && !P.StrideTimes.IsEmpty() && !P.TriedJoin) P.JoinStride();
                {
                    GaitMeter::FSample ForecastTime(GaitMeter::Forecast);
                    ForecastTerrain(P);
                    ForecastBeyond(P);
                }
            }
            const int BeforeAdvance=P.Cursor;
            int Next=P.Cursor;
            const double Available=P.Credit,Before=P.Simulated;
            int Cap=Dt>.1 && !Settling ? FMath::Max(1,P.TravelEnd()/8) :
                (P.GradeAxis.IsZero() && P.Tempo==1. ? 16 : 32);
            // В ходе корпуса без переноса кистей плотность геометрической
            // сетки не должна навязывать восемь кадров. Разрешить штатный
            // пакет, только пока сохраняются те же неподвижные опоры.
            if (Dt>.1 && Cap<32 && P.Spatial && P.Assist && !P.Prescribed &&
                !P.MovingDeck && P.Traffic->Moving.IsEmpty() && P.Effort.Impacts.IsEmpty())
            {
                const auto& Base=P.Route[Next];
                int J=Next;
                while (J<Through && J-Next<32 && Base.Swing<0 && Base.Partner<0)
                {
                    const auto& S=P.Route[J+1];
                    if (S.Swing>=0 || S.Partner>=0 || S.Count()!=Base.Count() || S.Missing!=Base.Missing ||
                        S.Arrest || S.Falling || S.RimPivot || S.OpenBeforeLoad || S.MidSwing) break;
                    bool Same=true;
                    for (int K=0;K<S.Count();++K)
                        if (S.Loaded(K)!=Base.Loaded(K) || (S.Loaded(K) && !S.Foot(K).SameSupport(Base.Foot(K))))
                        { Same=false; break; }
                    if (!Same) break;
                    ++J;
                }
                Cap=FMath::Max(Cap,J-Next);
            }
            double Budget=P.FrameBudget(Dt,Through);
            if (P.ReachJoin>=0 && Dt>.1) Budget=FMath::Min(Budget,1.5*Dt);
            const bool CanSplit=P.CanSubstep(Dt);
            const bool Flight=CanSplit && P.StrideTimes.IsValidIndex(Next+1);
            // На редком тике между касанием и следующим взмахом успевают
            // пройти и выход в равновесие, и разгрузка. Дать им общий
            // бюджет с началом взмаха, если стойка уже была опубликована.
            // Смена контакта, удар и передача команды остаются границами.
            const auto& Stance=P.Route[Next];
            const bool Four=!P.Assist && !P.Spatial && P.Flow && Stance.Count()==4 && !Stance.Missing;
            // После опубликованной посадки на потолке Hold разгружает
            // одну из четырёх верхних кистей за 0,05 с. При неизменных
            // опорах остатка кадра хватает на начало её переноса.
            // Отсутствие нижнего захвата определяется Tripod, а не только
            // маской утраты лапы. На нижней грани сохраняется EdgePass.
            const bool Overhead=P.Assist && P.Spatial && Stance.Count()==8 &&
                Stance.Partner<0 && Stance.Up().Z<-.999 && !Stance.RimPivot &&
                Stance.Loaded(4) && Stance.Loaded(5) && Stance.Loaded(6) && Stance.Loaded(7) &&
                Motion::Holds(Stance)==4 &&
                Next+2<=Through && P.Route[Next+1].Swing<0 && P.Route[Next+1].Unload>=4 &&
                P.Route[Next+2].Swing==P.Route[Next+1].Unload && P.Route[Next+2].Partner<0 &&
                !P.Route[Next+1].RimPivot && !P.Route[Next+2].RimPivot &&
                P.Route[Next+1].Missing==Stance.Missing && P.Route[Next+2].Missing==Stance.Missing;
            const bool PaidTransfer=Dt>.1 && Available>1.25*Dt && !P.OnFeet() && (Four || Overhead) &&
                !P.Vault && !P.MovingDeck && !P.Prescribed && Stance.Swing<0 &&
                P.Traffic->Moving.IsEmpty() && P.ReachLoads.IsEmpty() && P.Effort.Impacts.IsEmpty();
            if (PaidTransfer && Overhead)
                UE_LOG(LogTemp,Verbose,TEXT("Ceiling transfer at %s slot %d credit %.4f"),
                    *P.Dynamics.Center.ToString(),FSample::Slot(P.Route[Next+1].Unload),Available);
            if (PaidTransfer)
            {
                // Лимит в половину взмаха не учитывает добавленные перед
                // ним Rest и Hold. Если время уже накоплено, дойти ровно
                // до середины взмаха, сохранив раскрытие и посадку отдельно.
                Budget=FMath::Min(Available,3.*Dt);
                Cap+=2;
            }
            bool Opened=false,Required=false;
            // A tight wrist turn on any face can take much longer than
            // one render frame. Smoothing must not starve a fully paid
            // sample, even when the accumulated credit reaches its cap.
            if (Next<Through && P.Credit>=P.Route[Next+1].Seconds &&
                (!CanSplit || P.Credit>=CreditLimit || P.Credit>=(Flight ? 3. : 2.)*Dt))
                Budget=FMath::Max(Budget,P.Route[Next+1].Seconds);
            while (Next<Through && Budget+1.e-9>=P.Route[Next+1].Seconds && Next-P.Cursor<Cap)
            {
                if (Next>P.Cursor && P.Route[Next].Swing<0 && P.Route[Next+1].Swing>=0 &&
                    !(PaidTransfer && P.Route[Next].Body.Equals(P.Route[P.Cursor].Body,1.e-8) &&
                      P.Route[Next].Unload==P.Route[Next+1].Swing && P.Route[Next].Transfer==1.)) break;
                if (Opened && P.Route[Next+1].Swing<0) break;
                if (Next>P.Cursor && P.Assist)
                {
                    bool Seat=false;
                    for (int I=0;I<8;++I)
                        if (P.Route[Next+1].Points[I].Last().IsZero() && !P.Route[Next].Points[I].Last().IsZero() &&
                            !P.Route[Next+1].Last[I].Equals(P.Route[P.Cursor].Last[I],1.e-7)) Seat=true;
                    if (Seat) break;
                }
                P.Credit-=P.Route[++Next].Seconds;
                Budget-=P.Route[Next].Seconds;
                // The rig consumes a published angle on its next evaluation.
                // Never coalesce the last in-air spread into the loaded pose.
                if (P.Route[Next].OpenBeforeLoad)
                {
                    if (!Flight) { Required=true; break; }
                    Opened=true;
                }
                if (Next==P.CheckedRunway || Next==P.EntryBrake) break;
                // A short beat can fit entirely in the available credit
                // even at normal frame rates. Never publish the reopened
                // tripod as the first airborne pose. Keep the unused time.
                if (P.Route[Next].MidSwing && (Dt>.1 || !P.Route[P.Cursor].InCurl)) { Required=true; break; }
                if (!Settling && P.Route[Next].Swing<0 && P.Route[Next-1].Swing>=0) break;
            }
            // Не переходить за обязательную позу и не начинать новый
            // перенос в кадре касания. Дробить можно лишь следующий интервал.
            if (CanSplit && Next==P.Cursor && Next<Through && P.Credit>=2.*Dt &&
                P.Credit<P.Route[Next+1].Seconds) Budget=P.Credit;
            const double Partial=CanSplit && Next<Through && Budget>=.0002 &&
                Budget<P.Route[Next+1].Seconds && (Next==P.Cursor ||
                (Next-P.Cursor<Cap && !Required &&
                 Next!=P.EntryBrake && Next!=P.CheckedRunway && Next!=P.Handoff &&
                 (P.Route[Next].Swing>=0 || (P.Route[Next-1].Swing<0 && P.Route[Next+1].Swing<0))))
                ? Budget : 0.;
            if ((Next>P.Cursor || Partial>0.) && !P.CommitChecked(Body,Next,nullptr,Partial))
            {
                UE_LOG(LogTemp,Warning,TEXT("Drive commit refused %d -> %d"),P.Cursor,Next);
                P.Credit=FMath::Max(0.,Available-(P.Simulated-Before));
                if (P.Live(Body,false) && Motion::Recover(Body,P)) return 1;
                P.Stop(Body,-4);
                return -1;
            }
            // Без продолжения можно исполнить сразу несколько уже проверенных
            // интервалов. Обслужить пройденные метки, не расходуя новый кадр
            // на каждую и не возвращая интегратор к пропущенной позе.
            while (P.ReachJoin>=0 && P.ReachJoin<P.Cursor && !P.Ahead)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach crossing %d -> %d join %d exit %d ahead 0"),
                    BeforeAdvance,P.Cursor,P.ReachJoin,P.ReachExit);
                P.ReachJoin=P.ReachJoin<P.ReachExit ? P.ReachExit : INDEX_NONE;
                P.Previewed=false;
            }
            if (P.ReachJoin>=0 && P.Cursor==P.ReachJoin)
                UE_LOG(LogTemp,Verbose,TEXT("Reach node %d -> %d join %d exit %d ahead %d"),
                    BeforeAdvance,P.Cursor,P.ReachJoin,P.ReachExit,P.Ahead.IsValid());
            if (P.Cursor+1<P.Route.Num() && P.Cursor!=P.Handoff && P.Cursor!=P.ReachJoin) return 1;
            GaitMeter::FSample TransferTime(GaitMeter::Handoff);
            if (P.RetryLocal)
            {
                if (Motion::InMotion(P) || !Motion::HoldUntil(P,Time)) return Unstable();
                auto Local=P.Continuation(P.Route.Last());
                Local->Dynamics=P.Dynamics;
                Local->Serial=P.Serial;
                Local->Running=true;
                Local->LastTime=Time;
                Local->Reactions=P.Reactions;
                Local->SearchPass=P.SearchPass;
                Local->DesiredDrop=P.DesiredDrop;
                if (!Local->Reposition() || !Local->Live(Body)) return Unstable();
                SetIndex(Navigator,"ActivePace",Local->Pace);
                Plans.Add(Body,Local);
                return 1;
            }
            // Проверенная геометрия следующего подвесного шага ещё не
            // гарантирует допустимую тягу. Сначала закончить торможение
            // текущего. Тогда можно проверить и другие порядки переноса
            // без срыва с четырёх захватов при отказе первой пробы.
            if (P.Ahead && (P.Ahead->FaceTrial || LongApproach(P)) &&
                !Motion::Balanced(P) && SettleSurface(P)) return 1;
            // A late traffic revision can leave a new cycle with only
            // one frame of runway. Finish its sweeps here if possible;
            // missing the window means stopping in the crossing itself.
            if (P.Cursor==P.Handoff && P.Ahead && !P.Ahead->Vault &&
                !P.Traffic->Moving.IsEmpty() && P.Ahead->Checked+1<P.Ahead->Route.Num())
            {
                auto& Join=*P.Ahead;
                const double Until=FPlatformTime::Seconds()+.010;
                bool Safe=Join.ArrivalEnd || Join.CarryLanding(P);
                FSweepBatch Sweeps;
                while (Safe && Join.Checked+1<Join.Route.Num() && FPlatformTime::Seconds()<Until)
                    Safe=Join.PreflightNext(Sweeps);
                if (!Safe) P.Ahead.Reset();
            }
            // Пока рельеф проверен лишь частично, разрешена только
            // проверенная амортизация на четырёх уже принятых опорах.
            if (AdoptForecast(P,Body,Navigator,Goal,Time)) return 2;
            if (P.Cursor==P.ReachJoin)
            {
                // Длина остатка сама по себе может исключить ещё один
                // длинный шаг. Штатный выход не означает нехватку прогноза.
                P.Ahead.Reset();
                P.ReachJoin=P.Cursor<P.ReachExit ? P.ReachExit : INDEX_NONE;
                P.Previewed=false;
                return 1;
            }
            if (P.Cursor==P.Handoff || (P.JoinedStride && P.StrideSpeed>0.))
            {
                if (P.Ahead && (P.Ahead->Baking.IsValid() || P.Ahead->Checked+1<P.Ahead->Route.Num()))
                    UE_LOG(LogTemp,Display,TEXT("Прогноз не готов к смене шага: %s"),
                        P.JoinedStride ? TEXT("запрошено восстановление") : TEXT("оставлена амортизация на опорах"));
                P.Ahead.Reset();
                if (P.JoinedStride)
                {
                    // Сквозная скорость уже набрана. Стационарная
                    // амортизация старого плана для такой скорости не годится.
                    if (Motion::Recover(Body,P)) return 1;
                    P.Stop(Body,-2);
                    return -1;
                }
                return 1;
            }
            if (P.MovingDeck)
            {
                // Keep command ownership through the hand-off. The next
                // cycle starts in the measured deck frame and steers back
                // to the world goal, even if the platform drifted sideways.
                const auto& Held=P.Route[P.Cursor];
                const FVector To=(Goal->GetActorLocation()-P.Center(Held))*FVector(1,1,0);
                const double Left=To.Size()-Scalar(Navigator,"AttackRange");
                if (Left>Scalar(Navigator,"Acceptance") && Left>=1.)
                {
                    auto NextPlan=P.Continuation(Held);
                    NextPlan->MovingDeck=true;
                    NextPlan->DeckVelocity=P.DeckVelocity;
                    NextPlan->DeckAcceleration=P.DeckAcceleration;
                    NextPlan->DeckMotion=P.DeckMotion;
                    NextPlan->Serial=P.Serial;
                    NextPlan->LastTime=Time;
                    NextPlan->Credit=P.Credit;
                    NextPlan->Running=true;
                    NextPlan->Reactions=P.Reactions;
                    if (!NextPlan->Cruise(To.GetSafeNormal(),Left,Scalar(Navigator,"TravelLimit"),1) ||
                        !NextPlan->Live(Body))
                    {
                        if (Motion::Recover(Body,P)) return 1;
                        P.Stop(Body,-2);
                        return -1;
                    }
                    Plans.Add(Body,NextPlan);
                    return 2;
                }
            }
            if (SettleSurface(P)) return 1;
            P.Stop(Body,2);
            return P.Opening ? 1 : 2;
        }
        for (int J=0; J<(Dt>.1 ? 16 : 2) && P.Cursor+1<P.Route.Num(); ++J)
        {
            const double Seconds=P.Route[P.Cursor+1].Seconds;
            if (P.Credit<Seconds) break;
            const double Available=P.Credit,Before=P.Simulated;
            P.Credit-=Seconds;
            if ((J>0 && !P.Live(Body)) || !P.CommitChecked(Body,P.Cursor+1))
            {
                UE_LOG(LogTemp,Warning,TEXT("Surface commit refused at %d"),P.Cursor+1);
                P.Credit=FMath::Max(0.,Available-(P.Simulated-Before));
                if (P.Live(Body,false) && Motion::Recover(Body,P)) return 1;
                P.Stop(Body,-4);
                return -1;
            }
            if (P.Route[P.Cursor].OpenBeforeLoad) break;
        }
        if (P.Cursor+1<P.Route.Num()) return 1;
        if (SettleSurface(P)) return 1;
        P.Stop(Body,2);
        return 2;
    }
    // Между выдачей двух команд таймер навигатора мог пропустить кадр.
    // Сохранить импульсы в равновесии либо перенести остаток на ходу.
    if (Old && Old->Effort.Hands.Coupled && !Motion::InMotion(*Old) &&
        !Motion::HoldUntil(*Old,Time)) return Motion::Recover(Body,*Old) ? 1 : -1;
    TSharedPtr<FPlan> Plan;
    if (const auto* Status=Conditions.Find(Body); Old && Status && Status->Order && Status->Order->Navigator==Navigator)
    {
        if (!Motion::Select(*Old,*Status->Order,Plan))
            return Status->Order->GroundPreview || Status->Order->FinishSquare || Old->Detour ||
                (Old->FirstBrace && Old->FirstBrace->More) ? 1 : -1;
    }
    else
    {
        const int Result=PlanSurface(Navigator,Body,Goal,Old,Dummy,Plan,FVector::ZeroVector);
        if (!Result) return 1; // Ожидание манекена: команда жива, нового плана ещё нет.
        if (Result!=1) return Result;
    }
    auto& P=*Plan;
    P.Serial=IndexOf(Body,"GaitCommandSerial")+1;
    // Принятая серия перехватов передаёт незаконченный выбор выхода.
    if (P.FirstBrace && !P.VineAxis.IsZero()) P.FirstBrace->Start->Serial=P.Serial;
    if (Old && Motion::InMotion(*Old)) P.Credit=Old->Credit+FMath::Max(0.,Time-Old->LastTime);
    P.LastTime=Time;
    SetIndex(Body,"GaitCommandSerial",P.Serial);
    SetIndex(Body,"GaitResult",1);
    SetFlag(Body,"GaitActive",true);
    SetIndex(Navigator,"ActivePace",P.Pace);
    P.Running=true;
    Plans.Add(Body,Plan);
    for (auto D:P.Drivers)
    {
        SetFlag(D.Get(),"ClockOwned",true);
        if (!Invoke(D.Get(),"CaptureWalkCommand")) { P.Stop(Body,-1); return -1; }
    }
    if (!P.Stance(Body)) { P.Stop(Body,-2); return -1; }
    // Готовая серия стартует с фактических тормозных усилий. В этом
    // случае HoldUntil выше не расходовал время: первый оплаченный
    // интервал передаём исполнителю сейчас, а не на следующем тике.
    if ((!P.VineAxis.IsZero() || P.SettlingLoads) && Old && Motion::InMotion(*Old) && Old->LastTime<Time)
    {
        P.Credit=Old->Credit;
        P.LastTime=Old->LastTime;
        return AdvanceSurfaceGait(Navigator,Body,Goal);
    }
    return 1;
}

namespace GaitSurface
{
static int PlanSurface(AActor* Navigator,AActor* Body,AActor* Goal,const TSharedPtr<FPlan>& Old,
    UBeholderCombatDummy* Dummy,TSharedPtr<FPlan>& Plan,FVector TerminalNormal)
{
    GaitMeter::FSample Timer(GaitMeter::Surface);
    const double Time=Body->GetWorld()->GetTimeSeconds();
    if (Flag(Body,"GaitActive") || Flag(Body,"WalkActive") || Flag(Body,"BalanceActive") ||
        Flag(Body,"BodyShiftSaved") || Flag(Body,"NudgeActive") || (Old && Old->Route[0].Swing>=0)) return -1;
    Refusals.Remove(Body);
    const bool EdgeOrder=Goal->ActorHasTag("BeholderEdge");
    const bool Manual=EdgeOrder || Goal->ActorHasTag("BeholderSurface") || !TerminalNormal.IsZero();
    const auto Face=TerminalNormal.IsZero() ? Goal->GetActorUpVector() : TerminalNormal;
    const bool Tagged=Goal->ActorHasTag("BeholderAutoSurface");
    const double CurrentDrop=Old ? Old->Route[0].Drop : 0.;
    // Do not mistake a remote waypoint's elevation for a nearby wall command.
    // Surface-tagged orders still use full 3D routing at every distance.
    const bool Switched=Old && !Old->Route[0].SupportNormal.IsZero();
    const FVector SupportUp=Switched ? Old->Route[0].Up() : Body->GetActorUpVector();
    const bool SeekClimb=!Manual && !Tagged && !Switched && SupportUp.Z>=.99 &&
        FVector::Dist2D(Goal->GetActorLocation(),Body->GetActorLocation())<=800. &&
        Goal->GetActorLocation().Z-Body->GetActorLocation().Z-CurrentDrop>12.;
    const bool Auto=Tagged || (!Manual && (Switched || SupportUp.Z<.99));
    bool Explicit=Auto || Manual;
    const double Step=Scalar(Navigator,"MaxStep"), Lift=Scalar(Navigator,"MaxLift");
    if (!(Step>=2 && Step<=20 && Lift>=4 && Lift<=12)) return -1;
    FVector Delta=Goal->GetActorLocation()-Body->GetActorLocation();
    if (!Explicit) Delta.Z=0;
    const double Range=Delta.Size()-Scalar(Navigator,"AttackRange");
    const bool PendingFace=Old && Old->Target.Get()==Goal && Old->Intent.Equals(Goal->GetActorTransform(),.001) &&
        !Old->Waypoints.IsEmpty() && (Old->Waypoints[0].Normal|SupportUp)<.999;
    if (Explicit && !PendingFace && Range<=Scalar(Navigator,"Acceptance") &&
        (Auto || (Face|SupportUp)>.999))
        return Old && Old->Stance(Body) ? 3 : (Query(Body,"RefreshStance") ? 3 : -1);
    const FVector Move=Delta.GetSafeNormal()*FMath::Clamp(Range,0.,Step);
    const int Speed=IndexOf(Navigator,"Pace");
    if (Speed<0 || Speed>4) return -1;
    const double TravelLimit=Scalar(Navigator,"TravelLimit");
    Plan=MakeShared<FPlan>();
    auto& P=*Plan;
    if (Old) P.Traffic=Old->Traffic;
    if (Old && !Old->Running && Old->Effort.Hands.Coupled && Old->Effort.Impacts.IsEmpty() &&
        !Motion::InMotion(*Old) && P.Traffic && P.Traffic->Moving.IsEmpty()) P.LinkAttempt=0;
    P.Owner=Navigator;
    P.Target=Goal;
    P.Intent=Goal->GetActorTransform();
    // Только в доказанном равновесии между окнами. Перед каждым вызовом
    // HoldUntil уже проверил привязки и проинтегрировал время с реакциями.
    const bool CanSurvey=Old && !Old->Running && Old->Effort.Hands.Coupled && !Motion::InMotion(*Old) &&
        Old->Effort.Impacts.IsEmpty() && !Old->MovingDeck && !Explicit && !SeekClimb && !CurrentDrop &&
        Old->Traffic && Old->Traffic->Moving.IsEmpty() && Range>800. && TravelLimit>20.;
    auto Survey=[&]()
    {
        auto& Job=Old->Detour;
        if (!P.Route.IsEmpty())
        {
            // После неудачного Follow/Terrain в пробе могут остаться
            // кандидаты посадки, маски переноса и частичная траектория.
            P=FPlan();
            P.Owner=Navigator;
            P.Target=Goal;
            P.Intent=Goal->GetActorTransform();
            P.Traffic=Old->Traffic;
        }
        if (!P.Init(Body,&Old->Route[0]) || P.MovingDeck || !P.Traffic->Moving.IsEmpty())
        {
            Job.Reset();
            return -1;
        }
        if (Old->Target==Goal && Old->Intent.Equals(P.Intent,.001)) P.Recent=Old->Recent;
        const auto Start=P.Center(P.Route[0]);
        const auto End=Start+Delta.GetSafeNormal2D()*FMath::Min(Range,4800.);
        const uint32 Revision=Conditions.FindChecked(Body).LoadRevision;
        const int Serial=IndexOf(Body,"GaitCommandSerial");
        if (!Job || Job->Start!=Start || Job->Goal!=End || !Job->Pose.Equals(P.Route[0].Body,.00001) ||
            Job->Revision!=Revision || Job->Serial!=Serial || Job->Owner!=Navigator || Job->Target!=Goal ||
            !Job->Intent.Equals(P.Intent,.001))
        {
            Job=MakeShared<FGroundSearch>();
            Job->Start=Start;
            Job->Goal=End;
            Job->Pose=P.Route[0].Body;
            Job->Intent=P.Intent;
            Job->Owner=Navigator;
            Job->Target=Goal;
            Job->Revision=Revision;
            Job->Serial=Serial;
            Job->Restart();
        }
        const bool Found=P.FindRoute(End,FVector::UpVector,true,FVector::ZeroVector,false,Job.Get());
        if (Job->More) return 0;
        Job.Reset();
        if (!Found)
        {
            const auto Exit=Start+Delta.GetSafeNormal2D()*600.;
            // Потолок и стена требуют графа граней. Не принимать прямую
            // через преграду, если граф не сменил ни одной нормали.
            if (!(P.FindRoute(Exit,FVector::UpVector,false) &&
                    Algo::AnyOf(P.Waypoints,[](const FWaypoint& W){return W.Normal.Z<.999;})) &&
                !P.FindRoute(Exit,FVector::UpVector,true,FVector::ZeroVector,true))
            {
                return Refuse(Body,TEXT("Достигнута граница прохода: нет безопасного обхода"));
            }
        }
        if (!P.Follow(Step,Speed)) return Refuse(Body,TEXT("Дальний обход: первый шаг недоступен"));
        return P.Flow || P.Assist || P.Build(2.*(Speed==1 ? .9 : Speed==2 ? .65 : Speed==4 ? .36 : .45)) ? 1 : -1;
    };
    if (Old && Old->Detour)
    {
        auto& Job=Old->Detour;
        if (!CanSurvey || Job->Owner!=Navigator || Job->Target!=Goal || !Job->Intent.Equals(P.Intent,.001))
            Job.Reset();
        else return Survey();
    }
    bool Routed=false;
    const auto* Previous=Old ? &Old->Route[0] : nullptr;
    const FFacingRequest Facing=FacingRequests.FindRef(Body);
    if (Facing.Mode==EBeholderFacing::Combat && !Facing.Focus.IsValid())
        return Refuse(Body,TEXT("Потеряна цель наблюдения"));
    if (Facing.Mode==EBeholderFacing::TurnInPlace)
    {
        if (Explicit || !Previous || Previous->Missing || !Previous->Upper.IsEmpty() || CurrentDrop ||
            !P.Init(Body,Previous) || P.MovingDeck || Delta.Size2D()<1. || SupportUp.Z<.99999)
            return Refuse(Body,TEXT("Для разворота нужна ровная опора и направление"));
        const double Angle=HeadingError(Body->GetActorForwardVector(),Delta);
        if (FMath::Abs(Angle)<.005) return Old->Stance(Body) ? 3 : -1;
        if (!P.PivotStep(Angle,Speed)) return Refuse(Body,TEXT("Нет безопасного шага для разворота"));
        Routed=true;
    }
    if (Old && Old->Target.Get()==Goal && Old->Intent.Equals(P.Intent,.001))
        P.Recent=Old->Recent;
    // A convex roll leaves a mixed set (two sockets from each row).
    // Count the physical contacts rather than assuming a top/bottom face.
    int EdgeFeet=0;
    if (Previous && !Previous->Missing && Previous->Swing<0 && Previous->Partner<0 &&
        (Switched || Previous->Upper.IsEmpty()))
        for (int K=0;K<Previous->Count();++K) EdgeFeet+=Previous->Loaded(K);
    const bool ResumeRim=EdgeOrder && Previous && Motion::Suspension::AcrossRim(*Previous) &&
        !Motion::InMotion(*Old) && Motion::Holds(*Previous)==4;
    const bool EdgeReady=EdgeFeet==4;
    if (EdgeOrder && !EdgeReady && !ResumeRim)
        return Refuse(Body,TEXT("Для перехвата нужна устойчивая исходная стойка"));
    if (!Routed && Previous && !Explicit && Old->NewStance && Body->GetActorUpVector().Z>.99999)
    {
        double Floor=0.;
        for (const auto& A:Previous->Feet) Floor+=.25*A.Point.Z;
        const double Rise=Floor+105.-Old->Center(*Previous).Z;
        if (FMath::Abs(Rise)>.1)
        {
            if (!P.Init(Body,Previous)) return Refuse(Body,TEXT("Старт: изменились опоры"));
            P.Aligning=true;
            P.Uneven=Old->Uneven;
            P.Route[0].Drop=Rise;
            if (!P.Headroom(FVector::ZeroVector))
                return Refuse(Body,TEXT("Недостаточно места для корпуса"));
            if (FMath::Abs(P.DesiredDrop-Rise)<.1)
            {
                P.DesiredDrop=Rise;
                P.End=P.Route[0].Body;
                for (int K=0;K<4;++K) P.Goals[K]=Previous->Feet[K];
                FSample Held=P.Route[0];
                Held.Seconds=.02;
                P.Route.Add(MoveTemp(Held));
                P.Flow=true;
                P.Pace=1;
            }
            else if (!P.AdjustHeight()) return Refuse(Body,TEXT("Не удаётся выровнять корпус на опорах"));
            Routed=true;
        }
    }
    // A nearby body waypoint can expose an upper landing directly.
    // Try the hand-over before choosing a climb on the intervening face.
    const double Direct=FVector::Distance(P.Intent.GetLocation(),Body->GetActorLocation());
    const bool TryEdge=!Dummy && Direct>=200. && Direct<=600. &&
        (Explicit || SeekClimb || (Body->GetActorLocation().Z-P.Intent.GetLocation().Z>=32. &&
            Body->GetActorLocation().Z-P.Intent.GetLocation().Z<=155.));
    if (!Routed && (ResumeRim || (EdgeReady && (EdgeOrder || TryEdge))))
    {
        FPlan Candidate;
        Candidate.Owner=P.Owner;
        Candidate.Target=Goal;
        Candidate.Intent=P.Intent;
        Candidate.Traffic=P.Traffic;
        Candidate.Assist=Candidate.EdgePass=true;
        Candidate.StageSheet=EdgeOrder && Old && !Motion::InMotion(*Old);
        Candidate.Pace=1;
        Candidate.RequestedPace=Speed;
        if (const auto* Desired=Old ? SurfaceTarget(*Old) : nullptr; Desired && !Desired->Velocity.IsZero() &&
            !TerminalNormal.IsZero() && Desired->Center.Equals(Candidate.Intent.GetLocation(),.1))
            Candidate.FinalSpeed=GaitDynamics::FSpeed{Desired->Velocity,Desired->AngularVelocity};
        if (Candidate.Init(Body,Previous) && (ResumeRim ?
            Edge::FPlanner(Candidate,true).ResumeSheet(P.Intent.GetLocation(),Face) :
            (Old && (EdgeOrder || !TerminalNormal.IsZero()) && AcceptEdge(Candidate,*Old,Face)) ||
            Candidate.CrossEdge(P.Intent.GetLocation(),
            Manual ? Face : Auto ? Candidate.TerminalFace(P.Intent.GetLocation()) : FVector::UpVector)
            || Candidate.RetryEdge()))
        {
            P=MoveTemp(Candidate);
            Routed=true;
        }
        else if (EdgeOrder) return Refuse(Body,TEXT("Нет безопасного перехвата за ребро"));
    }
    bool Brace=!Switched && (Goal->ActorHasTag("BeholderAssist") || (Previous && !Previous->Upper.IsEmpty()));
    // Assistance is permission, not a request to deploy. On a continuous
    // bank let the normal gait shift weight over its three-foot triangles.
    if (Brace && Previous && Previous->Upper.IsEmpty() && !Previous->Missing &&
        !Goal->ActorHasTag("BeholderReserve") &&
        !Old->NeedsBraces(Delta.GetSafeNormal(),Range)) Brace=false;
    if (!Routed && !Brace && Previous && !Explicit && !SeekClimb && !Old->ContinueGrade &&
        Old->Waypoints.IsEmpty() && TravelLimit>20. && Range>1. && !CurrentDrop)
        Brace=Old->NeedsBraces(Delta.GetSafeNormal(),Range);
    // A short gap detected by the look-ahead is not necessarily a
    // climb. Require a complete four-foot crossing, not a partial
    // approach that could leave the shell stranded on the lip.
    if (!Routed && Brace && Previous && !Explicit && Previous->Upper.IsEmpty() &&
        !Previous->Missing && !CurrentDrop && TravelLimit>20. && Range>=300. &&
        !Goal->ActorHasTag("BeholderReserve") &&
        !Algo::AnyOf(Previous->Feet,[&](const FAnchor& A){return A.Component!=Previous->Feet[0].Component;}))
    {
        const auto Dir=Delta.GetSafeNormal();
        const auto Ray=Old->Center(*Previous)+Dir*210.;
        FPatch Far;
        if (Old->Probe(Ray,Ray-FVector::UpVector*120.,Far) && Far.Normal.Z>.999 &&
            Far.Component!=Previous->Feet[0].Component)
        {
            FPlan Ground;
            Ground.Owner=Navigator;
            Ground.Target=Goal;
            Ground.Intent=P.Intent;
            Ground.Traffic=P.Traffic;
            if (Ground.Init(Body,Previous) && Ground.Terrain(Dir,Range,TravelLimit,Speed) &&
                Ground.Independent && Ground.Flow)
            {
                P=MoveTemp(Ground);
                Routed=true;
            }
        }
    }
    if (!Routed && Brace)
    {
        if (!Previous || Explicit || Body->GetActorUpVector().Z<.9999) return -1;
        if (Range<=Scalar(Navigator,"Acceptance")) return !Previous->Missing && Old->Stance(Body) ? 3 : -1;
        P.Assist=true;
        P.Pace=1;
        const double Distance=BraceDistance(Range,TravelLimit,Scalar(Navigator,"Acceptance"));
        bool Unbrace=!Previous->Missing && !Previous->Upper.IsEmpty() && !Goal->ActorHasTag("BeholderAssist") &&
            Range>Distance && !Old->NeedsBraces(Delta.GetSafeNormal(),Range);
        if (Unbrace)
        {
            // Just over the lip all four toes may have reached the far
            // bank while the shell still hangs outside their load polygon.
            auto Ground=*Previous;
            Ground.Upper.Reset();
            Unbrace=Balance(Ground,Old->Center(Ground),-1);
        }
        const auto Travel=Delta.GetSafeNormal()*Distance;
        const bool Finish=Range-Distance<=Scalar(Navigator,"Acceptance");
        auto Choose=[&]()
        {
            if (!IsTelekinesisSuppressed(Body)) return P.SelectSupports(Travel,Finish);
            // При подвесе ближе ставим кисти к оси гнёзд: меньший поперечный
            // вылет оставляет запас для подъёма и компенсации момента.
            const bool Suspended=Previous->Missing==15;
            for (double Fraction:{1.,.6,.35})
            {
                if (Distance*Fraction<1.) break;
                const bool Last=Range-Distance*Fraction<=Scalar(Navigator,"Acceptance");
                for (double Inset:{Suspended ? 26. : 0.,Suspended ? 0. : 26.})
                    if (P.SelectSupports(Travel*Fraction,Last,Inset)) return true;
            }
            return false;
        };
        auto Fallback=[&]()
        {
            const bool CheckLoads=IsTelekinesisSuppressed(Body);
            if (Previous->Upper.IsEmpty() || Unbrace)
                return (Unbrace ? P.ReleaseBraces() : P.Brace()) && (!CheckLoads || P.TrialDynamics());
            // При неполном потолке или раздельных плитках остаётся поиск
            // вдоль берега. Проверять его вместе с последним снятием зацепов.
            for (double Fraction:{1.,.6,.35})
            {
                if (Fraction<1. && (!CheckLoads || Distance*Fraction<1.)) break;
                const bool Last=Range-Distance*Fraction<=Scalar(Navigator,"Acceptance");
                if (P.AssistStep(Travel*Fraction) && (!Last || P.ReleaseBraces()) &&
                    (!CheckLoads || (P.TrialDynamics() && P.ClearBeat(1)))) return true;
                P.Route.SetNum(1,EAllowShrinking::No);
                P.Landings.Reset();
            }
            return false;
        };
        if (!P.Init(Body,Previous)) return Refuse(Body,TEXT("Не удалось определить положение опор"));
        TOptional<FWindowScore> SwingScore;
        bool Compared=false;
        const bool Expected=Old->VineForecast && Old->VineForecast->Selected>=0;
        auto Swing=Vines::Candidate(*Old,P,Compared,SwingScore);
        // Даже после сверки в конце подхода Init заново прочитал мир.
        // Если серия отпала именно сейчас, исполнить торможение вместо
        // полного синхронного перебора из неуравновешенной стойки.
        if (Expected && !Swing && Motion::InMotion(*Old) && SettleSurface(P))
        {
            Old->FirstBrace.Reset();
            return 1;
        }
        // Дробить поиск только в равновесии: каждый тик до PlanSurface
        // уже провёл HoldUntil с реакциями всех фактических захватов.
        const bool Split=!Swing && !Old->Running && !Motion::InMotion(*Old) &&
            Old->Effort.Hands.Coupled && Old->Effort.Impacts.IsEmpty() && !P.MovingDeck &&
            P.Traffic->Moving.IsEmpty() && !Goal->ActorHasTag("BeholderReserve");
        bool Walking=false;
        if (Split)
        {
            auto& Search=Old->FirstBrace;
            if (Search && Search->Preview)
            {
                if (Search->Matches(P,Travel))
                {
                    // При редких кадрах перебор может не успеть до прихода.
                    // Продолжить на той же копии в равновесии, сохранив
                    // уже проверенные ветви. Передача всё равно через Install.
                    if (Search->More)
                    {
                        auto Start=Search->Start;
                        AdvanceBrace(*Start,Range,*Search);
                        if (Search->More) return 0;
                    }
                    Walking=Search->Install(P);
                }
                if (Walking)
                {
                    UE_LOG(LogTemp,Display,TEXT("Grip choice at %s candidates %d rejected %d changes %.0f time %.3f forecast"),
                        *P.Dynamics.Center.ToString(),Search->Compared,Search->Rejected,Search->Best.Changes,Search->Best.Time);
                }
                else
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Grip forecast discarded at %s ready %d compared %d"),
                        *P.Dynamics.Center.ToString(),Search->Ready,Search->Compared);
                }
                Search.Reset();
            }
            if (!Walking)
            {
                if (!Search || !Search->Matches(P,Travel)) Search=MakeShared<FSupportSearch>(P,Travel);
                Walking=AdvanceBrace(P,Range,*Search);
                if (Search->More) return 0;
                Search.Reset();
            }
            if (Walking && !P.SupportsCurrent(&P.Route[0])) return -1;
        }
        else
        {
            Old->FirstBrace.Reset();
            if (!Compared) Walking=Choose();
        }
        if (!Walking && !Compared) Walking=Fallback();
        if (Swing && (!Walking || Vines::Prefer(*Swing,*SwingScore,P)))
        {
            P=MoveTemp(*Swing);
            UE_LOG(LogTemp,Display,TEXT("Brachiation at %s distance %.1f grips %d"),
                *P.Dynamics.Center.ToString(),(P.Center(P.Route.Last())-P.Dynamics.Center).Size(),P.Landings.Num());
        }
        else if (!Walking)
        {
            UE_LOG(LogTemp,Warning,TEXT("Braced window refused, poses %d landings %d"),P.Route.Num(),P.Landings.Num());
            return Refuse(Body,TEXT("Не хватает опор для подстраховки"));
        }
        Routed=true;
    }
    bool OpenNeeded=!Previous;
    if (Previous && !Switched)
        for (const auto& Foot:Previous->Feet) OpenNeeded|=!Foot.Tripod;
    if (Dummy && !OpenNeeded && !Routed && !Explicit)
    {
        if (Dummy->bFallen || Dummy->Health<=0.f || Time<Old->StrikeRetry) return 0;
        if (Range<=1.)
        {
            P.Assist=true;
            if (!P.Init(Body,Previous) || !P.StrikeRoute())
            {
                Old->StrikeRetry=Time+.75;
                SetIndex(Navigator,"ActivePace",0);
                return 0;
            }
            Routed=true;
        }
        else if (Range<=600. && Old->Waypoints.IsEmpty())
        {
            if (!P.Init(Body,Previous) || !P.ApproachDummy(StrikeDistance,Speed))
                return Refuse(Body,TEXT("Нет безопасной позиции для удара"));
            Routed=true;
        }
    }
    if (!Routed && Old && Old->ContinueGrade && !OpenNeeded && Old->Target.Get()==Goal &&
        Old->Intent.Equals(P.Intent,.001))
    {
        if (!P.Init(Body,Previous) ||
            !P.Traverse(Old->GradeAxis,(Delta|Old->GradeAxis)-Scalar(Navigator,"AttackRange"),Speed)) return -1;
        Routed=true;
    }
    if (OpenNeeded && !Routed)
    {
        if (!P.Init(Body,Previous) || !P.SpreadClaws())
        {
            UE_LOG(LogTemp,Warning,TEXT("Three-claw setup refused at %d"),P.Route.Num());
            return -1;
        }
        Routed=true;
    }
    if (!Routed && Old && !Old->Waypoints.IsEmpty() && Old->Target.Get()==Goal &&
        Old->Intent.Equals(P.Intent,.001) && IndexOf(Navigator,"CompletedSegments")>0)
    {
        if (!P.Init(Body,Previous)) return -1;
        P.Waypoints=Old->Waypoints;
        Routed=P.Follow(Step,Speed);
        if (!Routed && !P.Waypoints.IsEmpty())
        {
            if (CanSurvey && P.Waypoints.Last().HalfSpan>0.)
            {
                UE_LOG(LogTemp,Display,TEXT("Ground survey replanning at %s"),*P.Dynamics.Center.ToString());
                return Survey();
            }
            if (!P.Reroute(Speed)) return -1;
            Routed=true;
        }
    }
    const bool Invert=Manual && (SupportUp|Face)<-.999;
    const bool Distant=(Goal->GetActorLocation()-Body->GetActorLocation()).Size()>Step*2.;
    if (!Routed && (Invert || ((Explicit || SeekClimb) && Distant)))
    {
        if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return -1;
        const FVector Terminal=Manual ? Face : P.TerminalFace(P.Intent.GetLocation());
        if (P.FindRoute(P.Intent.GetLocation(),Terminal,false))
        {
            if (!P.Follow(Step,Speed)) return -1;
            Routed=true;
        }
        else if (Invert) return -1;
    }
    if (!Routed && Old && Old->Uneven && !Explicit && TravelLimit>20. && Range>=1.)
    {
        if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return Refuse(Body,TEXT("Изменилась опора"));
        Routed=P.Reposition();
    }
    if (Routed) Explicit=true;
    // A raised waypoint can request a climb without a surface tag, but
    // only when all four claws can reach a wall. Never climb empty space.
    if (SeekClimb && !Routed)
    {
        if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return -1;
        if (P.SelectFace(Step,true)) Explicit=true;
        else if (Range<=Scalar(Navigator,"Acceptance")) return -1;
        else
        {
            P=FPlan();
            P.Owner=Navigator;
            P.Target=Goal;
            P.Intent=Goal->GetActorTransform();
        }
    }
    if (!Explicit)
    {
        if (Body->GetActorUpVector().Z<.99) return -1;
        // Ordinary terrain uses the existing rolling plan. Activate adaptive
        // placements early enough to take several inward steps before a wall.
        bool Needed=false;
        FCollisionQueryParams Params(SCENE_QUERY_STAT(BeholderCorridor),true);
        TArray<AActor*> Children;
        Body->GetAllChildActors(Children,true);
        Params.AddIgnoredActors(Children);
        Params.AddIgnoredActor(Body);
        for (int K=0; K<4; ++K)
        {
            auto* D=DriverAt(Body,K*2);
            auto* Leg=ObjectField<AActor>(D,"Leg7ZLeg");
            auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
            if (!Root) return -1;
            const FVector Radial=(Root->GetComponentLocation()-Body->GetActorLocation()).GetSafeNormal2D();
            const FVector A=Body->GetActorLocation()+Radial*(105.*FMath::Sqrt(2.))-FVector::UpVector*52.;
            // Cover the shortest cruise candidate plus its 75 cm lookout.
            // Otherwise both planners can decline in the last few cm before
            // a constriction and send one full cycle to the short-step grid.
            const double Horizon=TravelLimit>20. ? FMath::Max(100.,Step*4.) : Step*4.;
            const FVector B=A+Move.GetSafeNormal()*FMath::Clamp(Range,0.,Horizon);
            if (Body->GetWorld()->SweepTestByChannel(A,B,FQuat::Identity,ECC_Visibility,
                FCollisionShape::MakeSphere(5.),Params)) Needed=true;
            if (Old && (Old->Route[0].Feet[K].Point-A).Size2D()>1.) Needed=true;
        }
        if ((Range>=1. && Range>Scalar(Navigator,"Acceptance")) || CurrentDrop>0.)
        {
            if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return -1;
            const FVector Dir=ApproachDirection(P,Delta);
            const FVector From=P.Center(P.Route[0]),Horizon=Dir*FMath::Clamp(Range,0.,600.);
#if WITH_DEV_AUTOMATION_TESTS
            if (!Needed && !P.MovingDeck && !P.Assist && TravelLimit>=52.)
                GroundPairs::Check(P,Dir,Range,Speed);
#endif
            if (P.MovingDeck)
            {
                if (!P.Cruise(Dir,Range,TravelLimit,1)) return -1;
                Routed=true;
            }
            else if (P.TimedCruise(Dir,Range,TravelLimit,Speed,0.)) Routed=true;
            else if (P.Waiting) Routed=true;
            else if (!Needed && TravelLimit>=52. && ChooseStride(P,Dir,Range,TravelLimit,Speed)) Routed=true;
            else if (Old && Old->Replanted && !CurrentDrop && P.Traffic->Moving.IsEmpty())
            {
                auto Exit=P.Continuation(P.Route[0]);
                if (Exit->Bridge(Dir,Range,TravelLimit,Speed,true))
                {
                    P=MoveTemp(*Exit);
                    Routed=true;
                }
            }
            if (!Routed && TravelLimit>20. && P.Terrain(Dir,Range,TravelLimit,Speed)) Routed=true;
            if (!Routed && P.Vault) return Refuse(Body,TEXT("Нет безопасного перехода по рельефу"));
            const bool Fits=Routed || P.Headroom(Horizon);
            if (Routed) Explicit=true;
            else if (Range<=Scalar(Navigator,"Acceptance") && CurrentDrop>0.)
            {
                if (!Fits || P.DesiredDrop>=CurrentDrop) return P.Stance(Body) ? 3 : -1;
                if (!P.AdjustHeight()) return -1;
            }
            else if (!Fits && TravelLimit>20. && !P.LowPass())
            {
                if (CanSurvey) return Survey();
                // The nominal local exit can itself be inside a wall.
                // Try a point beyond it, but never turn a failed bypass
                // into a straight stride or a search for a gap in the floor.
                const FVector Exit=From+Horizon;
                const FVector Beyond=From+Dir*FMath::Min(Range,800.);
                auto SurfaceBypass=[&]()
                {
                    // The face graph has no ground footprint. Only use it
                    // here if the route really transfers onto another face.
                    if (P.FindRoute(Exit,FVector::UpVector,false) &&
                        Algo::AnyOf(P.Waypoints,[](const FWaypoint& W){return W.Normal.Z<.999;})) return true;
                    P.Waypoints.Reset();
                    return false;
                };
                if (!P.FindRoute(Exit,FVector::UpVector,true) &&
                    (Beyond.Equals(Exit,.01) || !P.FindRoute(Beyond,FVector::UpVector,true)) &&
                    !SurfaceBypass() &&
                    !(Range>800. && P.FindRoute(Exit,FVector::UpVector,true,FVector::ZeroVector,true)))
                {
                    return Refuse(Body,TEXT("Достигнута граница прохода: нет безопасного обхода"));
                }
                if (!P.Follow(Step,Speed) && !P.Reroute(Speed))
                    return Refuse(Body,TEXT("Обход: нет опоры для следующего шага"));
                Routed=true;
            }
            else if (P.LowPass())
            {
                if (!Fits || (!P.Cruise(Dir,Range,TravelLimit,Speed) && !P.AdjustHeight())) return -1;
            }
            else if (TravelLimit>=52. && P.Passage(Dir,Range,Speed)) Routed=true;
            else if (TravelLimit>20. && (Needed || !P.Cruise(Dir,Range,TravelLimit,Speed)))
            {
                // После подъёма корпус уже на обычной высоте, но кисти
                // ещё собраны. Раздвинуть их при продвижении, не возвращая
                // каждую отдельно к прежнему гнезду короткими шажками.
                const auto* Desired=SurfaceTarget(P);
                const double Exit=Range<=280. && (!Desired ||
                    (Desired->Velocity.IsNearlyZero() && Desired->AngularVelocity.IsNearlyZero() &&
                     Desired->Center.Equals(From+Dir*Range,.1))) ? Range : FMath::Min(220.,Range-104.);
                const bool Open=Needed && TravelLimit>=52. && Exit>=FPlan::MinSquare && Exit<=P.BrakeDistance &&
                    P.OnFeet() && !P.Assist && !P.MovingDeck && P.Traffic->Moving.IsEmpty() &&
                    !FacingRequests.Contains(P.Host) && P.Waypoints.IsEmpty() &&
                    FVector::Dist2D(P.Route[0].Feet[0].Point,From)<140.;
                if (!Open || !P.SquareRun(Dir,Exit,Speed)) P.Bridge(Dir,Range,TravelLimit,Speed);
            }
        }
        if (!Routed && !P.Flow && Range<=Scalar(Navigator,"Acceptance"))
        {
            return Old && Old->Stance(Body) ? 3 : -1;
        }
    }
    if (P.Route.IsEmpty() && !P.Init(Body,Old ? &Old->Route[0] : nullptr))
    {
        UE_LOG(LogTemp,Warning,TEXT("Surface initial contact or driver refused"));
        return -1;
    }
    const bool ApproachShore=Old && Old->ShoreStep && !Routed && !P.Flow && !Explicit;
    const bool Found=Routed || P.Flow || (SeekClimb && Explicit) ||
        (Auto ? P.SelectFace(Step) : Explicit ? P.Surface(P.Intent.GetLocation(),Face,Step) : P.Approach(Move,Lift,Speed));
    if (!Found && (Explicit || !P.Reposition()))
    {
        UE_LOG(LogTemp,Warning,TEXT("No reachable surface placement"));
        return Refuse(Body,TEXT("Нет доступного места для лапы"));
    }
    if (ApproachShore && Found) AcceptShore(P,*Old);
    const double Seconds=(Speed==1 ? .9 : Speed==2 ? .65 : Speed==4 ? .36 : .45)*(Explicit ? 2. : 1.);
    if (!P.Waiting && !P.Flow && !P.Assist && !P.Build(Seconds) && (Explicit || !P.Reposition()))
    {
        UE_LOG(LogTemp,Warning,TEXT("Surface support/arch refused at %d"),P.Route.Num());
        return Refuse(Body,TEXT("Не удалось перенести вес или согнуть лапу"));
    }
    if (!P.Flow && !P.Assist) P.Pace=Speed==0 ? (Explicit ? 1 : 3) : Speed;
    return 1;
}
}
