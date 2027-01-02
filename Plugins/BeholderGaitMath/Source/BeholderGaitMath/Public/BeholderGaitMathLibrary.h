#pragma once

#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "BeholderGaitMathLibrary.generated.h"

class UBeholderEyeControl;

/** Полное конечное состояние. Для Reference≠null центр и ориентация
 * заданы относительно объекта, обе скорости — в мировых осях. */
USTRUCT(BlueprintType)
struct FBeholderMotionGoal
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") FVector Center=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") FRotator Orientation=FRotator::ZeroRotator;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") FVector Velocity=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") FVector AngularVelocity=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double Seconds=0.;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") TObjectPtr<AActor> Reference=nullptr;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") int32 Priority=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") bool Stealth=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") bool Jump=false;
    /** Отпустить потолок, разогнаться вниз, затормозить и встать на пол. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") bool Drop=false;
    /** Для Jump: 1…8 прыжков с переносом всей стойки или число дуг Pounce. 0 — обычный прыжок или перехват. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") int32 Bounds=0;
    /** Четыре независимые нижние лапы. Один прыжок или серия из 3 либо 11. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") bool Pounce=false;
    /** По одному направлению в мировых осях на полёт. Пусто — прямо к цели. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") TArray<FVector> FlightDirections;
    /** Минимальная высота шара над стартовой плоскостью в середине полёта, см. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double FlightHeight=0.;
    /** Минимальный горизонтальный пролёт центра шара между опорами, см. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double FlightDistance=0.;
    /** Минимум только для последнего полёта серии с разбега, см. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double LastFlightDistance=0.;
    /** Длина шагового подхода к прыжку в см. Ноль — толчок из текущей позы. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double WalkApproach=0.;
    /** После одиночного Pounce пройти последние сантиметры до Center шагом, без остановки при посадке. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double WalkAfter=0.;
    /** Желаемый темп на прямой в см/с. Ноль оставляет выбор обычному планировщику. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") double CruiseSpeed=0.;
    /** Быстрый шаг без синхронного отрыва пары и без полёта всего тела. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Gait") bool WalkOnly=false;
};

USTRUCT(BlueprintType)
struct FBeholderMotionState
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector Velocity=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector AngularVelocity=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldForce=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldTorque=FVector::ZeroVector;
    /** Две силы (Н) приложены в точках ±FieldArm (м от центра, мировые оси). */
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldArm=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldPositive=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldNegative=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double FieldSpent=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector ContactForce=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector ContactTorque=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<double> LegLimits;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FVector> SocketForces;
    /** Силы в гнёздах и реакции поверхности различаются на вес и инерцию кисти. */
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FVector> SupportForces;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FVector> HandVelocities;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FVector> SeatForces;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FVector> TetherForces;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<double> TensionImpulses;
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FVector> SuspensionForces;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double CompressionCm=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double StoredJoules=0.;
    /** Наибольший запас пружин в завершённых интервалах текущей опорной фазы. В полёте сбрасывается. */
    UPROPERTY(BlueprintReadOnly,Category="Gait") double StrokePeakJoules=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double ReturnedJoules=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double DissipatedJoules=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector SystemCenter=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector SystemVelocity=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") bool CoupledHands=false;
    /** Кисти на опоре, включая касание до набора нагрузки. */
    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<int32> PlantedSlots;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double Elapsed=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector LinearImpulse=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector AngularImpulse=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldImpulse=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FName Method=NAME_None;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double ScheduledSeconds=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") int32 SelectedGoal=INDEX_NONE;
    UPROPERTY(BlueprintReadOnly,Category="Gait") bool Reached=false;
    UPROPERTY(BlueprintReadOnly,Category="Gait") bool Suppressed=false;
    UPROPERTY(BlueprintReadOnly,Category="Gait") bool Neutralized=false;
};

UINTERFACE(BlueprintType)
class UBeholderContactReceiver : public UInterface
{
    GENERATED_BODY()
};

class BEHOLDERGAITMATH_API IBeholderContactReceiver
{
    GENERATED_BODY()
public:
    /** Воздействие на опору в мировой точке UE: средняя сила (Н) и
     * импульс (Н·с) за завершённый интервал, отдельно для каждого когтя. */
    UFUNCTION(BlueprintNativeEvent, Category="Beholder|Gait")
    void ReceiveBeholderLoad(UPrimitiveComponent* Surface,FVector Point,FVector Force,FVector Impulse);
};

UENUM(BlueprintType)
enum class EBeholderFacing : uint8
{
    Fixed,
    Travel,
    TurnInPlace,
    Combat
};

UCLASS()
class BEHOLDERGAITMATH_API UBeholderGaitMathLibrary : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()

public:
    /** Скорости — см/с и рад/с, силы и моменты — Н и Н·м. */
    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static FBeholderMotionState GaitMotion(AActor* Body);

    /** Выбрать первое достижимое желание по приоритету. Время в секундах от команды. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool RequestGaitMotion(AActor* Body,const TArray<FBeholderMotionGoal>& Goals);

    /** Подготовить ближний финиш на текущей прямой, не меняя команды.
     * Вызывать раз в кадр: 0 — расчёт, 1 — можно запросить через RequestGaitMotion, -1 — отказ. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static int32 PreviewStrideBrake(AActor* Body,FVector Center);

    /** Относительная работоспособность 0..1. Ноль немедленно снимает опорную реакцию. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool SetGaitLegHealth(AActor* Body,int32 Slot,double Fraction);

    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static double GaitForceLimit(const TArray<FVector>& Chain,double SectionLimit,FVector Direction);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool SuppressTelekinesis(AActor* Body,bool Suppressed);

    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static bool KnowsSupport(AActor* Body,AActor* Surface);

    /** Auto-plant from the current sockets: -1 refused, 0 deploying, 1 planted.
     *  Goals is retained for existing Blueprint pins; world markers are ignored. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static int32 AdvanceGaitDeployment(AActor* Controller, AActor* Body, const TArray<AActor*>& Goals);

    /** Navigator phase 0: -1 refused, 0 ordinary navigation, 1 working, 2 segment, 3 at goal. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static int32 AdvanceSurfaceGait(AActor* Navigator, AActor* Body, AActor* Goal);

    /** Set before RequestNavigate. TurnInPlace uses the goal as a bearing only.
     *  Combat tracks Focus independently of the destination. Fixed clears the request. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool SetGaitFacing(AActor* Body, EBeholderFacing Mode, AActor* Focus=nullptr);

    /** Velocity impulse (world cm/s). False if there is no safe recovery window. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool PushGaitBody(AActor* Body, FVector DeltaVelocity);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void EndSurfaceGait(AActor* Navigator);

    /** -1 ordinary stance, 0 lost support, 1 supported. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static int32 RefreshSurfaceStance(AActor* Body);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void SurfaceContacts(AActor* Body, TArray<FVector>& Contacts, TArray<FVector>& Normals,
        TArray<FVector>& Reactions, int32& MovingSlot, int32& Cursor);

    /** Driver slots moving together in the current beat; empty in stance. */
    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static TArray<int32> SwingSlots(AActor* Body);

    /** Three loaded surface points per planted limb, in claw order. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void ClawContacts(AActor* Body, TArray<int32>& Slots, TArray<FVector>& Points,
        TArray<FVector>& Normals, TArray<FVector>& Forces);

    /** Accepted rolling pose: horizontal cm/s, world rad/s, contact slip cm/s, and completed/active pushes. */
    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static bool RollMotion(AActor* Body, FVector& Velocity, FVector& AngularVelocity, double& Slip, int32& Pushes);

    /** Фактическое ускорение центра, см/с². */
    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static FVector DriveAcceleration(AActor* Body);

    /** Суммарный момент относительно центра шара, в весах тела · см. */
    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static FVector DriveMoment(AActor* Body);

    /** Cycle-entry forecast. Choice: 0 straight, 1 slow, 2 faster, 3/4 left/right, 5 yield.
     * 6: scheduled route only, from current pose up to the last checked sample.
     * NominalHit is seconds to a predicted conflict at requested speed, or -1. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void TravelForecast(AActor* Body, int32& Choice, double& NominalHit,
        TArray<double>& Seconds, TArray<FVector>& Centers, TArray<double>& Speeds);

    /** Forces in units of body weight. Zero grip means compression/friction only. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool BalanceSurfaceContacts(FVector Center, const TArray<FVector>& Contacts,
        const TArray<FVector>& Normals, const TArray<double>& Grip, TArray<FVector>& Reactions);

    /** Fit a lower limb between the seated root and a directed, planted head. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void FitWalkingArch(const TArray<FVector>& Seed, const FTransform& Frame,
        FVector Delta, double Limit, double Blend, double Swing, bool& Ready, TArray<FVector>& Pose);

    UFUNCTION(BlueprintPure, Category="Beholder|Gait")
    static FVector WalkingOffset(FVector Delta, double Lift, int32 Index);

    /** Propose an early swing only after its entire overlap with weight transfer is clear. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void BuildJoinedLift(AActor* Body, int32 Start, const TArray<AActor*>& Ignore,
        bool& Ready, TArray<FVector>& Candidate);

    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    static UBeholderEyeControl* EyeControl(AActor* Body);

    UFUNCTION(BlueprintPure, Category="Beholder|Eyes")
    static bool ManagedEyeLid(AActor* Driver);

    /** Snapshot the 40 sections of one clock-owned limb before committing a pose. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool CaptureGaitSections(AActor* Driver);

    /** Read-only checks of the captured links before planning and after committing. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool VerifyGaitSections(AActor* Driver, bool Applied);

    /** Preflight a proposed foothold with the same object-query channel as the walking eye. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool WalkingEyeClear(AActor* Body, FVector Head, double Radius, const TArray<AActor*>& Ignore);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void CheckLiveFoot(AActor* Driver, int32 First, const TArray<TEnumAsByte<EObjectTypeQuery>>& Types,
        const TArray<AActor*>& Ignore, bool& Safe, TArray<FVector>& Pair);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void DeployGaitSockets(AActor* Body, AActor* Reference, bool& Ready, TArray<AActor*>& Goals);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool FollowGaitShell(AActor* Body, const TArray<AActor*>& Ignore);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool StartGaitClock(AActor* Body);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void StopGaitClock(AActor* Body);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool ApplyBodyPoses(AActor* Body);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool ApplyLimbPose(AActor* Leg, const TArray<FVector>& Targets);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool PublishGaitSkin(AActor* Driver);

    /** Nonblocking. Status: 0 queued/pending, 1 ready, -1 invalid. Lift zero selects body motion. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void RouteSlice(AActor* Driver, const TArray<FVector>& Seed, const FTransform& Frame,
        FVector Delta, double Lift, bool Eased, double Limit, double Diameter,
        const TArray<FVector>& Accepted, int32 Index, int32& Status, double& Turn,
        TArray<FVector>& Pair, TArray<FVector>& Pose);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void ReleaseRoute(AActor* Driver);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void ReadGaitTransition(const TArray<FVector>& Route, int32 First, const FTransform& Frame,
        FVector StartOffset, FVector EndOffset, bool& Valid, TArray<FVector>& Pose,
        TArray<FVector>& Before, TArray<FVector>& After);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void PackGaitPeers(const TArray<FVector>& Peers, int32 Slot,
        const TArray<FVector>& FromPoints, const TArray<FVector>& ToPoints,
        bool& Valid, TArray<FVector>& Before, TArray<FVector>& After);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void SolveStance(const TArray<int32>& Slots, const TArray<FVector>& Feet,
        FVector Center, bool& Stable, TArray<double>& Shares);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void PlanSupport(int32 Lifted, const TArray<int32>& Slots, const TArray<FVector>& Feet,
        FVector Center, FVector Goal, FVector Origin, FVector Step, double Side, double Allowance,
        bool& Found, FVector& Shift);

    /** Returns -2 while pending, -1 if no usable prediction, otherwise the next slot. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static int32 PredictNextFoot(AActor* Body, int32 Serial, int32 Current, const TArray<int32>& Used,
        const TArray<int32>& Slots, const TArray<FVector>& Feet, FVector Center, FVector Origin,
        FVector Step, double Side, double Allowance);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void ForgetPrediction(AActor* Body);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void PickStablePair(const TArray<int32>& Slots, const TArray<FVector>& Feet,
        const TArray<int32>& Used, FVector Center, FVector Step, int32& First, int32& Second);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool AlignGaitShell(UStaticMeshComponent* Shell, const TArray<FVector>& Feet,
        FVector Direction, double Clearance, const TArray<AActor*>& Ignore);

    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool GaitWorldFree(AActor* Driver, const TArray<FVector>& Before, const TArray<FVector>& After,
        double Tube, double Eye, const TArray<TEnumAsByte<EObjectTypeQuery>>& Types, const TArray<AActor*>& Ignore);

    /** Distribute the inverse world displacement along an extended chain, preserving collapsed sections. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void SolveGaitChain(const TArray<FVector>& Seed, const FTransform& Frame,
        FVector Delta, double Limit, bool& Ready, TArray<FVector>& Pose);

    /** Append a proposed pose to the last local route slice and test start/mid/end self clearance. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static void EvaluateGaitSlice(const TArray<FVector>& Route, const TArray<FVector>& Pose,
        double Diameter, bool& Safe, double& Turn, TArray<FVector>& Pair);

    /** Eight chains in world cm, 41 points per slot. Invalid inputs are blocked. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool CheckGaitPair(const TArray<FVector>& Before, const TArray<FVector>& After,
        const TArray<double>& TubeRadii, const TArray<double>& EyeRadii,
        int32 FirstSlot, int32 SecondSlot);

    /** MovingSlot = -1 checks all 28 pairs; 0..7 checks only that limb against the other seven. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Gait")
    static bool CheckGaitTransition(const TArray<FVector>& Before, const TArray<FVector>& After,
        const TArray<double>& TubeRadii, const TArray<double>& EyeRadii, int32 MovingSlot);
};
