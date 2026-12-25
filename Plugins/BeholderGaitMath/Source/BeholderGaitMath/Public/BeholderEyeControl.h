#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "BeholderEyeControl.generated.h"

class UPointLightComponent;
class UProceduralMeshComponent;
class UStaticMesh;

UENUM(BlueprintType)
enum class EBeholderLimbRole : uint8
{
    Free, Support, Observe, Aim, Beam, Stab, Slash, Retracting
};

USTRUCT(BlueprintType)
struct FBeholderEyeState
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Eyes") EBeholderLimbRole Role = EBeholderLimbRole::Free;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") bool Extended = false;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") bool Visible = false;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") FVector Origin = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") FVector Axis = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") FVector LastSeen = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") TObjectPtr<AActor> Target;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") bool Locked = false;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") double CooldownUntil = 0.;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") int32 Shots = 0;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") TObjectPtr<AActor> LastHit;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") FVector LastEnd = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Eyes") double LastPower = 0.;
};

/** One controller per BP_BeholderEight. The gait owns chain transforms. */
UCLASS(BlueprintType)
class BEHOLDERGAITMATH_API UBeholderEyeControl : public UActorComponent
{
    GENERATED_BODY()
public:
    UBeholderEyeControl();

    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    bool Observe(int32 Slot, const TArray<AActor*>& Candidates);

    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    bool ChargeBeam(int32 Slot, double Seconds = 0.5, double LockSeconds = 0.3);

    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    bool ReleaseEye(int32 Slot);

    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    FBeholderEyeState ReadEye(int32 Slot);

    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    void SetAntimagic(bool Open, FVector Origin, FVector Direction);

    UFUNCTION(BlueprintPure, Category="Beholder|Eyes")
    bool IsAntimagicActive() const;

    /** Body-local faces: +X, -X, +Y, -Y, +Z, -Z. Opening is a fraction of full travel. */
    UFUNCTION(BlueprintCallable, Category="Beholder|Eyes")
    bool SetMainEye(int32 Face, double Opening = 1.0);

    UPROPERTY(BlueprintReadOnly, Transient, Category="Eyes") int32 MainEyeFace = -1;
    UPROPERTY(BlueprintReadOnly, Transient, Category="Eyes") double MainEyeOpening = 0.;
    UPROPERTY(BlueprintReadOnly, Transient, Category="Eyes") int32 RequestedFace = -1;
    UPROPERTY(BlueprintReadOnly, Transient, Category="Eyes") double RequestedOpening = 0.;

    UFUNCTION(BlueprintPure, Category="Beholder|Eyes")
    int32 ChargingCount() const;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Beholder|Eyes", meta=(ClampMin="0"))
    float BeamDamage = 1.f;

    bool OwnsLid(AActor* Driver) const;
    // A physical aperture and its own leg (excluded from sight traces).
    AActor* SightPose(int32 Slot,double Dt,FVector& Origin,FVector& Axis,double& HalfAngle);
    bool BeginRoll(FVector Travel);
    void TrackRoll(FVector Velocity);
    bool RollReady() const;
    void FinishRoll();
    bool ProtectingEye() const { return RollGuard; }
    virtual void TickComponent(float Dt, ELevelTick Type, FActorComponentTickFunction* Tick) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    struct FWatch
    {
        TArray<TWeakObjectPtr<AActor>> Candidates;
        TWeakObjectPtr<AActor> Driver;
        TWeakObjectPtr<UPointLightComponent> Light;
        FVector LockedAxis = FVector::ZeroVector;
        double Start = 0., Duration = 0., LockAt = 0.;
        int32 Stamp = -1;
        bool Charging = false;
    };
    FWatch Watches[8];
    UPROPERTY(Transient) TArray<FBeholderEyeState> Eyes;
    UPROPERTY() TObjectPtr<UStaticMesh> Cylinder;
    // Borrowed from the body Blueprint, indexed by body-local face.
    UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> MainLids[6];
    UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> Globe;
    FRandomStream GazeRandom;
    FVector2D GazeFrom=FVector2D::ZeroVector, GazeTo=FVector2D::ZeroVector;
    double GazeTime=0., GazeDuration=0., Fixation=.55;
    bool BindMainEye(int32 Face);
    void LookAround(double Dt);
    bool CoverMages(const TArray<FVector>& Positions,FVector& Direction);
    bool RollGuard=false;
    FVector RollDirection=FVector::ZeroVector;
    void ScanLane(FBeholderEyeState& Eye,AActor* Leg,double Opening);
    double ClosedAt = -1.;
    void AdvanceMainEye(double Now, double Dt);
    bool MainEyeCone(FVector& Origin, FVector& Axis) const;
    bool ExternalCone = false;
    bool ConeOpen = false;
    FVector ConeOrigin = FVector::ZeroVector, ConeAxis = FVector::ZeroVector;
    bool Blocked(FVector Start, FVector End) const;
    bool Refresh(int32 Slot);
    void StopCharge(int32 Slot);
    void Fire(int32 Slot, double Now);
    void ShowPulse(FVector Start, FVector End);
};
