#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "BeholderEyeControl.generated.h"

class UPointLightComponent;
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
    int32 ChargingCount() const;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Beholder|Eyes", meta=(ClampMin="0"))
    float BeamDamage = 1.f;

    bool OwnsLid(AActor* Driver) const;
    virtual void TickComponent(float Dt, ELevelTick Type, FActorComponentTickFunction* Tick) override;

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
    bool ConeOpen = false;
    FVector ConeOrigin = FVector::ZeroVector, ConeAxis = FVector::ZeroVector;
    bool Blocked(FVector Start, FVector End) const;
    bool Refresh(int32 Slot);
    void StopCharge(int32 Slot);
    void Fire(int32 Slot, double Now);
    void ShowPulse(FVector Start, FVector End);
};
