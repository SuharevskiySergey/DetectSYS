#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "DetectSightComponent.generated.h"

class ULightComponent;

UENUM(BlueprintType)
enum class EDetectState : uint8
{
    Unnoticed, Suspicious, Detected, Lost
};

/** Optional signature for actors without the legacy BPC_Sercher_Stats. */
UCLASS(ClassGroup=(DetectSys), meta=(BlueprintSpawnableComponent))
class BEHOLDERGAITMATH_API UDetectSignatureComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DetectSys", meta=(ClampMin="0"))
    float VisibilityWeight=30.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DetectSys", meta=(ClampMin="0"))
    float SpeedFactor=1.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DetectSys") bool bAttacking=false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DetectSys") bool bCasting=false;
};

/** A snapshot. Only a currently identified target exposes a live actor. */
USTRUCT(BlueprintType)
struct FDetectContact
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") EDetectState State=EDetectState::Unnoticed;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") TObjectPtr<AActor> Target=nullptr;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") FVector LastSeen=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") double SeenAt=-1.;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") double Attention=0.;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") double Threshold=0.;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") double GainPerSecond=0.;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") int32 EyeMask=0;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") bool bKnownMage=false;
};

USTRUCT(BlueprintType)
struct FDetectView
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") FVector Origin=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") FVector Axis=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") double HalfAngle=0.;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") FVector Focus=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") TObjectPtr<AActor> Target=nullptr;
    UPROPERTY(BlueprintReadOnly, Category="DetectSys") double GainPerSecond=0.;
};

/** One notebook per observer. A normal actor uses its viewpoint; the Beholder supplies eight apertures. */
UCLASS(ClassGroup=(DetectSys), meta=(BlueprintSpawnableComponent))
class BEHOLDERGAITMATH_API UDetectSightComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    UDetectSightComponent();
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="DetectSys") bool bUseBeholderEyes=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="DetectSys", meta=(ClampMin="1", Units="cm"))
    float SightRange=3000.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="DetectSys", meta=(ClampMin="1", ClampMax="180", Units="deg"))
    float ViewAngle=120.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="DetectSys", meta=(ClampMin="0.01"))
    float MinThreshold=90.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="DetectSys", meta=(ClampMin="0.01"))
    float MaxThreshold=120.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="DetectSys", meta=(ClampMin="0.01"))
    float DecayPerSecond=20.f;

    UFUNCTION(BlueprintPure, Category="DetectSys")
    FDetectContact ReadContact(AActor* Actor) const;
    UFUNCTION(BlueprintPure, Category="DetectSys")
    TArray<FDetectContact> ReadContacts() const;
    UFUNCTION(BlueprintPure, Category="DetectSys")
    FDetectView ReadView(int32 Slot) const;
    UFUNCTION(BlueprintCallable, Category="DetectSys")
    void EndCombat();

    FString Status(double& Progress) const;
    bool LookAt(FVector Origin,FVector Axis,FVector& Direction) const;
    void VisibleMages(TArray<FVector>& Positions) const;
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    struct FCandidate
    {
        TWeakObjectPtr<AActor> Actor;
        TWeakObjectPtr<UActorComponent> Stats;
    };
    TArray<FCandidate> Candidates;
    TArray<TWeakObjectPtr<ULightComponent>> Lights;
    TMap<TWeakObjectPtr<AActor>,FDetectContact> Memory;
    UPROPERTY(Transient) FDetectView Views[8];
    FDelegateHandle SightTick;
    FRandomStream Random;
    double RefreshAt=-1.;
    void UpdateSight(UWorld* World,ELevelTick Type,float Dt);
    void Discover();
    double Illumination(AActor* Target,FVector Point) const;
};
