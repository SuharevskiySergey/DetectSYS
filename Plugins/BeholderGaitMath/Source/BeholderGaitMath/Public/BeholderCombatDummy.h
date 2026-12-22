#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "BeholderCombatDummy.generated.h"

class USkeletalMeshComponent;
class AHUD;
class UCanvas;

// Runtime only: the level owns the mesh, physics asset and resting animation.
UCLASS(BlueprintType)
class BEHOLDERGAITMATH_API UBeholderCombatDummy : public UActorComponent
{
    GENERATED_BODY()
public:
    static void AttachInWorld(UWorld* World);
    // Only the placed demo that explicitly targets this actor may attack.
    TWeakObjectPtr<AActor> TrainingController;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") float Health=1000.f;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") int32 Hits=0;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") int32 Falls=0;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") FName LastZone;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") FName LastBone;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") float LastDamage=0.f;
    UPROPERTY(BlueprintReadOnly, Category="Dummy") bool bFallen=false;

private:
    UPROPERTY(Transient) TObjectPtr<USkeletalMeshComponent> Mesh;
    FTransform Home;
    FTimerHandle Recovery;
    bool bPointPending=false;
    void Recover();
    void Draw(AHUD* Hud,UCanvas* Canvas);
    void Hit(float Damage,FName Bone,FVector Direction,FVector Position);
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    UFUNCTION()
    void PointDamage(AActor* Actor,float Damage,AController* Instigator,FVector Position,
        UPrimitiveComponent* Part,FName Bone,FVector Direction,const UDamageType* Type,AActor* Source);
    UFUNCTION()
    void AnyDamage(AActor* Actor,float Damage,const UDamageType* Type,AController* Instigator,AActor* Source);
};
