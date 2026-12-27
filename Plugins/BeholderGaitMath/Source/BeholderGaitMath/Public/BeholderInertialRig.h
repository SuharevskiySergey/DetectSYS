#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "BeholderInertialRig.generated.h"

/** Точечная кисть. Положения в см, скорости в см/с, силы в Н, импульсы в Н·с. */
USTRUCT(BlueprintType)
struct FBeholderInertialHand
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector Position=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector Velocity=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector Socket=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double Reach=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") bool Anchored=false;
    /** Активное усилие на корпус. Пассивное натяжение учитывается отдельно. */
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector Drive=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double DriveLimit=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double TensionImpulse=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector SupportImpulse=FVector::ZeroVector;
};

/** Независимый физический стенд. После старта читает из оригинала только запрет поля.
 * Условия: неподвижные опоры, свободный объём между гнездом и кистью. */
UCLASS(Transient,NotPlaceable)
class BEHOLDERGAITMATH_API ABeholderInertialRig : public AActor
{
    GENERATED_BODY()
public:
    ABeholderInertialRig();
    virtual void Tick(float DeltaSeconds) override;

    /** Начать с неподвижной стойки. Смещение относится только к отладочной отрисовке. */
    UFUNCTION(BlueprintCallable,Category="Beholder|Dynamics")
    static ABeholderInertialRig* FromStance(AActor* Body);
    UFUNCTION(BlueprintCallable,Category="Beholder|Dynamics")
    bool RequestDrive(int32 Slot,FVector ForceOnBody);
    UFUNCTION(BlueprintCallable,Category="Beholder|Dynamics")
    bool RequestField(FVector Force,FVector Torque);
    /** Контакт подтверждает вызывающий код. Захват в текущей точке без переноса кисти.
     * Возвращаемый через ContactImpulse импульс действует на кисть. */
    UFUNCTION(BlueprintCallable,Category="Beholder|Dynamics")
    bool SetFixedGrip(int32 Slot,bool Hold,FVector& ContactImpulse);

    UPROPERTY(BlueprintReadOnly,Category="Gait") TArray<FBeholderInertialHand> Hands;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector BodyVelocity=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector Omega=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldForce=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") FVector FieldTorque=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double FieldSpent=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double Elapsed=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double StepSeconds=0.;
    UPROPERTY(BlueprintReadOnly,Category="Gait") double MaxStretchCm=0.;
    /** Максимальное изменение силы за внутренний полуинтервал, Н/с. */
    UPROPERTY(BlueprintReadOnly,Category="Gait") double PeakDriveRate=0.;
    UPROPERTY(BlueprintReadWrite,Category="Gait") bool DrawRig=false;
    UPROPERTY(BlueprintReadWrite,Category="Gait") FVector DrawOffset=FVector::ZeroVector;

private:
    struct FLimb
    {
        FVector Mount=FVector::ZeroVector;
        FVector Target=FVector::ZeroVector;
        TArray<FVector> Bow,Points;
        double Health=1.;
    };
    FLimb Limbs[8];
    TWeakObjectPtr<AActor> Source;
    FVector Center=FVector::ZeroVector;
    FQuat Rotation=FQuat::Identity;
    FVector RequestedForce=FVector::ZeroVector,RequestedTorque=FVector::ZeroVector;

    void Shape(int32 Slot);
    void Kick(double Dt,double Rate);
    void Constrain(double Drift);
};
