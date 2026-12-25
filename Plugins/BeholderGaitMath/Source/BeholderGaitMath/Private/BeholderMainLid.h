#pragma once

#include "ProceduralMeshComponent.h"
#include "BeholderMainLid.generated.h"

/** One fixed socket on Shell. Its local +X points out of the body. */
UCLASS(BlueprintType, ClassGroup=Beholder, meta=(BlueprintSpawnableComponent))
class UBeholderMainLid : public UProceduralMeshComponent
{
    GENERATED_BODY()

public:
    UBeholderMainLid(const FObjectInitializer& ObjectInitializer);
    virtual void OnRegister() override;
};
