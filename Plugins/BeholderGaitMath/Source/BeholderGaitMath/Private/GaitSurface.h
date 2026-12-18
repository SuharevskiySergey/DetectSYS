#pragma once

#include "CoreMinimal.h"

class AActor;
class UWorld;

namespace GaitSurface
{
bool Arch(const TArray<FVector>& Seed, FVector Shift, FVector Terminal, FVector Up,
    double Limit, double Blend, double Swing, TArray<FVector>& Pose);

// Called only inside CaptureBodyShiftState / RestoreBodyShiftState.
bool Apply(AActor* Body, const FTransform& Transform, const TArray<FVector>* Points, const FQuat* Terminal);
void ForgetWorld(UWorld* World);
}
