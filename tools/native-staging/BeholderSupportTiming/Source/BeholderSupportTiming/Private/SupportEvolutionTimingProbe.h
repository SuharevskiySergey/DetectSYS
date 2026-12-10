#pragma once

#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace BeholderSupportCaptureDraft
{
struct FTimingRow
{
    int32 Step = INDEX_NONE;
    double RequestedDtSeconds = 0;
    double PreIntegrateDtSeconds = 0;
    double PostSolveDtSeconds = 0;
};

// Creates its own empty evolution and checks three explicit steps.
// No editor world, shared solver, particles, or load measurements.
bool ProbeEmptyEvolutionTiming(TArray<FTimingRow>& OutRows, FString& OutError);
}

#endif
