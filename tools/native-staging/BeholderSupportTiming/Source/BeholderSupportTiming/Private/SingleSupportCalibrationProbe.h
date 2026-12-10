#pragma once

#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace BeholderSupportCaptureDraft
{
struct FSingleSupportRow
{
    int32 Step = INDEX_NONE;
    double DtSeconds = 0;
    bool bPreObserved = false;
    bool bPostObserved = false;
    bool bPostScanComplete = false;
    double BeforeZCm = 0;
    double PredictedPostSolveZCm = 0;
    double BeforeVzCmPerSecond = 0;
    double AfterVzCmPerSecond = 0;
    int32 BodyStateBefore = INDEX_NONE;
    int32 BodyStateAfter = INDEX_NONE;
    bool bBodyDisabledBefore = false;
    bool bBodyDisabledAfter = false;
    // Keep Chaos' particle ordering and raw sign; do not label these body reactions yet.
    int32 BodyParticleIndex = INDEX_NONE;
    int32 ConstraintCount = INDEX_NONE;
    int32 ManifoldPointCount = INDEX_NONE;
    int32 ActivePointCount = 0;
    int32 ReportedPointCount = 0;
    double RawNetImpulseZ = 0;
    double RawNetPushOutZ = 0;
};

enum class ESingleSupportCase : uint8 { FreeFall, Pad };

// Raw calibration only: a 1 kg box with or without a static pad in a private evolution.
// Output rows on failure are attempted-step diagnostics, not completed measurements.
// Does not establish freshness or completeness of contact results.
bool ProbeSingleSupportCalibration(ESingleSupportCase Case,
    TArray<FSingleSupportRow>& OutRows, FString& OutSetup, FString& OutError);
}

#endif
