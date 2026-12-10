#pragma once

#include "CoreMinimal.h"

namespace BeholderSupportCaptureDraft
{
// Ephemeral IDs issued by a future fixture adapter; never engine addresses.
struct FBinding
{
    uint64 Run = 0;
    uint64 TestPair = 0;
    uint64 ReservePair = 0;
};

struct FStepStamp
{
    uint64 Run = 0;
    uint64 Step = 0;
    double DtSeconds = 0;
};

struct FPointReaction
{
    uint64 Pair = 0;
    uint64 PointKey = 0; // Unique within the pair in this step, not across steps.
    double NetImpulseZ = 0; // kg*cm/s, on the measured body (+Z up).
    double NetPushOutZ = 0; // kg*cm, same frame and sign; never folded into impulse here.
};

struct FChannel
{
    int32 PointCount = 0;
    double NetImpulseZ = 0;
    double NetPushOutZ = 0;
};

struct FRawStep
{
    FBinding Binding;
    FStepStamp Stamp;
    double BeforeVzCmPerSecond = 0;
    double AfterVzCmPerSecond = 0;
    FChannel Test;
    FChannel Reserve;
    // Well-formed rows are still raw diagnostics, not capture_complete evidence.
};

enum class EStop : uint8
{
    None,
    Sequence,
    InvalidStep,
    UnverifiedTraversal,
    InvalidPoint,
    Budget
};

// Thread-confined within one future physics capture. No solver hooks, UObject
// access, host registration, motion, or SupportState output.
class FStepCollector
{
public:
    FStepCollector(FBinding InBinding, uint64 FirstStep, int32 InMaxRows, double InMaxSeconds);
    bool BeginStep(FStepStamp Stamp, double VzCmPerSecond);
    bool EndStep(FStepStamp Stamp, double VzCmPerSecond, TArrayView<const FPointReaction> Points,
        bool bTraversalVerifiedByCaller);

    EStop GetStop() const { return Stop; }
    TArrayView<const FRawStep> GetRows() const { return Rows; }

private:
    bool Refuse(EStop Reason);

    FBinding Binding;
    uint64 NextStep;
    int32 MaxRows;
    double MaxSeconds;
    double Elapsed = 0;
    TOptional<FRawStep> Pending;
    TArray<FRawStep> Rows;
    EStop Stop = EStop::None;
};
}
