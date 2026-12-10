#include "SupportStepCollector.h"

namespace BeholderSupportCaptureDraft
{
namespace
{
constexpr int32 MaxPointsPerStep = 32;
constexpr int32 HardMaxRows = 4096;
}

FStepCollector::FStepCollector(FBinding InBinding, uint64 FirstStep, int32 InMaxRows, double InMaxSeconds)
    : Binding(InBinding), NextStep(FirstStep), MaxRows(InMaxRows), MaxSeconds(InMaxSeconds)
{
    if (!Binding.Run || !Binding.TestPair || !Binding.ReservePair || Binding.TestPair == Binding.ReservePair
        || FirstStep > MAX_uint64 - HardMaxRows || MaxRows < 1 || MaxRows > HardMaxRows
        || !FMath::IsFinite(MaxSeconds) || MaxSeconds <= 0)
    {
        Refuse(EStop::InvalidStep);
        return;
    }
    Rows.Reserve(MaxRows);
}

bool FStepCollector::Refuse(EStop Reason)
{
    if (Stop == EStop::None) { Stop = Reason; }
    Pending.Reset();
    return false;
}

bool FStepCollector::BeginStep(FStepStamp Stamp, double VzCmPerSecond)
{
    if (Stop != EStop::None) { return false; }
    if (Pending.IsSet() || Stamp.Run != Binding.Run || Stamp.Step != NextStep
        || (!Rows.IsEmpty() && Rows.Last().AfterVzCmPerSecond != VzCmPerSecond))
    {
        return Refuse(EStop::Sequence);
    }
    if (!FMath::IsFinite(Stamp.DtSeconds) || Stamp.DtSeconds <= 0 || !FMath::IsFinite(VzCmPerSecond))
    {
        return Refuse(EStop::InvalidStep);
    }
    if (Rows.Num() >= MaxRows || Elapsed + Stamp.DtSeconds > MaxSeconds || Elapsed + Stamp.DtSeconds <= Elapsed)
    {
        return Refuse(EStop::Budget);
    }
    FRawStep Row;
    Row.Binding = Binding;
    Row.Stamp = Stamp;
    Row.BeforeVzCmPerSecond = VzCmPerSecond;
    Pending = Row;
    return true;
}

bool FStepCollector::EndStep(FStepStamp Stamp, double VzCmPerSecond, TArrayView<const FPointReaction> Points,
    bool bTraversalVerifiedByCaller)
{
    if (Stop != EStop::None) { return false; }
    if (!Pending.IsSet() || Stamp.Run != Binding.Run || Stamp.Step != NextStep
        || Stamp.DtSeconds != Pending->Stamp.DtSeconds)
    {
        return Refuse(EStop::Sequence);
    }
    if (!bTraversalVerifiedByCaller) { return Refuse(EStop::UnverifiedTraversal); }
    if (!FMath::IsFinite(VzCmPerSecond)) { return Refuse(EStop::InvalidStep); }
    if (Points.Num() > MaxPointsPerStep) { return Refuse(EStop::Budget); }

    FRawStep Row = Pending.GetValue();
    Row.AfterVzCmPerSecond = VzCmPerSecond;
    for (int32 Index = 0; Index < Points.Num(); ++Index)
    {
        const FPointReaction& Point = Points[Index];
        if ((Point.Pair != Binding.TestPair && Point.Pair != Binding.ReservePair) || Point.PointKey == 0
            || !FMath::IsFinite(Point.NetImpulseZ) || !FMath::IsFinite(Point.NetPushOutZ))
        {
            return Refuse(EStop::InvalidPoint);
        }
        for (int32 Earlier = 0; Earlier < Index; ++Earlier)
        {
            if (Points[Earlier].Pair == Point.Pair && Points[Earlier].PointKey == Point.PointKey)
            {
                return Refuse(EStop::InvalidPoint);
            }
        }
        FChannel& Channel = Point.Pair == Binding.TestPair ? Row.Test : Row.Reserve;
        ++Channel.PointCount;
        Channel.NetImpulseZ += Point.NetImpulseZ;
        Channel.NetPushOutZ += Point.NetPushOutZ;
        if (!FMath::IsFinite(Channel.NetImpulseZ) || !FMath::IsFinite(Channel.NetPushOutZ))
        {
            return Refuse(EStop::InvalidPoint);
        }
    }
    Rows.Add(Row);
    Elapsed += Stamp.DtSeconds;
    ++NextStep;
    Pending.Reset();
    return true;
}
}
