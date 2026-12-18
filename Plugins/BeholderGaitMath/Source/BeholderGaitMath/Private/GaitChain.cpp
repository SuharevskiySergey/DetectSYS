#include "BeholderGaitMathLibrary.h"
#include "GaitSweep.h"
#include "Kismet/KismetMathLibrary.h"

namespace
{
using BeholderGait::Points;

bool SeparatedCaps(FVector A, FVector B, FVector C, FVector D, double Width)
{
    const FVector U = UKismetMathLibrary::Normal(B - A);
    const FVector V = UKismetMathLibrary::Normal(D - C);
    if ((U | V) < 0 || U.SizeSquared() < 0.99999 || V.SizeSquared() < 0.99999) return false;
    const double Gap = 0.001 + 0.5 * Width * (U ^ V).Size();
    return ((C - B) | U) > Gap && ((C - B) | V) > Gap;
}

bool ClearSample(const TArray<FVector>& Pair, double Alpha, double Width)
{
    FVector P[Points];
    for (int I = 0; I < Points; ++I)
        P[I] = UKismetMathLibrary::VLerp(Pair[I], Pair[I + Points], Alpha);

    const FVector Axis = UKismetMathLibrary::Normal(P[Points - 1] - P[0]);
    bool Ordered = true;
    for (int I = 1; I < Points; ++I)
        if (((P[I] - P[I - 1]) | Axis) < 0) Ordered = false;

    for (int I = 0; I < Points - 2; ++I)
    {
        const FVector A = P[I], B = P[I + 1];
        if (FVector::Distance(A, B) <= 1e-5) continue;
        double Arc = 0;
        for (int J = I + 2; J < Points - 1; ++J)
        {
            const FVector C = P[J], D = P[J + 1];
            if (Ordered && ((C - B) | Axis) > Width + 0.0001) break;
            Arc += FVector::Distance(P[J - 1], C);
            if (FVector::Distance(B, C) >= Width + 50.001 || FVector::Distance(C, D) <= 1e-5) continue;
            FVector X, Y;
            FMath::SegmentDistToSegmentSafe(A, B, C, D, X, Y);
            if (FVector::Distance(X, Y) < Width - 0.0001 &&
                Arc + (FVector::Distance(X, B) + FVector::Distance(Y, C)) >= Width &&
                !SeparatedCaps(A, B, C, D, Width)) return false;
        }
    }
    return true;
}
}

void UBeholderGaitMathLibrary::SolveGaitChain(const TArray<FVector>& Seed, const FTransform& Frame,
    FVector Delta, double Limit, bool& Ready, TArray<FVector>& Pose)
{
    Ready = false;
    Pose.Reset();
    if (Seed.Num() != Points || !Frame.IsValid() || Delta.ContainsNaN() || Delta.Size() > 64 ||
        !FMath::IsFinite(Limit) || Limit <= 0 || Frame.GetScale3D().GetAbsMin() <= UE_SMALL_NUMBER) return;
    for (const FVector& P : Seed) if (P.ContainsNaN()) return;

    int First = 1;
    while (First < 38 && FVector::Distance(Seed[First], Seed[First - 1]) == 0) ++First;
    if (First >= 38) return;
    const FVector Origin = Frame.GetLocation();
    const FVector Local = Frame.InverseTransformPosition(Origin + Delta) - Frame.InverseTransformPosition(Origin);
    Pose.Reserve(Points);
    for (int I = 0; I < Points; ++I)
    {
        FVector P = Seed[I];
        // Both terminal points receive the same shift to preserve the head direction.
        if (I >= Points - 2) P -= Local;
        else if (I > First)
        {
            if (FVector::Distance(P, Seed[I - 1]) == 0) P = Pose.Last();
            else P -= Local * (double(I - First) / (Points - 2 - First));
        }
        if (P.ContainsNaN()) return;
        Pose.Add(P);
    }
    for (int I = 1; I < Points; ++I)
    {
        const double Length = FVector::Distance(Pose[I], Pose[I - 1]);
        if (Length > Limit || (Length > 0 && FVector::Distance(Seed[I], Seed[I - 1]) == 0)) return;
    }
    Ready = true;
}

void UBeholderGaitMathLibrary::EvaluateGaitSlice(const TArray<FVector>& Route, const TArray<FVector>& Pose,
    double Diameter, bool& Safe, double& Turn, TArray<FVector>& Pair)
{
    Safe = false;
    Turn = 0;
    Pair.Reset();
    if (Route.Num() < Points || Route.Num() % Points || Pose.Num() != Points ||
        !FMath::IsFinite(Diameter) || Diameter <= 0) return;
    Pair.Reserve(2 * Points);
    Pair.Append(Route.GetData() + Route.Num() - Points, Points);
    Pair.Append(Pose);
    for (const FVector& P : Pair)
        if (P.ContainsNaN() || P.GetAbsMax() > 1e8) return;

    double Previous = 0;
    for (int I = 1; I < Points; ++I)
    {
        const FVector A = Pair[I] - Pair[I - 1], B = Pair[I + Points] - Pair[I + Points - 1];
        const double Product = A.Size() * B.Size();
        if (Product <= 0) continue;
        const double Angle = UKismetMathLibrary::DegAcos(FMath::Clamp((A | B) / Product, -1., 1.));
        Turn = FMath::Max(Turn, Previous + Angle);
        Previous = Angle;
    }
    Safe = ClearSample(Pair, 0, Diameter) && ClearSample(Pair, 0.5, Diameter) && ClearSample(Pair, 1, Diameter);
}
