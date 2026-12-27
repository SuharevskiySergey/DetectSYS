#include "BeholderGaitMathLibrary.h"
#include "GaitSweep.h"
#include "GaitFilm.h"

namespace
{
    double SegmentDistance(const FVector& A, const FVector& B, const FVector& C, const FVector& D)
    {
        // Same primitive as UKismetMathLibrary::FindNearestPointsOnLineSegments.
        FVector P, Q;
        FMath::SegmentDistToSegmentSafe(A, B, C, D, P, Q);
        return FVector::Distance(P, Q);
    }

    BeholderGait::FInputs<FVector> Inputs(const TArray<FVector>& Before, const TArray<FVector>& After,
        const TArray<double>& TubeRadii, const TArray<double>& EyeRadii)
    {
        return {{Before.GetData(), Before.Num()}, {After.GetData(), After.Num()},
                {TubeRadii.GetData(), TubeRadii.Num()}, {EyeRadii.GetData(), EyeRadii.Num()}};
    }
}

bool UBeholderGaitMathLibrary::CheckGaitPair(const TArray<FVector>& Before, const TArray<FVector>& After,
    const TArray<double>& TubeRadii, const TArray<double>& EyeRadii, int32 FirstSlot, int32 SecondSlot)
{
    return BeholderGait::CheckPair(Inputs(Before, After, TubeRadii, EyeRadii), FirstSlot, SecondSlot, SegmentDistance);
}

bool UBeholderGaitMathLibrary::CheckGaitTransition(const TArray<FVector>& Before, const TArray<FVector>& After,
    const TArray<double>& TubeRadii, const TArray<double>& EyeRadii, int32 MovingSlot)
{
    return BeholderGait::CheckTransition(Inputs(Before, After, TubeRadii, EyeRadii), MovingSlot, SegmentDistance);
}

bool GaitFilm::ClearPeers(const TArray<FVector>& Before,const TArray<FVector>& After,
    const TArray<double>& MaxRadii,const TArray<double>& Eyes,const FSweep* Sweeps,int& Conflict)
{
    auto Input=Inputs(Before,After,MaxRadii,Eyes);
    for (int I=0;I<BeholderGait::Slots;++I) Input.Links[I]=Sweeps[I].Link;
    return BeholderGait::CheckTransition(Input,-1,SegmentDistance,&Conflict);
}
