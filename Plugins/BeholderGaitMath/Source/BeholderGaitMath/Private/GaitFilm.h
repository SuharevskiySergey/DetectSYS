#pragma once
#include "CoreMinimal.h"

namespace GaitFilm
{
    void Track(AActor* Body);
    void Tick(UWorld* World, double Dt);
    void Forget(UWorld* World);
    bool IsTracked(AActor* Driver);

    // RuntimeDiameter is the unscaled core. Arc is measured in socket space.
    inline double ShaftRadius(double Diameter, double Arc)
    {
        return Diameter*(1.5-.5*FMath::SmoothStep(0.,100.,Arc));
    }

    // Conservative radius for a link over linear interpolation of both ends.
    // The minimum of each preceding length bounds the arc from below, so
    // tapering never underestimates the wider root during a retraction.
    struct FSweep
    {
        double Link[40];
        void Build(const FVector* A,const FVector* B,double Diameter,double Scale)
        {
            double Arc=0.;
            for (int I=0;I<40;++I)
            {
                Link[I]=Scale*ShaftRadius(Diameter,Arc);
                if (Arc>=100.) continue;
                const FVector U=A[I+1]-A[I], D=B[I+1]-B[I]-U;
                const double T=FMath::Clamp(-(U|D)/FMath::Max(1.e-16,D.SizeSquared()),0.,1.);
                Arc+=(U+D*T).Size()/Scale;
            }
        }
    };
    bool ClearPeers(const TArray<FVector>& Before,const TArray<FVector>& After,
        const TArray<double>& MaxRadii,const TArray<double>& Eyes,const FSweep* Sweeps,int& Conflict);
    void Evaluate(const TArray<FVector>& Route,const TArray<FVector>& Pose,double Diameter,
        bool& Safe,double& Turn,TArray<FVector>& Pair,bool Tapered);
}
