#pragma once

#include "CoreMinimal.h"

namespace GaitClaws
{
// BP_Lapa5_Head, in HeadMount space. The small transverse offsets of
// the actual tetrahedron tips matter: equal angles do not give equal depths.
inline FVector Tip(int I,double Degrees,double Scale)
{
    static const FVector Closed[]={
        {.054568918,.099432050,76.581801432},
        {.001023552,.006716370,76.581788043},
        {.023405356,.100352683,76.581793833}};
    static const FVector Axis[]={
        {.50179313371,-.86498765943,-2.5552354e-8},
        {-.99999992311,.00039215448,-2.0015829e-8},
        {.49931056189,.86642308532,3.9200855e-8}};
    const FVector Pivot(0.,.000004025,0.);
    return (Pivot+FQuat(Axis[I],FMath::DegreesToRadians(Degrees)).RotateVector(Closed[I]-Pivot))*Scale;
}

// On the outward branch the radial reach grows as axial depth decreases.
// Invert the actual orbit, not a nominal cone shared by the three bones.
inline bool Angle(int I,double Depth,double Scale,double& Degrees)
{
    if (!(Depth>0. && Depth<Tip(I,1.,Scale).Z)) return false;
    double Lo=1.,Hi=90.;
    for (int J=0;J<22;++J)
    {
        const double Mid=.5*(Lo+Hi);
        if (Tip(I,Mid,Scale).Z>Depth) Lo=Mid;
        else Hi=Mid;
    }
    Degrees=.5*(Lo+Hi);
    return FMath::Abs(Tip(I,Degrees,Scale).Z-Depth)<.0001;
}

constexpr double Clearance=.2; // world cm, independent of actor scale
constexpr double LidRadius=27.;

// Curl only after leaving the old patch. Reopen before descent. Reducing
// the angle increases the tip's axial reach, so reserve part of the lift
// for that extra length, even at a non-default eye scale.
inline void Curl(FVector& Angles,double T,double Lift,double Scale,double Run)
{
    if (T<=.08 || T>=.76 || Lift<=0.) return;
    const double U=(T-.08)/.68;
    const double Pulse=64.*U*U*U*(1.-U)*(1.-U)*(1.-U);
    const double Limit=FMath::RadiansToDegrees(.65*Lift/(77.*Scale));
    const double Fold=FMath::Min3(Pulse*(8.+5.*Run),Limit,FMath::Max(0.,Angles.GetMin()-1.));
    Angles-=FVector(Fold);
}
}
