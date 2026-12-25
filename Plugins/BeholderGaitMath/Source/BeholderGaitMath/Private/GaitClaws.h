#pragma once

#include "CoreMinimal.h"

namespace GaitClaws
{
// У почти закрытого века три точки обода перестают задавать плоскость
// с точностью материала. У свободной кисти закрываем их до проверки пути.
inline FVector FreeAngles(FVector Angles)
{
    return Angles.GetMax()<.08 ? FVector::ZeroVector : Angles;
}

inline FQuat Orbit(int I,double Degrees)
{
    static const FVector Axis[]={
        {.50179313371,-.86498765943,-2.5552354e-8},
        {-.99999992311,.00039215448,-2.0015829e-8},
        {.49931056189,.86642308532,3.9200855e-8}};
    return FQuat(Axis[I],FMath::DegreesToRadians(Degrees));
}

// BP_Lapa5_Head, in HeadMount space. The small transverse offsets of
// the actual tetrahedron tips matter: equal angles do not give equal depths.
inline FVector Vertex(int I,int J,double Degrees,double Scale)
{
    static const FVector Closed[]={
        {.054568918,.099432050,76.581801432},
        {.001023552,.006716370,76.581788043},
        {.023405356,.100352683,76.581793833}};
    // Remaining HeadMount-space vertices of the three rigid tetrahedra,
    // in rim, left, right order (tools/fixtures/lapa5_claw_vertices.json).
    static const FVector Base[3][3]={
        {{.000634,.000372,27.},{-18.969080,11.099977,27.000292},{-.014879,-21.573149,27.000293}},
        {{0.,-.000728,27.},{18.751850,11.232912,27.000269},{-19.025961,11.247726,27.000340}},
        {{-.000636,.000371,27.},{.001272,-21.572221,27.000289},{18.883473,11.192907,27.000288}}};
    const FVector Pivot(0.,.000004025,0.);
    const FVector P=J ? Base[I][J-1] : Closed[I];
    return (Pivot+Orbit(I,Degrees).RotateVector(P-Pivot))*Scale;
}

inline FVector Tip(int I,double Degrees,double Scale) { return Vertex(I,0,Degrees,Scale); }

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
