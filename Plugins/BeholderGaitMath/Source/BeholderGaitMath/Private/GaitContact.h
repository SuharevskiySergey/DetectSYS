#pragma once

#include "CoreMinimal.h"

class UWorld;
struct FHitResult;
struct FCollisionQueryParams;

namespace GaitClaws
{
// One hull per rigid bone, in the unrotated head frame.
struct FHulls;
TSharedPtr<FHulls> MakeHulls(double Scale);
bool Sweep(const FHulls& Hulls,int Digit,double Angle,FQuat Head,const UWorld* World,
    const FCollisionQueryParams& Query,FVector From,FVector To,FHitResult& Hit);
}
