#pragma once

#include "CoreMinimal.h"

class UPrimitiveComponent;
class UWorld;
struct FCollisionQueryParams;

namespace GaitPrediction
{
inline constexpr double Times[]={.25,.5,1.,2.,3.,4.,5.};
enum class EChoice : uint8 { Continue, Slow, Accelerate, Left, Right, Yield };

struct FObstacle
{
    TWeakObjectPtr<UPrimitiveComponent> Component;
    FVector Center,Extent,Velocity;
    double Drift;

    // Slab intersection in relative space, including crossings BETWEEN
    // observations. Returns absolute seconds from the sensor snapshot.
    double Conflict(FVector From,FVector To,FVector HalfSize,double Begin,double End) const;
};

// One history per walking body, shared by its tentative continuations.
// Only live world observations update this, never a forecast pose.
struct FTraffic
{
    struct FSeen
    {
        FVector Position,Velocity,Extent,Reference;
        double Time;
    };
    TMap<TWeakObjectPtr<UPrimitiveComponent>,FSeen> History;
    TArray<FObstacle> Moving;
    double Stamp=-1.;
    double FrameSeconds=0.;
    uint32 Revision=0;
    void Observe(UWorld* World,FVector Center,const FCollisionQueryParams& Params);
};

struct FOption
{
    FVector Direction;
    int Pace;
    EChoice Choice;
    double Cost;
};

struct FDecision
{
    EChoice Choice=EChoice::Continue;
    double NominalHit=-1.;
    TArray<FVector> Centers;
    TArray<double> Speeds;
};

// Cheap longitudinal envelope using the same acceleration and braking
// limits as FStride. Integrate with a short step even at distant checkpoints.
struct FTravel
{
    double Range,Speed,Cruise;
    double Distance=0.,Time=0.;
    double Advance(double Until);
};
}
