#pragma once

#include "CoreMinimal.h"

class AActor;
class UWorld;

namespace GaitDrive
{
constexpr double Speeds[]={0.,30.,100.,200.,350.};
struct FSupport
{
    FVector Point[4];
    int Swing=-1;
    FVector Pressure=FVector::ZeroVector;
    double Seconds=0.;
    double Rise=0.;
};

struct FStride
{
    FVector Incoming=FVector::ZeroVector;
    double Cruise=0.,Remaining=0.;
    double Schedule(double Length,TArray<FSupport>& Supports) const;
};

// Inverted pendulum preview with prescribed vertical motion, in cm and seconds.
bool Preview(FVector Origin,FVector Travel,FVector Incoming,TArray<FSupport>& Supports,TArray<FVector>& Centers,
    FVector Outgoing=FVector::ZeroVector);
inline FVector Acceleration(FVector A,FVector B,FVector C,double Before,double After)
{
    return 2.*((C-B)/After-(B-A)/Before)/(Before+After);
}
void Register();
void Unregister();
void Track(AActor* Navigator,AActor* Host);
void Tick(UWorld* World,float Dt);
void Forget(UWorld* World);
}
