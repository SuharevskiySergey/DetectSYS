#pragma once

#include "CoreMinimal.h"

class AActor;
class UWorld;
struct FBeholderMotionGoal;

namespace GaitSurface
{
// Peak sum of adjacent section turns, in degrees. Both poses have 41 points.
double PeakTurn(TConstArrayView<FVector> Before,TConstArrayView<FVector> After);

bool Arch(const TArray<FVector>& Seed, FVector Shift, FVector Terminal, FVector Up,
    double Limit, double Blend, double Swing, TArray<FVector>& Pose,bool Extended=false,
    double FoldScale=1.,double FoldTurn=0.);

// Called only inside CaptureBodyShiftState / RestoreBodyShiftState.
bool Apply(AActor* Body, const FTransform& Transform, const TArray<FVector>* Points, const FQuat* Terminal);
void ForgetWorld(UWorld* World);
FString Status(AActor* Body,AActor* Navigator);
double JumpInterval(AActor* Body,double LookAhead,bool& NearFlight);
bool PlantedOn(AActor* Body,AActor* Deck);
struct FMovementNotice
{
    double Until;
    FString Text;
};
TConstArrayView<FMovementNotice> MovementNotices(AActor* Body);
int32 DeployStand(AActor* Controller,AActor* Body,FVector* RollFinish=nullptr,AActor* EdgeNavigator=nullptr);
bool PounceReady(AActor* Body,const FBeholderMotionGoal& Goal);
bool PounceFromWalkReady(AActor* Body,const FBeholderMotionGoal& Walk,const FBeholderMotionGoal& Jump,
    FVector Gate,FVector Along);
void PreviewReturn(AActor* Body,AActor* Navigator,AActor* Marker,const FTransform& Destination);
// Одно желание с обязательной опорой. Preview не является запасной целью.
bool RequestSurfaceMotion(AActor* Body,AActor* Navigator,AActor* Marker,const FBeholderMotionGoal& Goal,
    int Index,const FBeholderMotionGoal* Preview,AActor* RequiredSupport=nullptr,FVector RequiredFrom=FVector::ZeroVector,
    AActor* PreviewSupport=nullptr,FVector PreviewExit=FVector::ZeroVector);
enum class EProgress { Moving, Arrived, Retry, Failed };
EProgress AdvanceSurfaceMotion(AActor* Body,AActor* Navigator,AActor* Marker);
void ForgetStand(AActor* Body);
bool OwnsMotion(AActor* Body);
bool AwaitingFirstStance(AActor* Body);
bool IsTelekinesisSuppressed(AActor* Body);
double ActiveForceRate();
void TickMotions(UWorld* World,double Seconds);
bool GazeDirection(AActor* Body,FVector Origin,FVector& Direction);
bool CanRedirectEye(AActor* Body);
bool WatchFromSeat(AActor* Body,int Slot,double Dt);
void YieldSeat(AActor* Body,int Slot);
bool ResolveLoads(FVector Center,const TArray<FVector>& Contacts,const TArray<FVector>& Normals,
    const TArray<double>& Grip,FVector Load,TArray<FVector>& Reactions,FVector Moment=FVector::ZeroVector);
}
