#pragma once

#include "CoreMinimal.h"

class UStaticMeshComponent;
class UWorld;

namespace BeholderChaosReadback
{
struct FShapeSnapshot
{
    FString ComponentPath;
    FTransform ComponentWorld = FTransform::Identity;
    FTransform BodyWorld = FTransform::Identity;
    FTransform OuterRigidTransform = FTransform::Identity;
    FVector WrapperScale = FVector::OneVector;
    FString WrapperKind;
    bool bHasOuterTransform = false;
    double OuterReportedMargin = 0;
    double WrapperReportedMargin = 0;
    double InnerReportedMargin = 0;
    int32 ShapeIndex = INDEX_NONE;
    FString RegisteredShapeDiagnostics;
    TArray<FVector> InnerConvexVertices;
    FVector InnerBoxMin = FVector::ZeroVector;
    FVector InnerBoxMax = FVector::ZeroVector;
};

struct FPairSnapshot
{
    FShapeSnapshot Section;
    FShapeSnapshot Block;
};

// Raw data only. Two sequential body reads are not atomic; no motion verdict.
// Section is the convex query source; Block is the target of a simple scene query.
// Each tag is supplied by the caller and must match the corresponding owner.
BEHOLDERCHAOSREADBACK_API bool ReadFixturePair(
    UWorld* ExpectedWorld,
    UStaticMeshComponent* Section, FName SectionOwnerTag,
    UStaticMeshComponent* Block, FName BlockOwnerTag,
    FPairSnapshot& Out, FString& Error);

#if WITH_DEV_AUTOMATION_TESTS
// Not registered as a command. Caller verifies the stock section index and cube identity.
bool ReadStockFixturePair(UWorld* World, UStaticMeshComponent* Section, FName SectionTag,
    UStaticMeshComponent* Block, FName BlockTag, FPairSnapshot& Out, FString& Error);

// Copied-map diagnostic: inspect only the explicitly bound trial rim body.
bool DescribeStockRim(UWorld* World, UStaticMeshComponent* Rim, FName LegTag, FString& Out, FString& Error);

struct FReplicaMtdSample
{
    double AngleDegrees = 0;
    FVector QueryOffset = FVector::ZeroVector;
    bool bOverlap = false;
    TOptional<double> PenetrationCm;
    TOptional<FVector> WorldNormal;
};

// Isolated test only: four fixed query offsets, not scene clearance or a motion interface.
bool ReadSuffixReplicaMtd(UWorld* World, UStaticMeshComponent* Section, FName SectionTag,
    UStaticMeshComponent* Block, FName BlockTag, TArray<FReplicaMtdSample>& Out, FString& Error);

struct FStockMtdSample : FReplicaMtdSample
{
    bool bPairOverlapWithoutMtd = false;
};

// One fixed-offset stock probe. Scene validation belongs to the Automation caller.
bool ReadStockMtdSample(UWorld* World, UStaticMeshComponent* Section, FName SectionTag,
    UStaticMeshComponent* Block, FName BlockTag, const FPairSnapshot& Baseline,
    int32 SampleIndex, FStockMtdSample& Out, FString& Error);
#endif
}
