#include "BeholderChaosReadback.h"

#include "Chaos/Box.h"
#include "Chaos/Convex.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Chaos/GeometryQueries.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif
#include "Chaos/ImplicitObjectScaled.h"
#include "Chaos/ImplicitObjectTransformed.h"
#include "Chaos/ShapeInstance.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Modules/ModuleManager.h"
#include "Physics/Experimental/PhysInterface_Chaos.h"
#include "Physics/PhysicsFiltering.h"
#include "PhysicsEngine/BodyInstance.h"

IMPLEMENT_MODULE(FDefaultModuleImpl, BeholderChaosReadback)

namespace BeholderChaosReadback
{
namespace
{
using FRigidWrapper = Chaos::TImplicitObjectTransformed<Chaos::FReal, 3>;
using FSimpleBox = Chaos::TBox<Chaos::FReal, 3>;

bool Refuse(FString& Error, const TCHAR* Reason)
{
    Error = Reason;
    return false;
}

bool IsPositiveScale(const FVector& Scale)
{
    return !Scale.ContainsNaN() && Scale.X > 0 && Scale.Y > 0 && Scale.Z > 0;
}

bool ValidTransform(const FTransform& Value)
{
    return !Value.ContainsNaN() && Value.GetRotation().IsNormalized() && IsPositiveScale(Value.GetScale3D());
}

bool ValidMargin(double Value)
{
    return FMath::IsFinite(Value) && Value >= 0;
}

// Called only inside ExecuteRead. Do not return any engine geometry pointers.
bool CopyGeometry(const Chaos::FImplicitObject& Shape, bool bSection, FShapeSnapshot& Row, FString& Error)
{
    const Chaos::FImplicitObject* Inner = &Shape;
    if (const auto* Rigid = Inner->GetObject<FRigidWrapper>())
    {
        Row.bHasOuterTransform = true;
        Row.OuterReportedMargin = Rigid->GetMargin();
        const auto& T = Rigid->GetTransform();
        Row.OuterRigidTransform = FTransform(T.GetRotation(), T.GetTranslation());
        Inner = Rigid->GetTransformedObject();
        if (!Inner || !ValidTransform(Row.OuterRigidTransform) || !ValidMargin(Row.OuterReportedMargin))
        {
            return Refuse(Error, TEXT("Invalid rigid wrapper"));
        }
    }

    Row.WrapperKind = TEXT("None");
    if (bSection)
    {
        if (const auto* Scaled = Inner->GetObject<Chaos::TImplicitObjectScaled<Chaos::FConvex>>())
        {
            Row.WrapperKind = TEXT("ScaledConvex");
            Row.WrapperScale = Scaled->GetScale();
            Row.WrapperReportedMargin = Scaled->GetMargin();
            Inner = Scaled->GetUnscaledObject();
        }
        else if (const auto* Instance = Inner->GetObject<Chaos::TImplicitObjectInstanced<Chaos::FConvex>>())
        {
            Row.WrapperKind = TEXT("InstancedConvex");
            Row.WrapperReportedMargin = Instance->GetMargin();
            Inner = Instance->GetInstancedObject();
        }
        const auto* Convex = Inner ? Inner->GetObject<Chaos::FConvex>() : nullptr;
        if (!Convex || !IsPositiveScale(Row.WrapperScale) || !ValidMargin(Row.WrapperReportedMargin)
            || Convex->NumVertices() < 4 || Convex->NumVertices() > 256)
        {
            return Refuse(Error, TEXT("Unsupported convex wrapper, scale or vertex count"));
        }
        Row.InnerConvexVertices.Reserve(Convex->NumVertices());
        for (int32 Index = 0; Index < Convex->NumVertices(); ++Index)
        {
            const FVector Vertex(Convex->GetVertex(Index));
            if (Vertex.ContainsNaN())
            {
                return Refuse(Error, TEXT("Nonfinite convex vertex"));
            }
            Row.InnerConvexVertices.Add(Vertex);
        }
    }
    else
    {
        const auto* Box = Inner->GetObject<FSimpleBox>();
        if (!Box)
        {
            return Refuse(Error, TEXT("Expected a direct Chaos box, optionally rigidly transformed"));
        }
        Row.InnerBoxMin = Box->Min();
        Row.InnerBoxMax = Box->Max();
        if (Row.InnerBoxMin.ContainsNaN() || !IsPositiveScale(Row.InnerBoxMax - Row.InnerBoxMin))
        {
            return Refuse(Error, TEXT("Invalid box bounds"));
        }
    }
    Row.InnerReportedMargin = Inner->GetMargin();
    return ValidMargin(Row.InnerReportedMargin) || Refuse(Error, TEXT("Invalid inner margin"));
}

bool Admit(UWorld* World, UStaticMeshComponent* Component, FName Tag, bool bAllowQueryAndPhysics = false)
{
    if (!IsValid(Component) || Tag.IsNone() || Component->GetWorld() != World || Component->IsTemplate()
        || !Component->IsRegistered() || !Component->IsPhysicsStateCreated() || Component->IsSimulatingPhysics())
    {
        return false;
    }
    const auto Mode = Component->GetCollisionEnabled();
    if (Mode != ECollisionEnabled::QueryOnly && !(bAllowQueryAndPhysics && Mode == ECollisionEnabled::QueryAndPhysics))
    {
        return false;
    }
    const AActor* Owner = Component->GetOwner();
    return IsValid(Owner) && Owner->GetWorld() == World && Owner->ActorHasTag(Tag);
}

// Called under ExecuteRead, only for a shape array that passed the count limit.
FString DescribeShapes(const FBodyInstance& Body, const TArray<FPhysicsShapeHandle>& Shapes)
{
    TArray<FString> Entries;
    Entries.Reserve(Shapes.Num());
    for (int32 Index = 0; Index < Shapes.Num(); ++Index)
    {
        const auto& Shape = Shapes[Index];
        if (!Shape.IsValid() || !Body.IsShapeBoundToBody(Shape))
        {
            Entries.Add(FString::Printf(TEXT("%d:invalid-or-foreign"), Index));
            continue;
        }
        const int32 QueryEnabled = Shape.Shape->GetQueryEnabled() ? 1 : 0;
        const uint32 Flags = Shape.Shape->GetQueryData().Word3;
        const int32 Simple = (Flags & EPDF_SimpleCollision) != 0;
        const int32 Complex = (Flags & EPDF_ComplexCollision) != 0;
        const auto* Geometry = Shape.Shape->GetGeometry();
        if (Geometry)
        {
            const auto Type = Geometry->GetType();
            const FString TypeName = Chaos::FImplicitObject::GetTypeName(Type).ToString();
            Entries.Add(FString::Printf(TEXT("%d:%s(type=%d,convex=%d,query=%d,simple=%d,complex=%d)"), Index,
                *TypeName, static_cast<int32>(Type), Geometry->IsConvex() ? 1 : 0, QueryEnabled, Simple, Complex));
        }
        else
        {
            Entries.Add(FString::Printf(TEXT("%d:no-geometry(query=%d,simple=%d,complex=%d)"), Index,
                QueryEnabled, Simple, Complex));
        }
    }
    return FString::Join(Entries, TEXT(", "));
}

// Only use the returned pointer inside the caller's read lock.
const Chaos::FImplicitObject* SelectLocked(FBodyInstance& Body, const FPhysicsActorHandle& Actor,
    bool bSection, FShapeSnapshot& Row, FString& Error)
{
        if (!FPhysicsInterface::IsValid(Actor))
        {
            Error = TEXT("Invalid physics actor");
            return nullptr;
        }
        TArray<FPhysicsShapeHandle> Shapes;
        const int32 Count = Body.GetAllShapes_AssumesLocked(Shapes);
        if (Count != Shapes.Num() || Count < 1 || Count > 8)
        {
            Error = TEXT("Invalid or unsupported shape count");
            return nullptr;
        }
        Row.RegisteredShapeDiagnostics = DescribeShapes(Body, Shapes);
        int32 CandidateCount = 0;
        for (int32 Index = 0; Index < Count; ++Index)
        {
            const auto& Shape = Shapes[Index];
            if (!Shape.IsValid() || !Body.IsShapeBoundToBody(Shape))
            {
                Error = TEXT("Invalid or foreign shape");
                return nullptr;
            }
            const auto* Geometry = Shape.Shape->GetGeometry();
            if (!Geometry)
            {
                Error = TEXT("Missing registered shape geometry");
                return nullptr;
            }
            // Match the source geometry enumeration separately from the target complexity filter.
            // Count every convex source shape, even if its registered query flag is off.
            const bool bCandidate = bSection ? Geometry->IsConvex()
                : (Shape.Shape->GetQueryEnabled() && (Shape.Shape->GetQueryData().Word3 & EPDF_SimpleCollision) != 0);
            if (bCandidate)
            {
                ++CandidateCount;
                Row.ShapeIndex = Index;
            }
        }
        if (CandidateCount != 1)
        {
            Error = FString::Printf(TEXT("Expected exactly one %s shape; candidates=%d"),
                bSection ? TEXT("convex source") : TEXT("query-enabled simple target"), CandidateCount);
            return nullptr;
        }
        if (!Shapes[Row.ShapeIndex].Shape->GetQueryEnabled())
        {
            Error = TEXT("Selected convex source is not query-enabled");
            return nullptr;
        }
        Row.BodyWorld = FPhysicsInterface::GetGlobalPose_AssumesLocked(Actor);
        if (!ValidTransform(Row.BodyWorld))
        {
            Error = TEXT("Invalid body pose");
            return nullptr;
        }
        return Shapes[Row.ShapeIndex].Shape->GetGeometry();
}

bool ReadOne(UStaticMeshComponent* Component, bool bSection, FShapeSnapshot& Row, FString& Error)
{
    Row.ComponentPath = Component->GetPathName();
    Row.ComponentWorld = Component->GetComponentTransform();
    auto* Body = Component->GetBodyInstance(NAME_None, false);
    if (!ValidTransform(Row.ComponentWorld) || !Body || Body->WeldParent)
    {
        return Refuse(Error, TEXT("Invalid component transform, absent body or welded body"));
    }
    // Raw read only: no fallback to BodySetup or to the render mesh.
    bool bCopied = false;
    const bool bRead = FPhysicsCommand::ExecuteRead(Body->GetPhysicsActor(), [&](const FPhysicsActorHandle& Actor)
    {
        const auto* Geometry = SelectLocked(*Body, Actor, bSection, Row, Error);
        bCopied = Geometry && CopyGeometry(*Geometry, bSection, Row, Error);
    });
    if (!bRead && Error.IsEmpty())
    {
        Error = TEXT("Could not acquire physics read access");
    }
    if (!bRead || !bCopied)
    {
        Error += FString::Printf(TEXT("; role=%s component=%s shapes=[%s]"),
            bSection ? TEXT("section") : TEXT("block"), *Row.ComponentPath, *Row.RegisteredShapeDiagnostics);
    }
    return bRead && bCopied;
}
}

static bool ReadPair(UWorld* ExpectedWorld, UStaticMeshComponent* Section, FName SectionOwnerTag,
    UStaticMeshComponent* Block, FName BlockOwnerTag, FPairSnapshot& Out, FString& Error, bool bStockBlock)
{
    Out = FPairSnapshot{};
    Error.Reset();
    if (!IsInGameThread() || !IsValid(ExpectedWorld) || ExpectedWorld->WorldType != EWorldType::PIE)
    {
        return Refuse(Error, TEXT("Expected a game-thread call in the explicit PIE world"));
    }
    const auto AdmitPair = [&]
    {
        return Admit(ExpectedWorld, Section, SectionOwnerTag) && Admit(ExpectedWorld, Block, BlockOwnerTag, bStockBlock)
            && Section->GetOwner() != Block->GetOwner() && SectionOwnerTag != BlockOwnerTag;
    };
    if (!AdmitPair())
    {
        return Refuse(Error, TEXT("Fixture owners or component query state were not admitted"));
    }
    const auto BlockMode = Block->GetCollisionEnabled();
    FPairSnapshot Result;
    if (!ReadOne(Section, true, Result.Section, Error) || !ReadOne(Block, false, Result.Block, Error))
    {
        return false;
    }
    if (!AdmitPair() || Block->GetCollisionEnabled() != BlockMode
        || !Result.Section.ComponentWorld.Equals(Section->GetComponentTransform(), 0)
        || !Result.Block.ComponentWorld.Equals(Block->GetComponentTransform(), 0)
        || Result.Section.ComponentPath != Section->GetPathName() || Result.Block.ComponentPath != Block->GetPathName())
    {
        return Refuse(Error, TEXT("Fixture configuration changed during readback"));
    }
    Out = MoveTemp(Result);
    return true;
}

bool ReadFixturePair(UWorld* ExpectedWorld, UStaticMeshComponent* Section, FName SectionOwnerTag,
    UStaticMeshComponent* Block, FName BlockOwnerTag, FPairSnapshot& Out, FString& Error)
{
    return ReadPair(ExpectedWorld, Section, SectionOwnerTag, Block, BlockOwnerTag, Out, Error, false);
}

#if WITH_DEV_AUTOMATION_TESTS
bool ReadStockFixturePair(UWorld* World, UStaticMeshComponent* Section, FName SectionTag,
    UStaticMeshComponent* Block, FName BlockTag, FPairSnapshot& Out, FString& Error)
{
    Out = FPairSnapshot{};
    if (!IsInGameThread() || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosStockHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStock"))
        || !IsValid(World) || World->GetPathName() != TEXT("/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson"))
    {
        return Refuse(Error, TEXT("Stock readback requires the opted-in temporary host and exact map"));
    }
    // The stock test must independently bind Sections[4] and the exact cube.
    return ReadPair(World, Section, SectionTag, Block, BlockTag, Out, Error, true);
}

bool DescribeStockRim(UWorld* World, UStaticMeshComponent* Rim, FName LegTag, FString& Out, FString& Error)
{
    Out.Reset();
    Error.Reset();
    if (!IsInGameThread()) { return Refuse(Error, TEXT("Rim read requires the game thread")); }
    if (FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosStockHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStockRim")))
    { return Refuse(Error, TEXT("Unexpected project or missing rim opt-in")); }
    if (!IsValid(World) || World->WorldType != EWorldType::PIE
        || World->GetPathName() != TEXT("/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson"))
    { return Refuse(Error, TEXT("Unexpected rim PIE world")); }
    if (!IsValid(Rim) || Rim->IsTemplate() || Rim->GetWorld() != World)
    { return Refuse(Error, TEXT("Rim is invalid, a template, or in the wrong world")); }
    const AActor* Owner = Rim->GetOwner();
    if (LegTag.IsNone() || !IsValid(Owner) || Owner->GetWorld() != World || !Owner->ActorHasTag(LegTag))
    { return Refuse(Error, TEXT("Rim owner or test tag mismatched")); }
    if (!Rim->IsRegistered()) { return Refuse(Error, TEXT("Rim component not registered")); }
    if (!Rim->IsPhysicsStateCreated()) { return Refuse(Error, TEXT("Rim physics state not created")); }
    if (Rim->IsSimulatingPhysics()) { return Refuse(Error, TEXT("Rim simulates physics")); }
    const auto Mode = Rim->GetCollisionEnabled();
    if (Mode != ECollisionEnabled::QueryOnly && Mode != ECollisionEnabled::QueryAndPhysics)
    { return Refuse(Error, TEXT("Rim collision mode is not admitted for query readback")); }
    if (Rim->GetFName() != FName(TEXT("TrialSocketRim")))
    { return Refuse(Error, TEXT("Native rim object name differs from TrialSocketRim")); }
    const FTransform Pose = Rim->GetComponentTransform();
    auto* Body = Rim->GetBodyInstance(NAME_None, false);
    if (!ValidTransform(Pose) || !Body || Body->WeldParent || !FPhysicsInterface::IsValid(Body->GetPhysicsActor()))
    {
        return Refuse(Error, TEXT("Missing, welded or invalid rim body"));
    }
    TArray<FString> Rows;
    const bool bRead = FPhysicsCommand::ExecuteRead(Body->GetPhysicsActor(), [&](const FPhysicsActorHandle& Actor)
    {
        TArray<FPhysicsShapeHandle> Shapes;
        const int32 Count = Body->GetAllShapes_AssumesLocked(Shapes);
        const FTransform BodyPose = FPhysicsInterface::GetGlobalPose_AssumesLocked(Actor);
        if (Count != Shapes.Num() || Count < 0 || Count > 32 || !ValidTransform(BodyPose)
            || !BodyPose.GetScale3D().Equals(FVector::OneVector, 0))
        {
            Error = TEXT("Unexpected rim shape count or body frame");
            return;
        }
        Rows.Add(FString::Printf(TEXT("component=%s component_pose=%s body_pose=%s shape_count=%d"),
            *Rim->GetPathName(), *Pose.ToString(), *BodyPose.ToString(), Count));
        const Chaos::FRigidTransform3 Frame(BodyPose.GetLocation(), BodyPose.GetRotation());
        for (int32 Index = 0; Index < Count; ++Index)
        {
            const auto& Shape = Shapes[Index];
            if (!Shape.IsValid() || !Body->IsShapeBoundToBody(Shape) || !Shape.Shape->GetGeometry())
            {
                Error = TEXT("Invalid or foreign registered rim shape");
                return;
            }
            const auto& Geometry = *Shape.Shape->GetGeometry();
            const auto& Filter = Shape.Shape->GetQueryData();
            FString Bounds = TEXT("unavailable");
            if (Geometry.HasBoundingBox())
            {
                const auto Local = Geometry.BoundingBox();
                const auto WorldBounds = Geometry.CalculateTransformedBounds(Frame);
                const FVector LocalMin(Local.Min()), LocalMax(Local.Max());
                const FVector Min(WorldBounds.Min()), Max(WorldBounds.Max());
                if (LocalMin.ContainsNaN() || LocalMax.ContainsNaN() || Min.ContainsNaN() || Max.ContainsNaN())
                { Error = TEXT("Nonfinite registered rim bounds"); return; }
                Bounds = FString::Printf(TEXT("local_min=%s local_max=%s world_min=%s world_max=%s"),
                    *LocalMin.ToString(), *LocalMax.ToString(), *Min.ToString(), *Max.ToString());
            }
            Rows.Add(FString::Printf(TEXT("shape=%d type=%s convex=%d query=%d simple=%d complex=%d filter=(%08x,%08x,%08x,%08x) %s"),
                Index, *Chaos::FImplicitObject::GetTypeName(Geometry.GetType()).ToString(), Geometry.IsConvex(),
                Shape.Shape->GetQueryEnabled(), (Filter.Word3 & EPDF_SimpleCollision) != 0,
                (Filter.Word3 & EPDF_ComplexCollision) != 0, Filter.Word0, Filter.Word1, Filter.Word2, Filter.Word3, *Bounds));
        }
    });
    if (!bRead || !Error.IsEmpty() || Rows.IsEmpty() || !Admit(World, Rim, LegTag, true)
        || Rim->GetOwner() != Owner || Rim->GetCollisionEnabled() != Mode || !Pose.Equals(Rim->GetComponentTransform(), 0))
    {
        if (Error.IsEmpty()) { Error = TEXT("Incomplete rim read or changed component"); }
        return false;
    }
    Out = FString::Join(Rows, TEXT("\n"));
    return true;
}

static bool SameRegisteredShape(const FShapeSnapshot& A, const FShapeSnapshot& B)
{
    return A.BodyWorld.Equals(B.BodyWorld, 0) && A.ShapeIndex == B.ShapeIndex
        && A.RegisteredShapeDiagnostics == B.RegisteredShapeDiagnostics
        && A.bHasOuterTransform == B.bHasOuterTransform && A.OuterRigidTransform.Equals(B.OuterRigidTransform, 0)
        && A.WrapperKind == B.WrapperKind && A.WrapperScale == B.WrapperScale
        && A.OuterReportedMargin == B.OuterReportedMargin && A.WrapperReportedMargin == B.WrapperReportedMargin
        && A.InnerReportedMargin == B.InnerReportedMargin && A.InnerConvexVertices == B.InnerConvexVertices
        && A.InnerBoxMin == B.InnerBoxMin && A.InnerBoxMax == B.InnerBoxMax;
}

bool ReadStockMtdSample(UWorld* World, UStaticMeshComponent* Section, FName SectionTag,
    UStaticMeshComponent* Block, FName BlockTag, const FPairSnapshot& Baseline,
    int32 SampleIndex, FStockMtdSample& Out, FString& Error)
{
    Out = FStockMtdSample{};
    Error.Reset();
    constexpr double Angles[] = {0., 5., 7.5, 10.};
    const auto Stable = [&]
    {
        return Admit(World, Section, SectionTag) && Admit(World, Block, BlockTag, true)
            && Block->GetCollisionEnabled() == ECollisionEnabled::QueryAndPhysics
            && SectionTag != BlockTag && Section->GetOwner() != Block->GetOwner()
            && Section->GetPathName() == Baseline.Section.ComponentPath && Block->GetPathName() == Baseline.Block.ComponentPath
            && Section->GetComponentTransform().Equals(Baseline.Section.ComponentWorld, 0)
            && Block->GetComponentTransform().Equals(Baseline.Block.ComponentWorld, 0);
    };
    if (SampleIndex < 0 || SampleIndex >= UE_ARRAY_COUNT(Angles) || !IsInGameThread() || !IsValid(World)
        || World->WorldType != EWorldType::PIE
        || World->GetPathName() != TEXT("/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson")
        || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosStockHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStock"))
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStockMtd")) || !Stable())
    {
        return Refuse(Error, TEXT("Stock MTD requires the opted-in stationary pair"));
    }
    auto* A = Section->GetBodyInstance(NAME_None, false);
    auto* B = Block->GetBodyInstance(NAME_None, false);
    if (!A || !B || A == B || A->WeldParent || B->WeldParent
        || !FPhysicsInterface::IsValid(A->GetPhysicsActor()) || !FPhysicsInterface::IsValid(B->GetPhysicsActor()))
    {
        return Refuse(Error, TEXT("Missing, shared, invalid or welded stock bodies"));
    }
    FStockMtdSample Sample;
    Sample.AngleDegrees = Angles[SampleIndex];
    const double Radians = FMath::DegreesToRadians(Sample.AngleDegrees);
    Sample.QueryOffset = FVector(100 * (FMath::Cos(Radians) - 1), 100 * FMath::Sin(Radians), 0);
    bool bProbed = false;
    const bool bRead = FPhysicsCommand::ExecuteRead(A->GetPhysicsActor(), B->GetPhysicsActor(),
        [&](const FPhysicsActorHandle& SourceActor, const FPhysicsActorHandle& TargetActor)
        {
            FShapeSnapshot Source, Target;
            const auto* SourceGeometry = SelectLocked(*A, SourceActor, true, Source, Error);
            const auto* TargetGeometry = SourceGeometry ? SelectLocked(*B, TargetActor, false, Target, Error) : nullptr;
            if (!SourceGeometry || !TargetGeometry) { return; }
            const auto* Convex = SourceGeometry->GetObject<Chaos::TImplicitObjectScaled<Chaos::FConvex>>();
            if (!Convex || TargetGeometry->GetType() != Chaos::ImplicitObjectType::Transformed
                || !CopyGeometry(*SourceGeometry, true, Source, Error) || !CopyGeometry(*TargetGeometry, false, Target, Error)
                || !SameRegisteredShape(Source, Baseline.Section) || !SameRegisteredShape(Target, Baseline.Block)
                || !Target.bHasOuterTransform || !Target.OuterRigidTransform.Equals(FTransform::Identity, 0)
                || Source.BodyWorld.GetScale3D() != FVector::OneVector || Target.BodyWorld.GetScale3D() != FVector::OneVector)
            {
                if (Error.IsEmpty()) { Error = TEXT("Stock registered geometry or body pose changed or is unsupported"); }
                return;
            }
            const Chaos::FRigidTransform3 TargetTM(Target.BodyWorld.GetLocation(), Target.BodyWorld.GetRotation());
            const Chaos::FRigidTransform3 SourceTM(Source.BodyWorld.GetLocation() + Sample.QueryOffset, Source.BodyWorld.GetRotation());
            // Pass the registered target as-is: OverlapQuery composes its outer rigid transform itself.
            Sample.bPairOverlapWithoutMtd = Chaos::OverlapQuery(*TargetGeometry, TargetTM, *Convex, SourceTM, 0);
            Chaos::FMTDInfo Mtd{FVector::ZeroVector, FVector::ZeroVector, -1};
            Sample.bOverlap = Chaos::OverlapQuery(*TargetGeometry, TargetTM, *Convex, SourceTM, 0, &Mtd);
            if (Sample.bOverlap)
            {
                if (!FMath::IsFinite(Mtd.Penetration) || Mtd.Penetration < 0 || Mtd.Normal.ContainsNaN()
                    || Mtd.Position.ContainsNaN() || !FMath::IsNearlyEqual(Mtd.Normal.SizeSquared(), 1.0, .01))
                {
                    Error = FString::Printf(TEXT("Invalid MTD at %g deg: pair=%d with_mtd=%d depth=%g normal=%s position=%s"),
                        Sample.AngleDegrees, Sample.bPairOverlapWithoutMtd, Sample.bOverlap,
                        Mtd.Penetration, *Mtd.Normal.ToString(), *Mtd.Position.ToString());
                    return;
                }
                Sample.PenetrationCm = Mtd.Penetration;
                Sample.WorldNormal = Mtd.Normal;
            }
            bProbed = true;
        });
    if (!bRead || !bProbed || !Error.IsEmpty() || !Stable())
    {
        if (Error.IsEmpty()) { Error = TEXT("Incomplete stock MTD read or changed component state"); }
        return false;
    }
    Out = MoveTemp(Sample);
    return true;
}

bool ReadSuffixReplicaMtd(UWorld* World, UStaticMeshComponent* Section, FName SectionTag,
    UStaticMeshComponent* Block, FName BlockTag, TArray<FReplicaMtdSample>& Out, FString& Error)
{
    Out.Reset();
    Error.Reset();
    if (!IsInGameThread() || !IsValid(World) || World->WorldType != EWorldType::PIE
        || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosReadbackHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackFixture"))
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackSuffixReplica"))
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackMtd"))
        || !Admit(World, Section, SectionTag) || !Admit(World, Block, BlockTag)
        || Section->GetOwner() == Block->GetOwner() || SectionTag == BlockTag)
    {
        return Refuse(Error, TEXT("MTD requires the explicitly opted-in isolated PIE pair"));
    }
    auto* A = Section->GetBodyInstance(NAME_None, false);
    auto* B = Block->GetBodyInstance(NAME_None, false);
    if (!A || !B || A == B || A->WeldParent || B->WeldParent
        || !FPhysicsInterface::IsValid(A->GetPhysicsActor()) || !FPhysicsInterface::IsValid(B->GetPhysicsActor()))
    {
        return Refuse(Error, TEXT("Missing, shared, invalid or welded fixture bodies"));
    }
    const FTransform SourcePose = Section->GetComponentTransform(), TargetPose = Block->GetComponentTransform();
    TArray<FReplicaMtdSample> Samples;
    const bool bRead = FPhysicsCommand::ExecuteRead(A->GetPhysicsActor(), B->GetPhysicsActor(),
        [&](const FPhysicsActorHandle& SourceActor, const FPhysicsActorHandle& TargetActor)
        {
            FShapeSnapshot Source, Target;
            const auto* SourceGeometry = SelectLocked(*A, SourceActor, true, Source, Error);
            const auto* TargetGeometry = SourceGeometry ? SelectLocked(*B, TargetActor, false, Target, Error) : nullptr;
            if (!SourceGeometry || !TargetGeometry)
            {
                return;
            }
            const auto* Convex = SourceGeometry->GetObject<Chaos::TImplicitObjectScaled<Chaos::FConvex>>();
            const auto* Box = TargetGeometry->GetObject<FSimpleBox>();
            if (!Convex || !Box || !CopyGeometry(*SourceGeometry, true, Source, Error)
                || !CopyGeometry(*TargetGeometry, false, Target, Error)
                || !Source.WrapperScale.Equals(FVector(.1, .1, 1), .00001)
                || !(Target.InnerBoxMax - Target.InnerBoxMin).Equals(FVector(10), .01)
                || !Source.BodyWorld.GetScale3D().Equals(FVector::OneVector, 0)
                || !Target.BodyWorld.GetScale3D().Equals(FVector::OneVector, 0)
                || !Source.BodyWorld.GetLocation().Equals(FVector(8450, 8000, 8000), .01)
                || !Target.BodyWorld.GetLocation().Equals(Source.BodyWorld.GetLocation(), .01)
                || !Target.BodyWorld.GetRotation().Equals(FQuat::Identity, .00001)
                || !Source.BodyWorld.GetRotation().Equals(FRotator(-90, 0, 0).Quaternion(), .00001))
            {
                if (Error.IsEmpty()) { Error = TEXT("Unsupported MTD replica geometry or body pose"); }
                return;
            }
            const Chaos::FRigidTransform3 BoxTM(Target.BodyWorld.GetLocation(), Target.BodyWorld.GetRotation());
            constexpr double Angles[] = {0., 5., 7.5, 10.};
            for (const double Angle : Angles)
            {
                FReplicaMtdSample Sample;
                Sample.AngleDegrees = Angle;
                const double Radians = FMath::DegreesToRadians(Angle);
                Sample.QueryOffset = FVector(100 * (FMath::Cos(Radians) - 1), 100 * FMath::Sin(Radians), 0);
                const Chaos::FRigidTransform3 SourceTM(Source.BodyWorld.GetLocation() + Sample.QueryOffset,
                    Source.BodyWorld.GetRotation());
                Chaos::FMTDInfo Mtd{FVector::ZeroVector, FVector::ZeroVector, -1};
                Sample.bOverlap = Chaos::OverlapQuery(*Box, BoxTM, *Convex, SourceTM, 0, &Mtd);
                if (Sample.bOverlap)
                {
                    if (!FMath::IsFinite(Mtd.Penetration) || Mtd.Penetration < 0
                        || Mtd.Normal.ContainsNaN() || Mtd.Position.ContainsNaN()
                        || !FMath::IsNearlyEqual(Mtd.Normal.SizeSquared(), 1.0, .01))
                    {
                        Error = FString::Printf(TEXT("Invalid pair MTD at %g degrees"), Angle);
                        return;
                    }
                    Sample.PenetrationCm = Mtd.Penetration;
                    Sample.WorldNormal = Mtd.Normal;
                }
                Samples.Add(MoveTemp(Sample));
            }
        });
    if (!bRead || !Error.IsEmpty() || Samples.Num() != 4
        || !Admit(World, Section, SectionTag) || !Admit(World, Block, BlockTag)
        || !SourcePose.Equals(Section->GetComponentTransform(), 0) || !TargetPose.Equals(Block->GetComponentTransform(), 0))
    {
        if (Error.IsEmpty()) { Error = TEXT("Incomplete MTD read or changed fixture state"); }
        return false;
    }
    Out = MoveTemp(Samples);
    return true;
}
#endif
}
