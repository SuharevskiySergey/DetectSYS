#include "BeholderChaosReadback.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "IPythonScriptPlugin.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Misc/App.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Misc/ScopeExit.h"
#include "PhysicsEngine/BodySetup.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/StructOnScope.h"
#include "UObject/UnrealType.h"

namespace
{
TArray<TSharedPtr<FJsonValue>> JsonVector(const FVector& Value)
{
    return {MakeShared<FJsonValueNumber>(Value.X), MakeShared<FJsonValueNumber>(Value.Y),
        MakeShared<FJsonValueNumber>(Value.Z)};
}

TSharedPtr<FJsonObject> JsonTransform(const FTransform& Transform)
{
    const auto Rotation = Transform.GetRotation();
    auto Row = MakeShared<FJsonObject>();
    Row->SetArrayField(TEXT("translation_cm"), JsonVector(Transform.GetTranslation()));
    Row->SetArrayField(TEXT("rotation_xyzw"), {MakeShared<FJsonValueNumber>(Rotation.X),
        MakeShared<FJsonValueNumber>(Rotation.Y), MakeShared<FJsonValueNumber>(Rotation.Z),
        MakeShared<FJsonValueNumber>(Rotation.W)});
    Row->SetArrayField(TEXT("scale_xyz"), JsonVector(Transform.GetScale3D()));
    return Row;
}

TSharedPtr<FJsonObject> JsonShape(const BeholderChaosReadback::FShapeSnapshot& Shape, bool bSection)
{
    auto Row = MakeShared<FJsonObject>();
    Row->SetStringField(TEXT("component_path"), Shape.ComponentPath);
    Row->SetObjectField(TEXT("component_world"), JsonTransform(Shape.ComponentWorld));
    Row->SetObjectField(TEXT("body_world"), JsonTransform(Shape.BodyWorld));
    Row->SetBoolField(TEXT("has_outer_transform"), Shape.bHasOuterTransform);
    Row->SetObjectField(TEXT("outer_rigid_transform"), JsonTransform(Shape.OuterRigidTransform));
    Row->SetNumberField(TEXT("shape_index"), Shape.ShapeIndex);
    Row->SetStringField(TEXT("registered_shape_diagnostics"), Shape.RegisteredShapeDiagnostics);
    Row->SetStringField(TEXT("wrapper_kind"), Shape.WrapperKind);
    Row->SetArrayField(TEXT("wrapper_scale_xyz"), JsonVector(Shape.WrapperScale));
    Row->SetNumberField(TEXT("outer_reported_margin_cm"), Shape.OuterReportedMargin);
    Row->SetNumberField(TEXT("wrapper_reported_margin_cm"), Shape.WrapperReportedMargin);
    Row->SetNumberField(TEXT("inner_reported_margin_cm"), Shape.InnerReportedMargin);
    if (bSection)
    {
        TArray<TSharedPtr<FJsonValue>> Vertices;
        Vertices.Reserve(Shape.InnerConvexVertices.Num());
        for (const FVector& Vertex : Shape.InnerConvexVertices)
        {
            Vertices.Add(MakeShared<FJsonValueArray>(JsonVector(Vertex)));
        }
        Row->SetArrayField(TEXT("inner_convex_vertices_cm"), MoveTemp(Vertices));
    }
    else
    {
        Row->SetArrayField(TEXT("inner_box_min_cm"), JsonVector(Shape.InnerBoxMin));
        Row->SetArrayField(TEXT("inner_box_max_cm"), JsonVector(Shape.InnerBoxMax));
    }
    return Row;
}

bool SaveSnapshotArtifact(const BeholderChaosReadback::FPairSnapshot& Snapshot, const FString& WorldPath,
    const FString& Path, const TCHAR* FixtureKind, const TCHAR* BlockCollisionMode = nullptr)
{
    auto Document = MakeShared<FJsonObject>();
    Document->SetNumberField(TEXT("schema_version"), 1);
    Document->SetStringField(TEXT("fixture_kind"), FixtureKind);
    if (BlockCollisionMode)
    {
        Document->SetStringField(TEXT("block_collision_mode"), BlockCollisionMode);
    }
    Document->SetStringField(TEXT("world_path"), WorldPath);
    Document->SetBoolField(TEXT("atomic_pair_read"), false);
    Document->SetBoolField(TEXT("motion_authorized"), false);
    Document->SetObjectField(TEXT("section"), JsonShape(Snapshot.Section, true));
    Document->SetObjectField(TEXT("block"), JsonShape(Snapshot.Block, false));
    FString Serialized;
    const auto Writer = TJsonWriterFactory<>::Create(&Serialized);
    return FJsonSerializer::Serialize(Document, Writer)
        && FFileHelper::SaveStringToFile(Serialized, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
            &IFileManager::Get(), FILEWRITE_NoReplaceExisting);
}

// Fixture-specific zero-margin reference, not a general signed-distance or motion solver.
bool CompareBoundarySamples(FAutomationTestBase& Test, UStaticMeshComponent* Source, UStaticMeshComponent* Target,
    const BeholderChaosReadback::FPairSnapshot& Snapshot)
{
    const auto& Section = Snapshot.Section;
    const auto& Block = Snapshot.Block;
    const FTransform SourcePose = Source->GetComponentTransform();
    const FTransform TargetPose = Target->GetComponentTransform();
    constexpr double PoseTolerance = .00001;
    if (Section.bHasOuterTransform || Block.bHasOuterTransform || Section.WrapperKind != TEXT("ScaledConvex")
        || Block.WrapperKind != TEXT("None") || !Block.BodyWorld.GetRotation().Equals(FQuat::Identity, PoseTolerance)
        || !Block.BodyWorld.GetScale3D().Equals(FVector::OneVector, PoseTolerance)
        || !Section.BodyWorld.GetScale3D().Equals(FVector::OneVector, PoseTolerance)
        || !Section.BodyWorld.GetLocation().Equals(SourcePose.GetLocation(), PoseTolerance)
        || !Section.BodyWorld.GetRotation().Equals(SourcePose.GetRotation(), PoseTolerance)
        || Section.InnerConvexVertices.Num() < 4)
    {
        Test.AddError(TEXT("Boundary samples require the verified rigid fixture layout"));
        return false;
    }
    const auto ObjectType = UEngineTypes::ConvertToObjectType(Target->GetCollisionObjectType());
    if (ObjectType >= EObjectTypeQuery::ObjectTypeQuery_MAX)
    {
        Test.AddError(TEXT("Fixture block has no object query type"));
        return false;
    }
    const TArray<TEnumAsByte<EObjectTypeQuery>> Types{ObjectType};
    const TArray<AActor*> ActorsToIgnore;
    const FVector BoxMin = Block.BodyWorld.GetLocation() + Block.InnerBoxMin;
    const FVector BoxMax = Block.BodyWorld.GetLocation() + Block.InnerBoxMax;
    const FVector BoxCenter = (BoxMin + BoxMax) * .5;
    const auto Run = [&](const TCHAR* Label, bool bEdge)
    {
        const FVector Direction = FVector(0, 1, bEdge ? 1 : 0).GetSafeNormal();
        FVector Witness = FVector::ZeroVector;
        double MinProjection = TNumericLimits<double>::Max();
        for (const FVector& Local : Section.InnerConvexVertices)
        {
            const FVector Vertex = Section.BodyWorld.TransformPosition(Local * Section.WrapperScale);
            const double Projection = FVector::DotProduct(Vertex - BoxCenter, Direction);
            if (Projection < MinProjection)
            {
                MinProjection = Projection;
                Witness = Vertex;
            }
        }
        const FVector Anchor(Witness.X, BoxMax.Y, bEdge ? BoxMax.Z : BoxCenter.Z);
        if (Anchor.X <= BoxMin.X + .25 || Anchor.X >= BoxMax.X - .25)
        {
            Test.AddError(TEXT("Boundary witness is outside the interior of the face or edge span"));
            return false;
        }
        const FVector ContactDelta = Anchor - Witness;
        // First the clear intersection/separation controls, then four near-boundary observations.
        constexpr double Offsets[] = {-.25, .25, -.04, -.01, .01, .04};
        for (int32 Index = 0; Index < UE_ARRAY_COUNT(Offsets); ++Index)
        {
            const double Offset = Offsets[Index];
            const FVector Delta = ContactDelta + Direction * Offset;
            const FVector SampleWitness = Witness + Delta;
            const double ProjectedGap = MinProjection + FVector::DotProduct(Delta, Direction)
                - FVector::DotProduct(BoxMax - BoxCenter, Direction);
            const bool bWitnessInside = SampleWitness.X > BoxMin.X && SampleWitness.X < BoxMax.X
                && SampleWitness.Y > BoxMin.Y && SampleWitness.Y < BoxMax.Y
                && SampleWitness.Z > BoxMin.Z && SampleWitness.Z < BoxMax.Z;
            if (!FMath::IsNearlyEqual(ProjectedGap, Offset, PoseTolerance)
                || (Offset < 0 && !bWitnessInside))
            {
                Test.AddError(TEXT("Boundary reference failed its separation or intersection witness check"));
                return false;
            }
            FTransform QueryPose = SourcePose;
            QueryPose.AddToTranslation(Delta);
            TArray<UPrimitiveComponent*> Hits;
            UKismetSystemLibrary::ComponentOverlapComponents(Source, QueryPose, Types, nullptr, ActorsToIgnore, Hits);
            int32 TargetHits = 0;
            for (const auto* Hit : Hits)
            {
                if (Hit == Target) { ++TargetHits; }
                else if (Hit != Source)
                {
                    Test.AddError(TEXT("Unexpected component in isolated boundary query"));
                    return false;
                }
            }
            if (TargetHits > 1 || !SourcePose.Equals(Source->GetComponentTransform(), 0)
                || !TargetPose.Equals(Target->GetComponentTransform(), 0))
            {
                Test.AddError(TEXT("Duplicate target or fixture transform changed during boundary query"));
                return false;
            }
            const FVector Position = QueryPose.GetTranslation();
            Test.AddInfo(FString::Printf(
                TEXT("Boundary %s offset_cm=%+.3f projected_gap_cm=%+.9f query_position_cm=(%.9f,%.9f,%.9f) exact_block_hit=%d"),
                Label, Offset, ProjectedGap, Position.X, Position.Y, Position.Z, TargetHits));
            if (Index < 2 && (TargetHits == 1) != (Offset < 0))
            {
                Test.AddError(TEXT("Boundary overlap control disagreed with the geometric reference"));
                return false;
            }
        }
        return true;
    };
    return Run(TEXT("face"), false) && Run(TEXT("edge"), true);
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderChaosReadbackPIETest,
    "Beholder.ChaosReadback.IsolatedFixture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FBeholderChaosReadbackPIETest::RunTest(const FString& Parameters)
{
    using namespace BeholderChaosReadback;
    if (FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosReadbackHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackFixture")) || !IsInGameThread() || !GEngine)
    {
        AddError(TEXT("Use only the opted-in BeholderChaosReadbackHost staging editor"));
        return false;
    }

    UWorld* World = nullptr;
    for (const FWorldContext& Context : GEngine->GetWorldContexts())
    {
        if (Context.WorldType != EWorldType::PIE)
        {
            continue;
        }
        if (World || !Context.World())
        {
            AddError(TEXT("Expected exactly one live PIE world"));
            return false;
        }
        World = Context.World();
    }
    if (!World || World->GetNetMode() != NM_Standalone || !World->HasBegunPlay())
    {
        AddError(TEXT("Start single-player PIE in the empty staging map before invoking the test"));
        return false;
    }

    const bool bExport = FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackExport"));
    const bool bBoundary = FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackBoundary"));
    const bool bSuffixReplica = FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackSuffixReplica"));
    const bool bMtd = FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackMtd"));
    if (bMtd && !bSuffixReplica)
    {
        AddError(TEXT("MTD requires the suffix replica fixture"));
        return false;
    }
    if (bSuffixReplica && (!bExport || bBoundary))
    {
        AddError(TEXT("Suffix replica requires export and cannot use the legacy boundary samples"));
        return false;
    }
    const FString Artifact = FPaths::ProjectSavedDir() / (bSuffixReplica
        ? TEXT("BeholderChaosSuffixReplicaSnapshot.json") : TEXT("BeholderChaosFixtureSnapshot.json"));
    if (bExport && (IFileManager::Get().FileExists(*Artifact) || IFileManager::Get().DirectoryExists(*Artifact)))
    {
        AddError(TEXT("Snapshot artifact path is already occupied"));
        return false;
    }

    auto* Cylinder = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    auto* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    if (!Cylinder || !Cube)
    {
        AddError(TEXT("Missing stock fixture shapes"));
        return false;
    }

    AStaticMeshActor* Section = nullptr;
    AStaticMeshActor* Block = nullptr;
    ON_SCOPE_EXIT
    {
        if (IsValid(Block) && !Block->Destroy()) { AddError(TEXT("Could not destroy own block fixture")); }
        if (IsValid(Section) && !Section->Destroy()) { AddError(TEXT("Could not destroy own section fixture")); }
    };
    const FString Suffix = FGuid::NewGuid().ToString(EGuidFormats::Digits);
    const FName SectionTag(*(TEXT("ReadbackSection_") + Suffix));
    const FName BlockTag(*(TEXT("ReadbackBlock_") + Suffix));

    auto Spawn = [&](AStaticMeshActor*& Actor, UStaticMesh* Mesh, FName Tag, FVector Location,
        FRotator Rotation, FVector Scale) -> UStaticMeshComponent*
    {
        FActorSpawnParameters Params;
        Params.ObjectFlags |= RF_Transient;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        Actor = World->SpawnActor<AStaticMeshActor>(Location, Rotation, Params);
        if (!Actor) { return nullptr; }
        Actor->Tags.Add(Tag);
        auto* MeshComponent = Actor->GetStaticMeshComponent();
        MeshComponent->SetMobility(EComponentMobility::Movable);
        MeshComponent->SetGenerateOverlapEvents(false);
        MeshComponent->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (!MeshComponent->SetStaticMesh(Mesh)) { return nullptr; }
        Actor->SetActorScale3D(Scale);
        MeshComponent->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
        return MeshComponent;
    };
    const FVector SectionCenter = bSuffixReplica ? FVector(8450, 8000, 8000) : FVector(8015, 8004, 8000);
    const FVector BlockCenter = bSuffixReplica ? SectionCenter : FVector(8015, 7990, 8000);
    const FVector SectionScale(.1, .1, bSuffixReplica ? 1. : .3);
    const FVector BlockScale = bSuffixReplica ? FVector(.1, .1, .1) : FVector(.5, .2, .2);
    auto* Source = Spawn(Section, Cylinder, SectionTag, SectionCenter, FRotator(-90, 0, 0), SectionScale);
    auto* Target = Spawn(Block, Cube, BlockTag, BlockCenter, FRotator::ZeroRotator, BlockScale);
    if (!Source || !Target)
    {
        AddError(TEXT("Transient fixture setup failed"));
        return false;
    }

    FString Error;
    FPairSnapshot Snapshot;
    if (!ReadFixturePair(World, Source, SectionTag, Target, BlockTag, Snapshot, Error))
    {
        AddError(FString::Printf(TEXT("Live readback refused: %s"), *Error));
        return false;
    }
    AddInfo(FString::Printf(TEXT("Section selected=%d shapes=[%s]"),
        Snapshot.Section.ShapeIndex, *Snapshot.Section.RegisteredShapeDiagnostics));
    AddInfo(FString::Printf(TEXT("Block selected=%d shapes=[%s]"),
        Snapshot.Block.ShapeIndex, *Snapshot.Block.RegisteredShapeDiagnostics));
    if (!TestEqual(TEXT("Exact section"), Snapshot.Section.ComponentPath, Source->GetPathName())
        || !TestEqual(TEXT("Exact block"), Snapshot.Block.ComponentPath, Target->GetPathName())
        || !TestTrue(TEXT("Selected indices and diagnostics for both bodies"),
            Snapshot.Section.ShapeIndex >= 0 && Snapshot.Block.ShapeIndex >= 0
            && !Snapshot.Section.RegisteredShapeDiagnostics.IsEmpty() && !Snapshot.Block.RegisteredShapeDiagnostics.IsEmpty())
        || !TestTrue(TEXT("Nonempty convex vertices"), Snapshot.Section.InnerConvexVertices.Num() >= 4)
        || !TestTrue(TEXT("Section body center"), Snapshot.Section.BodyWorld.GetLocation().Equals(SectionCenter, .01))
        || !TestTrue(TEXT("Section body +Z points along +X"),
            Snapshot.Section.BodyWorld.GetRotation().RotateVector(FVector::UpVector).Equals(FVector::ForwardVector, .00001))
        || !TestTrue(TEXT("Block body center"), Snapshot.Block.BodyWorld.GetLocation().Equals(BlockCenter, .01))
        || !TestTrue(TEXT("Registered box size"),
            (Snapshot.Block.InnerBoxMax - Snapshot.Block.InnerBoxMin).Equals(
                bSuffixReplica ? FVector(10, 10, 10) : FVector(50, 20, 20), .01)))
    {
        return false;
    }
    AddInfo(FString::Printf(TEXT("Convex vertices=%d wrapper=%s scale=%s margins=(%g,%g,%g); box margin=%g"),
        Snapshot.Section.InnerConvexVertices.Num(), *Snapshot.Section.WrapperKind, *Snapshot.Section.WrapperScale.ToString(),
        Snapshot.Section.OuterReportedMargin, Snapshot.Section.WrapperReportedMargin,
        Snapshot.Section.InnerReportedMargin, Snapshot.Block.InnerReportedMargin));

    if (bBoundary && !CompareBoundarySamples(*this, Source, Target, Snapshot))
    {
        return false;
    }

    if (bSuffixReplica)
    {
        if (!TestTrue(TEXT("Suffix replica registered section scale"), Snapshot.Section.WrapperKind == TEXT("ScaledConvex")
            && Snapshot.Section.WrapperScale.Equals(SectionScale, .00001) && !Snapshot.Section.bHasOuterTransform
            && !Snapshot.Block.bHasOuterTransform))
        {
            return false;
        }
        const FTransform SourcePose = Source->GetComponentTransform(), TargetPose = Target->GetComponentTransform();
        const TArray<AActor*> ActorsToIgnore;
        const auto ObjectType = UEngineTypes::ConvertToObjectType(Target->GetCollisionObjectType());
        if (ObjectType >= EObjectTypeQuery::ObjectTypeQuery_MAX)
        {
            AddError(TEXT("Replica cube has no object query type"));
            return false;
        }
        const TArray<TEnumAsByte<EObjectTypeQuery>> Types{ObjectType};
        const auto Check = [&](const TCHAR* Label, const FVector& Offset, bool Expected)
        {
            FTransform Pose = SourcePose;
            Pose.AddToTranslation(Offset);
            TArray<UPrimitiveComponent*> Hits;
            UKismetSystemLibrary::ComponentOverlapComponents(Source, Pose, Types, nullptr, ActorsToIgnore, Hits);
            Hits.Remove(Source); // Account for an exact own-component result, not the whole actor.
            return TestTrue(Label, (Expected ? Hits.Num() == 1 && Hits[0] == Target : Hits.IsEmpty())
                && SourcePose.Equals(Source->GetComponentTransform(), 0) && TargetPose.Equals(Target->GetComponentTransform(), 0));
        };
        if (bMtd)
        {
            TArray<FReplicaMtdSample> Samples;
            FString MtdError;
            if (!ReadSuffixReplicaMtd(World, Source, SectionTag, Target, BlockTag, Samples, MtdError))
            {
                AddError(FString::Printf(TEXT("Replica MTD refused: %s"), *MtdError));
                return false;
            }
            for (const FReplicaMtdSample& Sample : Samples)
            {
                const FString Label = FString::Printf(TEXT("Replica MTD agrees with exact scene component at %g degrees"), Sample.AngleDegrees);
                if (Sample.bOverlap != (Sample.AngleDegrees <= 5) || !Check(*Label, Sample.QueryOffset, Sample.bOverlap))
                {
                    AddError(FString::Printf(TEXT("Replica MTD disagreement at %g degrees"), Sample.AngleDegrees));
                    return false;
                }
                if (Sample.bOverlap)
                {
                    AddInfo(FString::Printf(TEXT("Replica MTD angle_deg=%g overlap=1 penetration_cm=%.9g normal=%s"),
                        Sample.AngleDegrees, Sample.PenetrationCm.GetValue(), *Sample.WorldNormal.GetValue().ToString()));
                }
                else
                {
                    AddInfo(FString::Printf(TEXT("Replica MTD angle_deg=%g overlap=0 penetration=not_measured"), Sample.AngleDegrees));
                }
            }
        }
        else
        {
            const double Angle = FMath::DegreesToRadians(10.0);
            if (!Check(TEXT("Suffix replica initial exact overlap"), FVector::ZeroVector, true)
                || !Check(TEXT("Suffix replica final sample separated"),
                    FVector(100 * (FMath::Cos(Angle) - 1), 100 * FMath::Sin(Angle), 0), false))
            {
                return false;
            }
        }
        AddInfo(TEXT("Suffix replica initial hit and final empty sample confirmed; no physical movement"));
    }

    // Refusal controls clear Snapshot; preserve the already copied pair only for opt-in export.
    const FPairSnapshot ExportPair = bExport ? Snapshot : FPairSnapshot{};

    auto ExpectRefusal = [&](const TCHAR* Label, UStaticMeshComponent* A, FName ATag, UStaticMeshComponent* B, FName BTag)
    {
        const bool bAccepted = ReadFixturePair(World, A, ATag, B, BTag, Snapshot, Error);
        const bool bRefused = TestFalse(Label, bAccepted) && TestTrue(TEXT("Refusal has a reason and no partial result"),
            !Error.IsEmpty() && Snapshot.Section.ComponentPath.IsEmpty() && Snapshot.Block.ComponentPath.IsEmpty()
            && Snapshot.Section.ShapeIndex == INDEX_NONE && Snapshot.Block.ShapeIndex == INDEX_NONE
            && Snapshot.Section.RegisteredShapeDiagnostics.IsEmpty() && Snapshot.Block.RegisteredShapeDiagnostics.IsEmpty());
        if (bRefused)
        {
            AddInfo(FString::Printf(TEXT("%s: %s"), Label, *Error));
        }
        return bRefused;
    };
    if (!ExpectRefusal(TEXT("Wrong tag refused"), Source, BlockTag, Target, SectionTag)
        || !ExpectRefusal(TEXT("Swapped shape types refused"), Target, BlockTag, Source, SectionTag))
    {
        return false;
    }
    Target->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    if (!ExpectRefusal(TEXT("Disabled query shape refused"), Source, SectionTag, Target, BlockTag))
    {
        return false;
    }
    if (bExport)
    {
        if (!SaveSnapshotArtifact(ExportPair, World->GetPathName(), Artifact,
            bSuffixReplica ? TEXT("suffix_section4_isolated_replica") : TEXT("legacy_face_boundary")))
        {
            AddError(TEXT("Could not write the isolated raw snapshot artifact"));
            return false;
        }
        AddInfo(FString::Printf(TEXT("Raw snapshot artifact: %s"), *Artifact));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderChaosStockPairTest, "Beholder.ChaosReadback.StockPair",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderChaosStockPairMtdTest, "Beholder.ChaosReadback.StockMtd",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderChaosStockEyeSweepTest, "Beholder.ChaosReadback.StockEyeSweep",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderChaosStockClearSweepTest, "Beholder.ChaosReadback.StockClearSweep",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

enum class EStockProbe { Snapshot, Mtd, EyeSweep, ClearSweep };

static constexpr TCHAR StockRimMeshPath[] =
    TEXT("/Game/BeholderPrototype/PointChain/SM_BeholderPointSocketTrial.SM_BeholderPointSocketTrial");

static UWorld* FindBegunStockPie()
{
    if (!IsInGameThread() || !GEngine) { return nullptr; }
    UWorld* World = nullptr;
    for (const FWorldContext& Context : GEngine->GetWorldContexts())
    {
        if (Context.WorldType == EWorldType::PIE)
        {
            if (World || !Context.World()) { return nullptr; }
            World = Context.World();
        }
    }
    return IsValid(World) && World->HasBegunPlay() && World->GetNetMode() == NM_Standalone
        && World->GetPathName() == TEXT("/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson") ? World : nullptr;
}

static bool RunStockPair(FAutomationTestBase& Test, EStockProbe Probe)
{
    using namespace BeholderChaosReadback;
    const bool bProbeMtd = Probe == EStockProbe::Mtd;
    const bool bClear = Probe == EStockProbe::ClearSweep;
    const bool bProbeEye = Probe == EStockProbe::EyeSweep || bClear;
    const bool bManual = FParse::Param(FCommandLine::Get(), TEXT("BeholderClearManualPass"));
    const bool bSeatOnce = FParse::Param(FCommandLine::Get(), TEXT("BeholderClearSeatOnce"));
    const bool bExtendOnce = FParse::Param(FCommandLine::Get(), TEXT("BeholderClearExtendOnce"));
    const bool bRim = FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStockRim"));
    const auto AddError = [&](const FString& Message) { Test.AddError(Message); };
    const auto AddInfo = [&](const FString& Message) { Test.AddInfo(Message); };
    if (!IsInGameThread() || !GEngine || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosStockHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStock"))
        || FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStockMtd")) != bProbeMtd
        || FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStockEyeSweep")) != (Probe == EStockProbe::EyeSweep)
        || FParse::Param(FCommandLine::Get(), TEXT("BeholderChaosReadbackStockClearSweep")) != bClear
        || (bManual && (!bClear || !FParse::Param(FCommandLine::Get(), TEXT("BeholderClearTrackPreflight"))))
        || (bExtendOnce && !bSeatOnce)
        || (bSeatOnce && (!bClear || bManual || bRim
            || !FParse::Param(FCommandLine::Get(), TEXT("BeholderClearSeatingPreflight"))
            || FParse::Param(FCommandLine::Get(), TEXT("BeholderClearTrackPreflight"))
            || FParse::Param(FCommandLine::Get(), TEXT("BeholderClearReversePass"))))
        || (bRim && (!bClear || bManual
            || FParse::Param(FCommandLine::Get(), TEXT("BeholderClearTrackPreflight"))
            || FParse::Param(FCommandLine::Get(), TEXT("BeholderClearReversePass"))
            || FParse::Param(FCommandLine::Get(), TEXT("BeholderClearSeatingPreflight")))))
    {
        AddError(TEXT("Stock pair test requires the opted-in temporary project"));
        return false;
    }
    UWorld* World = FindBegunStockPie();
    if (!World)
    {
        AddError(TEXT("Expected one begun standalone PIE of the copied stock level"));
        return false;
    }
    const FString Artifact = bRim ? FPaths::ProjectDir() / TEXT("StockRimReadback.txt")
        : bProbeEye ? FPaths::ProjectDir() / (bClear ? TEXT("ClearSweepReport.json") : TEXT("EyeSweepReport.json"))
        : FPaths::ProjectSavedDir() / (bProbeMtd
            ? TEXT("BeholderChaosStockPairMtdSnapshot.json") : TEXT("BeholderChaosStockPairSnapshot.json"));
    auto* Python = bProbeEye && !bRim ? IPythonScriptPlugin::Get() : nullptr;
    if (bProbeEye && !bRim && (!Python || !Python->IsPythonInitialized()))
    { AddError(TEXT("Stock eye sweep requires the initialized copied-host Python driver")); return false; }
    if (IFileManager::Get().FileExists(*Artifact) || IFileManager::Get().DirectoryExists(*Artifact))
    {
        AddError(TEXT("Stock snapshot destination already occupied"));
        return false;
    }

    auto* LegClass = LoadClass<AActor>(nullptr, TEXT("/Game/BeholderPrototype/PointChain/BP_BeholderPointLeg.BP_BeholderPointLeg_C"));
    auto* CubeMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    if (!LegClass || !CubeMesh)
    {
        AddError(TEXT("Missing stock leg class or cube dependency"));
        return false;
    }
    FActorSpawnParameters Spawn;
    Spawn.ObjectFlags |= RF_Transient;
    Spawn.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    AActor* Leg = World->SpawnActor<AActor>(LegClass, FVector(8000), FRotator::ZeroRotator, Spawn);
    AStaticMeshActor* Cube = nullptr;
    ON_SCOPE_EXIT
    {
        if (IsValid(Cube) && !Cube->Destroy()) { AddError(TEXT("Could not destroy temporary cube")); }
        if (IsValid(Leg) && !Leg->Destroy()) { AddError(TEXT("Could not destroy temporary leg")); }
    };
    const auto* Sections = FindFProperty<FArrayProperty>(LegClass, TEXT("Sections"));
    const auto* Element = Sections ? CastField<FObjectPropertyBase>(Sections->Inner) : nullptr;
    if (!Leg || !Element) { AddError(TEXT("Missing leg or typed section inventory")); return false; }
    FScriptArrayHelper SectionArray(Sections, Sections->ContainerPtrToValuePtr<void>(Leg));
    if (SectionArray.Num() != 10) { AddError(TEXT("Expected ten initialized sections")); return false; }
    auto* Section = Cast<AActor>(Element->GetObjectPropertyValue(SectionArray.GetRawPtr(4)));
    if (!IsValid(Section) || Section->GetOwner() != Leg || Section->GetAttachParentActor() != Leg
        || Section->GetWorld() != World || Section->GetClass()->GetPathName()
            != TEXT("/Game/BeholderPrototype/PointChain/BP_BeholderSection.BP_BeholderSection_C"))
    {
        AddError(TEXT("Unexpected stock section 4 identity or ownership"));
        return false;
    }
    const auto GetMesh = [&](const TCHAR* Name)
    {
        const auto* Property = FindFProperty<FObjectPropertyBase>(Section->GetClass(), Name);
        return Property ? Cast<UStaticMeshComponent>(Property->GetObjectPropertyValue_InContainer(Section)) : nullptr;
    };
    auto* Sensor = GetMesh(TEXT("ContactCylinder"));
    const auto* Visual = GetMesh(TEXT("Cylinder"));
    auto* Enable = Section->FindFunction(TEXT("SetSectionContactSensorEnabled"));
    const FBoolProperty* EnableInput = nullptr;
    if (Enable)
    {
        for (TFieldIterator<FProperty> It(Enable); It && It->HasAnyPropertyFlags(CPF_Parm); ++It)
        {
            if (It->HasAnyPropertyFlags(CPF_OutParm | CPF_ReturnParm)) { continue; }
            if (EnableInput || It->HasAnyPropertyFlags(CPF_ReferenceParm) || !CastField<FBoolProperty>(*It))
            { AddError(TEXT("Unexpected sensor opt-in signature")); return false; }
            EnableInput = CastField<FBoolProperty>(*It);
        }
    }
    if (!Sensor || !Visual || Sensor == Visual || Sensor->GetOwner() != Section || Visual->GetOwner() != Section
        || !EnableInput || Sensor->GetCollisionEnabled() != ECollisionEnabled::NoCollision
        || Visual->GetCollisionEnabled() != ECollisionEnabled::NoCollision
        || !Sensor->GetStaticMesh() || Sensor->GetStaticMesh()->GetPathName() != TEXT("/Engine/BasicShapes/Cylinder.Cylinder"))
    {
        AddError(TEXT("Unexpected sensor or visual component"));
        return false;
    }
    const FTransform VisualPose = Visual->GetComponentTransform(), LegPose = Leg->GetActorTransform();
    FStructOnScope Arguments(Enable);
    EnableInput->SetPropertyValue_InContainer(Arguments.GetStructMemory(), true);
    Section->ProcessEvent(Enable, Arguments.GetStructMemory());
    if (Sensor->GetCollisionEnabled() != ECollisionEnabled::QueryOnly || Sensor->GetGenerateOverlapEvents()
        || Sensor->GetCollisionObjectType() != ECC_GameTraceChannel1 || !VisualPose.Equals(Visual->GetComponentTransform(), 0)
        || !Sensor->GetComponentTransform().Equals(VisualPose, .00001)
        || !VisualPose.GetLocation().Equals(FVector(8450, 8000, 8000), .01)
        || !VisualPose.GetScale3D().Equals(FVector(.1, .1, 1), .00001)
        || !VisualPose.GetRotation().RotateVector(FVector::UpVector).Equals(FVector::ForwardVector, .00001))
    {
        AddError(TEXT("Stock sensor opt-in or section frame was not confirmed"));
        return false;
    }

    const FVector CubeCenter(8450, bClear ? 8100 : 8000, 8000);
    Cube = World->SpawnActor<AStaticMeshActor>(CubeCenter, FRotator::ZeroRotator, Spawn);
    if (!Cube) { AddError(TEXT("Temporary cube spawn failed")); return false; }
    auto* Block = Cube->GetStaticMeshComponent();
    Block->SetMobility(EComponentMobility::Movable);
    if (!Block->SetStaticMesh(CubeMesh))
    { AddError(TEXT("Temporary cube mesh assignment failed")); return false; }
    Cube->SetActorScale3D(FVector(.1));
    const auto Mode = Block->GetCollisionEnabled();
    const auto Channel = Block->GetCollisionObjectType();
    const FTransform BlockPose = Block->GetComponentTransform(), SensorPose = Sensor->GetComponentTransform();
    const TCHAR* ModeLabel = Mode == ECollisionEnabled::QueryOnly ? TEXT("QueryOnly") :
        Mode == ECollisionEnabled::QueryAndPhysics ? TEXT("QueryAndPhysics") : TEXT("Unsupported");
    AddInfo(FString::Printf(TEXT("Stock cube collision mode: %s"), ModeLabel));
    if ((Channel != ECC_WorldStatic && Channel != ECC_WorldDynamic)
        || (Mode != ECollisionEnabled::QueryOnly && Mode != ECollisionEnabled::QueryAndPhysics)
        || Block->IsSimulatingPhysics())
    { AddError(TEXT("Unexpected stock cube collision settings")); return false; }
    const TArray<TEnumAsByte<EObjectTypeQuery>> Types{UEngineTypes::ConvertToObjectType(ECC_WorldStatic),
        UEngineTypes::ConvertToObjectType(ECC_WorldDynamic)};
    const TArray<AActor*> Ignore;
    TArray<UPrimitiveComponent*> Hits;
    const bool bInitialHit = UKismetSystemLibrary::ComponentOverlapComponents(Sensor, SensorPose, Types, nullptr, Ignore, Hits);
    if (bClear)
    {
        if (bInitialHit || !Hits.IsEmpty()) { AddError(TEXT("Unexpected initial overlap in clear control")); return false; }
        if (!UKismetSystemLibrary::BoxOverlapComponents(World, CubeCenter, FVector(1), Types, nullptr, Ignore, Hits)
            || Hits.Num() != 1 || Hits[0] != Block)
        { AddError(TEXT("Off-path cube not identified by the scene-query positive control")); return false; }
        AddInfo(TEXT("Clear sweep controls: section-4 start empty, off-path cube queryable"));
    }
    else if (!bInitialHit || Hits.Num() != 1 || Hits[0] != Block)
    { AddError(TEXT("Exact stock pair overlap not confirmed")); return false; }

    const FString Suffix = FGuid::NewGuid().ToString(EGuidFormats::Digits);
    const FName SectionTag(*(TEXT("StockSection4_") + Suffix)), BlockTag(*(TEXT("StockCube_") + Suffix));
    Section->Tags.Add(SectionTag);
    Cube->Tags.Add(BlockTag);
    FPairSnapshot Snapshot;
    FString Error;
    if (!ReadStockFixturePair(World, Sensor, SectionTag, Block, BlockTag, Snapshot, Error))
    { AddError(FString::Printf(TEXT("Stock readback refused: %s"), *Error)); return false; }
    const auto Stable = [&]
    {
        return LegPose.Equals(Leg->GetActorTransform(), 0) && VisualPose.Equals(Visual->GetComponentTransform(), 0)
            && SensorPose.Equals(Sensor->GetComponentTransform(), 0) && BlockPose.Equals(Block->GetComponentTransform(), 0)
            && Sensor->GetCollisionEnabled() == ECollisionEnabled::QueryOnly
            && Mode == Block->GetCollisionEnabled() && Channel == Block->GetCollisionObjectType();
    };
    if (bRim)
    {
        const auto* Property = FindFProperty<FObjectPropertyBase>(LegClass, TEXT("TrialSocketRim"));
        auto* Rim = Property ? Cast<UStaticMeshComponent>(Property->GetObjectPropertyValue_InContainer(Leg)) : nullptr;
        const FName LegTag(*(TEXT("StockRimLeg_") + Suffix));
        Leg->Tags.Add(LegTag);
        FString Description;
        if (!Stable()) { AddError(TEXT("Stock fixture changed before rim readback")); return false; }
        if (!IsValid(Rim)) { AddError(TEXT("TrialSocketRim property did not resolve a live static mesh component")); return false; }
        const UStaticMesh* RimMesh = Rim->GetStaticMesh().Get();
        AddInfo(FString::Printf(TEXT("Rim property binding: name=%s path=%s owner=%s mesh=%s registered=%d physics_state=%d collision_mode=%d object_channel=%d pose=%s"),
            *Rim->GetName(), *Rim->GetPathName(), *GetPathNameSafe(Rim->GetOwner()), *GetPathNameSafe(RimMesh),
            Rim->IsRegistered(), Rim->IsPhysicsStateCreated(), static_cast<int32>(Rim->GetCollisionEnabled()),
            static_cast<int32>(Rim->GetCollisionObjectType()), *Rim->GetComponentTransform().ToString()));
        if (Rim->GetOwner() != Leg || !RimMesh
            || RimMesh->GetPathName() != StockRimMeshPath)
        { AddError(TEXT("TrialSocketRim owner or fixture mesh mismatched")); return false; }
        const bool bCompiling = RimMesh->IsCompiling();
        const auto* Defer = IConsoleManager::Get().FindConsoleVariable(TEXT("p.EnableDeferredPhysicsCreation"));
        AddInfo(FString::Printf(TEXT("Rim readiness: mesh_compiling=%d world_has_physics_scene=%d world_allows_deferred=%d deferred_cvar=%d overlap_events=%d"),
            bCompiling, World->GetPhysicsScene() != nullptr, World->GetAllowDeferredPhysicsStateCreation(),
            Defer ? Defer->GetInt() : -1, Rim->GetGenerateOverlapEvents()));
        // GetBodySetup on the mesh can wait on async property access. Do not call it during compilation.
        const UBodySetup* Setup = bCompiling ? nullptr : RimMesh->GetBodySetup();
        if (Setup)
        {
            AddInfo(FString::Printf(TEXT("Rim asset collision (not registered shapes): convex_elements=%d meshes_created=%d meshes_failed=%d has_cooked_data_flag=%d never_needs_cooked_data=%d"),
                Setup->AggGeom.ConvexElems.Num(), Setup->bCreatedPhysicsMeshes, Setup->bFailedToCreatePhysicsMeshes,
                Setup->bHasCookedCollisionData, Setup->bNeverNeedsCookedCollisionData));
        }
        else
        {
            AddInfo(bCompiling ? TEXT("Rim BodySetup read skipped while mesh compiles") : TEXT("Rim mesh has no BodySetup"));
        }
        if (!DescribeStockRim(World, Rim, LegTag, Description, Error))
        {
            AddError(FString::Printf(TEXT("Stock rim readback refused: %s"), *Error));
            return false;
        }
        if (!Stable()) { AddError(TEXT("Stock fixture changed during rim readback")); return false; }
        const FString Text = TEXT("STOCK_RIM_READBACK motion_authorized=false\n") + Description;
        if (!FFileHelper::SaveStringToFile(Text, *Artifact, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
             &IFileManager::Get(), FILEWRITE_NoReplaceExisting))
        { AddError(TEXT("Stock rim readback file could not be written")); return false; }
        AddInfo(FString::Printf(TEXT("Stock rim readback artifact: %s"), *Artifact));
        return true;
    }
    if (bProbeEye)
    {
        if (FParse::Param(FCommandLine::Get(), TEXT("BeholderClearSeatingPreflight")))
        {
            const auto* Property = FindFProperty<FObjectPropertyBase>(LegClass, TEXT("TrialSocketRim"));
            const auto* Rim = Property ? Cast<UStaticMeshComponent>(Property->GetObjectPropertyValue_InContainer(Leg)) : nullptr;
            if (!IsValid(Rim) || Rim->GetOwner() != Leg || !Rim->IsRegistered() || !Rim->IsPhysicsStateCreated()
                || Rim->GetCollisionEnabled() != ECollisionEnabled::QueryOnly || Rim->GetCollisionObjectType() != ECC_WorldStatic
                || !Rim->GetStaticMesh() || Rim->GetStaticMesh()->IsCompiling()
                || Rim->GetStaticMesh()->GetPathName() != StockRimMeshPath)
            { AddError(TEXT("Seating preflight requires a registered physics state on the ready trial rim")); return false; }
        }
        const FName LegTag(*(TEXT("StockEyeLeg_") + Suffix));
        Leg->Tags.Add(LegTag);
        const FString LegPath = Leg->GetPathName(), CubePath = Cube->GetPathName();
        const FString LegLabel = LegTag.ToString(), CubeLabel = BlockTag.ToString();
        const auto SafeLiteral = [](const FString& Text)
        {
            if (Text.IsEmpty() || Text.Len() > 256) { return false; }
            for (const TCHAR C : Text)
            {
                const bool bAsciiAlnum = (C >= '0' && C <= '9') || (C >= 'a' && C <= 'z') || (C >= 'A' && C <= 'Z');
                if (!bAsciiAlnum && C != '_' && C != '/' && C != ':' && C != '.') { return false; }
            }
            return true;
        };
        if (!Stable() || Mode != ECollisionEnabled::QueryAndPhysics || !SafeLiteral(LegPath)
            || !SafeLiteral(CubePath) || !SafeLiteral(LegLabel) || !SafeLiteral(CubeLabel))
        { AddError(TEXT("Unexpected stock eye sweep fixture or handoff arguments")); return false; }
        const FString Command = FString::Printf(TEXT("import stock_eye_sweep_handoff; stock_eye_sweep_handoff.run('%s','%s','%s','%s')"),
            *LegPath, *LegLabel, *CubePath, *CubeLabel);
        const bool bHandoffOk = Python->ExecPythonCommand(*Command);
        const bool bFixtureOk = bExtendOnce
            ? IsValid(Leg) && IsValid(Cube) && IsValid(Sensor) && IsValid(Visual) && IsValid(Block)
                && Visual->IsVisible() && Visual->GetCollisionEnabled() == ECollisionEnabled::NoCollision && Stable()
            : (bManual || bSeatOnce)
            ? IsValid(Leg) && IsValid(Cube) && IsValid(Sensor) && IsValid(Visual) && IsValid(Block)
                && LegPose.Equals(Leg->GetActorTransform(), 0) && BlockPose.Equals(Block->GetComponentTransform(), 0)
                && Mode == Block->GetCollisionEnabled() && Channel == Block->GetCollisionObjectType()
                && Visual->GetCollisionEnabled() == ECollisionEnabled::NoCollision
                && (bSeatOnce
                    ? Sensor->GetCollisionEnabled() == ECollisionEnabled::NoCollision && !Visual->IsVisible()
                    : Sensor->GetCollisionEnabled() == ECollisionEnabled::QueryOnly
                        && Sensor->GetComponentTransform().Equals(Visual->GetComponentTransform(), .00001))
            : Stable();
        if (!bHandoffOk || !bFixtureOk || !IFileManager::Get().FileExists(*Artifact))
        { AddError(TEXT("Stock eye sweep handoff refused or fixture changed; see Python log")); return false; }
        AddInfo(FString::Printf(TEXT("%s exact components: %s | %s"), bClear ? TEXT("Stock clear sweep") : TEXT("Stock eye sweep"),
            *Snapshot.Section.ComponentPath, *Snapshot.Block.ComponentPath));
        return true;
    }
    if (bProbeMtd)
    {
        const FString Prefix = World->GetPathName() + TEXT(":PersistentLevel.");
        const auto& Source = Snapshot.Section;
        const auto& Target = Snapshot.Block;
        if (!Stable() || Mode != ECollisionEnabled::QueryAndPhysics
            || Source.ComponentPath != Prefix + TEXT("BP_BeholderSection_C_4.ContactCylinder")
            || Target.ComponentPath != Prefix + TEXT("StaticMeshActor_0.StaticMeshComponent0")
            || Source.ShapeIndex != 0 || Target.ShapeIndex != 0
            || Source.bHasOuterTransform || Source.WrapperKind != TEXT("ScaledConvex")
            || !Source.WrapperScale.Equals(FVector(.1, .1, 1), .00001) || Source.InnerConvexVertices.Num() != 64
            || Source.OuterReportedMargin != 0 || Source.WrapperReportedMargin != .5 || Source.InnerReportedMargin != 0
            || !Target.bHasOuterTransform || !Target.OuterRigidTransform.Equals(FTransform::Identity, 0)
            || Target.WrapperKind != TEXT("None") || Target.InnerBoxMin != FVector(-5) || Target.InnerBoxMax != FVector(5)
            || Target.OuterReportedMargin != 0 || Target.WrapperReportedMargin != 0 || Target.InnerReportedMargin != 0
            || !Source.BodyWorld.GetLocation().Equals(FVector(8450, 8000, 8000), .01)
            || !Target.BodyWorld.GetLocation().Equals(Source.BodyWorld.GetLocation(), .01)
            || !Target.BodyWorld.GetRotation().Equals(FQuat::Identity, .00001)
            || !Source.BodyWorld.GetRotation().Equals(FRotator(-90, 0, 0).Quaternion(), .00001))
        {
            AddError(TEXT("Stock MTD initial identities, geometry or body poses differ from the recorded fixture"));
            return false;
        }
        for (int32 Index = 0; Index < 4; ++Index)
        {
            FStockMtdSample Sample;
            if (!Stable() || !ReadStockMtdSample(World, Sensor, SectionTag, Block, BlockTag, Snapshot, Index, Sample, Error))
            {
                AddError(FString::Printf(TEXT("Stock MTD sample %d refused: %s"), Index,
                    Error.IsEmpty() ? TEXT("fixture changed") : *Error));
                return false;
            }
            FTransform QueryPose = SensorPose;
            QueryPose.AddToTranslation(Sample.QueryOffset);
            Hits.Reset();
            const bool bScene = UKismetSystemLibrary::ComponentOverlapComponents(Sensor, QueryPose, Types, nullptr, Ignore, Hits);
            TArray<FString> HitPaths;
            for (auto* Hit : Hits) { HitPaths.Add(IsValid(Hit) ? Hit->GetPathName() : TEXT("<invalid>")); }
            const FString Depth = Sample.PenetrationCm.IsSet()
                ? FString::Printf(TEXT("%.17g"), Sample.PenetrationCm.GetValue()) : TEXT("not_measured");
            const FString Normal = Sample.WorldNormal.IsSet()
                ? FString::Printf(TEXT("(%.17g,%.17g,%.17g)"), Sample.WorldNormal->X,
                    Sample.WorldNormal->Y, Sample.WorldNormal->Z) : TEXT("not_measured");
            AddInfo(FString::Printf(TEXT("Stock MTD angle=%g offset_cm=(%.17g,%.17g,%.17g) pair=%d with_mtd=%d scene=%d hits=[%s] depth_cm=%s normal=%s"),
                Sample.AngleDegrees, Sample.QueryOffset.X, Sample.QueryOffset.Y, Sample.QueryOffset.Z,
                Sample.bPairOverlapWithoutMtd, Sample.bOverlap, bScene, *FString::Join(HitPaths, TEXT(" | ")), *Depth, *Normal));
            const bool bExpectedHits = bScene ? Hits.Num() == 1 && Hits[0] == Block : Hits.IsEmpty();
            if (!Stable() || !bExpectedHits || bScene != Sample.bOverlap
                || bScene != Sample.bPairOverlapWithoutMtd || (Index == 0 && !bScene))
            {
                AddError(FString::Printf(TEXT("Stock MTD discrepancy or changed fixture at %g degrees"), Sample.AngleDegrees));
                return false;
            }
        }
    }
    if (!Stable() || !SaveSnapshotArtifact(Snapshot, World->GetPathName(), Artifact, TEXT("suffix_section4_stock_pair"), ModeLabel))
    { AddError(TEXT("Stock fixture changed or snapshot could not be saved")); return false; }
    AddInfo(FString::Printf(TEXT("Stock exact pair: %s | %s"), *Snapshot.Section.ComponentPath, *Snapshot.Block.ComponentPath));
    AddInfo(FString::Printf(TEXT("Raw stock snapshot artifact: %s"), *Artifact));
    return true;
}

bool FBeholderChaosStockPairTest::RunTest(const FString& Parameters)
{
    return RunStockPair(*this, EStockProbe::Snapshot);
}

bool FBeholderChaosStockPairMtdTest::RunTest(const FString& Parameters)
{
    return RunStockPair(*this, EStockProbe::Mtd);
}

bool FBeholderChaosStockEyeSweepTest::RunTest(const FString& Parameters)
{
    return RunStockPair(*this, EStockProbe::EyeSweep);
}

bool FBeholderChaosStockClearSweepTest::RunTest(const FString& Parameters)
{
    const TCHAR* CommandLine = FCommandLine::Get();
    if (FParse::Param(CommandLine, TEXT("BeholderChaosReadbackStockRim"))
        || FParse::Param(CommandLine, TEXT("BeholderClearSeatingPreflight")))
    {
        if (!IsInGameThread() || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderChaosStockHost")) != 0
            || !FParse::Param(CommandLine, TEXT("BeholderChaosReadbackStock"))
            || !FParse::Param(CommandLine, TEXT("BeholderChaosReadbackStockClearSweep"))
            || FParse::Param(CommandLine, TEXT("BeholderClearManualPass"))
            || FParse::Param(CommandLine, TEXT("BeholderClearReversePass")))
        { AddError(TEXT("Rim warmup requires the opted-in copied host and no motion flags")); return false; }
        UWorld* World = FindBegunStockPie();
        if (!World) { AddError(TEXT("Rim warmup requires the exact begun PIE world")); return false; }
        UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, StockRimMeshPath);
        if (!IsValid(Mesh) || Mesh->GetPathName() != StockRimMeshPath)
        { AddError(TEXT("Trial rim mesh preload failed")); return false; }
        AddInfo(FString::Printf(TEXT("Trial rim preloaded before spawn: mesh_compiling=%d"), Mesh->IsCompiling()));
        constexpr double WaitLimitSeconds = 30.0;
        ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand(([
            this, WorldRef = TWeakObjectPtr<UWorld>(World), MeshRef = TWeakObjectPtr<UStaticMesh>(Mesh),
            Deadline = FPlatformTime::Seconds() + WaitLimitSeconds]()
        {
            UStaticMesh* CurrentMesh = MeshRef.Get();
            if (!CurrentMesh || !WorldRef.IsValid() || FindBegunStockPie() != WorldRef.Get())
            { AddError(TEXT("Rim warmup asset or PIE world changed")); return true; }
            if (FPlatformTime::Seconds() > Deadline)
            { AddError(TEXT("Trial rim mesh did not become ready within 30 seconds; fixture not spawned")); return true; }
            if (CurrentMesh->IsCompiling()) { return false; }
            AddInfo(TEXT("Trial rim mesh ready before fixture spawn"));
            if (!RunStockPair(*this, EStockProbe::ClearSweep) && !HasAnyErrors())
            { AddError(TEXT("Stock clear sweep failed after rim warmup")); }
            return true;
        })));
        return true;
    }
    return RunStockPair(*this, EStockProbe::ClearSweep);
}

#endif
