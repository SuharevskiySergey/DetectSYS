#include "SingleSupportCalibrationProbe.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "Chaos/Box.h"
#include "Chaos/Collision/CollisionFilter.h"
#include "Chaos/CollisionFilterData.h"
#include "Chaos/Defines.h"
#include "Chaos/Framework/Handles.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "Chaos/PBDRigidsSOAs.h"
#include "Chaos/ShapeInstance.h"

namespace BeholderSupportCaptureDraft
{
bool ProbeSingleSupportCalibration(ESingleSupportCase Case,
    TArray<FSingleSupportRow>& OutRows, FString& OutSetup, FString& OutError)
{
    using namespace Chaos;
    OutRows.Reset();
    OutSetup.Reset();
    OutError.Reset();
    if (!IsInGameThread())
    {
        OutError = TEXT("Single support probe requires the isolated test thread");
        return false;
    }

    constexpr int32 StepCount = 16;
    constexpr FReal Dt = 1.0 / 128.0;
    constexpr FReal GravityZ = -980.0;
    const bool bWithPad = Case == ESingleSupportCase::Pad;
    enum class EPhase : uint8 { Idle, AwaitPre, AwaitPost, Complete };
    EPhase Phase = EPhase::Idle;
    FSingleSupportRow Row;
    const auto Refuse = [&](const TCHAR* Reason)
    {
        if (OutError.IsEmpty()) { OutError = FString::Printf(TEXT("step=%d: %s"), Row.Step, Reason); }
    };

    FParticleUniqueIndices UniqueIndices;
    FPBDRigidsSOAs Particles(UniqueIndices);
    THandleArray<FChaosPhysicsMaterial> Materials;
    FPBDRigidsEvolutionGBF Evolution(Particles, Materials, nullptr, nullptr, nullptr, nullptr, true);
    // The fixture body uses group 0; this is also the group read by the collision solver.
    constexpr int32 GravityGroup = 0;
    Evolution.GetGravityForces().SetAcceleration(FVec3(0, 0, GravityZ), GravityGroup);
    FGeometryParticleHandle* Pad = nullptr;
    if (bWithPad)
    {
        const auto Static = Evolution.CreateStaticParticles(1);
        if (Static.Num() != 1 || !Static[0])
        {
            Refuse(TEXT("Unexpected pad inventory"));
            return false;
        }
        Pad = Static[0];
    }
    const auto Dynamic = Evolution.CreateDynamicParticles(1);
    if (Dynamic.Num() != 1 || !Dynamic[0])
    {
        Refuse(TEXT("Unexpected particle inventory"));
        return false;
    }
    auto* Body = Dynamic[0];
    const auto Rotation = FRotation3::FromIdentity();
    const auto SetupBox = [&](FGeometryParticleHandle* Particle, const FVec3& Position, const FVec3& Half)
    {
        Particle->SetX(Position);
        Particle->SetR(Rotation);
        Particle->SetGeometry(MakeImplicitObjectPtr<TBox<FReal, 3>>(-Half, Half));
        if (Particle->ShapesArray().Num() != 1 || !Particle->ShapesArray()[0]) { return false; }
        // Both fixture boxes are on channel 0 (Word3=0) and block only that channel.
        // There are no other participants in this evolution.
        FCollisionFilterData Filter{};
        Filter.Word1 = 1u;
        Particle->ShapesArray()[0]->SetSimData(Filter);
        Particle->ShapesArray()[0]->SetSimEnabled(true);
        Particle->UpdateWorldSpaceState(FRigidTransform3(Position, Rotation), FVec3(0));
        Evolution.DirtyParticle(*Particle);
        return true;
    };
    // Initial surfaces touch exactly at z=0; no imposed penetration or frame-by-frame position writes.
    if (!SetupBox(Body, FVec3(0, 0, 10), FVec3(10))
        || (Pad && !SetupBox(Pad, FVec3(0, 0, -5), FVec3(40, 40, 5))))
    {
        Refuse(TEXT("Unexpected box shape inventory"));
        return false;
    }
    Body->SetP(Body->GetX());
    Body->SetQ(Rotation);
    Body->SetM(1);
    Body->SetInvM(1);
    Body->SetI(FVec3f(200.0f / 3.0f));
    Body->SetInvI(FVec3f(3.0f / 200.0f));
    Body->SetV(FVec3(0));
    Body->SetW(FVec3(0));
    Body->SetGravityEnabled(true);
    Body->SetGravityGroupIndex(GravityGroup);
    Body->SetCCDEnabled(false);
    Evolution.SetParticleSleepType(Body, ESleepType::NeverSleep);

    const auto DescribeFilter = [](const FGeometryParticleHandle& Particle)
    {
        const auto& Shape = *Particle.ShapesArray()[0];
        const auto& Filter = Shape.GetSimData();
        return FString::Printf(TEXT("z_cm=%.17g sim=%d filter=(%08x,%08x,%08x,%08x)"),
            Particle.GetX().Z, Shape.GetSimEnabled(), Filter.Word0, Filter.Word1, Filter.Word2, Filter.Word3);
    };
    const FString PadDescription = Pad ? DescribeFilter(*Pad) : TEXT("absent");
    OutSetup = FString::Printf(TEXT("mass_kg=%.17g gravity_group=%d gravity_enabled=%d gravity_z_cm_s2=%.17g body=[%s] pad=[%s]"),
        static_cast<double>(Body->M()), GravityGroup, Body->GravityEnabled(),
        Evolution.GetGravityForces().GetAcceleration(GravityGroup).Z, *DescribeFilter(*Body), *PadDescription);
    if (Pad && !ShapePairNarrowPhaseFilter(ImplicitObjectType::Box, Body->ShapesArray()[0].Get(),
        ImplicitObjectType::Box, Pad->ShapesArray()[0].Get()))
    {
        Refuse(TEXT("Exact fixture pair failed the simulation shape filter"));
        return false;
    }

    const auto IsBodyDynamic = [&] { return !Body->Disabled() && Body->ObjectState() == EObjectStateType::Dynamic; };
    Evolution.SetPreIntegrateCallback([&](FReal ObservedDt)
    {
        if (!OutError.IsEmpty()) { return; }
        if (Phase != EPhase::AwaitPre || ObservedDt != Dt)
        {
            Refuse(TEXT("Unexpected pre-integrate phase or duration"));
            return;
        }
        Row.bPreObserved = true;
        Row.BeforeZCm = Body->GetX().Z;
        Row.BeforeVzCmPerSecond = Body->GetV().Z;
        Row.BodyStateBefore = static_cast<int32>(Body->ObjectState());
        Row.bBodyDisabledBefore = Body->Disabled();
        if (!IsBodyDynamic() || Body->GetX().ContainsNaN() || Body->GetV().ContainsNaN())
        {
            Refuse(TEXT("Unexpected pre-integrate body state"));
            return;
        }
        Phase = EPhase::AwaitPost;
    });
    Evolution.SetPostSolveCallback([&](FReal ObservedDt)
    {
        if (!OutError.IsEmpty()) { return; }
        if (Phase != EPhase::AwaitPost || ObservedDt != Dt)
        {
            Refuse(TEXT("Unexpected post-solve phase or duration"));
            return;
        }
        Row.bPostObserved = true;
        Row.PredictedPostSolveZCm = Body->GetP().Z;
        Row.AfterVzCmPerSecond = Body->GetV().Z;
        Row.BodyStateAfter = static_cast<int32>(Body->ObjectState());
        Row.bBodyDisabledAfter = Body->Disabled();
        if (!IsBodyDynamic() || Body->GetP().ContainsNaN() || Body->GetV().ContainsNaN())
        {
            Refuse(TEXT("Unexpected post-solve body state"));
            return;
        }
        const auto Constraints = Evolution.GetCollisionConstraints().GetConstraints();
        Row.ConstraintCount = Constraints.Num();
        if (Constraints.Num() > (bWithPad ? 1 : 0)) { Refuse(TEXT("Unexpected constraint count")); return; }
        for (const FPBDCollisionConstraint* Constraint : Constraints)
        {
            if (!Constraint || !Constraint->IsEnabled() || Constraint->GetIsProbe())
            {
                Refuse(TEXT("Invalid, inactive or probe constraint"));
                return;
            }
            const auto* P0 = Constraint->GetParticle(0);
            const auto* P1 = Constraint->GetParticle(1);
            Row.ManifoldPointCount = Constraint->NumManifoldPoints();
            Row.BodyParticleIndex = (P0 == Body && P1 == Pad) ? 0 : ((P1 == Body && P0 == Pad) ? 1 : INDEX_NONE);
            if (Row.BodyParticleIndex == INDEX_NONE
                || Constraint->GetShape(Row.BodyParticleIndex) != Body->ShapesArray()[0].Get()
                || Constraint->GetShape(1 - Row.BodyParticleIndex) != Pad->ShapesArray()[0].Get()
                || Row.ManifoldPointCount > 8)
            {
                Refuse(TEXT("Unexpected contact pair, shape or point count"));
                return;
            }
            for (int32 I = 0; I < Row.ManifoldPointCount; ++I)
            {
                if (!Constraint->IsManifoldPointActive(I)) { continue; }
                ++Row.ActivePointCount;
                const auto& Point = Constraint->GetManifoldPointResult(I);
                if (!Point.bIsValid || Point.NetImpulse.ContainsNaN() || Point.NetPushOut.ContainsNaN())
                {
                    Refuse(TEXT("Active manifold point has no usable raw result"));
                    return;
                }
                ++Row.ReportedPointCount;
                Row.RawNetImpulseZ += Point.NetImpulse.Z;
                Row.RawNetPushOutZ += Point.NetPushOut.Z;
            }
        }
        Row.bPostScanComplete = true;
        Phase = EPhase::Complete;
    });

    OutRows.Reserve(StepCount);
    for (int32 Index = 0; Index < StepCount; ++Index)
    {
        Row = FSingleSupportRow{};
        Row.Step = Index;
        Row.DtSeconds = Dt;
        Phase = EPhase::AwaitPre;
        Evolution.GetCollisionConstraints().BeginFrame();
        Evolution.AdvanceOneTimeStep(Dt);
        Evolution.EndFrame(Dt);
        OutRows.Add(Row);
        if (!OutError.IsEmpty()) { return false; }
        if (Phase != EPhase::Complete) { Refuse(TEXT("Missing step phase")); return false; }
        if (!bWithPad && !FMath::IsNearlyEqual(Row.AfterVzCmPerSecond - Row.BeforeVzCmPerSecond,
            GravityZ * Dt, 1e-6))
        {
            Refuse(TEXT("Free fall vertical velocity increment disagrees with gravity"));
            return false;
        }
        Phase = EPhase::Idle;
    }
    if (bWithPad && OutRows.Last().ReportedPointCount == 0)
    {
        Refuse(TEXT("Positive control has no reported support points at final step"));
        return false;
    }
    return true;
}
}

#endif
