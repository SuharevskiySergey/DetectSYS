#include "SupportEvolutionTimingProbe.h"

#include "Chaos/Defines.h"
#include "Chaos/Framework/Handles.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "Chaos/PBDRigidsSOAs.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace BeholderSupportCaptureDraft
{
bool ProbeEmptyEvolutionTiming(TArray<FTimingRow>& OutRows, FString& OutError)
{
    OutRows.Reset();
    OutError.Reset();
    if (!IsInGameThread())
    {
        OutError = TEXT("Expected the isolated timing probe on the game thread");
        return false;
    }

    enum class EPhase : uint8 { Idle, AwaitPre, AwaitPost, Complete };
    EPhase Phase = EPhase::Idle;
    FTimingRow Row;
    const auto RefusePhase = [&](const TCHAR* Name, double ObservedDt)
    {
        if (OutError.IsEmpty())
        {
            OutError = FString::Printf(TEXT("Unexpected %s: step=%d phase=%u expected_dt=%.17g observed_dt=%.17g"),
                Name, Row.Step, static_cast<unsigned>(Phase), Row.RequestedDtSeconds, ObservedDt);
        }
    };

    // Keep callback state, materials and particle storage alive through evolution teardown.
    Chaos::FParticleUniqueIndices UniqueIndices;
    Chaos::FPBDRigidsSOAs Particles(UniqueIndices);
    Chaos::THandleArray<Chaos::FChaosPhysicsMaterial> Materials;
    Chaos::FPBDRigidsEvolutionGBF Evolution(Particles, Materials, nullptr, nullptr, nullptr, nullptr, true);
    Evolution.SetPreIntegrateCallback([&](Chaos::FReal Dt)
    {
        if (!OutError.IsEmpty()) { return; }
        if (Phase != EPhase::AwaitPre || Dt != Row.RequestedDtSeconds)
        {
            RefusePhase(TEXT("PreIntegrate"), Dt);
            return;
        }
        Row.PreIntegrateDtSeconds = Dt;
        Phase = EPhase::AwaitPost;
    });
    Evolution.SetPostSolveCallback([&](Chaos::FReal Dt)
    {
        if (!OutError.IsEmpty()) { return; }
        if (Phase != EPhase::AwaitPost || Dt != Row.RequestedDtSeconds)
        {
            RefusePhase(TEXT("PostSolve"), Dt);
            return;
        }
        Row.PostSolveDtSeconds = Dt;
        Phase = EPhase::Complete;
    });

    constexpr Chaos::FReal Durations[] = {1.0 / 128.0, 1.0 / 64.0, 1.0 / 128.0};
    TArray<FTimingRow> Rows;
    Rows.Reserve(UE_ARRAY_COUNT(Durations));
    for (const Chaos::FReal Dt : Durations)
    {
        Row = FTimingRow{};
        Row.Step = Rows.Num();
        Row.RequestedDtSeconds = Dt;
        Phase = EPhase::AwaitPre;
        Evolution.AdvanceOneTimeStep(Dt);
        if (!OutError.IsEmpty()) { return false; }
        if (Phase != EPhase::Complete || Evolution.GetCollisionConstraints().NumConstraints() != 0)
        {
            OutError = FString::Printf(TEXT("Incomplete phases or unexpected constraints at step %d"), Row.Step);
            return false;
        }
        Phase = EPhase::Idle;
        Rows.Add(Row);
    }
    OutRows = MoveTemp(Rows);
    return true;
}
}

#endif
