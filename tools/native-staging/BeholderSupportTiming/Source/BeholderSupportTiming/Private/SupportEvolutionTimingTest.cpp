#include "SupportEvolutionTimingProbe.h"
#include "SingleSupportCalibrationProbe.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Misc/App.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderSupportEmptyEvolutionTimingTest, "Beholder.SupportTiming.EmptyEvolution",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBeholderSingleSupportCalibrationTest, "Beholder.SupportTiming.SinglePadRaw",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FBeholderSupportEmptyEvolutionTimingTest::RunTest(const FString& Parameters)
{
    using namespace BeholderSupportCaptureDraft;
    if (!IsInGameThread() || !GEngine
        || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderSupportTimingHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderSupportTimingProbe")))
    {
        AddError(TEXT("Empty evolution timing requires the explicitly opted-in temporary host"));
        return false;
    }
    for (const FWorldContext& Context : GEngine->GetWorldContexts())
    {
        if (Context.WorldType == EWorldType::PIE || Context.WorldType == EWorldType::Game)
        {
            AddError(TEXT("Empty evolution timing must run without a game or PIE world"));
            return false;
        }
    }

    TArray<FTimingRow> Rows;
    FString Error;
    if (!ProbeEmptyEvolutionTiming(Rows, Error))
    {
        AddError(Error);
        return false;
    }
    if (!TestEqual(TEXT("Explicit step count"), Rows.Num(), 3)) { return false; }
    for (const FTimingRow& Row : Rows)
    {
        AddInfo(FString::Printf(TEXT("Empty evolution step=%d requested_dt=%.17g pre_dt=%.17g post_dt=%.17g"),
            Row.Step, Row.RequestedDtSeconds, Row.PreIntegrateDtSeconds, Row.PostSolveDtSeconds));
    }
    return true;
}

bool FBeholderSingleSupportCalibrationTest::RunTest(const FString& Parameters)
{
    using namespace BeholderSupportCaptureDraft;
    if (!IsInGameThread() || !GEngine
        || FCString::Strcmp(FApp::GetProjectName(), TEXT("BeholderSupportTimingHost")) != 0
        || !FParse::Param(FCommandLine::Get(), TEXT("BeholderSingleSupportCalibration")))
    {
        AddError(TEXT("Single pad probe requires the separately opted-in temporary host"));
        return false;
    }
    for (const FWorldContext& Context : GEngine->GetWorldContexts())
    {
        if (Context.WorldType == EWorldType::PIE || Context.WorldType == EWorldType::Game)
        {
            AddError(TEXT("Single pad probe must run without a game or PIE world"));
            return false;
        }
    }

    const auto RunCase = [&](ESingleSupportCase Case, const TCHAR* Label)
    {
        TArray<FSingleSupportRow> Rows;
        FString Setup;
        FString Error;
        const bool bPassed = ProbeSingleSupportCalibration(Case, Rows, Setup, Error);
        if (!Setup.IsEmpty()) { AddInfo(FString::Printf(TEXT("%s fixture (raw only): %s"), Label, *Setup)); }
        for (const auto& Row : Rows)
        {
            AddInfo(FString::Printf(TEXT("%s step=%d dt=%.17g pre_seen=%d post_seen=%d scan_complete=%d z_pre=%.17g pz_post=%.17g vz_pre=%.17g vz_post=%.17g state_pre=%d state_post=%d disabled_pre=%d disabled_post=%d constraints=%d body_index=%d manifold_points=%d active_points=%d reported_points=%d raw_impulse_z=%.17g raw_pushout_z=%.17g"),
                Label, Row.Step, Row.DtSeconds, Row.bPreObserved, Row.bPostObserved, Row.bPostScanComplete,
                Row.BeforeZCm, Row.PredictedPostSolveZCm, Row.BeforeVzCmPerSecond, Row.AfterVzCmPerSecond,
                Row.BodyStateBefore, Row.BodyStateAfter, Row.bBodyDisabledBefore, Row.bBodyDisabledAfter,
                Row.ConstraintCount, Row.BodyParticleIndex, Row.ManifoldPointCount, Row.ActivePointCount,
                Row.ReportedPointCount, Row.RawNetImpulseZ, Row.RawNetPushOutZ));
        }
        if (!bPassed)
        {
            AddError(FString::Printf(TEXT("%s: %s"), Label, *Error));
            return false;
        }
        return TestEqual(FString::Printf(TEXT("%s explicit step count"), Label), Rows.Num(), 16);
    };
    // Independent evolutions: do not enter the contact control if the time/force baseline fails.
    return RunCase(ESingleSupportCase::FreeFall, TEXT("Free fall"))
        && RunCase(ESingleSupportCase::Pad, TEXT("Single pad"));
}

#endif
