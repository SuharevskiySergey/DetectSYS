#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitMeter.h"
#include "Misc/FileHelper.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "EngineUtils.h"
#include "Engine/World.h"
#include "Kismet/GameplayStatics.h"

namespace
{
using namespace GaitBindings;
struct FGaitClock
{
    int32 Serial = 0;
    int32 Phase = -1;
    double Credit = 0;
};
TMap<TWeakObjectPtr<AActor>, TSharedPtr<FGaitClock>> Clocks;
FDelegateHandle TickHandle;

bool Current(AActor* Body, const FGaitClock& Clock)
{
    return Flag(Body, "GaitActive") && IndexOf(Body, "GaitCommandSerial") == Clock.Serial;
}

// One clock owns all automatic gait phases. BP pumps retain their per-transition
// validation, rollback and stop paths. Never run past an ownership change.
bool RunFrame(AActor* Body, FGaitClock& Clock, double Dt)
{
    if (!Invoke(Body, "PumpGait") || !Current(Body, Clock)) return false;
    for (int32 Scan = 0; Scan < 5 && Current(Body, Clock); ++Scan)
    {
        if (!Flag(Body, "WalkActive")) break;
        if (!Invoke(Body, "PumpWalk")) return false;
        if (Flag(Body, "BalanceActive") || Flag(Body, "TwinActive")) break;
    }
    if (!Current(Body, Clock)) return false;
    if (!Flag(Body, "WalkActive")) return Invoke(Body, "PumpGait");
    const bool Twin = Flag(Body, "TwinActive");
    if (!Twin && !Flag(Body, "BalanceActive")) return true;
    const int32 Phase = Twin ? (Flag(Body, "TwinExecuting") ? 8 : 7) : IndexOf(Body, "BalancePhase");
    if (Phase < 0 || Phase > 8) return false;
    if (Clock.Phase != Phase) { Clock.Phase = Phase; Clock.Credit = 0; }
    if (Phase == 7)
    {
        GaitMeter::FSample Timer(GaitMeter::Plan);
        const double Until = FPlatformTime::Seconds()+FMath::Clamp(.4*Dt,.009,.08);
        for (int I=0; I<32 && Current(Body, Clock) && Flag(Body,"TwinActive") && !Flag(Body,"TwinExecuting") && FPlatformTime::Seconds()<Until; ++I)
            if (!Invoke(Body,"PumpTwin")) return false;
        return true;
    }
    if (Phase != 2 && Phase != 3 && Phase != 8)
    {
        GaitMeter::FSample Timer(GaitMeter::Plan);
        const double Deadline = FPlatformTime::Seconds() + FMath::Clamp(.4*Dt, .008, .08);
        for (int I=0; I<32 && Current(Body, Clock) && Flag(Body,"BalanceActive"); ++I)
        {
            const int32 State = IndexOf(Body,"BalancePhase");
            if (State == 2 || State == 3 || FPlatformTime::Seconds() >= Deadline) break;
            if (!Invoke(Body,"PumpWalkPlanA")) return false;
        }
        return true;
    }
    const double Seconds = Scalar(Body, Twin ? "WalkFootSeconds" : Phase == 2 ? "BalanceSeconds" : "BalanceFootSeconds");
    if (!(Seconds > 0 && Seconds <= 12)) return false;
    AActor* Driver = Phase == 3 ? ActorAt(Body, "BodyShiftDrivers", 8, IndexOf(Body,"BalanceFoot")) : Body;
    if (!IsValid(Driver)) return false;
    const int CatchUp = Twin ? (Seconds>=4 ? 2 : Seconds>2 ? 4 : 6) :
        Phase==2 ? (Seconds>=2 ? 2 : Seconds>1 ? 6 : 8) : (Seconds>=4 ? 4 : Seconds>2 ? 12 : 16);
    // Do not let heavy pose commits generate yet more work on the next frame.
    // Retain the larger bounded catch-up for a throttled background editor.
    const int Cap = Twin || Dt>.1 ? CatchUp : FMath::Min(CatchUp,Phase==2 ? 2 : 4);
    Clock.Credit = FMath::Min(double(Cap), Clock.Credit + Dt * (Phase==2 ? 32 : 96) / Seconds);
    while (Clock.Credit >= 1 && Current(Body, Clock))
    {
        Clock.Credit -= 1;
        if (Twin)
        {
            if (!Flag(Body,"TwinActive")) break;
            if (!Invoke(Body,"PumpTwin")) return false;
        }
        else
        {
            if (!Flag(Body,"BalanceActive") || IndexOf(Body,"BalancePhase") != Phase) break;
            if (Phase==3 && Flag(Driver,"FootStepActive") && !Invoke(Driver,"PumpFootStep")) return false;
            if (Phase==3 && Flag(Driver,"FootStepActive")) continue;
            if (!Invoke(Body,"PumpBalancedStep")) return false;
        }
    }
    return true;
}

void TickGaits(UWorld* World, ELevelTick Type, float Dt)
{
    if (Type==LEVELTICK_TimeOnly || Dt<=0 || !World->IsGameWorld() ||
        UGameplayStatics::IsGamePaused(World)) return;
    static const bool Profile = FParse::Param(FCommandLine::Get(),TEXT("BeholderProfile")) && !GIsEditor;
    static TWeakObjectPtr<AActor> Demo;
    static FString Rows = TEXT("time,dt,clock_ms,plan_ms,sweep_ms,pose_ms,skin_ms,demo,result,gait,pair,executing,index,body,orders,x,y,z,phase,foot,cursor,forecast,serial,join_start\n");
    if (Clocks.IsEmpty() && !Profile) return;
    const double Start = FPlatformTime::Seconds();
    for (double& Value : GaitMeter::Times) Value=0;
    // A stop callback can remove its own clock or dispatch another command.
    const auto Snapshot = Clocks;
    for (const auto& Entry : Snapshot)
    {
        AActor* Body = Entry.Key.Get();
        if (!Body) { Clocks.Remove(Entry.Key); continue; }
        if (Body->GetWorld()!=World || Clocks.FindRef(Entry.Key)!=Entry.Value) continue;
        if (!Current(Body,*Entry.Value)) { Clocks.Remove(Entry.Key); continue; }
        if (!RunFrame(Body,*Entry.Value,Dt) && Current(Body,*Entry.Value)) Invoke(Body,"HaltGait");
    }
    if (Profile)
    {
        const double Ms = (FPlatformTime::Seconds()-Start)*1000;
        if (!Demo.IsValid())
            for (TActorIterator<AActor> It(World); It; ++It)
                if (It->GetClass()->GetFName()=="BP_BeholderGaitDemo_C") { Demo=*It; break; }
        auto* Host = ObjectField<AActor>(Demo.Get(),"DemoHost");
        const auto Pos = Host ? Host->GetActorLocation() : FVector::ZeroVector;
        const int Result = IndexOf(Demo.Get(),"DemoResult");
        const auto* T = GaitMeter::Times;
        const int Foot = IndexOf(Host,"BalanceFoot");
        const int Phase = IndexOf(Host,"BalancePhase");
        auto* Driver = ActorAt(Host,"BodyShiftDrivers",8,Foot);
        Rows += FString::Printf(TEXT("%.6f,%.7f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%.7f,%.7f,%.7f,%d,%d,%d,%d,%d,%d\n"),
            World->GetTimeSeconds(),Dt,Ms,T[0],T[1],T[2],T[3],IndexOf(Demo.Get(),"DemoPhase"),Result,
            IndexOf(Host,"GaitResult"),Flag(Host,"TwinActive"),Flag(Host,"TwinExecuting"),IndexOf(Host,"TwinIndex"),
            IndexOf(Host,"BalanceCursor"),IndexOf(Host,"WalkCompleted"),Pos.X,Pos.Y,Pos.Z,
            Phase,Foot,Phase==3 ? IndexOf(Driver,"FootStepCursor") : -1,IndexOf(Host,"ForecastHits"),
            IndexOf(Host,"GaitCommandSerial"),IndexOf(Driver,"JoinStart"));
        if ((Host && (Result<0 || Result==2)) || World->GetTimeSeconds()>180)
        {
            FFileHelper::SaveStringToFile(Rows,*(FPaths::ProjectSavedDir()/TEXT("GaitProfile_")+FGuid::NewGuid().ToString()+TEXT(".csv")),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
            FPlatformMisc::RequestExit(false);
        }
    }
}
}

void RegisterGaitClock() { TickHandle = FWorldDelegates::OnWorldPostActorTick.AddStatic(TickGaits); }
void UnregisterGaitClock()
{
    FWorldDelegates::OnWorldPostActorTick.Remove(TickHandle);
    Clocks.Empty();
}

bool UBeholderGaitMathLibrary::StartGaitClock(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body) || !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() ||
        !Flag(Body,"GaitActive") || !Field<FIntProperty>(Body,"GaitCommandSerial")) return false;
    for (FName Name : {FName("PumpGait"), FName("PumpWalk"), FName("PumpWalkPlanA"),
        FName("PumpBalancedStep"), FName("PumpTwin"), FName("HaltGait")})
    {
        UFunction* Fn = Body->FindFunction(Name);
        if (!Fn || Fn->NumParms) return false;
    }
    auto Clock = MakeShared<FGaitClock>();
    Clock->Serial = IndexOf(Body,"GaitCommandSerial");
    Clocks.Add(Body,Clock);
    return true;
}

void UBeholderGaitMathLibrary::StopGaitClock(AActor* Body)
{
    if (IsInGameThread() && Body) Clocks.Remove(Body);
}
