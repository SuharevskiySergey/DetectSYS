#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitMeter.h"
#include "GaitDrive.h"
#include "GaitStands.h"
#include "GaitSurface.h"
#include "GaitFilm.h"
#include "Misc/ScopeExit.h"
#include "Misc/FileHelper.h"
#include "Misc/CommandLine.h"
#include "Misc/App.h"
#include "Misc/CoreDelegates.h"
#include "Misc/Paths.h"
#include "Stats/ThreadIdleStats.h"
#include "EngineUtils.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "InputKeyEventArgs.h"
#include "InputCoreTypes.h"
#include "UnrealClient.h"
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

#if !UE_BUILD_SHIPPING
// От конца одного TickGaits до следующего. Включение не требует подробного
// LogTemp: можно отделить работу самой трассировки от задержки кадра.
static TAutoConsoleVariable<float> FrameReport(TEXT("beholder.FrameReportMs"),0.f,
    TEXT("Report intervals between gait ticks at or above this many ms (0 disables)."));
static TAutoConsoleVariable<int32> FrameSeries(TEXT("beholder.FrameSeries"),0,
    TEXT("Buffer up to 131072 consecutive gait frame measurements; write CSV at world teardown."));
struct FFrameReport
{
    FDelegateHandle BeginHandle,EndHandle,StartHandle,DoneHandle,GCStartHandle,GCStopHandle,FlushHandle;
    TWeakObjectPtr<UWorld> LastWorld;
    double Last=0.,Begin=0.,End=0.,Start=0.,Done=0.,GCStart=0.,GC=0.;
    uint64 Frame=0,Tick=0;
    uint32 StartWaits=0;
    struct FRow
    {
        uint64 Number,Tick;
        double World,Interval,WorldTail,FrameTail,Boundary,PreWorld,Actors,Drive,GC;
        double Surface,Choice,Forecast,Handoff,Idle,ActorWait;
    };
    TArray<FRow> Rows;

    void Flush(UWorld* W)
    {
        if (W!=LastWorld || Rows.IsEmpty()) return;
        FString Text=TEXT("frame,world,interval,worldTail,frameTail,boundary,preWorld,actors,drive,gc,surface,choice,forecast,handoff,idle,actorWait,tick\n");
        Text.Reserve(Rows.Num()*160+128);
        for (const auto& R:Rows)
            Text.Appendf(TEXT("%llu,%.9f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%llu\n"),
                R.Number,R.World,R.Interval,R.WorldTail,R.FrameTail,R.Boundary,R.PreWorld,R.Actors,R.Drive,
                R.GC,R.Surface,R.Choice,R.Forecast,R.Handoff,R.Idle,R.ActorWait,R.Tick);
        const auto Path=FPaths::ProjectSavedDir()/FString::Printf(TEXT("GaitFrames-%s.csv"),*FGuid::NewGuid().ToString());
        if (!FFileHelper::SaveStringToFile(Text,*Path,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
            UE_LOG(LogTemp,Error,TEXT("Gait series write failed: %s"),*Path);
        Rows.Empty();
    }

    void Register()
    {
        BeginHandle=FCoreDelegates::OnBeginFrame.AddLambda([this](){ Begin=FPlatformTime::Seconds(); });
        EndHandle=FCoreDelegates::OnEndFrame.AddLambda([this](){ End=FPlatformTime::Seconds(); });
        StartHandle=FWorldDelegates::OnWorldTickStart.AddLambda([this](UWorld* W,ELevelTick,float)
        {
            if (W!=LastWorld) return;
            Start=FPlatformTime::Seconds();
            StartWaits=UE::Stats::FThreadIdleStats::Get().Waits;
        });
        DoneHandle=FWorldDelegates::OnWorldTickEnd.AddLambda([this](UWorld* W,ELevelTick,float)
        {
            if (W==LastWorld) Done=FPlatformTime::Seconds();
        });
        GCStartHandle=FCoreUObjectDelegates::GetPreGarbageCollectDelegate().AddLambda([this]()
        {
            if (IsInGameThread()) GCStart=FPlatformTime::Seconds();
        });
        GCStopHandle=FCoreUObjectDelegates::GetPostGarbageCollect().AddLambda([this]()
        {
            if (IsInGameThread() && GCStart>0.) { GC+=FPlatformTime::Seconds()-GCStart; GCStart=0.; }
        });
        FlushHandle=FWorldDelegates::OnWorldBeginTearDown.AddRaw(this,&FFrameReport::Flush);
    }
    void Unregister()
    {
        FCoreDelegates::OnBeginFrame.Remove(BeginHandle);
        FCoreDelegates::OnEndFrame.Remove(EndHandle);
        FWorldDelegates::OnWorldTickStart.Remove(StartHandle);
        FWorldDelegates::OnWorldTickEnd.Remove(DoneHandle);
        FCoreUObjectDelegates::GetPreGarbageCollectDelegate().Remove(GCStartHandle);
        FCoreUObjectDelegates::GetPostGarbageCollect().Remove(GCStopHandle);
        FWorldDelegates::OnWorldBeginTearDown.Remove(FlushHandle);
    }
    void Report(UWorld* W,double Entered)
    {
        const double Threshold=FrameReport.GetValueOnGameThread();
        const bool Series=FrameSeries.GetValueOnGameThread()!=0;
        if (!(Threshold>0.) && !Series) { LastWorld.Reset(); Rows.Empty(); return; }
        if (LastWorld!=W) { Rows.Reset(); Tick=0; }
        // В редакторе возможны кадры без тика игрового мира. Считать
        // вызовы до проверки меток: потеря строки останется видна в CSV.
        ++Tick;
        const double Now=FPlatformTime::Seconds();
        const double Interval=1000.*(Now-Last);
        const auto* T=GaitMeter::Times;
        const bool Ordered=LastWorld==W && GFrameCounter>Frame && Last<=Done && Done<=End &&
            End<=Begin && Begin<=Start && Start<=Entered;
        if (Series && LastWorld==W && (!Ordered || GFrameCounter!=Frame+1))
            UE_LOG(LogTemp,Warning,TEXT("Gait series gap %llu -> %llu tick %llu world %.9f interval %.5f ms ordered %d"),
                Frame,GFrameCounter,Tick,W->GetTimeSeconds(),Interval,Ordered);
        if (Ordered && Series && Rows.Num()<131072)
        {
            // Никаких файловых операций на измеряемом кадре. Длительность
            // ожидания события вложена в actors; пауза ограничителя FPS — в preWorld.
            const uint32 Waits=UE::Stats::FThreadIdleStats::Get().Waits;
            Rows.Add(FRow{GFrameCounter,Tick,W->GetTimeSeconds(),Interval,1000.*(Done-Last),1000.*(End-Done),
                1000.*(Begin-End),1000.*(Start-Begin),1000.*(Entered-Start),1000.*(Now-Entered),1000.*GC,
                T[GaitMeter::Surface],T[GaitMeter::Choice],T[GaitMeter::Forecast],T[GaitMeter::Handoff],
                1000.*FApp::GetIdleTime(),Waits>=StartWaits ? FPlatformTime::ToMilliseconds(Waits-StartWaits) : -1.});
        }
        if (Ordered && Threshold>0. && (Interval>=Threshold || T[GaitMeter::Choice]>.1))
            UE_LOG(LogTemp,Display,TEXT("Gait stages %.6f interval %.3f worldTail %.3f frameTail %.3f boundary %.3f preWorld %.3f actors %.3f drive %.3f gc %.3f surface %.3f choice %.3f forecast %.3f"),
                W->GetTimeSeconds(),Interval,1000.*(Done-Last),1000.*(End-Done),1000.*(Begin-End),
                1000.*(Start-Begin),1000.*(Entered-Start),1000.*(Now-Entered),1000.*GC,
                T[GaitMeter::Surface],T[GaitMeter::Choice],T[GaitMeter::Forecast]);
        Last=Now;
        LastWorld=W;
        Frame=GFrameCounter;
        GC=0.;
    }
};
FFrameReport Frames;
#endif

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
    static FString Rows = TEXT("time,dt,clock_ms,plan_ms,sweep_ms,pose_ms,skin_ms,demo,result,gait,pair,executing,index,body,orders,x,y,z,phase,foot,cursor,forecast,serial,join_start,surface,swing,pace,segments,requested,surface_ms\n");
#if !UE_BUILD_SHIPPING
    const double Entered=FPlatformTime::Seconds();
#endif
    GaitDrive::Tick(World,Dt);
    GaitSurface::TickMotions(World,Dt);
    GaitStands::UpdatePlayback(World,Dt);
#if !UE_BUILD_SHIPPING
    Frames.Report(World,Entered);
#endif
    if (GaitMeter::Times[GaitMeter::Surface]>0.)
        UE_LOG(LogTemp,Verbose,TEXT("Gait frame %.6f surface %.5f"),World->GetTimeSeconds(),GaitMeter::Times[GaitMeter::Surface]);
    // Integrate the visual envelope once per frame, even after gait motion stops.
    ON_SCOPE_EXIT { GaitFilm::Tick(World,Dt); };
    if (Clocks.IsEmpty() && !Profile)
    {
        for (double& Value : GaitMeter::Times) Value=0;
        return;
    }
    const double Start = FPlatformTime::Seconds();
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
        auto* Nav=ObjectField<AActor>(Demo.Get(),"DemoNavigator");
        TArray<FVector> Contacts,Normals,Forces;
        int32 Swing,Surface;
        UBeholderGaitMathLibrary::SurfaceContacts(Host,Contacts,Normals,Forces,Swing,Surface);
        Rows += FString::Printf(TEXT("%.6f,%.7f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%.7f,%.7f,%.7f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.4f\n"),
            World->GetTimeSeconds(),Dt,Ms,T[0],T[1],T[2],T[3],IndexOf(Demo.Get(),"DemoPhase"),Result,
            IndexOf(Host,"GaitResult"),Flag(Host,"TwinActive"),Flag(Host,"TwinExecuting"),IndexOf(Host,"TwinIndex"),
            IndexOf(Host,"BalanceCursor"),IndexOf(Host,"WalkCompleted"),Pos.X,Pos.Y,Pos.Z,
            Phase,Foot,Phase==3 ? IndexOf(Driver,"FootStepCursor") : -1,IndexOf(Host,"ForecastHits"),
            IndexOf(Host,"GaitCommandSerial"),IndexOf(Driver,"JoinStart"),
            Surface,Swing,IndexOf(Nav,"ActivePace"),IndexOf(Nav,"CompletedSegments"),IndexOf(Nav,"Pace"),T[GaitMeter::Surface]);
        bool Finished=false;
#if !UE_BUILD_SHIPPING
        // Optional standalone profile: exercise the same player-input path
        // as Ctrl + number row after passing the road's constriction.
        static const bool Keys=FParse::Param(FCommandLine::Get(),TEXT("BeholderProfileKeys"));
        if (Keys && Pos.X>=4700.)
        {
            static double First=World->GetTimeSeconds();
            static int Pressed=-1;
            const double Elapsed=World->GetTimeSeconds()-First;
            const FKey Sequence[]={EKeys::One,EKeys::Two,EKeys::Three,EKeys::Four,EKeys::Zero};
            const int Requested=FMath::Min(4,int(Elapsed/5.));
            auto* PC=World->GetFirstPlayerController();
            if (PC && Requested!=Pressed)
            {
                if (Pressed>=0) PC->InputKey(FInputKeyEventArgs::CreateSimulated(Sequence[Pressed],IE_Released,0.f));
                else PC->InputKey(FInputKeyEventArgs::CreateSimulated(EKeys::LeftControl,IE_Pressed,1.f));
                PC->InputKey(FInputKeyEventArgs::CreateSimulated(Sequence[Requested],IE_Pressed,1.f));
                Pressed=Requested;
            }
            static const bool Capture=FParse::Param(FCommandLine::Get(),TEXT("BeholderProfileHUD"));
            static bool Captured=false;
            if (Capture && !Captured && Elapsed>=24.)
            {
                Captured=true;
                FScreenshotRequest::RequestScreenshot(TEXT("BeholderDriveHUD"),true,true);
            }
            Finished=Elapsed>=(Capture ? 24.5 : 24.);
            if (Finished && PC)
            {
                PC->InputKey(FInputKeyEventArgs::CreateSimulated(Sequence[4],IE_Released,0.f));
                PC->InputKey(FInputKeyEventArgs::CreateSimulated(EKeys::LeftControl,IE_Released,0.f));
            }
        }
#endif
        if (Finished || (Host && (Result<0 || Result==2)) || World->GetTimeSeconds()>180)
        {
            FFileHelper::SaveStringToFile(Rows,*(FPaths::ProjectSavedDir()/TEXT("GaitProfile_")+FGuid::NewGuid().ToString()+TEXT(".csv")),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
            FPlatformMisc::RequestExit(false);
        }
    }
    for (double& Value : GaitMeter::Times) Value=0;
}
}

void RegisterGaitClock()
{
#if !UE_BUILD_SHIPPING
    Frames.Register();
#endif
    TickHandle = FWorldDelegates::OnWorldPostActorTick.AddStatic(TickGaits);
    GaitDrive::Register();
}
void UnregisterGaitClock()
{
#if !UE_BUILD_SHIPPING
    Frames.Unregister();
#endif
    FWorldDelegates::OnWorldPostActorTick.Remove(TickHandle);
    GaitDrive::Unregister();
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
