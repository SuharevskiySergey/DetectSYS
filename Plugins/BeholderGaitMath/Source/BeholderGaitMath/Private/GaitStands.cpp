#include "GaitStands.h"
#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitCat.h"
#include "GaitDrive.h"
#include "GaitSurface.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Level.h"
#include "Engine/LevelStreamingDynamic.h"
#include "Engine/PointLight.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/TargetPoint.h"
#include "EngineUtils.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpectatorPawn.h"
#include "GameFramework/WorldSettings.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "TimerManager.h"
#include "UObject/StructOnScope.h"

namespace GaitStands
{
using namespace GaitBindings;
using Math=UBeholderGaitMathLibrary;
constexpr int Walk=11;
constexpr int Trip=15,Split=16,Drop=17,Shove=18;
constexpr int Bend=19,Pivot=20,Strafe=21,Vines=22,Showcase=23,Bound=24,RunningBounds=25;
constexpr int Diagonal=26,SideJump=27,BackJump=28,Oblique=29,Curve=30,HighJump=31;
constexpr int NormalJump=32,HighRange=33,RunRange=38;
constexpr int StepJump=43,JumpLevels=44,JumpDistance=45,JumpBars=46,JumpGaps=47;
constexpr int WalkJump=48,TurnJump=49;
constexpr int FastWalk=50,FreePace=51;
static TAutoConsoleVariable<float> JumpFromWalkCm(TEXT("beholder.JumpFromWalkCm"),2.f,
    TEXT("Стенды 48/49: после скольких сантиметров ходьбы запросить прыжок"));
namespace Launch
{
constexpr double Gaps[]={350.,400.,450.,500.,600.};
constexpr int Last=FreePace;
constexpr int Series=3,LongSeries=11;
constexpr double WalkIn=200.;
constexpr double Banks[][2]={{-300.,135.},{285.,490.},{690.,900.},{1150.,1600.}};
constexpr double Levels[]={0.,30.,-15.,15.};
constexpr double Rails[]={225.,600.,1065.};
constexpr double Run=GaitCat::Run*100.,StartZ=GaitCat::Rise*100.-105.;
struct FCourse
{
    double Lip,Gap,Length;
    double Landing() const { return Lip+Gap; }
};
static FCourse Course(int Test)
{
    if (Test==NormalJump) return {175.,150.,410.};
    if (Test==StepJump) return {WalkIn+180.,130.,WalkIn+410.};
    if (Test==WalkJump || Test==TurnJump) return {310.,90.,650.};
    if (Test==JumpDistance || Test==FastWalk || Test==FreePace) return {0.,0.,5000.};
    if (Test>=JumpLevels) return {0.,0.,Run};
    if (Test>=RunRange)
    {
        const double Gap=Gaps[Test-RunRange];
        return {850.,Gap,1000.+Gap};
    }
    if (Test>=HighRange)
    {
        const double Gap=Gaps[Test-HighRange];
        return {150.,Gap,Gap+(Gap>=400. ? 260. : 300.)};
    }
    if (Test==RunningBounds || Test==Curve) return {0.,0.,Run};
    return {150.,300.,600.};
}
}
namespace Reel
{
enum ETake { Turn, Up, Forward, Wall, Ceiling, Redirect };
struct FTake
{
    const TCHAR* Name;
    FVector Destination;
    int Supports;
};
// Относительно стартовой стойки. В первом и последнем опытах это
// первоначальная цель, новую показываем только после смены желания.
static const FTake Takes[]={
    {TEXT("Смена курса на шаге"),{84,0,0},4},
    {TEXT("Прыжок на месте"),{0,0,0},4},
    {TEXT("Прыжок вперёд"),{20,0,0},4},
    {TEXT("Захват стены"),{20,0,70},6},
    {TEXT("Захват потолка"),{0,0,70},8},
    {TEXT("Смена цели в полёте"),{20,0,0},4}};
static_assert(UE_ARRAY_COUNT(Takes)==Redirect+1);
enum class ESpeed { Auto, Slow, Normal };
}
constexpr double LongGapExtra=600.;
constexpr double UnderSheetTravel=120.;
// Distances along the continuous approach, in cm from the single deployment.
// The streamed start marker is the join with the original obstacle course.
namespace Trail
{
constexpr double Straight=2000., Wall=Straight+840., Gap=Wall+360., Loss=Wall+1640.;
// Measured from the start of stand 8 or from Gap on the continuous course.
constexpr double NearLip=130., FarLip=NearLip+610., BridgeExit=FarLip+160.;
static_assert(BridgeExit<Loss-Gap-300.);
constexpr double Block=5300., Sheet=6100., Bank=6800., Join=9600.;
enum class EPart { Speed, Steps, Up, Down, Gate, ApproachGap, Bridge, ApproachTile, Recovery,
    ApproachBlock, Side, Under, BackSide, BackTop, ApproachSheet, Flip, ReturnTop,
    ApproachBank, Pull, Summit, Lower, Exit, Link, Road };

struct FWish
{
    EPart Part;
    FBeholderMotionGoal Goal;
    const TCHAR* Name;
};
}
enum class EPhase { Setup, Deploy, Run, Return, Done, Fault, Loading, UnderSheet, ToRim, PlanJump };

struct FMarker
{
    FVector Center;
    const TCHAR* Name;
};
struct FStand
{
    int Number=0;
    EPhase Phase=EPhase::Setup;
    FVector Origin=FVector(3000.,-4200.,2600.);
    TWeakObjectPtr<AActor> Body,Nav,Goal,Camera,Tile,View,Key,Fill,Opponent;
    TWeakObjectPtr<ULevelStreamingDynamic> Course;
    TWeakObjectPtr<AActor> RoadFinish,Gate,Canopy;
    Trail::EPart Part=Trail::EPart::Speed;
    TArray<Trail::FWish> Wishes;
    TArray<FMarker> Markers;
    int Wish=0,Retries=0;
    double RetryAt=0.;
    double GateTime=0.,RoadEdge=0.;
    TWeakObjectPtr<AActor> PendingDemo;
    TWeakObjectPtr<ASpectatorPawn> FreeView;
    FTransform OriginalView;
    FRotator OriginalControl;
    TOptional<FVector> LastFocus;
    FVector CameraLead=FVector::ZeroVector,CameraFocus=FVector::ZeroVector;
    TArray<TWeakObjectPtr<AActor>> Actors;
    bool Dropped=false;
    double Seconds=0.,FPS=0.;
    int Contacts=0;
    TWeakObjectPtr<AActor> DemoSource;
    Reel::ESpeed Playback=Reel::ESpeed::Normal;
    float OriginalRate=1.f,AppliedRate=1.f;
    double Settled=-1.;
    bool Changed=false,Airborne=false,SeriesOnly=false;
    int Flights=0;
    FVector LiftPoint=FVector::ZeroVector;
    int JumpTest=0;
    bool FromWalk() const { return JumpTest==WalkJump || JumpTest==TurnJump; }
    bool Striding() const { return JumpTest==FastWalk || JumpTest==FreePace; }
    TArray<TWeakObjectPtr<AActor>> JumpDecks;
    int JumpCount() const { return JumpTest==JumpDistance ? Launch::LongSeries : SeriesOnly ? Launch::Series : 1; }
    FBeholderMotionGoal JumpGoal() const;
    double InFlight=0.,LiftSpeed=0.,LastSpeed=0.;
    bool StartBounds();
    bool ContinueBounds();
    void DrawBounds(AHUD& Hud,const UCanvas& Canvas) const;
    FVector TakeStart() const { return Wish==Reel::Turn ? Origin-FVector(0,0,30) : Origin; }
    bool SpawnPair(AActor* Demo);
    bool BeginTake();
    bool ContinueTake();
    void SetPlayback(UWorld* W,float Scale);
    bool LoadCourse(UWorld* W,AActor* Demo);
    bool BindCourse();
    void UnloadCourse();
    bool Start(UWorld* W,APlayerController* PC,AActor* Demo);
    bool Request();
    FBeholderMotionGoal StraightGoal() const;
    bool BuildTrail();
    bool StartWish();
    bool ContinueTrail(float Dt);
    void BuildMarkers();
    void DrawTake(AHUD& Hud,const UCanvas& Canvas) const;
    void DrawWishes(AHUD& Hud,const UCanvas& Canvas,const FString& Title) const;
    bool Update(APlayerController* PC,float Dt);
    void FollowBody(APlayerController* PC,double Dt);
    void Close(APlayerController* PC);
};
static TMap<TWeakObjectPtr<UWorld>,FStand> Stands;
static TMap<TWeakObjectPtr<UWorld>,int> Pending;
static FAutoConsoleCommandWithWorldAndArgs Show(TEXT("beholder.Stand"),
    TEXT("5 speed, 6 rhythm, 7 inversion, 8 bridge, 9 loss, 10 roll, 11 course, 12 corner, 13 underside, 14 mantle, 15 trip, 16 split, 17 drop, 18 shove, 19 bend, 20 pivot, 21 strafe, 22 vines, 23 turns and jumps, 24 horizontal jump, 25 bounds, 26 diagonal, 27 side, 28 back, 29 oblique, 30 curved bounds, 31 obstacle, 32 normal stance, 33-37 raised, 38-42 run-up (350,400,450,500,600 cm), 43 walking start, 44 levels, 45 fifty metres, 46 hurdles, 47 gaps, 48-49 walk-jump-walk, 50 fast walk, 51 adaptive stride, 0 return"),
    FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args,UWorld* W)
    {
        int N;
        if (W && W->IsGameWorld() && Args.Num()==1 && LexTryParseString(N,*Args[0]) &&
            (N==0 || (N>=5 && N<=Launch::Last))) Pending.Add(W,N);
    }));

void Forget(UWorld* W)
{
    if (auto* S=Stands.Find(W)) S->SetPlayback(W,1.f);
    Stands.Remove(W);
    Pending.Remove(W);
}
bool OtherBody(AActor* Body)
{
    const auto* S=Stands.Find(Body->GetWorld());
    return S && S->Body!=Body;
}

bool FStand::LoadCourse(UWorld* W,AActor* Demo)
{
    Phase=EPhase::Loading;
    PendingDemo=Demo;
    bool Loaded=false;
    Course=ULevelStreamingDynamic::LoadLevelInstance(W,TEXT("/Game/BeholderPrototype/Stands/Lvl_BeholderWalk"),
        FVector(0,8192,0),FRotator::ZeroRotator,Loaded);
    return Loaded && Course.IsValid();
}

bool FStand::BindCourse()
{
    // A previous instance may still be unloading after a restart. Only
    // use markers from this instance, never a world-wide tag search.
    auto* Level=Course->GetLoadedLevel();
    if (!Level) return false;
    AActor* StartPoint=nullptr;
    for (AActor* Actor:Level->Actors)
    {
        if (!IsValid(Actor)) continue;
        if (Actor->ActorHasTag("BeholderWalkStart"))
        {
            if (StartPoint) return false;
            StartPoint=Actor;
        }
        if (Actor->ActorHasTag("BeholderWalkFinish"))
        {
            if (RoadFinish.IsValid()) return false;
            RoadFinish=Actor;
        }
    }
    if (!StartPoint || !RoadFinish.IsValid() || StartPoint==RoadFinish.Get()) return false;
    const FVector Join=StartPoint->GetActorLocation();
    Origin=Join-FVector(Trail::Join,0,0);
    // Butt the last deck against the road, without filling the gap or
    // putting a second collider underneath the breakaway tile.
    for (AActor* Actor:Level->Actors)
    {
        if (!IsValid(Actor)) continue;
        FVector Center,Half;
        Actor->GetActorBounds(true,Center,Half);
        if (Half.X<2000. || FMath::Abs(Join.X-Center.X)>=Half.X ||
            FMath::Abs(Join.Y-Center.Y)+150.>=Half.Y || FMath::Abs(Center.Z+Half.Z+105.-Join.Z)>.1) continue;
        RoadEdge=Center.X-Half.X-Origin.X;
        return RoadEdge>Trail::Bank+1400. && RoadEdge<Trail::Join-150.;
    }
    return false;
}

void FStand::UnloadCourse()
{
    if (auto* Stream=Course.Get())
    {
        Stream->SetShouldBeVisible(false);
        Stream->SetShouldBeLoaded(false);
        Stream->SetIsRequestingUnloadAndRemoval(true);
    }
    Course.Reset();
    PendingDemo.Reset();
}

bool FStand::SpawnPair(AActor* Demo)
{
    if (!IsValid(Demo)) return false;
    auto* Original=ObjectField<AActor>(Demo,"DemoHost");
    auto* Navigator=ObjectField<AActor>(Demo,"DemoNavigator");
    if (!Original || !Navigator) return false;
    auto* W=Demo->GetWorld();
    FActorSpawnParameters Params;
    Params.ObjectFlags|=RF_Transient;
    Params.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    const FVector At=Number==Showcase ? TakeStart() : Origin;
    const double Yaw=JumpTest==Diagonal ? 45. : JumpTest==SideJump ? 90. :
        JumpTest==BackJump ? 180. : JumpTest==Oblique ? 23. : 0.;
    Body=W->SpawnActor<AActor>(Original->GetClass(),FTransform(FRotator(0.,Yaw,0.),At,FVector(.25)),Params);
    if (!Body.IsValid()) return false;
    Actors.Add(Body);
    Body->SetActorScale3D(FVector(.25));
    Nav=W->SpawnActor<AActor>(Navigator->GetClass(),FTransform(At+FVector(0,0,400)),Params);
    if (!Nav.IsValid()) return false;
    Actors.Add(Nav);
    Body->Tags.Add("BeholderStand");
    Nav->Tags.Add("BeholderStand");
    // Стенд наследует настройки размещённого Бехолдера.
    if (auto* Angle=Field<FDoubleProperty>(Original,"MaxStepAngle"))
        Angle->SetPropertyValue_InContainer(Body.Get(),Angle->GetPropertyValue_InContainer(Original));
    if (auto* Rate=Field<FDoubleProperty>(Original,"MovementSpeedMultiplier"))
        Rate->SetPropertyValue_InContainer(Body.Get(),Rate->GetPropertyValue_InContainer(Original));
    return true;
}

bool FStand::Start(UWorld* W,APlayerController* PC,AActor* Demo)
{
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube"));
    auto* Paint=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    if (!Cube || !Paint) return false;
    View=PC->GetViewTarget();
    FreeView=Cast<ASpectatorPawn>(PC->GetPawnOrSpectator());
    if (FreeView.IsValid())
    {
        OriginalView=FreeView->GetActorTransform();
        OriginalControl=PC->GetControlRotation();
    }
    FActorSpawnParameters Params;
    Params.ObjectFlags|=RF_Transient;
    Params.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    auto Spawn=[&](UClass* Class,FVector Offset)
    {
        const FTransform Pose(Origin+Offset);
        auto* A=W->SpawnActor<AActor>(Class,Pose,Params);
        if (A) Actors.Add(A);
        return A;
    };
    const FLinearColor Slate(.095f,.17f,.24f),Mint(.035f,.48f,.45f),Amber(1.f,.31f,.025f);
    auto Plate=[&](FVector Pos,FVector Size,FLinearColor Tint,bool Grip=false,bool Solid=true,bool Reinforced=false)
    {
        auto* A=Cast<AStaticMeshActor>(Spawn(AStaticMeshActor::StaticClass(),Pos));
        if (!A) return A;
        auto* Mesh=A->GetStaticMeshComponent();
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->SetStaticMesh(Cube);
        Mesh->SetCollisionProfileName(Solid ? TEXT("BlockAll") : TEXT("NoCollision"));
        Mesh->SetCastShadow(false);
        A->SetActorScale3D(Size/100.);
        // На стендах известен материал. Выбор манёвра делается после
        // проверки всех опор в движении, а не по этому числу.
        if (Grip)
        {
            Mesh->ComponentTags.Add(Reinforced ? TEXT("BeholderPierce=12") : TEXT("BeholderPierce=3"));
            Mesh->GetOwner()->Tags.AddUnique("BeholderKnown");
        }
        if (auto* M=Mesh->CreateDynamicMaterialInstance(0,Paint)) M->SetVectorParameterValue(TEXT("Color"),Tint);
        return A;
    };
    const bool Facing=Number>=Bend && Number<=Strafe;
    const bool Bridge=Number==8 || Number==Vines;
    const double Extra=Number==Vines ? LongGapExtra : 0.;
    const auto Track=Launch::Course(JumpTest);
    const double Length=Number==Bound ? Track.Length : Bridge ? Trail::BridgeExit+Extra : Number>=Trip ? 240. : Number==10 ? 3000. :
        Number==5 ? Trail::Straight : Number==6 ? Trail::Wall-Trail::Straight : Number==7 ? -12. : 120.;
    if (Number==Showcase)
    {
        DemoSource=Demo;
        Playback=Reel::ESpeed::Auto;
        OriginalRate=AppliedRate=W->GetWorldSettings()->TimeDilation;
        if (!Plate({50,0,-145},{900,700,20},Slate)) return false;
        Gate=Plate({182,0,132},{20,500,400},Mint,true);
        Canopy=Plate({0,0,190},{500,500,20},Mint,true);
        if (!Gate.IsValid() || !Canopy.IsValid()) return false;
        for (int X=-300;X<=400;X+=50)
            Plate({double(X),0,-134.9},{X%100 ? 1. : 3.,690,.1},X==0 ? Amber : Mint,false,false);
        Plate({50,0,-134.8},{890,3,.1},Amber,false,false);
    }
    else if (JumpTest==JumpLevels || JumpTest==JumpGaps)
    {
        OriginalRate=AppliedRate=W->GetWorldSettings()->TimeDilation;
        for (int J=0;J<=Launch::Series;++J)
        {
            const auto& Span=Launch::Banks[J];
            const double Z=(JumpTest==JumpLevels ? Launch::Levels[J] : 0.)-105.;
            auto* Deck=Plate({(Span[0]+Span[1])*.5,0,Z-30.},{Span[1]-Span[0],520,60},J%2 ? Mint : Slate);
            if (!Deck) return false;
            JumpDecks.Add(Deck);
            for (double X:{Span[0]+3.,Span[1]-3.}) Plate({X,0,Z+.2},{6,520,.25},Amber,false,false);
        }
    }
    else if (SeriesOnly && !Track.Gap)
    {
        OriginalRate=AppliedRate=W->GetWorldSettings()->TimeDilation;
        Tile=Plate({Length*.5,0,-135.},{Length+600.,JumpTest==Curve ? 760. : 520.,60},Slate);
        if (!Tile.IsValid()) return false;
        for (int I=-2;I<=Length*.01+2;++I)
            Plate({100.*I,0,-104.9},{I%5 ? 2. : 5.,516,.1},I%5 ? Mint : Amber,false,false);
        if (JumpTest==JumpBars)
            for (int J=0;J<Launch::Series;++J)
            {
                const double H=75.+40.*J;
                if (!Plate({Launch::Rails[J],0,H*.5-105.},{20,380,H},Amber)) return false;
            }
    }
    else if (Number==Bound)
    {
        OriginalRate=AppliedRate=W->GetWorldSettings()->TimeDilation;
        // Ровно две коллизии. Линейка за разрывом и краевые полосы
        // не блокируют ни траекторию, ни лучи поиска опор.
        const double Deck=FMath::Max(600.,Track.Lip+300.);
        Tile=Plate({Track.Lip-Deck*.5,0,-135.},{Deck,520,60},Slate);
        Gate=Plate({Track.Landing()+300.,0,-135.},{600,520,60},Mint);
        if (!Tile.IsValid() || !Gate.IsValid()) return false;
        if (JumpTest==StepJump)
            for (int J=0;J<=4;++J) Plate({J*Launch::WalkIn*.25,0,-104.8},{J==4 ? 5. : 2.,516,.2},Mint,false,false);
        if (JumpTest==HighJump && !Plate({300,0,-27.5},{20,380,155},Amber)) return false;
        for (double X:{Track.Lip-3.,Track.Landing()+3.})
            Plate({X,0,-104.8},{6,520,.25},Amber,false,false);
        for (double X=100.;X<Deck;X+=100.)
            Plate({Track.Lip-X,0,-104.9},{2.,516,.1},Mint,false,false);
        for (double X=100.;X<600.;X+=100.)
            Plate({Track.Landing()+X,0,-104.9},{2.,516,.1},Slate,false,false);
        Plate({Track.Lip+Track.Gap*.5,-410,-105},{Track.Gap,2,2},Amber,false,false);
        for (double X=0.;X<Track.Gap;X+=100.)
            Plate({Track.Lip+X,-410,-105},{3,2,26},Amber,false,false);
        Plate({Track.Landing(),-410,-105},{3,2,26},Amber,false,false);
    }
    else if (Facing)
    {
        if (!Plate({0,0,-115},{1200,1200,20},Slate)) return false;
    }
    else if (Bridge)
    {
        if (!Plate({(Trail::NearLip-300.)*.5,0,-115},{Trail::NearLip+300.,540,20},Slate) ||
            !Plate({Trail::FarLip+Extra+195.,0,-115},{390,540,20},Mint)) return false;
    }
    else if (Number==9)
    {
        Plate({-240,0,-115},{120,540,20},Slate);
        Plate({180,0,-115},{480,540,20},Mint);
    }
    else if (Number==Trip || Number==Split)
    {
        // At the cut, either one rear lane or the entire rear bank drops.
        const double Width=Number==Trip ? 270. : 540.,Y=Number==Trip ? 135. : 0.;
        Tile=Plate({-180,Y,-110},{240,Width,10},Amber);
        if (!Tile.IsValid() || !Plate({-180,Y,-125},{240,Width,20},Slate) ||
            !Plate({240,0,-115},{600,540,20},Mint)) return false;
        if (Number==Trip && !Plate({-180,-135,-115},{240,270,20},Mint)) return false;
        if (!Plate({120,0,142},{840,480,20},Mint,true)) return false;
    }
    else if (Number==Drop)
    {
        Tile=Plate({120,0,-110},{840,540,10},Amber);
        if (!Tile.IsValid() || !Plate({120,0,-147},{840,540,20},Mint)) return false;
    }
    else if (Number>Walk && Number<Trip)
    {
        const double Depth=Number==12 ? 340. : 24.;
        if (!Plate({-295,0,-105.-Depth*.5},{900,540,Depth},Slate,true,true,Number==13)) return false;
        if (Number==14 && !Plate({550,0,-75},{790,540,150},Mint,true)) return false;
    }
    else if (Number!=Walk) Plate({Length*.5,0,-115},{600+Length,Number==10 ? 960. : 540.,20},Slate);
    if (Number==6 || Number==Walk)
        for (int I=0;I<3;++I)
            if (!Plate({(Number==Walk ? Trail::Straight : 0.)+300.+145.*I,0,-103},{100,440,4},I==1 ? Amber : Mint))
                return false;
    if (Number==7 || Number==Walk)
    {
        const double X=Number==Walk ? Trail::Wall : 0.;
        Gate=Plate({X+136.,0,40},{20,510,490},Mint,true);
        Canopy=Plate({X,0,217},{600,510,20},Amber,true);
        if (!Gate.IsValid() || !Canopy.IsValid()) return false;
    }
    if (Number==9 || Number==Walk)
    {
        // Removable rear tile; a second deck underneath takes the replant.
        const double X=(Number==Walk ? Trail::Loss : 0.)-120.;
        Tile=Plate({X,-135,-110},{120,270,10},Amber);
        if (!Tile.IsValid() || !Plate({X,135,-115},{120,270,20},Slate) ||
            !Plate({X,-135,-125},{120,270,20},Slate)) return false;
    }
    const FLinearColor Roof=Number==Vines ? FLinearColor(.015f,.125f,.14f) : Mint;
    if (Bridge && !Plate({Length*.5,0,142},{Length+610.,460,20},Roof,true)) return false;
    if (Number==Vines)
    {
        // Неподвижные деления на фасаде потолка. Отметки не дают опор.
        for (int X=0;X<=Length;X+=100)
            Plate({double(X),-231,142},{X%500 ? 3. : 9.,2,20},X%500 ? Mint : Amber,false,false);
    }
    if (Number==9) Plate({180,0,142},{970,460,20},Mint,true);
    if (Number==Walk)
    {
        OriginalRate=AppliedRate=W->GetWorldSettings()->TimeDilation;
        using namespace Trail;
        auto Deck=[&](double Left,double Right,FLinearColor Color)
        {
            return Plate({(Left+Right)*.5,0,-115},{Right-Left,540,20},Color);
        };
        if (!Deck(-300.,Gap+NearLip,Slate) || !Deck(Gap+FarLip,Loss-180.,Mint) ||
            !Deck(Loss-60.,Block-400.,Slate)) return false;
        // Exposed edges run alongside the course so the same animal can
        // walk back up, then continue forward without moving its support.
        if (!Plate({Block,-115,-260},{800,540,310},Amber,true) ||
            !Plate({Sheet,-115,-117},{800,540,24},Mint,true,true,true) ||
            !Plate({Bank-72.5,0,-117},{455,540,24},Slate,true) ||
            !Plate({Bank+310.,0,-65},{310,540,130},Mint,true) ||
            !Plate({Bank+620.,0,-27.5},{310,540,205},Amber,true) ||
            !Plate({Bank+930.,0,-65},{310,540,130},Mint,true)) return false;
        const double Left=Bank+1085.;
        if (!Plate({(Left+RoadEdge)*.5,0,-117},{RoadEdge-Left,540,24},Slate,true)) return false;
        // End the last grip just beyond the replant. Otherwise the split
        // between the deck and road can trigger a new, partial brace.
        // A single ceiling spans the crossing and recovery. Start beyond
        // the lifting gate so it cannot obstruct the preceding climb.
        const double RoofStart=Gap-190.,RoofEnd=Loss+220.;
        if (!Plate({(RoofStart+RoofEnd)*.5,0,142},{RoofEnd-RoofStart,460,20},Mint,true)) return false;
        Goal=Spawn(ATargetPoint::StaticClass(),{Straight,0,0});
    }
    if (Number==10)
    {
        for (int X=0;X<=Length;X+=50)
            Plate({double(X),0,-104.9},{X%100 ? 1. : 3.,920,.1},X<50 || X>=Length-150 ? Amber : Mint,false,false);
        // A fixed centre stripe makes sideways travel visible even when the camera follows.
        Plate({Length*.5,0,-104.8},{Length,4,.1},Amber,false,false);
    }
    // A non-colliding studio back and metre marks separate the silhouette
    // from unrelated level geometry. Never admit them as contact patches.
    AActor* Focus=nullptr;
    if (Facing)
    {
        const FVector Offset=Number==Pivot ? FVector(-320,0,0) : FVector(0,-320,0);
        Goal=Spawn(ATargetPoint::StaticClass(),Offset);
        const FVector Mark=Number==Strafe ? FVector(280,0,0) : Number==Bend ? FVector(0,-500,0) : Offset;
        Focus=Plate(Mark,{24,24,210},Amber,false,false);
        if (!Focus) return false;
        if (Number==Strafe) Opponent=Focus;
        for (int I=-5;I<=5;++I)
            Plate({0,100.*I,-105},{1150,2,.4},Mint,false,false);
        Plate({0,0,-104.6},{6,1150,.4},Mint,false,false);
    }
    else if (Number!=Walk)
    {
        const double Back=Number==10 ? 600. : (Number==12 || Number==13 || Number==Bound) ? -430. : 430.;
        Plate({Length*.5,Back,0},{Length+3600,10,2400},FLinearColor(.055f,.1f,.16f),false,false);
        for (int X=Number==Bound ? -550 : -300;X<=Length+500;X+=100)
            Plate({double(X),Back-FMath::Sign(Back)*6.,0},{2,1,820},Slate,false,false);
        Goal=Spawn(ATargetPoint::StaticClass(),{Length,0,JumpTest==JumpLevels ? Launch::Levels[Launch::Series] :
            Number==7 ? 80. : Number==Drop ? -32. : 0.});
        if (JumpTest==Curve && Goal.IsValid())
        {
            FVector End=Origin;
            for (int J=0;J<Launch::Series;++J) End+=FRotator(0.,8.*J,0.).Vector()*(Length/Launch::Series);
            Goal->SetActorLocation(End);
        }
    }
    auto Light=[&](FLinearColor Color,float Intensity)
    {
        auto* Actor=Cast<APointLight>(Spawn(APointLight::StaticClass(),{0,0,0}));
        if (!Actor) return Actor;
        auto* Lamp=Actor->PointLightComponent.Get();
        Lamp->SetMobility(EComponentMobility::Movable);
        Lamp->SetCastShadows(false);
        Lamp->SetAttenuationRadius(850.f);
        Lamp->SetLightColor(Color);
        Lamp->SetIntensity(Intensity);
        return Actor;
    };
    Key=Light(FLinearColor(1.f,.93f,.83f),Number==Vines ? 7200.f : 16000.f);
    Fill=Light(FLinearColor(.51f,.8f,1.f),Number==Vines ? 4400.f : 9000.f);
    if (Number==Bound && JumpTest!=NormalJump && JumpTest!=StepJump && !FromWalk() && !Striding()) Origin.Z+=Launch::StartZ;
    if (!SpawnPair(Demo)) return false;
    Camera=Spawn(ACameraActor::StaticClass(),{-120,-540,70});
    if (!Goal.IsValid() || !Camera.IsValid()) return false;
    auto* Lens=CastChecked<ACameraActor>(Camera.Get())->GetCameraComponent();
    Lens->bConstrainAspectRatio=false;
    if (Number==12 || Number==13 || Number==Showcase || Number==Bound)
    {
        Lens->SetFieldOfView(70.f);
        Lens->PostProcessSettings.bOverride_AutoExposureBias=true;
        Lens->PostProcessSettings.AutoExposureBias=-1.f;
        if (Number==Bound)
        {
            Lens->PostProcessSettings.bOverride_MotionBlurAmount=true;
            Lens->PostProcessSettings.MotionBlurAmount=0.f;
        }
    }
    if (Number==7)
    {
        Goal->Tags.Add("BeholderSurface");
        Goal->SetActorRotation(FRotator(180,0,0));
    }
    if (Bridge) Goal->Tags.Add("BeholderAssist");
    if (Number>Walk && Number<Trip)
    {
        Goal->Tags.Add("BeholderEdge");
        const FVector Delta=Number==12 ? FVector(260,0,-260) : Number==13 ? FVector(0,0,-234) : FVector(310,0,105);
        Goal->SetActorLocationAndRotation(Origin+Delta,FRotator(Number==12 ? -90. : Number==13 ? 180. : 0.,0,0));
    }
    if (Number==10) Body->Tags.Add("BeholderRollStand");
    if (Striding()) Body->Tags.Add("BeholderStrideStand");
    else if (Number==Bound && !FromWalk()) Body->Tags.Add("BeholderJumpStand");
    if (JumpTest==NormalJump) Body->Tags.Add("BeholderNormalJump");
    if (JumpTest==StepJump) Body->Tags.Add("BeholderWalkingJump");
    if (Number==Walk) Body->Tags.Add("BeholderWalkStand");
    else if (Number!=10 && Number!=Bound) BuildMarkers();
    if (auto* Pace=Field<FIntProperty>(Nav.Get(),"Pace")) Pace->SetPropertyValue_InContainer(Nav.Get(),Number==5 || Number==Walk ? 4 : 0);
    PC->SetViewTarget(Camera.Get());
    GaitDrive::Track(Nav.Get(),Body.Get());
    if (Number==Showcase) return BeginTake();
    if (Facing)
        return Math::SetGaitFacing(Body.Get(),Number==Pivot ? EBeholderFacing::TurnInPlace :
            Number==Bend ? EBeholderFacing::Travel : EBeholderFacing::Combat,Focus);
    return true;
}

void FStand::BuildMarkers()
{
    if (Number==Showcase)
    {
        for (const auto& Take:Reel::Takes) Markers.Add({Origin+Take.Destination,Take.Name});
        Markers[Reel::Turn].Center=TakeStart()+Reel::Takes[Reel::Turn].Destination;
        return;
    }
    // Стенды с навигатором переиспользуют один TargetPoint. Сохраняем
    // последовательность для HUD, не добавляя остановок в маршрут.
    static const TCHAR* const Names[]={
        TEXT("Конец прямой"),TEXT("За ступенями"),TEXT("Потолок"),TEXT("Дальний берег"),
        TEXT("За плиткой"),TEXT("Остановка после качения"),TEXT("Трасса"),
        TEXT("Бок блока"),TEXT("Под плитой"),TEXT("На уступе"),
        TEXT("За местом срыва"),TEXT("За обвалом"),TEXT("На нижней площадке"),TEXT("После толчка"),
        TEXT("После поворота"),TEXT("Разворот на месте"),TEXT("Конец бокового хода"),TEXT("Дальний берег")};
    static_assert(UE_ARRAY_COUNT(Names)==Vines-5+1);
    // При развороте TargetPoint задаёт только направление взгляда.
    const FVector First=Number==Pivot ? Origin : Goal->GetActorLocation();
    Markers.Add({First,Names[Number-5]});
    if (Number==13)
    {
        Markers.Add({First-FVector(UnderSheetTravel,0,0),TEXT("Влево под плитой")});
        Markers.Add({First,TEXT("Обратно к краю")});
    }
    if (Number==7 || (Number>Walk && Number<Trip))
        Markers.Add({Origin,Number==12 || Number==13 ? TEXT("Снова наверху") : TEXT("Обратно на пол")});
}

bool FStand::Request()
{
    const bool Chase=Number==Showcase;
    auto* Fn=Nav->FindFunction(Chase ? TEXT("RequestHunt") : TEXT("RequestNavigate"));
    if (!Fn) return false;
    FStructOnScope Args(Fn);
    auto* Data=Args.GetStructMemory();
    auto* Host=FindFProperty<FObjectPropertyBase>(Fn,"Body");
    auto* Target=FindFProperty<FObjectPropertyBase>(Fn,"Target");
    if (!Host || !Target) return false;
    Host->SetObjectPropertyValue_InContainer(Data,Body.Get());
    Target->SetObjectPropertyValue_InContainer(Data,Goal.Get());
    if (Chase)
    {
        auto* Distance=FindFProperty<FDoubleProperty>(Fn,"Distance");
        auto* Speed=FindFProperty<FIntProperty>(Fn,"SpeedMode");
        if (!Distance || !Speed) return false;
        Distance->SetPropertyValue_InContainer(Data,0.);
        Speed->SetPropertyValue_InContainer(Data,3);
        Nav->ProcessEvent(Fn,Data);
        return Flag(Nav.Get(),"Active") && Flag(Nav.Get(),"Pursuing");
    }
    auto* Step=FindFProperty<FDoubleProperty>(Fn,"StepLimit");
    auto* Lift=FindFProperty<FDoubleProperty>(Fn,"LiftLimit");
    auto* Tolerance=FindFProperty<FDoubleProperty>(Fn,"Tolerance");
    if (!Step || !Lift || !Tolerance) return false;
    Step->SetPropertyValue_InContainer(Data,80.);
    Lift->SetPropertyValue_InContainer(Data,12.);
    Tolerance->SetPropertyValue_InContainer(Data,.1);
    // RequestNavigate initializes Pace to Auto. Keep the selected pace
    // across section boundaries and apply the speed test's initial 4.
    const int Requested=IndexOf(Nav.Get(),"Pace");
    Nav->ProcessEvent(Fn,Data);
    if (!Flag(Nav.Get(),"Active")) return false;
    if (auto* Pace=Field<FIntProperty>(Nav.Get(),"Pace"); Pace && Requested>0)
        Pace->SetPropertyValue_InContainer(Nav.Get(),Requested);
    return true;
}

void FStand::SetPlayback(UWorld* W,float Scale)
{
    if ((Number!=Showcase && Number!=Bound && Number!=Walk) || (Scale==1.f && AppliedRate==OriginalRate)) return;
    auto* Settings=W->GetWorldSettings();
    if (!Settings) return;
    // Умножаем исходный темп мира, а не длительности тактов Бехолдера.
    // Не затирать внешнюю смену slomo при выходе из стенда.
    if (Settings->TimeDilation!=AppliedRate) OriginalRate=AppliedRate=Settings->TimeDilation;
    const float Wanted=OriginalRate*Scale;
    if (Wanted!=AppliedRate) AppliedRate=Settings->SetTimeDilation(Wanted);
}

void UpdatePlayback(UWorld* W,double Dt)
{
    auto* S=Stands.Find(W);
    if (!S || (S->Number!=Showcase && S->Number!=Bound && S->Number!=Walk)) return;
    float Scale=1.f;
    if (S->Phase==EPhase::Run && S->Settled<0. && S->Playback!=Reel::ESpeed::Normal)
    {
        if (S->Playback==Reel::ESpeed::Slow) Scale=.25f;
        if (S->Number==Bound || (S->Number==Showcase && S->Wish!=Reel::Turn))
        {
            // Уже ПОСЛЕ интеграции: следующий кадр должен вместить хотя бы
            // один неделимый интервал. При редких кадрах начать замедление
            // заранее, при частых уменьшить его, не меняя сам план прыжка.
            const double NormalDt=Dt*S->OriginalRate/S->AppliedRate;
            bool NearFlight=false;
            const double Step=GaitSurface::JumpInterval(S->Body.Get(),NormalDt+.12,NearFlight);
            if (S->Number==Showcase && NearFlight) Scale=.1f;
            if (Scale<1.f && NormalDt>0.)
            {
                const float Minimum=.05f*FMath::CeilToInt(20.*Step/NormalDt-1.e-6);
                Scale=FMath::Clamp(Minimum,Scale,1.f);
            }
        }
    }
    S->SetPlayback(W,Scale);
}

bool FStand::BeginTake()
{
    if (!Gate.IsValid() || !Canopy.IsValid()) return false;
    // Менять декорации только между независимыми опытами, до расстановки.
    Gate->SetActorHiddenInGame(Wish!=Reel::Wall);
    Gate->SetActorEnableCollision(Wish==Reel::Wall);
    Canopy->SetActorHiddenInGame(Wish!=Reel::Ceiling);
    Canopy->SetActorEnableCollision(Wish==Reel::Ceiling);
    if (!Goal->SetActorLocation(Markers[Wish].Center)) return false;
    Changed=Airborne=false;
    Settled=-1.;
    Contacts=0;
    LastFocus.Reset();
    Phase=EPhase::Setup;
    RetryAt=Seconds+.6;
    UE_LOG(LogTemp,Display,TEXT("Show take %d: %s at %.3f"),Wish+1,Markers[Wish].Name,Seconds);
    return Wish!=Reel::Turn || Math::SetGaitFacing(Body.Get(),EBeholderFacing::Travel,nullptr);
}

bool FStand::ContinueTake()
{
    auto* Host=Body.Get();
    const auto Motion=Math::GaitMotion(Host);
    const auto Here=Host->GetActorLocation();
    auto& Target=Markers[Wish].Center;
    if (Wish==Reel::Turn)
    {
        if (Flag(Nav.Get(),"Active"))
        {
            if (!Changed && Motion.Velocity.X>.1 && !Math::SwingSlots(Host).IsEmpty())
            {
                // Меняется только цель преследования. Направление и опоры
                // следующего шага выберет навигатор на текущем переносе.
                Target=TakeStart()+FVector(62,10,0);
                if (!Goal->SetActorLocation(Target)) return false;
                Changed=true;
                UE_LOG(LogTemp,Display,TEXT("Show turn at %s velocity %s"),*(Here-TakeStart()).ToString(),*Motion.Velocity.ToString());
            }
            return true;
        }
        if (!Changed || IndexOf(Nav.Get(),"Result")!=2) return false;
    }
    else
    {
        if (Motion.Method!="Jump" || IndexOf(Host,"GaitResult")<0) return false;
        if (Motion.PlantedSlots.IsEmpty())
        {
            Airborne=true;
            if (Wish==Reel::Redirect && !Changed)
            {
                FBeholderMotionGoal Next;
                Next.Center=TakeStart()+FVector(12,6,0);
                Next.Orientation=Host->GetActorRotation();
                Next.Orientation.Yaw+=4.;
                Next.Seconds=1.;
                Next.Jump=true;
                if (!Math::RequestGaitMotion(Host,{Next})) return false;
                Target=Next.Center;
                Changed=true;
                UE_LOG(LogTemp,Display,TEXT("Show redirect in flight at %.6f to %s"),Motion.Elapsed,*Target.ToString());
            }
        }
        if (!Motion.Reached) return true;
        if (!Airborne || (Wish==Reel::Redirect && !Changed)) return false;
    }
    if (!Here.Equals(Target,.11) || Motion.PlantedSlots.Num()!=Reel::Takes[Wish].Supports) return false;
    if (!Motion.Velocity.IsNearlyZero(.001) || !Motion.AngularVelocity.IsNearlyZero(.0001) ||
        Motion.HandVelocities.ContainsByPredicate([](const FVector& V){ return !V.IsNearlyZero(.001); }))
    {
        Settled=-1.;
        return true;
    }
    if (Settled<0.) Settled=Motion.Elapsed;
    if (Motion.Elapsed-Settled<1.) return true;
    UE_LOG(LogTemp,Display,TEXT("Show take %d complete at %.3f on %d supports"),Wish+1,Seconds,Motion.PlantedSlots.Num());
    if (Wish==Reel::Redirect)
    {
        Phase=EPhase::Done;
        Host->Tags.Add("StandComplete");
        UE_LOG(LogTemp,Display,TEXT("Stand %d finished in %.2f s"),Number,Seconds);
        return true;
    }
    // Отдельные опыты, а не перенос позы между несовместимыми опорами.
    // Завершённый экземпляр уходит вместе со своими захватами. Камера,
    // выбор поля и режим просмотра принадлежат всему показу.
    GaitSurface::ForgetStand(Host);
    Nav->Destroy();
    Host->Destroy();
    ++Wish;
    if (!SpawnPair(DemoSource.Get())) return false;
    GaitDrive::Track(Nav.Get(),Body.Get());
    return BeginTake();
}

FBeholderMotionGoal FStand::StraightGoal() const
{
    FBeholderMotionGoal G;
    G.Center=Origin+FVector(Trail::Straight,0.,0.);
    G.Velocity=FVector(20.,0.,0.);
    const int Mode=IndexOf(Nav.Get(),"Pace");
    if (!Mode || Mode>=3)
    {
        G.WalkOnly=Mode==3;
        G.CruiseSpeed=G.WalkOnly ? 200. : 240.;
    }
    G.Stealth=!G.CruiseSpeed;
    G.Seconds=Trail::Straight/GaitDrive::Speeds[4];
    return G;
}

bool FStand::BuildTrail()
{
    using namespace Trail;
    if (!RoadFinish.IsValid() || !Wishes.IsEmpty()) return false;
    FVector Previous=Origin;
    // Здесь заданы состояния корпуса, а не нормали поверхностей. Например,
    // на потолке корпус стоит прямо, а на боковой грани блока перевёрнут.
    auto Add=[&](EPart Section,FVector Offset,const TCHAR* Name,double Through=0.)
    {
        FBeholderMotionGoal G;
        G.Center=Origin+Offset;
        if (Section==EPart::Side || Section==EPart::BackSide) G.Orientation.Roll=180.;
        G.Velocity=FVector(Through,0,0);
        G.AngularVelocity=FVector::ZeroVector;
        G.Seconds=FMath::Max(.1,FVector::Distance(G.Center,Previous)/GaitDrive::Speeds[4]);
        G.Stealth=true;
        Wishes.Add({Section,G,Name});
        Previous=G.Center;
    };
#if WITH_DEV_AUTOMATION_TESTS
    // Две остановки на начальной прямой. Только временная метка финиша
    // копии уровня в PIE; те же RequestSurfaceMotion и проверки прибытия.
    if (RoadFinish->ActorHasTag("BeholderShortTrail"))
    {
        const double X=RoadFinish->GetActorLocation().X-Origin.X;
        if (!(X>2. && X<Straight)) return false;
        Add(EPart::Speed,{X*.5,0,0},TEXT("Промежуточная остановка"));
        Add(EPart::Road,{X,0,0},TEXT("Остановка на опорах"));
        for (const auto& Point:Wishes) Markers.Add({Point.Goal.Center,Point.Name});
        return StartWish();
    }
#endif
    Wishes.Add({EPart::Speed,StraightGoal(),TEXT("Прямая")});
    Previous=Wishes.Last().Goal.Center;
    Add(EPart::Steps,{Wall,0,0},TEXT("За ступенями"));
    Add(EPart::Up,{Wall-12.,0,80},TEXT("Потолок"));
    Add(EPart::Down,{Wall,0,0},TEXT("Пол у ворот"));
    Add(EPart::ApproachGap,{Gap,0,0},TEXT("Ближний берег"));
    Add(EPart::Bridge,{Gap+BridgeExit,0,0},TEXT("Дальний берег"));
    Add(EPart::ApproachTile,{Loss-300.,0,0},TEXT("Перед плиткой"));
    Add(EPart::Recovery,{Loss+120.,0,0},TEXT("За плиткой"));
    Add(EPart::ApproachBlock,{Block,0,0},TEXT("Верх блока"),10.);
    Add(EPart::Side,{Block,260,-260},TEXT("Бок блока"));
    Wishes.Last().Goal.Velocity=FVector(0.,0.,-12.);
    Add(EPart::Under,{Block,0,-520},TEXT("Под блоком"));
    Add(EPart::BackSide,{Block,260,-260},TEXT("Обратно на бок"));
    Wishes.Last().Goal.Velocity=FVector(0.,0.,8.);
    Add(EPart::BackTop,{Block,0,0},TEXT("Обратно наверх"));
    Add(EPart::ApproachSheet,{Sheet,0,0},TEXT("Верх плиты"));
    Add(EPart::Flip,{Sheet,0,-234},TEXT("Под плитой"));
    Add(EPart::ReturnTop,{Sheet,0,0},TEXT("Снова над плитой"));
    Add(EPart::ApproachBank,{Bank,0,0},TEXT("Перед уступами"));
    Add(EPart::Pull,{Bank+310.,0,105},TEXT("Первый уступ"));
    Add(EPart::Summit,{Bank+620.,0,180},TEXT("Вершина"));
    Add(EPart::Lower,{Bank+930.,0,105},TEXT("Нижний уступ"));
    Add(EPart::Exit,{Bank+1240.,0,0},TEXT("После спуска"));
    Add(EPart::Link,{Join,0,0},TEXT("Начало дороги"),20.);
    // Координаты на дороге относительно её входа. Указатель финиша
    // стоит у пола: его XY определяют финиш, Z центра — на высоте ходьбы.
    auto Finish=RoadFinish->GetActorLocation()-Origin;
    if (Finish.X<=Join) return false;
    Finish.Z=0.;
    auto Road=[&](double X,const TCHAR* Name)
    {
        if (Join+X<Finish.X-100.) Add(EPart::Road,{Join+X,0,0},Name,20.);
    };
    Road(1400.,TEXT("За первым подъёмом"));
    Road(3040.,TEXT("После низкого прохода"));
    Road(4110.,TEXT("За обходом стены"));
    Road(11000.,TEXT("После склонов, сфер и труб"));
    Add(EPart::Road,Finish,TEXT("Финиш дороги"));
#if WITH_DEV_AUTOMATION_TESTS
    // Отдельное развёртывание перед спуском, проходом или склоном.
    // С этого места идут обычные желания T, включая проходные скорости.
    if (RoadFinish->ActorHasTag("BeholderLaneProbe"))
    {
        const FVector Start=Body->GetActorLocation();
        const bool Descent=Start.Equals(Origin+FVector(Bank+930.,0,105.),.1);
        if (!Descent && !Start.Equals(Origin+FVector(Join+1058.,0,0),.1) &&
            !Start.Equals(Origin+FVector(Join+3990.,0,0),.1)) return false;
        Wish=Wishes.IndexOfByPredicate([Start,Descent](const FWish& W)
        {
            return W.Part==(Descent ? EPart::Exit : EPart::Road) && W.Goal.Center.X>Start.X;
        });
        if (Wish<0) return false;
    }
#endif
    for (const auto& Point:Wishes) Markers.Add({Point.Goal.Center,Point.Name});
    return StartWish();
}

bool FStand::StartWish()
{
    if (!Wishes.IsValidIndex(Wish) || !RoadFinish.IsValid()) return false;
    const auto& Current=Wishes[Wish];
    Part=Current.Part;
    const auto* Preview=Wishes.IsValidIndex(Wish+1) ? &Wishes[Wish+1].Goal : nullptr;
    if (!Preview) Goal=RoadFinish;
    RetryAt=0.;
    const auto Support=[&](int I)->AActor*
    {
        return !Dropped && Wishes.IsValidIndex(I) && Wishes[I].Part==Trail::EPart::Recovery ? Tile.Get() : nullptr;
    };
    const FVector Exit=Wishes.IsValidIndex(Wish+2) ? Wishes[Wish+2].Goal.Center-Preview->Center : FVector::ZeroVector;
    return GaitSurface::RequestSurfaceMotion(Body.Get(),Nav.Get(),Goal.Get(),Current.Goal,Wish,Preview,
        Support(Wish),Origin+FVector(Trail::Loss+.5,0.,0.),Support(Wish+1),Exit);
}

bool FStand::ContinueTrail(float Dt)
{
    using namespace Trail;
    if (!RoadFinish.IsValid() || !Wishes.IsValidIndex(Wish) ||
        FVector::Dist2D(RoadFinish->GetActorLocation(),Wishes.Last().Goal.Center)>.01) return false;
    if (Part==EPart::Gate)
    {
        if (!Gate.IsValid() || !Canopy.IsValid() || Math::RefreshSurfaceStance(Body.Get())!=1) return false;
        GateTime+=Dt;
        const double Lift=500.*FMath::SmoothStep(0.,1.6,GateTime);
        Gate->SetActorLocation(Origin+FVector(Wall+136.,0,40.+Lift));
        Canopy->SetActorLocation(Origin+FVector(Wall,0,217.+Lift));
        return GateTime<1.8 || StartWish();
    }
    if (RetryAt>0.) return Seconds<RetryAt || StartWish();
    const auto Result=GaitSurface::AdvanceSurfaceMotion(Body.Get(),Nav.Get(),Goal.Get());
    if (Result==GaitSurface::EProgress::Moving) return true;
    if (Result==GaitSurface::EProgress::Failed) return false;
    if (Result==GaitSurface::EProgress::Retry)
    {
        if (Retries>=3) return false;
        RetryAt=Seconds+.25*(1<<Retries);
        UE_LOG(LogTemp,Display,TEXT("Wish %d retry %d at %s"),Wish+1,Retries+1,*Body->GetActorLocation().ToString());
        ++Retries;
        return true;
    }
    if (Part==EPart::Recovery && !Dropped) return false;
    UE_LOG(LogTemp,Display,TEXT("Wish %d/%d reached at %s"),Wish+1,Wishes.Num(),*Body->GetActorLocation().ToString());
    if (Wish+1==Wishes.Num())
    {
        Phase=EPhase::Done;
        Body->Tags.Add("StandComplete");
        UE_LOG(LogTemp,Display,TEXT("Stand %d finished in %.2f s"),Number,Seconds);
        return true;
    }
    ++Wish;
    Retries=0;
    if (Part!=EPart::Down) return StartWish();
    Part=EPart::Gate;
    return Math::GaitMotion(Body.Get()).PlantedSlots.Num()==4;
}

bool FStand::Update(APlayerController* PC,float Dt)
{
    if (Phase==EPhase::Loading)
    {
        // Registration of the road's collision must precede deployment.
        Seconds+=Dt;
        if (!Course.IsValid() || !PendingDemo.IsValid() || Seconds>30. ||
            Course->GetLevelStreamingState()==ELevelStreamingState::FailedToLoad) return false;
        if (!Course->IsLevelVisible()) return true;
        if (!BindCourse() || !Start(PC->GetWorld(),PC,PendingDemo.Get())) return false;
        PendingDemo.Reset();
        Seconds=0.;
        Phase=EPhase::Setup;
    }
    if (!Body.IsValid() || !Nav.IsValid() || !Camera.IsValid() || !Goal.IsValid()) return false;
    Seconds+=Dt;
    FPS=FMath::Lerp(FPS,1./Dt,FMath::Min(1.,double(Dt)*4.));
    const auto Focus=Body->GetActorLocation();
    if (Phase==EPhase::Done) return true;
    if ((Number==Showcase || Number==Bound || Number==Walk) && PC->WasInputKeyJustPressed(EKeys::O))
    {
        // Только на J есть автоматический показ.
        if (Number==Showcase && Playback==Reel::ESpeed::Normal) Playback=Reel::ESpeed::Auto;
        else Playback=Playback==Reel::ESpeed::Slow ? Reel::ESpeed::Normal : Reel::ESpeed::Slow;
    }
    if (Phase==EPhase::Setup)
    {
        if (Seconds<(Number==Showcase ? RetryAt : .6)) return true;
        Phase=EPhase::Deploy;
    }
    if (Phase==EPhase::PlanJump) return StartBounds();
    if (Phase==EPhase::Deploy)
    {
        // Конец качения зависит от отталкивания и торможения, а не от длины дорожки.
        FVector* Finish=nullptr;
        if (Number==10)
        {
            if (Markers.IsEmpty()) BuildMarkers();
            Finish=&Markers[0].Center;
        }
        const int State=GaitSurface::DeployStand(Goal.Get(),Body.Get(),Finish,Number==13 ? Nav.Get() : nullptr);
        if (!State && Number==Bound) GaitSurface::PounceReady(Body.Get(),JumpGoal());
        if (!State && Number==Walk && RoadFinish.IsValid() && Body->GetActorLocation().Equals(Origin,.01) &&
            !RoadFinish->ActorHasTag("BeholderShortTrail") && GaitDrive::PendingFieldOff(Body.Get()))
        {
            const auto G=StraightGoal();
            if (G.CruiseSpeed>0.) GaitSurface::PounceReady(Body.Get(),G);
        }
        if (State<=0) return State==0;
        if (Number!=10)
        {
            Phase=EPhase::Run;
            if (Number==Bound) return StartBounds();
            if (Number==Showcase && Wish!=Reel::Turn)
            {
                FBeholderMotionGoal Jump;
                Jump.Center=Markers[Wish].Center;
                Jump.Orientation=Body->GetActorRotation();
                Jump.Seconds=1.;
                Jump.Jump=true;
                return Math::RequestGaitMotion(Body.Get(),{Jump});
            }
            return Number==Walk ? BuildTrail() : Request();
        }
    }
    TArray<int32> Slots;
    TArray<FVector> Tips,Normals,Forces;
    Math::ClawContacts(Body.Get(),Slots,Tips,Normals,Forces);
    Contacts=Slots.Num();
    if (Number>=Trip && Number<=Shove && !Dropped && Focus.X>Origin.X+.05 && Flag(Nav.Get(),"Active"))
    {
        const auto Swing=Math::SwingSlots(Body.Get());
        if (Number==Shove && Contacts==9)
            Dropped=Math::PushGaitBody(Body.Get(),FVector(0,45,0));
        else if ((Number==Trip && Contacts==9 && Swing.Contains(0) && Slots.Contains(2)) ||
            ((Number==Split || Number==Drop) && Contacts==12 && Swing.IsEmpty()))
        {
            if (!Tile.IsValid()) return false;
            Tile->SetActorEnableCollision(false);
            Tile->SetActorLocation(Tile->GetActorLocation()-FVector(0,0,300));
            Dropped=true;
        }
        if (Dropped) Body->Tags.Add("StandDisturbed");
    }
    const bool LossTest=Number==Walk && Part==Trail::EPart::Recovery;
    const double DropX=Origin.X+(LossTest ? Trail::Loss : 0.);
    if ((Number==9 || LossTest) && !Dropped && Tile.IsValid() && Focus.X>DropX+.5 &&
        Math::GaitMotion(Body.Get()).PlantedSlots.Num()>=4 &&
        Tips.ContainsByPredicate([&](const FVector& Tip)
        {
            return Tip.X>DropX-180. && Tip.X<DropX-60. && Tip.Y<Origin.Y && Tip.Z<Origin.Z-100.;
        }))
    {
        Tile->SetActorEnableCollision(false);
        Tile->SetActorLocation(Tile->GetActorLocation()-FVector(0,0,220));
        Dropped=true;
        Body->Tags.AddUnique("StandDisturbed");
    }
    if (Number==Walk) return ContinueTrail(Dt);
    if (Number==Showcase) return ContinueTake();
    if (Number==Bound) return ContinueBounds();
    if (Number==13)
    {
        if (Phase==EPhase::ToRim && Flag(Nav.Get(),"Active"))
            GaitSurface::PreviewReturn(Body.Get(),Nav.Get(),Goal.Get(),FTransform(FQuat::Identity,Origin,Goal->GetActorScale3D()));
        const auto Motion=Math::GaitMotion(Body.Get());
        // После срыва прежний маршрут отменён. Навигатор сообщает отказ
        // цели, но устойчивый перехват не является отказом стенда.
        if (Motion.Reached && (Motion.Method=="Swing" || Motion.Method=="Damp") &&
            !Motion.PlantedSlots.IsEmpty() && Flag(Body.Get(),"StanceValid"))
        {
            Phase=EPhase::Done;
            Body->Tags.AddUnique("StandCaught");
            return true;
        }
    }
    if (Flag(Nav.Get(),"Active")) return true;
    if ((Number==9 || (Number>=Trip && Number<=Shove)) && !Dropped) return false;
    if (Number!=10 && IndexOf(Nav.Get(),"Result")!=2) return false;
    if (Number==13 && (Phase==EPhase::Run || Phase==EPhase::UnderSheet))
    {
        // Exercise the new supporting face with ordinary surface orders.
        // Keep the measured landing height, including on a thicker sheet.
        Phase=Phase==EPhase::Run ? EPhase::UnderSheet : EPhase::ToRim;
        Goal->Tags.Remove("BeholderEdge");
        Goal->Tags.AddUnique("BeholderSurface");
        FVector At=Goal->GetActorLocation();
        ++Wish;
        At.X=Origin.X-(Phase==EPhase::UnderSheet ? UnderSheetTravel : 0.);
        Markers[Wish].Center=At;
        if (Phase==EPhase::UnderSheet) Markers[Wish+1].Center.Z=At.Z;
        return Goal->SetActorLocation(At) && Request();
    }
    if ((Number==7 || (Number>Walk && Number<Trip)) && Phase!=EPhase::Return)
    {
        if (Number==13)
        {
            Goal->Tags.Remove("BeholderSurface");
            Goal->Tags.AddUnique("BeholderEdge");
        }
        Phase=EPhase::Return;
        ++Wish;
        Goal->SetActorLocationAndRotation(Origin,FQuat::Identity);
        return Request();
    }
    Phase=EPhase::Done;
    Body->Tags.Add("StandComplete");
    UE_LOG(LogTemp,Display,TEXT("Stand %d finished in %.2f s"),Number,Seconds);
    return true;
}

void FStand::FollowBody(APlayerController* PC,double Dt)
{
    const FVector Here=Body->GetActorLocation();
    if (Key.IsValid()) Key->SetActorLocation(Here+FVector(-140,-260,48));
    if (Fill.IsValid()) Fill->SetActorLocation(Here+FVector(160,155,35));
    // Два последовательных фильтра с одинаковой постоянной времени.
    // Точное решение для линейного перемещения между двумя замерами:
    // задержка не зависит от FPS, в том числе при редких тиках редактора.
    if (!LastFocus || FVector::DistSquared(Here,*LastFocus)>FMath::Square(400.))
        CameraFocus=CameraLead=Here;
    else
    {
        constexpr double Tau=.048;
        const FVector Lag=(Here-*LastFocus)*(Tau/Dt);
        const double T=Dt/Tau;
        const double Keep=FMath::Exp(-T);
        const FVector LeadError=CameraLead-*LastFocus+Lag;
        CameraFocus=Here-2.*Lag+Keep*(CameraFocus-*LastFocus+2.*Lag+T*LeadError);
        CameraLead=Here-Lag+Keep*LeadError;
    }
    LastFocus=Here;
    const FVector Focus=CameraFocus;
    auto Offset=Number>=7 ? FVector(-140,-420,35) : FVector(-320,-470,199);
    // Look along the lip from the open side so the block cannot hide
    // the first grip or the rear feet folding under the shell.
    if (Number==12 || Number==13) Offset=FVector(80,535,35);
    if (Number==Trip || Number==Split) Offset=FVector(-260,410,72);
    if (Number==Drop) Offset=FVector(-140,-440,45)+FVector::UpVector*(Origin.Z-Focus.Z);
    if (Number==Shove) Offset=FVector(-465,0,155)+FVector::RightVector*(Origin.Y-Focus.Y);
    if (Number>=Bend && Number<=Strafe)
        Offset=Number==Bend ? FVector(205,-285,388) :
            Number==Pivot ? FVector(40,330,415) : FVector(432,-190,415);
    if (Number==Walk)
    {
        // A side view keeps the feet and the ceiling in frame. Orbit
        // behind the body on the clear link, before the near-side wall.
        const double X=Focus.X-Origin.X;
        const double Side=FMath::SmoothStep(Trail::Straight+450.,Trail::Wall-70.,X);
        const double Edge=FMath::SmoothStep(Trail::Loss+160.,Trail::Block,X)-FMath::SmoothStep(Trail::Sheet,Trail::Bank,X);
        const double Turn=FMath::SmoothStep(Trail::Bank+1240.,Trail::Join,X);
        const double Angle=FMath::Lerp(1.03,1.30,Side)-1.44*Edge-2.33*Turn;
        Offset=FVector(-540.*FMath::Cos(Angle),-540.*FMath::Sin(Angle),224.-184.*Side+184.*Turn-40.*Edge);
    }
    if (Number==10)
    {
        // Show the lateral eye closing, then arc towards the direction
        // of travel in time to see it reopen after braking.
        const double X=Focus.X-Origin.X;
        const double Follow=FMath::SmoothStep(100.,395.,X);
        const double Finish=FMath::SmoothStep(2550.,2880.,X);
        const double Angle=1.04*Finish-.68*Follow*(1.-Finish);
        Offset=FVector(425.*FMath::Sin(Angle),-425.*FMath::Cos(Angle),80.+195.*Follow*(1.-Finish));
    }
    // Горизонт камеры не следует за маятником: видны и перепад, и ход.
    if (Number==Vines) Offset=FVector(-96,-490,-24);
    FVector Frame=Number==Vines ? FVector(Focus.X+32.,Origin.Y,Origin.Z+22.) :
        Opponent.IsValid() ? FMath::Lerp(Focus,Opponent->GetActorLocation(),.42) : Focus;
    if (Number==Showcase)
    {
        // Фиксированный горизонт: высоту прыжка видно по полу и делениям.
        const bool Walking=Wish==Reel::Turn;
        Frame=Origin+(Walking ? FVector(30,5,-54) : FVector(10,0,12));
        Offset=Walking ? FVector(195,-405,410) : FVector(-190,-690,68);
    }
    if (Number==Bound)
    {
        // Кромки неподвижны на экране в течение толчка и приёма.
        const auto Track=Launch::Course(JumpTest);
        const double X=SeriesOnly ? FMath::Clamp(Focus.X-Origin.X+65.,235.,Track.Length-220.) : Track.Length*.5;
        Frame=Origin+FVector(X,0,JumpTest==NormalJump || JumpTest==StepJump || FromWalk() || Striding() ? 20. : -78.);
        if (JumpTest==Curve) Frame.Y=Focus.Y;
        Offset=SeriesOnly ? FVector(80,706,125) : FVector(50,FMath::Max(590.,Track.Length*1.30667),140);
    }
    Camera->SetActorLocationAndRotation(Frame+Offset,(-Offset).Rotation());
    if (PC->WasInputKeyJustPressed(EKeys::C) && FreeView.IsValid() && PC->GetPawnOrSpectator()==FreeView.Get())
    {
        if (PC->GetViewTarget()==Camera.Get())
        {
            FreeView->SetActorLocation(Camera->GetActorLocation());
            PC->SetControlRotation(Camera->GetActorRotation());
            PC->SetViewTarget(FreeView.Get());
        }
        else PC->SetViewTarget(Camera.Get());
    }
}

void FStand::Close(APlayerController* PC)
{
    SetPlayback(PC->GetWorld(),1.f);
    if (FreeView.IsValid() && PC->GetPawnOrSpectator()==FreeView.Get())
    {
        FreeView->SetActorTransform(OriginalView);
        PC->SetControlRotation(OriginalControl);
    }
    if (View.IsValid() && (PC->GetViewTarget()==Camera.Get() || PC->GetViewTarget()==FreeView.Get()))
        PC->SetViewTarget(View.Get());
    if (Nav.IsValid()) Invoke(Nav.Get(),"HaltNavigation");
    if (Goal.IsValid()) Math::EndSurfaceGait(Goal.Get());
    GaitSurface::ForgetStand(Body.Get());
    for (int I=Actors.Num()-1;I>=0;--I) if (Actors[I].IsValid()) Actors[I]->Destroy();
    UnloadCourse();
}

static void Advance(FStand& Stand,APlayerController* PC,float Dt)
{
    if (Stand.Phase==EPhase::Fault || Dt<=0.) return;
    const bool Ok=Stand.Update(PC,Dt);
    if (Stand.Body.IsValid() && Stand.Camera.IsValid()) Stand.FollowBody(PC,Dt);
    if (Ok) return;
    Stand.SetPlayback(PC->GetWorld(),1.f);
    UE_LOG(LogTemp,Warning,TEXT("Stand %d stopped phase %d at %.2f s"),Stand.Number,int(Stand.Phase),Stand.Seconds);
    if (Stand.Phase==EPhase::Loading) Stand.Close(PC);
    Stand.Phase=EPhase::Fault;
    if (Stand.Body.IsValid()) Stand.Body->Tags.Add("StandFailed");
}

void Tick(UWorld* W,float Dt,bool StartShow)
{
    auto* PC=W->GetFirstPlayerController();
    if (!PC || !PC->IsLocalController() || W->GetNetMode()!=NM_Standalone) return;
    int N=-1;
    Pending.RemoveAndCopyValue(W,N);
    // Route each top-row press once. Console stand IDs remain 5..14.
    const bool Ctrl=PC->IsInputKeyDown(EKeys::LeftControl) || PC->IsInputKeyDown(EKeys::RightControl) ||
        PC->WasInputKeyJustPressed(EKeys::LeftControl) || PC->WasInputKeyJustPressed(EKeys::RightControl);
    const FKey Keys[]={EKeys::Zero,EKeys::One,EKeys::Two,EKeys::Three,EKeys::Four,
        EKeys::Five,EKeys::Six,EKeys::Seven,EKeys::Eight,EKeys::Nine};
    for (int Digit=0;Digit<UE_ARRAY_COUNT(Keys);++Digit)
    {
        if (!PC->WasInputKeyJustPressed(Keys[Digit])) continue;
        if (!Ctrl) N=Digit==0 ? 14 : Digit+4;
        else if (Digit<=5) GaitDrive::SelectSpeed(W,Digit);
    }
    if (PC->WasInputKeyJustPressed(EKeys::R)) N=10;
    if (PC->WasInputKeyJustPressed(EKeys::T)) N=Walk;
    if (PC->WasInputKeyJustPressed(EKeys::F)) N=12;
    if (PC->WasInputKeyJustPressed(EKeys::G)) N=13;
    if (PC->WasInputKeyJustPressed(EKeys::Z)) N=Trip;
    if (PC->WasInputKeyJustPressed(EKeys::X)) N=Split;
    if (PC->WasInputKeyJustPressed(EKeys::V)) N=Drop;
    if (PC->WasInputKeyJustPressed(EKeys::B)) N=Shove;
    if (PC->WasInputKeyJustPressed(EKeys::Y)) N=Bend;
    if (PC->WasInputKeyJustPressed(EKeys::U)) N=Pivot;
    if (PC->WasInputKeyJustPressed(EKeys::I)) N=Strafe;
    if (PC->WasInputKeyJustPressed(EKeys::L)) N=Vines;
    const bool Shift=PC->IsInputKeyDown(EKeys::LeftShift) || PC->IsInputKeyDown(EKeys::RightShift) ||
        PC->WasInputKeyJustPressed(EKeys::LeftShift) || PC->WasInputKeyJustPressed(EKeys::RightShift);
    if (PC->WasInputKeyJustPressed(EKeys::P))
        N=Ctrl ? (Shift ? Curve : Diagonal) : Shift ? RunningBounds : Bound;
    if (PC->WasInputKeyJustPressed(EKeys::LeftBracket)) N=Shift ? HighRange : NormalJump;
    if (PC->WasInputKeyJustPressed(EKeys::RightBracket)) N=RunRange+(Shift ? 2 : 3);
    if (PC->WasInputKeyJustPressed(EKeys::Comma)) N=Ctrl ? (Shift ? TurnJump : WalkJump) : Shift ? JumpLevels : StepJump;
    if (PC->WasInputKeyJustPressed(EKeys::Period)) N=Ctrl ? JumpGaps : Shift ? JumpBars : JumpDistance;
    if (PC->WasInputKeyJustPressed(EKeys::Slash)) N=Shift ? FreePace : FastWalk;
    if (StartShow) N=Showcase;
    if (PC->WasInputKeyJustPressed(EKeys::BackSpace)) N=0;
    if (N>=0)
    {
        if (auto* Old=Stands.Find(W)) Old->Close(PC);
        Stands.Remove(W);
        for (TActorIterator<AActor> It(W);It;++It)
        {
            if (It->GetClass()->GetFName()!="BP_BeholderGaitDemo_C") continue;
            if (!N)
            {
                auto* Host=ObjectField<AActor>(*It,"DemoHost");
                if (Host) GaitDrive::Track(ObjectField<AActor>(*It,"DemoNavigator"),Host);
                break;
            }
            auto& New=Stands.Add(W);
            New.JumpTest=N>=Bound ? N : 0;
            New.SeriesOnly=N==RunningBounds || N==Curve || (N>=RunRange && N!=StepJump && !New.FromWalk());
            New.Number=New.JumpTest ? Bound : N;
            if (!(N==Walk ? New.LoadCourse(W,*It) : New.Start(W,PC,*It)))
            {
                New.Close(PC);
                New.Phase=EPhase::Fault;
            }
            break;
        }
    }
    auto* S=Stands.Find(W);
    if (!S || S->Phase==EPhase::Fault) return;
    if (S->Number!=10 && (S->Number!=Walk || !S->Body.IsValid()))
    {
        Advance(*S,PC,Dt);
        return;
    }
    // Для R и T опубликовать позу и сопровождение до обновления камеры
    // и ригов в этом же игровом кадре. Таймер принадлежит ровно одному телу.
    W->GetTimerManager().SetTimerForNextTick(FTimerDelegate::CreateWeakLambda(PC,[PC,Expected=S->Body]()
    {
        auto* World=PC->GetWorld();
        if (!World || World->bIsTearingDown || World->GetFirstPlayerController()!=PC) return;
        if (PC->WasInputKeyJustPressed(EKeys::BackSpace)) return;
        auto* Active=Stands.Find(World);
        if (Active && (Active->Number==10 || Active->Number==Walk) && Expected.IsValid() && Active->Body==Expected)
            Advance(*Active,PC,World->GetDeltaSeconds());
    }));
}

FBeholderMotionGoal FStand::JumpGoal() const
{
    FBeholderMotionGoal Jump;
    if (Striding())
    {
        Jump.Center=Goal->GetActorLocation();
        Jump.WalkOnly=JumpTest==FastWalk;
        Jump.CruiseSpeed=Jump.WalkOnly ? 200. : 240.;
        Jump.Seconds=Launch::Course(JumpTest).Length/Jump.CruiseSpeed;
        return Jump;
    }
    Jump.Jump=true;
    Jump.Pounce=true;
    Jump.Seconds=1.;
    Jump.Orientation=Body->GetActorRotation();
    if (JumpTest==Oblique) Jump.Orientation.Yaw+=12.;
    Jump.Bounds=JumpCount();
    if (JumpTest==StepJump) Jump.WalkApproach=Launch::WalkIn;
    if (FromWalk())
    {
        Jump.WalkAfter=140.;
        Jump.FlightDirections.Add(FVector::ForwardVector);
        Jump.Orientation=FRotator::ZeroRotator;
    }
    const auto Track=Launch::Course(JumpTest);
    if (SeriesOnly) Jump.LastFlightDistance=Track.Gap;
    else Jump.FlightDistance=Track.Gap;
    if (JumpTest==Curve)
        for (int J=0;J<Launch::Series;++J) Jump.FlightDirections.Add(FRotator(0.,8.*J,0.).Vector());
    Jump.Center=Goal->GetActorLocation();
    return Jump;
}

bool FStand::StartBounds()
{
    if (Phase!=EPhase::PlanJump && !Math::SuppressTelekinesis(Body.Get(),true)) return false;
    const auto Jump=JumpGoal();
    if (!GaitSurface::PounceReady(Body.Get(),Jump))
    {
        Phase=EPhase::PlanJump;
        return true;
    }
    Phase=EPhase::Run;
    if (FromWalk())
    {
        FBeholderMotionGoal Approach;
        Approach.Seconds=1.;
        Approach.Stealth=true;
        Approach.Center=Origin+FVector(115.,0.,0.);
        Approach.Orientation=FRotator(0.,JumpTest==TurnJump ? 8. : 0.,0.);
        if (!GaitSurface::PounceFromWalkReady(Body.Get(),Approach,Jump,
            Origin+FVector(JumpFromWalkCm.GetValueOnGameThread(),0.,0.),FVector::ForwardVector))
        {
            Phase=EPhase::PlanJump;
            return true;
        }
        return Math::RequestGaitMotion(Body.Get(),{Approach});
    }
    if (Math::RequestGaitMotion(Body.Get(),{Jump})) return true;
    Phase=EPhase::Done;
    Body->Tags.AddUnique("BoundRefused");
    UE_LOG(LogTemp,Display,TEXT("Bound refused before takeoff, series %d"),SeriesOnly);
    return true;
}

bool FStand::ContinueBounds()
{
    const auto State=Math::GaitMotion(Body.Get());
    if (!State.Suppressed || State.FieldSpent || IndexOf(Body.Get(),"GaitResult")<0) return false;
    if (Striding())
    {
        const int Held=State.PlantedSlots.Num();
        if (State.Method!="Walk" && State.Method!="FastWalk" && State.Method!="Trot" &&
            State.Method!="Run" && State.Method!="Gallop")
        {
            Body->Tags.AddUnique("BoundInterrupted");
            Phase=EPhase::Done;
            return true;
        }
        if ((JumpTest==FastWalk && Held<2) || State.PlantedSlots.ContainsByPredicate([](int K){return K&1;}))
            return false;
        if (!Airborne && !Held) ++Flights;
        Airborne=!Held;
        if (!State.Reached) return true;
        if (Held!=4 || !GaitSurface::PlantedOn(Body.Get(),Tile.Get()) || !Flag(Body.Get(),"StanceValid") ||
            !Body->GetActorLocation().Equals(Goal->GetActorLocation(),.01) ||
            !State.Velocity.IsNearlyZero(.001) || !State.AngularVelocity.IsNearlyZero(.0001)) return false;
        Body->Tags.AddUnique("StandComplete");
        Phase=EPhase::Done;
        return true;
    }
    if (FromWalk() && State.Method=="Walk")
    {
        const double At=Body->GetActorLocation().X-Origin.X;
        if (!Changed && At>JumpFromWalkCm.GetValueOnGameThread() && State.Velocity.X>1.)
        {
            const auto Swing=Math::SwingSlots(Body.Get());
            if (Swing.Num()>1 || Swing.Num()+State.PlantedSlots.Num()!=4) return false;
            const auto Pose=Body->GetActorTransform();
            const auto Before=FPlatformTime::Seconds();
            Changed=Math::RequestGaitMotion(Body.Get(),{JumpGoal()});
            const auto After=Math::GaitMotion(Body.Get());
            UE_LOG(LogTemp,Display,TEXT("Bound live swing %d speed %.8f spin %.8f accepted %d compute %.6f"),
                Swing.Num() ? Swing[0] : -1,State.Velocity.X,State.AngularVelocity.Size(),Changed,FPlatformTime::Seconds()-Before);
            UE_LOG(LogTemp,Display,TEXT("Bound command at %.9f cm threshold %.6f"),At,JumpFromWalkCm.GetValueOnGameThread());
            UE_LOG(LogTemp,Display,TEXT("Bound handover %.12f system %.12f %.12f %.12f wrist %.9f"),
                State.Elapsed,State.SystemVelocity.X,State.SystemVelocity.Y,State.SystemVelocity.Z,
                Swing.Num() ? State.HandVelocities[Swing[0]].Size() : 0.);
            if (!Changed || After.Method!="Bound" || !Pose.Equals(Body->GetActorTransform(),0.) ||
                State.Elapsed!=After.Elapsed || State.Velocity!=After.Velocity ||
                State.SystemCenter!=After.SystemCenter || State.SystemVelocity!=After.SystemVelocity ||
                Swing!=Math::SwingSlots(Body.Get()) ||
                State.AngularVelocity!=After.AngularVelocity || State.LinearImpulse!=After.LinearImpulse ||
                State.AngularImpulse!=After.AngularImpulse || State.PlantedSlots!=After.PlantedSlots ||
                State.HandVelocities!=After.HandVelocities || State.SocketForces!=After.SocketForces ||
                State.SupportForces!=After.SupportForces) return false;
        }
        if (State.Reached)
        {
            if (!Changed || Flights!=1 || !Body->GetActorLocation().Equals(Goal->GetActorLocation(),.01) ||
                !GaitSurface::PlantedOn(Body.Get(),Gate.Get()) || State.PlantedSlots.Num()!=4 ||
                !State.Velocity.IsNearlyZero(.001) || !State.AngularVelocity.IsNearlyZero(.0001)) return false;
            Phase=EPhase::Done;
            Body->Tags.AddUnique("StandComplete");
        }
        return true;
    }
    if (State.Method!="Bound")
    {
        // Потеря площадки во время полёта передаёт тело восстановлению.
        // Дать ему продолжить движение, не засчитывая посадку.
        if (!Airborne || State.Reached) return false;
        Phase=EPhase::Done;
        Body->Tags.AddUnique("BoundInterrupted");
        return true;
    }
    const double X=Body->GetActorLocation().X-Origin.X;
    const int Count=JumpCount();
    const auto Track=Launch::Course(JumpTest);
    auto Deck=[&](int Flight)
    {
        if (JumpDecks.IsValidIndex(Flight)) return JumpDecks[Flight].Get();
        return Track.Gap && Flight==Count ? Gate.Get() : Tile.Get();
    };
    if (State.PlantedSlots.IsEmpty())
    {
        if (!Airborne)
        {
            if (LiftSpeed<=LastSpeed) return false;
            LastSpeed=LiftSpeed;
        }
        Airborne=true;
        return true;
    }
    if (!Airborne) { LiftPoint=Body->GetActorLocation(); LiftSpeed=State.SystemVelocity.Size2D()*.01; }
    else
    {
        if (State.PlantedSlots.Num()>3 || State.PlantedSlots.ContainsByPredicate([](int I){return (I&1)!=0;}) ||
            !GaitSurface::PlantedOn(Body.Get(),Deck(Flights+1))) return false;
        InFlight=(Body->GetActorLocation()-LiftPoint).Size2D();
        if (Flights>=Count || (Flights+1==Count && InFlight+.001<Track.Gap)) return false;
        if (JumpDecks.Num() && InFlight+.001<Launch::Banks[Flights+1][0]-Launch::Banks[Flights][1]) return false;
        Airborne=false;
        ++Flights;
        UE_LOG(LogTemp,Display,TEXT("Bound touch %d at %.4f air %.4f tips %d"),Flights,X,InFlight,3*State.PlantedSlots.Num());
    }
    if (!State.Reached) return true;
    const auto At=Goal->GetActorLocation();
    if (Flights!=Count || !Flag(Body.Get(),"StanceValid") ||
        !GaitSurface::PlantedOn(Body.Get(),Deck(Count)) ||
        State.PlantedSlots.Num()!=4 || !Body->GetActorLocation().Equals(At,.01) ||
        !State.Velocity.IsNearlyZero(.001) || !State.AngularVelocity.IsNearlyZero(.0001)) return false;
    Phase=EPhase::Done;
    Body->Tags.AddUnique(SeriesOnly ? TEXT("BoundSeries") : TEXT("StandComplete"));
    return true;
}

void FStand::DrawBounds(AHUD& Hud,const UCanvas& Canvas) const
{
    if (!Body.IsValid()) return;
    const FLinearColor Grey(.68f,.8f,.95f),Mint(.24f,1.f,.77f),Gold(1.f,.68f,.12f);
    const bool Refused=Body->ActorHasTag("BoundRefused");
    const bool Interrupted=Phase==EPhase::Fault || Body->ActorHasTag("BoundInterrupted");
    // Низкая полоса над траекторией: в высокой стойке шар проходит
    // через левую половину экрана и не должен уходить за показания.
    const float W=FMath::Clamp((Canvas.SizeX-72.f)*.5f,1.f,362.f);
    Hud.DrawRect(FLinearColor(.008f,.016f,.032f,.9f),12,10,W*2.f+48.f,75);
    auto Line=[&](const FString& Text,float Y,FLinearColor Ink,bool Right=false)
    {
        auto* Font=GEngine->GetMediumFont();
        float Width,Height;
        Hud.GetTextSize(Text,Width,Height,Font);
        Hud.DrawText(Text,Ink,Right ? 48.f+W : 24.f,Y,Font,W/FMath::Max(W,Width));
    };
    const auto Track=Launch::Course(JumpTest);
    if (Striding())
    {
        const auto S=Math::GaitMotion(Body.Get());
        const TCHAR* Pace=GaitDrive::PaceName(S.Method);
        Line(JumpTest==FastWalk ? TEXT("/    Ходьба    /    50 м") : TEXT("Shift+/    Смена походки    /    50 м"),16,Grey);
        Line(Refused ? TEXT("Нет безопасного прохода") : Interrupted ? TEXT("Проход прерван") :
            Phase==EPhase::PlanJump ? TEXT("Расчёт шагов и торможения") : Phase==EPhase::Done ? TEXT("Финиш") :
            *FString::Printf(TEXT("%s    |    %.2f м/с"),Pace ? Pace : TEXT("Шаг"),S.SystemVelocity.X*.01),38,Refused || Interrupted ? Gold : Mint);
        Line(FString::Printf(TEXT("%.1f м    |    Опор: %d    |    ×%g"),(Body->GetActorLocation().X-Origin.X)*.01,
            S.PlantedSlots.Num(),AppliedRate/OriginalRate),60,FLinearColor::White);
        Line(TEXT("Без телекинеза    |    O скорость    C камера"),16,Grey,true);
        Line(FString::Printf(TEXT("Сжатие %.1f см    |    запас %.2f кДж"),S.CompressionCm,S.StoredJoules*.001),38,Grey,true);
        Line(FString::Printf(TEXT("Возврат %.2f кДж    |    потери %.2f кДж"),S.ReturnedJoules*.001,S.DissipatedJoules*.001),60,Grey,true);
        return;
    }
    const auto Distance=FString::Printf(TEXT("%s    /    разрыв %.2f м"),
        JumpTest==NormalJump ? TEXT("Со стойки 1,05 м") : SeriesOnly ? TEXT("С разбега") : TEXT("С высокой стойки"),Track.Gap*.01);
    Line(JumpTest==WalkJump ? TEXT("Ctrl+,    Шаг → прыжок → шаг    /    0,90 м") :
        JumpTest==TurnJump ? TEXT("Ctrl+Shift+,    Прыжок с поворота    /    0,90 м") :
        JumpTest==StepJump ? TEXT(",    Шаг → прыжок    /    разрыв 1,30 м") :
        JumpTest==JumpLevels ? TEXT("Shift+,    Площадки    /    0 → +30 → −15 → +15 см") :
        JumpTest==JumpDistance ? TEXT(".    Непрерывные прыжки    /    50 м") :
        JumpTest==JumpBars ? TEXT("Shift+.    Преграды    /    75, 115 и 155 см") :
        JumpTest==JumpGaps ? TEXT("Ctrl+.    Разрывы    /    1,5 → 2 → 2,5 м") :
        JumpTest>=NormalJump ? *Distance : JumpTest==Diagonal ? TEXT("Ctrl+P    Диагональ 2 → 4") :
        JumpTest==Curve ? TEXT("Ctrl+Shift+P    Прыжки по дуге") :
        JumpTest==SideJump ? TEXT("Боковой прыжок") : JumpTest==BackJump ? TEXT("Прыжок назад") :
        JumpTest==Oblique ? TEXT("Косой прыжок с разворотом") : JumpTest==HighJump ? TEXT("Прыжок через преграду") :
        SeriesOnly ? TEXT("Shift+P    Передвижение прыжками") :
        TEXT("P    Горизонтальный прыжок    /    разрыв 3 м"),16,Grey);
    const auto State=Math::GaitMotion(Body.Get());
    Line(Interrupted ? TEXT("Попытка прервана") : Phase==EPhase::PlanJump ? TEXT("Расчёт толчка и посадки") :
        FromWalk() ? (Phase==EPhase::Done ? TEXT("Финиш на 6,50 м") :
        !Changed ? TEXT("Ходьба до смены цели") : State.Method=="Walk" ? TEXT("Ещё 1,40 м шагом") :
        TEXT("Новая цель принята на ходу")) :
        SeriesOnly ? (Refused ? TEXT("Нет безопасной серии") :
        Phase==EPhase::Done ? TEXT("Серия завершена") : JumpTest==JumpDistance ?
        *FString::Printf(TEXT("Пройдено %.1f м из 50"),(Body->GetActorLocation().X-Origin.X)*.01) :
        Track.Gap ? TEXT("Два разгонных прыжка и перелёт") : TEXT("Цель: три прыжка с разгоном")) :
        Refused ? TEXT("Нет безопасной посадки") :
        Phase==EPhase::Done ? TEXT("Посадка на второй плите") : TEXT("Цель: вторая плита"),38,Refused || Interrupted ? Gold : Mint);
    double Ax=0.;
    const auto Along=State.SystemVelocity.Size2D()>.1 ? State.SystemVelocity.GetSafeNormal2D() : FVector::ForwardVector;
    for (auto F:State.SupportForces) Ax+=(F|Along)/GaitDynamics::Mass;
    auto Display=[](double X){ return FMath::Abs(X)<.005 ? 0. : X; };
    Line(FString::Printf(TEXT("По ходу  %.2f м/с    %+.2f м/с²    |    отрыв %.2f м/с"),Display(State.SystemVelocity.Size2D()*.01),Display(Ax),LastSpeed),16,Grey,true);
    Line(FString::Printf(TEXT("Сжатие %.1f см    |    запас %.2f кДж"),State.CompressionCm,State.StoredJoules*.001),38,Grey,true);
    Line(FString::Printf(TEXT("Возврат %.2f кДж    |    потери %.2f кДж"),State.ReturnedJoules*.001,State.DissipatedJoules*.001),60,Grey,true);
    Line(FString::Printf(TEXT("%d/%d   ×%g   |   %s"),Flights,JumpCount(),AppliedRate/OriginalRate,
        Refused || Interrupted ? TEXT("Без посадки") : Phase==EPhase::Done ? *FString::Printf(TEXT("Полёт %.2f м"),InFlight*.01) :
        *GaitSurface::Status(Body.Get(),Nav.Get())),60,FLinearColor::White);
}

void FStand::DrawTake(AHUD& Hud,const UCanvas& Canvas) const
{
    if (!Body.IsValid() || !Markers.IsValidIndex(Wish))
    {
        Hud.DrawText(TEXT("J  |  Не удалось открыть показ"),FLinearColor::White,24,24);
        return;
    }
    const FLinearColor Panel(.008f,.016f,.032f,.88f),Mint(.28f,1.f,.76f),Grey(.58f,.73f,.9f),Grid(.09f,.16f,.24f);
    const auto Ink=Phase==EPhase::Done ? Mint : Phase==EPhase::Fault ?
        FLinearColor(1.f,.2f,.12f) : FLinearColor(1.f,.78f,.06f);
    auto* Small=GEngine->GetSmallFont();
    auto* Medium=GEngine->GetMediumFont();
    const auto& Current=Markers[Wish];
    const auto To=Current.Center-TakeStart();
    const auto At=Body->GetActorLocation()-TakeStart();
    const float Span=FMath::Clamp(Canvas.SizeX-48.f,1.f,314.f);
    Hud.DrawRect(Panel,12,12,Span+24,112);
    auto Line=[&](const FString& Text,float Y,FLinearColor Color,bool Bold=false)
    {
        auto* Font=Bold ? Medium : Small;
        float Width,Height;
        const float Scale=Bold ? 1.24f : 1.f;
        Hud.GetTextSize(Text,Width,Height,Font,Scale);
        Hud.DrawText(Text,Color,24,Y,Font,Scale*Span/FMath::Max(Span,Width));
    };
    const auto Speed=Playback==Reel::ESpeed::Auto ? TEXT("Авто") :
        Playback==Reel::ESpeed::Slow ? TEXT("Замедление") : TEXT("Обычная");
    Line(FString::Printf(TEXT("J    Поворот и прыжки    |    %s ×%g"),Speed,AppliedRate/OriginalRate),18,Grey);
    Line(FString::Printf(TEXT("%d/%d    %s"),Wish+1,Markers.Num(),Current.Name),38,Ink,true);
    const float Pitch=(Span+3.f)/Markers.Num();
    for (int I=0;I<Markers.Num();++I)
        Hud.DrawRect(I==Wish ? Ink : I<Wish ? Mint : Grid,24+Pitch*I,64,Pitch-3.f,3);
    const FString Status=Phase==EPhase::Fault ? TEXT("Остановка") : Phase==EPhase::Done ? TEXT("Показ завершён") :
        Phase!=EPhase::Run ? TEXT("Расстановка лап") : Settled>=0. ? TEXT("Удержание опор") :
        GaitSurface::Status(Body.Get(),Nav.Get());
    Line(Status,74,FLinearColor::White);
    Line(FString::Printf(TEXT("%s:  X %+.0f    Y %+.0f    Z %+.0f см"),
        Changed ? TEXT("Новая цель") : TEXT("Цель"),To.X,To.Y,To.Z),96,Changed ? Ink : Grey);

    // Вынести цели за силуэт. Для смены курса важен вид сверху, для
    // остальных прыжков — высота над стартом. Оси в сантиметрах.
    if (Canvas.SizeX<610) return;
    const bool Plan=Wish==Reel::Turn || Wish==Reel::Redirect;
    const float Left=Canvas.SizeX-202.f;
    Hud.DrawRect(Panel,Left,12,190,112);
    Hud.DrawText(Plan ? TEXT("Сверху  ·  X / Y") : TEXT("Сбоку  ·  X / Z"),Grey,Left+10,18,Small);
    Hud.DrawText(Plan ? FString::Printf(TEXT("%.1f°"),Body->GetActorRotation().Yaw) :
        FString::Printf(TEXT("%+.0f см"),At.Z),Mint,Left+126,18,Small);
    const FVector2D Zero(Left+(Plan ? 24. : 72.),Plan ? 98. : 84.);
    const double Scale=Wish==Reel::Turn ? 1.75 : Plan ? 6.6 : .38;
    auto Plot=[&](FVector V)
    {
        return Zero+FVector2D(Scale*V.X,-Scale*(Plan ? V.Y : V.Z));
    };
    Hud.DrawLine(Left+10,Zero.Y,Left+180,Zero.Y,Grid,1);
    Hud.DrawLine(Zero.X,37,Zero.X,115,Grid,1);
    const auto B=Plot(To),P=Plot(At);
    if (Changed)
    {
        const auto A=Plot(Reel::Takes[Wish].Destination);
        Hud.DrawLine(A.X,A.Y,B.X,B.Y,Ink,1.5f);
        Hud.DrawRect(FLinearColor::White,A.X-3,A.Y-3,6,6);
    }
    Hud.DrawLine(Zero.X,Zero.Y,P.X,P.Y,Mint,2);
    Hud.DrawRect(Mint,P.X-3,P.Y-3,6,6);
    for (int X:{-1,1})
        for (int Y:{-1,1}) Hud.DrawLine(B.X+9*X,B.Y,B.X,B.Y+9*Y,Ink,2);
}

void FStand::DrawWishes(AHUD& Hud,const UCanvas& Canvas,const FString& Title) const
{
    // OnHUDPostRender передаёт DebugCanvas. Проецируем и рисуем через
    // игровой HUD, чтобы указатели оставались видны и без отладочного слоя.
    if (!Body.IsValid() || !Markers.IsValidIndex(Wish))
    {
        Hud.DrawText(Title,FLinearColor::White,24,24);
        return;
    }
    const auto& Current=Markers[Wish];
    const FVector Here=Body->GetActorLocation();
    const FLinearColor Passed(.18f,1.f,.46f),Active(1.f,.78f,.06f),Blocked(1.f,.15f,.1f);
    const auto Color=Phase==EPhase::Fault ? Blocked : Body->ActorHasTag("StandCaught") ?
        FLinearColor(1.f,.43f,.08f) : Phase==EPhase::Done ? Passed : Active;
    const auto Retry=Retries ? FString::Printf(TEXT("   |   Повтор %d/3"),Retries) : FString();
    const auto Label=FString::Printf(TEXT("Желание %d/%d   |   %s   |   %.2f м до точки%s"),
        Wish+1,Markers.Num(),Current.Name,FVector::Distance(Here,Current.Center)/100.,*Retry);
    const FLinearColor Panel(.008f,.016f,.032f,.88f);
    auto* Small=GEngine->GetSmallFont();
    auto* Medium=GEngine->GetMediumFont();
    float Width,Height,TitleWidth;
    Hud.GetTextSize(Label,Width,Height,Medium,1.1f);
    Hud.GetTextSize(Title,TitleWidth,Height,Small);
    const float Span=FMath::Min(560.f,FMath::Max(1.f,Canvas.SizeX-48.f));
    // Показывать измеренную походку вместе с целью на игровом HUD.
    // DebugCanvas на части конфигураций не попадает в изображение игры.
    const bool Trail=Number==Walk && Nav.IsValid();
    const float BarY=Trail ? 91.f : 68.f;
    Hud.DrawRect(Panel,12,12,Span+24,BarY);
    Hud.DrawText(Title,{.73f,.83f,.95f},24,18,Small,Span/FMath::Max(Span,TitleWidth));
    Hud.DrawText(Label,Color,24,39,Medium,1.1f*Span/FMath::Max(Span,Width));
    if (Trail)
    {
        const auto Motion=Math::GaitMotion(Body.Get());
        const auto* Pace=GaitDrive::PaceName(Motion.Method);
        FString Info;
        if (Pace && Phase==EPhase::Run && !Motion.Reached && !Motion.SystemVelocity.IsNearlyZero(.001))
        {
            Info=FString::Printf(TEXT("%s   |   %.2f м/с   |   Опор: %d"),
                Pace,Motion.SystemVelocity.Size2D()*.01,Motion.PlantedSlots.Num());
            if (Motion.PlantedSlots.IsEmpty()) Info+=TEXT("   |   Полёт между шагами");
            else
            {
                Info+=TEXT("   |   Лапы:");
                for (int Slot:Motion.PlantedSlots) Info+=FString::Printf(TEXT("  %d"),Slot);
            }
        }
        else Info=GaitSurface::Status(Body.Get(),Nav.Get());
        Hud.GetTextSize(Info,Width,Height,Medium);
        Hud.DrawText(Info,{.46f,1.f,.76f},24,63,Medium,Span/FMath::Max(Span,Width));
    }
    const float Pitch=(Span+2.f)/Markers.Num();
    for (int I=0;I<Markers.Num();++I)
        Hud.DrawRect(I==Wish ? Color : I<Wish ? Passed : FLinearColor(.16f,.23f,.3f),
            24+Pitch*I,BarY,FMath::Max(1.f,Pitch-2.f),4);

    // Небольшой вынос над целью оставляет видимым сам центр корпуса.
    // У соседних проекций (включая путь туда и обратно) приоритет у текущей.
    TArray<FVector2D,TInlineAllocator<8>> Drawn;
    auto Marker=[&](int I)
    {
        if (!Markers.IsValidIndex(I) || FVector::DistSquared(Here,Markers[I].Center)>FMath::Square(2500.)) return;
        const FVector P=Hud.Project(Markers[I].Center);
        if (P.Z<=0. || P.X<20. || P.X>Canvas.SizeX-20. || P.Y<BarY+32. || P.Y>Canvas.SizeY-150.) return;
        const FVector2D At(P.X,FMath::Max(BarY+32.,P.Y-56.));
        if (Drawn.ContainsByPredicate([&](FVector2D Other){return (At-Other).SizeSquared()<36.*36.;})) return;
        Drawn.Add(At);
        const auto Ink=I==Wish ? Color : I<Wish ? Passed : FLinearColor::White;
        const float R=I==Wish ? 14.f : 12.f;
        Hud.DrawLine(At.X,At.Y,P.X,P.Y,Panel,4);
        Hud.DrawLine(At.X,At.Y,P.X,P.Y,Ink,2);
        Hud.DrawRect(Panel,P.X-4,P.Y-4,8,8);
        Hud.DrawRect(Ink,P.X-2,P.Y-2,4,4);
        Hud.DrawRect(Panel,At.X-R-2,At.Y-R-2,2*R+4,2*R+4);
        Hud.DrawRect(Ink,At.X-R,At.Y-R,2*R,2*R);
        const auto NumberText=FString::FromInt(I+1);
        Hud.GetTextSize(NumberText,Width,Height,Small);
        Hud.DrawText(NumberText,FLinearColor::Black,At.X-.5*Width,At.Y-.5*Height,Small);
    };
    Marker(Wish);
    for (int D=1;D<Markers.Num();++D)
    {
        Marker(Wish+D);
        Marker(Wish-D);
    }
}

bool Draw(AHUD* Hud,UCanvas* Canvas)
{
    const auto* S=Stands.Find(Hud->GetWorld());
    if (!S) return false;
    if (S->Number==Bound)
    {
        S->DrawBounds(*Hud,*Canvas);
        return true;
    }
    if (S->Number==Showcase)
    {
        S->DrawTake(*Hud,*Canvas);
        return true;
    }
    const TCHAR* Names[]={TEXT("Скорость"),TEXT("Ритм ступеней"),TEXT("Пол · стена · потолок · обратно"),
        TEXT("По потолку · 6,1 м"),TEXT("Потеря опоры"),TEXT("Качение"),TEXT("Трасса"),
        TEXT("Внешний угол"),TEXT("Тонкая плита · 360°"),TEXT("Подтягивание"),
        TEXT("Срыв во время шага"),TEXT("Обрушение половины пола"),TEXT("Падение и приземление"),TEXT("Боковой толчок"),
        TEXT("Поворот на ходу"),TEXT("Разворот на месте"),TEXT("Боковой ход лицом к цели"),TEXT("Лианы · 12,1 м")};
    static_assert(UE_ARRAY_COUNT(Names)==Vines-5+1);
    const TCHAR* State=S->Phase==EPhase::Loading ? TEXT("Загрузка") :
        S->Phase==EPhase::Done && S->Body.IsValid() && S->Body->ActorHasTag("StandCaught") ? TEXT("Перехват · удержание") :
        S->Phase==EPhase::Done ? TEXT("Финиш") : S->Phase==EPhase::Fault ? TEXT("Остановка") :
        S->Phase==EPhase::Return ? TEXT("Возвращение") :
        S->Phase==EPhase::UnderSheet ? TEXT("По потолку влево") :
        S->Phase==EPhase::ToRim ? TEXT("К краю") :
        S->Dropped && S->Number>=Trip ? (S->Number==Shove ? TEXT("После толчка") :
            S->Contacts==0 ? TEXT("Падение") : S->Contacts<9 ? TEXT("Перехват") : TEXT("После обрушения")) :
        S->Dropped && (S->Number==9 || S->Part==Trail::EPart::Recovery) ? TEXT("Плита снята") :
        S->Phase==EPhase::Run ? TEXT("Движение") : TEXT("Расстановка");
    const TCHAR* Parts[]={TEXT("1/13  Скорость"),TEXT("2/13  Ступени"),TEXT("3/13  Стена и потолок"),
        TEXT("3/13  Спуск"),TEXT("3/13  Ворота"),TEXT("4/13  Подход к разрыву"),TEXT("4/13  По потолку · 6,1 м"),
        TEXT("5/13  Подход к плите"),TEXT("5/13  Потеря опоры"),TEXT("6/13  Подход к ребру"),
        TEXT("6/13  Внешний угол"),TEXT("7/13  Второй угол"),TEXT("8/13  Возврат с нижней грани"),
        TEXT("8/13  Выход наверх"),TEXT("9/13  Тонкая плита"),TEXT("9/13  Захват снизу"),TEXT("9/13  Обратно через край"),
        TEXT("10/13  Подход к уступу"),TEXT("10/13  Подтягивание на 105 см"),TEXT("11/13  Ещё 75 см"),
        TEXT("12/13  Спуск на 75 см"),TEXT("12/13  Спуск на 105 см"),TEXT("13/13  Выход на дорожку"),TEXT("13/13  Полоса препятствий")};
    static_assert(UE_ARRAY_COUNT(Parts)==int(Trail::EPart::Road)+1);
    const TCHAR* Shortcuts[]={TEXT("1"),TEXT("2"),TEXT("3"),TEXT("4"),TEXT("5"),TEXT("6 / R"),TEXT("7 / T"),
        TEXT("8 / F"),TEXT("9 / G"),TEXT("0"),TEXT("Z"),TEXT("X"),TEXT("V"),TEXT("B"),TEXT("Y"),TEXT("U"),TEXT("I"),TEXT("L")};
    static_assert(UE_ARRAY_COUNT(Shortcuts)==UE_ARRAY_COUNT(Names));
    const TCHAR* Shortcut=Shortcuts[S->Number-5];
    const FString Title=S->Number==Walk ?
        FString::Printf(TEXT("%s   %s   |   %s   |   %.1f м   |   ×%g   |   %.0f FPS"),Shortcut,Parts[int(S->Part)],State,
            S->Body.IsValid() ? (S->Body->GetActorLocation().X-S->Origin.X)/100. : 0.,S->AppliedRate/S->OriginalRate,S->FPS) :
        S->Number==10 ?
        FString::Printf(TEXT("%s   Качение   |   %s   |   %.0f FPS"),
            Shortcut,S->Phase==EPhase::Deploy ? TEXT("30 м · Разгон и повороты лапами") : State,S->FPS) :
        FString::Printf(TEXT("%s   %s   |   %s   |   %d контактов   |   %.0f FPS"),
            Shortcut,Names[S->Number-5],State,S->Contacts,S->FPS);
    S->DrawWishes(*Hud,*Canvas,Title);
    if (S->Number==Vines && S->Body.IsValid() && S->Nav.IsValid())
    {
        const auto Phase=GaitSurface::Status(S->Body.Get(),S->Nav.Get());
        auto* Font=GEngine->GetSmallFont();
        const float Span=FMath::Min(560.f,FMath::Max(1.f,Canvas->SizeX-48.f));
        const double Width=Canvas->K2_TextSize(Font,Phase).X;
        Hud->DrawRect({.008f,.016f,.032f,.88f},12,80,Span+24,24);
        Hud->DrawText(Phase,{.46f,1.f,.76f},24,82,Font,Span/FMath::Max(double(Span),Width));
    }
    else if (S->Number!=Walk)
        Hud->DrawText(TEXT("Z  Срыв в шаге     X  Обвал     V  Падение     B  Толчок     Y  Поворот     U  Разворот     I  Бой"),
            FLinearColor::White,24,82,GEngine->GetSmallFont());
    return false;
}
}
