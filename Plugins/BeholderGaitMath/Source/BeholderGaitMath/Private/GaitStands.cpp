#include "GaitStands.h"
#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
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
constexpr int Bend=19,Pivot=20,Strafe=21,Vines=22;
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
enum class EPhase { Setup, Deploy, Run, Return, Done, Fault, Loading, UnderSheet, ToRim };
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
    bool LoadCourse(UWorld* W,AActor* Demo);
    bool BindCourse();
    void UnloadCourse();
    bool Start(UWorld* W,APlayerController* PC,AActor* Demo);
    bool Request();
    bool BuildTrail();
    bool StartWish();
    bool ContinueTrail(float Dt);
    void BuildMarkers();
    void DrawWishes(AHUD& Hud,const UCanvas& Canvas,const FString& Title) const;
    bool Update(APlayerController* PC,float Dt);
    void FollowBody(APlayerController* PC,double Dt);
    void Close(APlayerController* PC);
};
static TMap<TWeakObjectPtr<UWorld>,FStand> Stands;
static TMap<TWeakObjectPtr<UWorld>,int> Pending;
static FAutoConsoleCommandWithWorldAndArgs Show(TEXT("beholder.Stand"),
    TEXT("5 speed, 6 rhythm, 7 inversion, 8 bridge, 9 loss, 10 roll, 11 course, 12 corner, 13 underside, 14 mantle, 15 trip, 16 split, 17 drop, 18 shove, 19 bend, 20 pivot, 21 strafe, 22 vines, 0 return"),
    FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args,UWorld* W)
    {
        int N;
        if (W && W->IsGameWorld() && Args.Num()==1 && LexTryParseString(N,*Args[0]) &&
            (N==0 || (N>=5 && N<=Vines))) Pending.Add(W,N);
    }));

void Forget(UWorld* W) { Stands.Remove(W); Pending.Remove(W); }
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

bool FStand::Start(UWorld* W,APlayerController* PC,AActor* Demo)
{
    auto* Original=ObjectField<AActor>(Demo,"DemoHost");
    auto* Navigator=ObjectField<AActor>(Demo,"DemoNavigator");
    auto* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube"));
    auto* Paint=LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    if (!Original || !Navigator || !Cube || !Paint) return false;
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
    auto Spawn=[&](UClass* Class,FVector Offset,double Scale=1.)
    {
        const FTransform Pose(FQuat::Identity,Origin+Offset,FVector(Scale));
        auto* A=W->SpawnActor<AActor>(Class,Pose,Params);
        if (A)
        {
            Actors.Add(A);
            if (Scale!=1.) A->SetActorScale3D(FVector(Scale));
        }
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
    const double Length=Bridge ? Trail::BridgeExit+Extra : Number>=Trip ? 240. : Number==10 ? 3000. :
        Number==5 ? Trail::Straight : Number==6 ? Trail::Wall-Trail::Straight : Number==7 ? -12. : 120.;
    if (Facing)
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
        const double Back=Number==10 ? 600. : (Number==12 || Number==13) ? -430. : 430.;
        Plate({Length*.5,Back,0},{Length+3600,10,2400},FLinearColor(.055f,.1f,.16f),false,false);
        for (int X=-300;X<=Length+500;X+=100)
            Plate({double(X),Back-FMath::Sign(Back)*6.,0},{2,1,820},Slate,false,false);
        Goal=Spawn(ATargetPoint::StaticClass(),{Length,0,Number==7 ? 80. : Number==Drop ? -32. : 0.});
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
    Body=Spawn(Original->GetClass(),FVector::ZeroVector,.25);
    Nav=Spawn(Navigator->GetClass(),{0,0,400});
    Camera=Spawn(ACameraActor::StaticClass(),{-120,-540,70});
    if (!Body.IsValid() || !Goal.IsValid() || !Camera.IsValid() || !Nav.IsValid()) return false;
    // Stands spawn a fresh body, but use the placed animal's gait setting.
    if (auto* Angle=Field<FDoubleProperty>(Original,"MaxStepAngle"))
        Angle->SetPropertyValue_InContainer(Body.Get(),Angle->GetPropertyValue_InContainer(Original));
    if (auto* Rate=Field<FDoubleProperty>(Original,"MovementSpeedMultiplier"))
        Rate->SetPropertyValue_InContainer(Body.Get(),Rate->GetPropertyValue_InContainer(Original));
    auto* Lens=CastChecked<ACameraActor>(Camera.Get())->GetCameraComponent();
    Lens->bConstrainAspectRatio=false;
    if (Number==12 || Number==13)
    {
        Lens->SetFieldOfView(70.f);
        Lens->PostProcessSettings.bOverride_AutoExposureBias=true;
        Lens->PostProcessSettings.AutoExposureBias=-1.f;
    }
    Body->Tags.Add("BeholderStand");
    Nav->Tags.Add("BeholderStand");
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
    if (Number==Walk) Body->Tags.Add("BeholderWalkStand");
    else if (Number!=10) BuildMarkers();
    if (auto* Pace=Field<FIntProperty>(Nav.Get(),"Pace")) Pace->SetPropertyValue_InContainer(Nav.Get(),Number==5 || Number==Walk ? 4 : 0);
    PC->SetViewTarget(Camera.Get());
    GaitDrive::Track(Nav.Get(),Body.Get());
    if (Facing)
        return Math::SetGaitFacing(Body.Get(),Number==Pivot ? EBeholderFacing::TurnInPlace :
            Number==Bend ? EBeholderFacing::Travel : EBeholderFacing::Combat,Focus);
    return true;
}

void FStand::BuildMarkers()
{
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
    auto* Fn=Nav->FindFunction("RequestNavigate");
    if (!Fn) return false;
    FStructOnScope Args(Fn);
    auto* Data=Args.GetStructMemory();
    auto* Host=FindFProperty<FObjectPropertyBase>(Fn,"Body");
    auto* Target=FindFProperty<FObjectPropertyBase>(Fn,"Target");
    auto* Step=FindFProperty<FDoubleProperty>(Fn,"StepLimit");
    auto* Lift=FindFProperty<FDoubleProperty>(Fn,"LiftLimit");
    auto* Tolerance=FindFProperty<FDoubleProperty>(Fn,"Tolerance");
    if (!Host || !Target || !Step || !Lift || !Tolerance) return false;
    Host->SetObjectPropertyValue_InContainer(Data,Body.Get());
    Target->SetObjectPropertyValue_InContainer(Data,Goal.Get());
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
    Add(EPart::Speed,{Straight,0,0},TEXT("Прямая"),20.);
    Add(EPart::Steps,{Wall,0,0},TEXT("За ступенями"));
    Add(EPart::Up,{Wall-12.,0,80},TEXT("Потолок"));
    Add(EPart::Down,{Wall,0,0},TEXT("Пол у ворот"));
    Add(EPart::ApproachGap,{Gap,0,0},TEXT("Ближний берег"));
    Add(EPart::Bridge,{Gap+BridgeExit,0,0},TEXT("Дальний берег"));
    Add(EPart::ApproachTile,{Loss-300.,0,0},TEXT("Перед плиткой"));
    Add(EPart::Recovery,{Loss+120.,0,0},TEXT("За плиткой"));
    Add(EPart::ApproachBlock,{Block,0,0},TEXT("Верх блока"));
    Add(EPart::Side,{Block,260,-260},TEXT("Бок блока"));
    Add(EPart::Under,{Block,0,-520},TEXT("Под блоком"));
    Add(EPart::BackSide,{Block,260,-260},TEXT("Обратно на бок"));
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
    return GaitSurface::RequestSurfaceMotion(Body.Get(),Nav.Get(),Goal.Get(),Current.Goal,Wish,Preview);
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
    if (Phase==EPhase::Setup)
    {
        if (Seconds<.6) return true;
        Phase=EPhase::Deploy;
    }
    if (Phase==EPhase::Deploy)
    {
        // Конец качения зависит от отталкивания и торможения, а не от длины дорожки.
        FVector* Finish=nullptr;
        if (Number==10)
        {
            if (Markers.IsEmpty()) BuildMarkers();
            Finish=&Markers[0].Center;
        }
        const int State=GaitSurface::DeployStand(Goal.Get(),Body.Get(),Finish);
        if (State<=0) return State==0;
        if (Number!=10)
        {
            Phase=EPhase::Run;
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
    if (Number==13)
    {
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
    const FVector Frame=Number==Vines ? FVector(Focus.X+32.,Origin.Y,Origin.Z+22.) :
        Opponent.IsValid() ? FMath::Lerp(Focus,Opponent->GetActorLocation(),.42) : Focus;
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
    UE_LOG(LogTemp,Warning,TEXT("Stand %d stopped phase %d at %.2f s"),Stand.Number,int(Stand.Phase),Stand.Seconds);
    if (Stand.Phase==EPhase::Loading) Stand.Close(PC);
    Stand.Phase=EPhase::Fault;
    if (Stand.Body.IsValid()) Stand.Body->Tags.Add("StandFailed");
}

void Tick(UWorld* W,float Dt)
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
            New.Number=N;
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
    Hud.DrawRect(Panel,12,12,Span+24,68);
    Hud.DrawText(Title,{.73f,.83f,.95f},24,18,Small,Span/FMath::Max(Span,TitleWidth));
    Hud.DrawText(Label,Color,24,39,Medium,1.1f*Span/FMath::Max(Span,Width));
    const float Pitch=(Span+2.f)/Markers.Num();
    for (int I=0;I<Markers.Num();++I)
        Hud.DrawRect(I==Wish ? Color : I<Wish ? Passed : FLinearColor(.16f,.23f,.3f),
            24+Pitch*I,68,FMath::Max(1.f,Pitch-2.f),4);

    // Небольшой вынос над целью оставляет видимым сам центр корпуса.
    // У соседних проекций (включая путь туда и обратно) приоритет у текущей.
    TArray<FVector2D,TInlineAllocator<8>> Drawn;
    auto Marker=[&](int I)
    {
        if (!Markers.IsValidIndex(I) || FVector::DistSquared(Here,Markers[I].Center)>FMath::Square(2500.)) return;
        const FVector P=Hud.Project(Markers[I].Center);
        if (P.Z<=0. || P.X<20. || P.X>Canvas.SizeX-20. || P.Y<100. || P.Y>Canvas.SizeY-150.) return;
        const FVector2D At(P.X,FMath::Max(100.,P.Y-56.));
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

void Draw(AHUD* Hud,UCanvas* Canvas)
{
    const auto* S=Stands.Find(Hud->GetWorld());
    if (!S) return;
    const TCHAR* Names[]={TEXT("Скорость"),TEXT("Ритм ступеней"),TEXT("Пол · стена · потолок · обратно"),
        TEXT("По потолку · 6,1 м"),TEXT("Потеря опоры"),TEXT("Качение"),TEXT("Трасса"),
        TEXT("Внешний угол"),TEXT("Тонкая плита · 360°"),TEXT("Подтягивание"),
        TEXT("Срыв во время шага"),TEXT("Обрушение половины пола"),TEXT("Падение и приземление"),TEXT("Боковой толчок"),
        TEXT("Поворот на ходу"),TEXT("Разворот на месте"),TEXT("Боковой ход лицом к цели"),TEXT("Лианы · 12,1 м")};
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
        FString::Printf(TEXT("%s   %s   |   %s   |   %.1f м   |   %d контактов   |   %.0f FPS"),Shortcut,Parts[int(S->Part)],State,
            S->Body.IsValid() ? (S->Body->GetActorLocation().X-S->Origin.X)/100. : 0.,S->Contacts,S->FPS) :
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
}
}
