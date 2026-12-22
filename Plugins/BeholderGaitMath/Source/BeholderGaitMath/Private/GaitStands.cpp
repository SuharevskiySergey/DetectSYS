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
#include "Engine/PointLight.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/TargetPoint.h"
#include "EngineUtils.h"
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
enum class EPhase { Setup, Deploy, Run, Return, Done, Fault };
struct FStand
{
    int Number=0;
    EPhase Phase=EPhase::Setup;
    FVector Origin=FVector(3000.,-4200.,2600.);
    TWeakObjectPtr<AActor> Body,Nav,Goal,Camera,Tile,View,Key,Fill;
    TWeakObjectPtr<ASpectatorPawn> FreeView;
    FTransform OriginalView;
    FRotator OriginalControl;
    TArray<TWeakObjectPtr<AActor>> Actors;
    bool Dropped=false;
    double Seconds=0.,FPS=0.;
    int Contacts=0;
    bool Start(UWorld* W,APlayerController* PC,AActor* Demo);
    bool Request();
    bool Update(APlayerController* PC,float Dt);
    void Close(APlayerController* PC);
};
static TMap<TWeakObjectPtr<UWorld>,FStand> Stands;
static TMap<TWeakObjectPtr<UWorld>,int> Pending;
static FAutoConsoleCommandWithWorldAndArgs Show(TEXT("beholder.Stand"),
    TEXT("5 speed, 6 rhythm, 7 inversion, 8 bridge, 9 loss, 10 roll, 0 return"),
    FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args,UWorld* W)
    {
        int N;
        if (W && W->IsGameWorld() && Args.Num()==1 && LexTryParseString(N,*Args[0]) &&
            (N==0 || (N>=5 && N<=10))) Pending.Add(W,N);
    }));

void Forget(UWorld* W) { Stands.Remove(W); Pending.Remove(W); }
bool OtherBody(AActor* Body)
{
    const auto* S=Stands.Find(Body->GetWorld());
    return S && S->Body!=Body;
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
    auto Plate=[&](FVector Pos,FVector Size,FLinearColor Tint,bool Grip=false,bool Solid=true)
    {
        auto* A=Cast<AStaticMeshActor>(Spawn(AStaticMeshActor::StaticClass(),Pos));
        if (!A) return A;
        auto* Mesh=A->GetStaticMeshComponent();
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->SetStaticMesh(Cube);
        Mesh->SetCollisionProfileName(Solid ? TEXT("BlockAll") : TEXT("NoCollision"));
        Mesh->SetCastShadow(false);
        A->SetActorScale3D(Size/100.);
        if (Grip) Mesh->ComponentTags.Add("BeholderPierce=3");
        if (auto* M=Mesh->CreateDynamicMaterialInstance(0,Paint)) M->SetVectorParameterValue(TEXT("Color"),Tint);
        return A;
    };
    const double Length=Number==10 ? 3000. : Number==5 ? 2000. : Number==6 ? 840. : Number==7 ? -12. : Number==8 ? 360. : 120.;
    if (Number==8)
    {
        Plate({-85,0,-115},{430,540,20},Slate);
        Plate({415,0,-115},{390,540,20},Mint);
    }
    else if (Number==9)
    {
        Plate({-240,0,-115},{120,540,20},Slate);
        Plate({180,0,-115},{480,540,20},Mint);
        // Removable rear tile; a second deck underneath takes the replant.
        Plate({-120,135,-115},{120,270,20},Slate);
        Plate({-120,-135,-125},{120,270,20},Slate);
        Tile=Plate({-120,-135,-110},{120,270,10},Amber);
    }
    else Plate({Length*.5,0,-115},{600+Length,Number==10 ? 960. : 540.,20},Slate);
    if (Number==6)
        for (int I=0;I<3;++I) Plate({300.+145.*I,0,-103},{100,440,4},I==1 ? Amber : Mint);
    if (Number==7)
    {
        Plate({136,0,40},{20,510,490},Mint,true);
        Plate({0,0,217},{600,510,20},Amber,true);
    }
    if (Number==8 || Number==9) Plate({180,0,142},{970,460,20},Mint,true);
    if (Number==10)
    {
        for (int X=0;X<=Length;X+=50)
            Plate({double(X),0,-104.9},{X%100 ? 1. : 3.,920,.1},X<50 || X>=Length-150 ? Amber : Mint,false,false);
        // A fixed centre stripe makes sideways travel visible even when the camera follows.
        Plate({Length*.5,0,-104.8},{Length,4,.1},Amber,false,false);
    }
    // A non-colliding studio back and metre marks separate the silhouette
    // from unrelated level geometry. Never admit them as contact patches.
    const double Back=Number==10 ? 600. : 430.;
    Plate({Length*.5,Back,0},{Length+3600,10,2400},FLinearColor(.055f,.1f,.16f),false,false);
    for (int X=-300;X<=Length+500;X+=100)
        Plate({double(X),Back-6.,0},{2,1,820},Slate,false,false);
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
    Key=Light(FLinearColor(1.f,.93f,.83f),16000.f);
    Fill=Light(FLinearColor(.51f,.8f,1.f),9000.f);
    Body=Spawn(Original->GetClass(),FVector::ZeroVector,.25);
    Nav=Spawn(Navigator->GetClass(),{0,0,400});
    Goal=Spawn(ATargetPoint::StaticClass(),{Length,0,Number==7 ? 80. : 0.});
    Camera=Spawn(ACameraActor::StaticClass(),{-120,-540,70});
    if (!Body.IsValid() || !Goal.IsValid() || !Camera.IsValid() || !Nav.IsValid()) return false;
    CastChecked<ACameraActor>(Camera.Get())->GetCameraComponent()->bConstrainAspectRatio=false;
    Body->Tags.Add("BeholderStand");
    Nav->Tags.Add("BeholderStand");
    if (Number==7)
    {
        Goal->Tags.Add("BeholderSurface");
        Goal->SetActorRotation(FRotator(180,0,0));
    }
    if (Number==8 || Number==9) Goal->Tags.Add("BeholderAssist");
    if (Number==10) Body->Tags.Add("BeholderRollStand");
    if (auto* Pace=Field<FIntProperty>(Nav.Get(),"Pace")) Pace->SetPropertyValue_InContainer(Nav.Get(),Number==5 ? 4 : 0);
    PC->SetViewTarget(Camera.Get());
    GaitDrive::Track(Nav.Get(),Body.Get());
    return true;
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
    Nav->ProcessEvent(Fn,Data);
    return Flag(Nav.Get(),"Active");
}

bool FStand::Update(APlayerController* PC,float Dt)
{
    if (!Body.IsValid() || !Nav.IsValid() || !Camera.IsValid() || !Goal.IsValid()) return false;
    Seconds+=Dt;
    FPS=FMath::Lerp(FPS,1./Dt,FMath::Min(1.,double(Dt)*4.));
    const auto Focus=Body->GetActorLocation();
    if (Key.IsValid()) Key->SetActorLocation(Focus+FVector(-140,-260,48));
    if (Fill.IsValid()) Fill->SetActorLocation(Focus+FVector(160,155,35));
    auto Offset=Number>=7 ? FVector(-140,-420,35) : FVector(-320,-470,199);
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
    Camera->SetActorLocationAndRotation(Focus+Offset,(-Offset).Rotation());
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
    if (Phase==EPhase::Done) return true;
    if (Phase==EPhase::Setup)
    {
        if (Seconds<.6) return true;
        Phase=EPhase::Deploy;
    }
    if (Phase==EPhase::Deploy)
    {
        const int State=GaitSurface::DeployStand(Goal.Get(),Body.Get());
        if (State<=0) return State==0;
        if (Number!=10)
        {
            Phase=EPhase::Run;
            return Request();
        }
    }
    TArray<int32> Slots;
    TArray<FVector> Tips,Normals,Forces;
    Math::ClawContacts(Body.Get(),Slots,Tips,Normals,Forces);
    Contacts=Slots.Num();
    if (Number==9 && !Dropped && Tile.IsValid() && Contacts==21 && Focus.X>Origin.X+.5)
    {
        Tile->SetActorEnableCollision(false);
        Tile->SetActorLocation(Tile->GetActorLocation()-FVector(0,0,220));
        Dropped=true;
    }
    if (Flag(Nav.Get(),"Active")) return true;
    if (Number!=10 && IndexOf(Nav.Get(),"Result")!=2) return false;
    if (Number==7 && Phase!=EPhase::Return)
    {
        Phase=EPhase::Return;
        Goal->SetActorLocationAndRotation(Origin,FQuat::Identity);
        return Request();
    }
    Phase=EPhase::Done;
    Body->Tags.Add("StandComplete");
    UE_LOG(LogTemp,Display,TEXT("Stand %d finished in %.2f s"),Number,Seconds);
    return true;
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
}

static void Advance(FStand& Stand,APlayerController* PC,float Dt)
{
    if (Stand.Phase==EPhase::Fault || Dt<=0. || Stand.Update(PC,Dt)) return;
    UE_LOG(LogTemp,Warning,TEXT("Stand %d stopped phase %d at %.2f s"),Stand.Number,int(Stand.Phase),Stand.Seconds);
    Stand.Phase=EPhase::Fault;
    if (Stand.Body.IsValid()) Stand.Body->Tags.Add("StandFailed");
}

void Tick(UWorld* W,float Dt)
{
    auto* PC=W->GetFirstPlayerController();
    if (!PC || !PC->IsLocalController() || W->GetNetMode()!=NM_Standalone) return;
    int N=-1;
    Pending.RemoveAndCopyValue(W,N);
    const FKey Keys[]={EKeys::Five,EKeys::Six,EKeys::Seven,EKeys::Eight,EKeys::Nine};
    for (int I=0;I<5;++I) if (PC->WasInputKeyJustPressed(Keys[I])) N=5+I;
    if (PC->WasInputKeyJustPressed(EKeys::R)) N=10;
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
            if (!New.Start(W,PC,*It)) New.Phase=EPhase::Fault;
            break;
        }
    }
    auto* S=Stands.Find(W);
    if (!S || S->Phase==EPhase::Fault) return;
    if (S->Number!=10)
    {
        Advance(*S,PC,Dt);
        return;
    }
    // This hook runs after PostUpdateWork. Publish R in the next timer
    // phase, before the head rigs, so moving mounts and digit bones show
    // the same checked pose. A replaced stand cannot inherit the callback.
    W->GetTimerManager().SetTimerForNextTick(FTimerDelegate::CreateWeakLambda(PC,[PC,Expected=S->Body]()
    {
        auto* World=PC->GetWorld();
        if (!World || World->bIsTearingDown || World->GetFirstPlayerController()!=PC) return;
        auto* Active=Stands.Find(World);
        if (Active && Active->Number==10 && Active->Body==Expected)
            Advance(*Active,PC,World->GetDeltaSeconds());
    }));
}

void Draw(UWorld* W,UCanvas* Canvas)
{
    const auto* S=Stands.Find(W);
    if (!S) return;
    const TCHAR* Names[]={TEXT("Скорость"),TEXT("Ритм ступеней"),TEXT("Пол · стена · потолок · обратно"),
        TEXT("Мост на восьми лапах"),TEXT("Потеря опоры"),TEXT("Качение")};
    const TCHAR* State=S->Phase==EPhase::Done ? TEXT("Финиш") : S->Phase==EPhase::Fault ? TEXT("Остановка") :
        S->Phase==EPhase::Return ? TEXT("Возвращение") : S->Dropped ? TEXT("Плита снята") :
        S->Phase==EPhase::Run ? TEXT("Движение") : TEXT("Расстановка");
    const FString Title=S->Number==10 ?
        FString::Printf(TEXT("R   Качение   |   %s   |   %.0f FPS"),
            S->Phase==EPhase::Deploy ? TEXT("30 м · Разгон и повороты лапами") : State,S->FPS) :
        FString::Printf(TEXT("%d   %s   |   %s   |   %d контактов   |   %.0f FPS"),
            S->Number,Names[S->Number-5],State,S->Contacts,S->FPS);
    Canvas->K2_DrawText(GEngine->GetMediumFont(),Title,{24,24},{1.1,1.1},FLinearColor::White);
    Canvas->K2_DrawText(GEngine->GetSmallFont(),TEXT("5–9  Стенды     R  Качение     C  Камера     Backspace  Арена"),{24,52});
}
}
