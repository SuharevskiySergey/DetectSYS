#include "BeholderCombatDummy.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Animation/SkeletalMeshActor.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "PhysicsEngine/PhysicsAsset.h"
#include "TimerManager.h"

void UBeholderCombatDummy::AttachInWorld(UWorld* World)
{
    if (!World || !World->IsGameWorld()) return;
    for (TActorIterator<ASkeletalMeshActor> It(World);It;++It)
    {
        if (!It->ActorHasTag("BeholderCombatDummy") || It->FindComponentByClass<UBeholderCombatDummy>()) continue;
        auto* Body=It->GetSkeletalMeshComponent();
        if (!Body || !Body->GetPhysicsAsset() || Body->GetPhysicsAsset()->FindBodyIndex("pelvis")==INDEX_NONE) continue;
        auto* Dummy=NewObject<UBeholderCombatDummy>(*It,NAME_None,RF_Transient);
        Dummy->Mesh=Body;
        Dummy->Home=Body->GetComponentTransform();
        Dummy->RegisterComponent();
        Body->VisibilityBasedAnimTickOption=EVisibilityBasedAnimTickOption::AlwaysTickPoseAndRefreshBones;
        Body->SetCollisionProfileName("Ragdoll");
        Body->SetCollisionResponseToChannel(ECC_Visibility,ECR_Block);
        // ReceiveComponentDamage runs after our delegate and would add
        // the damage type's default impulse a second time.
        Body->bApplyImpulseOnDamage=false;
        It->OnTakePointDamage.AddDynamic(Dummy,&UBeholderCombatDummy::PointDamage);
        It->OnTakeAnyDamage.AddDynamic(Dummy,&UBeholderCombatDummy::AnyDamage);
        AHUD::OnHUDPostRender.AddUObject(Dummy,&UBeholderCombatDummy::Draw);
    }
}

void UBeholderCombatDummy::EndPlay(const EEndPlayReason::Type Reason)
{
    AHUD::OnHUDPostRender.RemoveAll(this);
    GetWorld()->GetTimerManager().ClearTimer(Recovery);
    GetOwner()->OnTakePointDamage.RemoveDynamic(this,&UBeholderCombatDummy::PointDamage);
    GetOwner()->OnTakeAnyDamage.RemoveDynamic(this,&UBeholderCombatDummy::AnyDamage);
    Super::EndPlay(Reason);
}

void UBeholderCombatDummy::PointDamage(AActor* Actor,float Damage,AController* Instigator,FVector Position,
    UPrimitiveComponent* Part,FName Bone,FVector Direction,const UDamageType* Type,AActor* Source)
{
    // AActor broadcasts AnyDamage immediately after the point event.
    bPointPending=true;
    if (Part==Mesh && !Position.ContainsNaN() && !Direction.ContainsNaN())
        Hit(Damage,Bone,Direction,Position);
}

void UBeholderCombatDummy::AnyDamage(AActor* Actor,float Damage,const UDamageType* Type,
    AController* Instigator,AActor* Source)
{
    if (bPointPending) { bPointPending=false; return; }
    const FVector P=Mesh->GetSocketLocation("spine_03");
    Hit(Damage,"spine_03",Source ? P-Source->GetActorLocation() : Home.GetRotation().GetAxisX(),P);
}

void UBeholderCombatDummy::Hit(float Damage,FName Bone,FVector Direction,FVector Position)
{
    if (!(Damage>0.f) || !FMath::IsFinite(Damage) || Health<=0.f) return;
    // Trace bones and simulated bodies need not have identical names.
    const auto* Asset=Mesh->GetPhysicsAsset();
    while (!Bone.IsNone() && Asset->FindBodyIndex(Bone)==INDEX_NONE) Bone=Mesh->GetParentBone(Bone);
    if (Bone.IsNone()) Bone="pelvis";
    const FString Name=Bone.ToString();
    const bool Head=Name.StartsWith("head") || Name.StartsWith("neck");
    const bool Arm=Name.Contains("arm") || Name.StartsWith("hand") || Name.StartsWith("clavicle");
    const bool Leg=Name.StartsWith("thigh") || Name.StartsWith("calf") || Name.StartsWith("foot") || Name.StartsWith("ball");
    LastZone=Head ? "Head" : Arm ? "Arm" : Leg ? "Leg" : "Torso";
    LastBone=Bone;
    LastDamage=FMath::Min(Health,Damage*(Head ? 2.f : Arm ? .65f : Leg ? .8f : 1.f));
    Health-=LastDamage;
    ++Hits;
    const bool Knockdown=Health<=0.f || LastDamage>=250.f;
    if (!bFallen && Knockdown)
    {
        ++Falls;
        bFallen=true;
        Mesh->SetAllBodiesSimulatePhysics(true);
        Mesh->SetAllBodiesPhysicsBlendWeight(1.f);
    }
    if (!bFallen)
    {
        // Keep the pelvis anchored on minor strikes, including pelvis hits.
        FName Branch=Bone;
        if (Head || Bone=="pelvis")
        {
            // Free the neck's parent too: the head pivot alone is fixed
            // to its kinematic parent by the mannequin's joint.
            Branch="head";
            for (FName Link="head"; !Link.IsNone() && Link!="pelvis"; Link=Mesh->GetParentBone(Link))
            {
                if (Asset->FindBodyIndex(Link)==INDEX_NONE) continue;
                Branch=Link;
                if (Head && Link!="head") break;
            }
            if (!Head) Bone=Branch;
        }
        Mesh->SetAllBodiesBelowSimulatePhysics(Branch,true);
        Mesh->SetAllBodiesBelowPhysicsBlendWeight(Branch,.65f);
    }
    const double Kick=FMath::Clamp(LastDamage*22.f,400.f,6500.f);
    Mesh->AddImpulseAtLocation(Direction.GetSafeNormal()*Kick,Position,Bone);
    if (!bFallen || Knockdown)
        GetWorld()->GetTimerManager().SetTimer(Recovery,this,&UBeholderCombatDummy::Recover,
            Health<=0.f ? 4.f : bFallen ? 2.5f : .45f,false);
}

void UBeholderCombatDummy::Recover()
{
    Mesh->SetAllBodiesPhysicsBlendWeight(0.f);
    Mesh->SetAllBodiesSimulatePhysics(false);
    Mesh->SetWorldTransform(Home,false,nullptr,ETeleportType::ResetPhysics);
    Mesh->TickAnimation(0.f,false);
    Mesh->RefreshBoneTransforms();
    if (Health<=0.f) Health=1000.f;
    bFallen=false;
}

void UBeholderCombatDummy::Draw(AHUD* Hud,UCanvas* Canvas)
{
    if (!Hud || !Canvas || !GEngine || Hud->GetWorld()!=GetWorld()) return;
    auto* PC=Hud->GetOwningPlayerController();
    const FVector Above=Mesh->GetSocketLocation("head")+FVector(0,0,34);
    FVector2D XY;
    if (!PC || FVector::DistSquared(PC->GetFocalLocation(),Above)>FMath::Square(1800.) ||
        !PC->ProjectWorldLocationToScreen(Above,XY,true) || XY.X<80 || XY.X>Canvas->SizeX-80 ||
        XY.Y<30 || XY.Y>Canvas->SizeY-120) return;
    const FVector2D Left=XY-FVector2D(80,0);
    Canvas->K2_DrawLine(Left,Left+FVector2D(160,0),8,FLinearColor(.04f,.02f,.02f));
    if (Health>0.f) Canvas->K2_DrawLine(Left,Left+FVector2D(.16*Health,0),6,FLinearColor(.85f,.08f,.04f));
    FString Label=FString::Printf(TEXT("HP %.0f / 1000   ×%d"),Health,Hits);
    if (Hits) Label+=FString::Printf(TEXT("   %s −%.1f"),*LastZone.ToString(),LastDamage);
    Canvas->K2_DrawText(GEngine->GetSmallFont(),Label,Left-FVector2D(0,22));
}
