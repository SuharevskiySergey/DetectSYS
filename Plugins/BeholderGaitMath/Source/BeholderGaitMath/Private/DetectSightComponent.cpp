#include "DetectSightComponent.h"
#include "BeholderEyeControl.h"
#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "Components/ChildActorComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "Components/SpotLightComponent.h"
#include "Engine/Light.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/SpectatorPawn.h"

namespace
{
using namespace GaitBindings;

double Stat(UActorComponent* Stats,FName Name,double Fallback)
{
    if (auto* P=Field<FDoubleProperty>(Stats,Name)) return P->GetPropertyValue_InContainer(Stats);
    if (auto* P=Field<FFloatProperty>(Stats,Name)) return P->GetPropertyValue_InContainer(Stats);
    return Fallback;
}

struct FSilhouette
{
    FVector Points[5];
    double Size;

    explicit FSilhouette(AActor* Actor)
    {
        FVector Center,Extent;
        Actor->GetActorBounds(true,Center,Extent);
        if (Extent.IsNearlyZero()) Actor->GetActorBounds(false,Center,Extent);
        Size=FMath::Clamp(Extent.GetMax()/90.,.25,3.);
        // Head and upper torso are the two samples that can identify a cast.
        const FName Bones[]={"head","spine_03","pelvis","calf_l","calf_r"};
        if (auto* Mesh=Actor->FindComponentByClass<USkeletalMeshComponent>())
        {
            bool Complete=true;
            for (int I=0;I<UE_ARRAY_COUNT(Bones);++I)
            {
                if (Mesh->GetBoneIndex(Bones[I])==INDEX_NONE) { Complete=false; break; }
                Points[I]=Mesh->GetSocketLocation(Bones[I]);
            }
            if (Complete) return;
        }
        const FVector Side=Actor->GetActorRightVector()*(.6*FMath::Min(Extent.X,Extent.Y));
        const FVector Height(0.,0.,Extent.Z);
        Points[0]=Center+Height*.82;
        Points[1]=Center+Height*.35;
        Points[2]=Center;
        Points[3]=Center-Height*.6+Side;
        Points[4]=Center-Height*.6-Side;
    }
};

struct FObservation
{
    FVector Point=FVector::ZeroVector;
    double Gain=0.;
    bool UpperVisible=false;
};

FObservation Sample(UWorld* World,const FDetectView& View,const FCollisionQueryParams& Query,
    AActor* Actor,const FSilhouette& Shape,double Range)
{
    FObservation Out;
    double Best=0.;
    const double Edge=FMath::Cos(FMath::DegreesToRadians(View.HalfAngle));
    for (int J=0;J<UE_ARRAY_COUNT(Shape.Points);++J)
    {
        const FVector End=Shape.Points[J],Delta=End-View.Origin;
        const double D=Delta.Size();
        if (!(D>0. && D<=Range)) continue;
        const double Cosine=(Delta|View.Axis)/D;
        if (Cosine<Edge) continue;
        FHitResult Hit;
        if (World->LineTraceSingleByChannel(Hit,View.Origin,End,ECC_Visibility,Query) &&
            Hit.GetActor()!=Actor) continue;
        Out.UpperVisible|=J<2;
        // Keep a positive contribution at the edge of the allowed field.
        const double Weight=(1.-.85*D/Range)*(.35+.65*(Cosine-Edge)/(1.-Edge));
        Out.Gain+=Weight/UE_ARRAY_COUNT(Shape.Points);
        if (Weight>Best) { Best=Weight; Out.Point=End; }
    }
    return Out;
}
}

UDetectSightComponent::UDetectSightComponent()
{
    bAutoActivate=true;
}

void UDetectSightComponent::BeginPlay()
{
    Super::BeginPlay();
    Random.GenerateNewSeed();
    RefreshAt=-1.;
    // Stands and impulse recovery may reassign feet in OnWorldPostActorTick.
    // Sample the published pose once, after that hand-off, even on a slow frame.
    SightTick=FWorldDelegates::OnWorldTickEnd.AddUObject(this,&UDetectSightComponent::UpdateSight);
}

void UDetectSightComponent::Discover()
{
    Candidates.Reset();
    Lights.Reset();
    for (TActorIterator<AActor> It(GetWorld());It;++It)
    {
        AActor* A=*It;
        if (A==GetOwner() || A->IsA<ASpectatorPawn>() || A->IsOwnedBy(GetOwner()) || A->IsAttachedTo(GetOwner())) continue;
        if (auto* Light=Cast<ALight>(A))
        {
            Lights.Add(Light->GetLightComponent());
            continue;
        }
        auto* Pawn=Cast<APawn>(A);
        UActorComponent* Stats=A->FindComponentByClass<UDetectSignatureComponent>();
        if (!Stats)
            for (auto* C:A->GetComponents())
                if (IsValid(C) && C->GetClass()->GetFName()=="BPC_Sercher_Stats_C") { Stats=C; break; }
        if (Stats || (Pawn && Pawn->IsPlayerControlled()) || A->ActorHasTag("BeholderCombatDummy") ||
            A->ActorHasTag("DetectTarget")) Candidates.Add({A,Stats});
    }
}

double UDetectSightComponent::Illumination(AActor* Target,FVector Point) const
{
    // Gameplay estimate of direct light, also available without a renderer.
    FCollisionQueryParams Query(SCENE_QUERY_STAT(DetectLight),false,Target);
    double Brightest=0.;
    for (auto Weak:Lights)
    {
        auto* L=Weak.Get();
        if (!L || !L->IsVisible() || !L->bAffectsWorld || !(L->Intensity>0.) || L->GetOwner()->IsHidden()) continue;
        FVector Ray;
        double Factor=FMath::Min(1.,L->Intensity/4.);
        if (L->IsA<UDirectionalLightComponent>()) Ray=-L->GetForwardVector()*100000.;
        else if (auto* Local=Cast<ULocalLightComponent>(L))
        {
            Ray=L->GetComponentLocation()-Point;
            if (Ray.Size()>=Local->AttenuationRadius) continue;
            if (auto* Spot=Cast<USpotLightComponent>(L))
                if ((-Ray.GetSafeNormal()|Spot->GetForwardVector())<Spot->GetCosHalfConeAngle()) continue;
            Factor*=1.-Ray.Size()/Local->AttenuationRadius;
        }
        else continue;
        if (Factor<=Brightest || (L->CastShadows && GetWorld()->LineTraceTestByChannel(Point,Point+Ray,ECC_Visibility,Query))) continue;
        Brightest=Factor;
        if (Brightest>=1.) break;
    }
    return .45+.55*Brightest;
}

void UDetectSightComponent::UpdateSight(UWorld* World,ELevelTick Type,float Dt)
{
    if (World!=GetWorld() || Type==LEVELTICK_TimeOnly || Dt<=0.f || World->IsPaused() ||
        World->bIsTearingDown || !IsActive()) return;
    auto* Body=GetOwner();
    if (!IsValid(Body) || !Body->HasActorBegunPlay() || !World->IsGameWorld()) return;
    const double Now=World->GetTimeSeconds();
    if (Now>=RefreshAt)
    {
        Discover();
        RefreshAt=Now+.25;
    }
    auto* Control=bUseBeholderEyes ? UBeholderGaitMathLibrary::EyeControl(Body) : nullptr;
    FCollisionQueryParams Queries[8];
    for (int I=0;I<8;++I)
    {
        auto& View=Views[I];
        View={};
        AActor* Ignore=Body;
        if (bUseBeholderEyes)
        {
            if (!Control) continue;
            Ignore=Control->SightPose(I,Dt,View.Origin,View.Axis,View.HalfAngle);
            if (!Ignore) { View.HalfAngle=0.; continue; }
            View.HalfAngle=FMath::Min(View.HalfAngle,.5*ViewAngle);
        }
        else if (!I)
        {
            FRotator Rotation;
            Body->GetActorEyesViewPoint(View.Origin,Rotation);
            View.Axis=Rotation.Vector();
            View.HalfAngle=.5*ViewAngle;
        }
        else continue;
        Queries[I]=FCollisionQueryParams(SCENE_QUERY_STAT(DetectSight),true,Ignore);
        if (auto* Module=GaitBindings::ObjectField<UChildActorComponent>(Ignore,"HeadModule"))
            Queries[I].AddIgnoredActor(Module->GetChildActor());
    }
    for (auto& Pair:Memory)
    {
        Pair.Value.EyeMask=0;
        Pair.Value.GainPerSecond=0.;
    }
    const double Range=bUseBeholderEyes ? FMath::Min(3000.f,SightRange) : SightRange;
    for (const auto& Candidate:Candidates)
    {
        auto* Actor=Candidate.Actor.Get();
        if (!Actor || Actor->IsHidden() || Actor->IsAttachedTo(Body) || Actor->IsOwnedBy(Body)) continue;
        auto* Stats=Candidate.Stats.Get();
        const auto* Pawn=Cast<APawn>(Actor);
        if (!Stats && !(Pawn && Pawn->IsPlayerControlled()) && !Actor->ActorHasTag("BeholderCombatDummy") &&
            !Actor->ActorHasTag("DetectTarget")) continue;
        const auto* Signature=Cast<UDetectSignatureComponent>(Stats);
        const double Weight=Signature ? Signature->VisibilityWeight : Stat(Stats,"Weight_To_See",30.);
        if (!(Weight>0.) || !FMath::IsFinite(Weight)) continue;
        const double Speed=Signature ? FMath::Max(0.f,Signature->SpeedFactor) : Stat(Stats,"Speed_Coif",1.);
        const double Motion=1.+FMath::Min(1.,Actor->GetVelocity().Size()/600.)*(Signature || Speed>0. ? Speed : 1.);
        const bool Casting=(Signature && Signature->bCasting) || Actor->ActorHasTag("DetectCasting");
        const bool Attacking=(Signature && Signature->bAttacking) || Actor->ActorHasTag("DetectAttacking");
        const FSilhouette Shape(Actor);
        FObservation Hits[8];
        TArray<double,TInlineAllocator<8>> Gains;
        int Best=-1,Mask=0;
        bool SawCast=false;
        for (int I=0;I<8;++I)
        {
            if (!(Views[I].HalfAngle>0.)) continue;
            auto& Hit=Hits[I];
            Hit=Sample(World,Views[I],Queries[I],Actor,Shape,Range);
            if (!(Hit.Gain>0.)) continue;
            const bool SeesCast=Casting && Hit.UpperVisible;
            SawCast|=SeesCast;
            Hit.Gain*=SeesCast ? 2. : (Attacking && Hit.UpperVisible) ? 1.5 : 1.;
            if (Best<0 || Hit.Gain>Hits[Best].Gain) Best=I;
            Mask|=1<<I;
            Gains.Add(Hit.Gain);
        }
        if (Best<0) continue;
        const double Scale=2.*Weight*Motion*Shape.Size*Illumination(Actor,Hits[Best].Point);
        if (!(Scale>0.) || !FMath::IsFinite(Scale)) continue;
        auto& Contact=Memory.FindOrAdd(Actor);
        if (Contact.Threshold<=0.) Contact.Threshold=Random.FRandRange(MinThreshold,FMath::Max(MinThreshold,MaxThreshold));
        // Strongest eye first, independent of slot order. Never charge Dt eight times.
        Gains.Sort();
        for (double G:Gains) Contact.GainPerSecond=G*Scale+.5*Contact.GainPerSecond;
        Contact.EyeMask=Mask;
        Contact.LastSeen=Hits[Best].Point;
        Contact.SeenAt=Now;
        Contact.Attention=FMath::Min(Contact.Threshold,Contact.Attention+Dt*Contact.GainPerSecond);
        const bool Recognized=Contact.State==EDetectState::Lost || Contact.State==EDetectState::Detected ||
            Contact.Attention>=Contact.Threshold;
        Contact.State=Recognized ? EDetectState::Detected : EDetectState::Suspicious;
        Contact.bKnownMage|=SawCast;
        for (int I=0;I<8;++I)
        {
            if (!(Mask&(1<<I))) continue;
            auto& View=Views[I];
            const double Gain=Hits[I].Gain*Scale;
            // A more salient glimpse can shift attention, but cannot displace
            // an identified opponent with an unidentified one.
            if (!Recognized && View.Target) continue;
            if (Recognized==(View.Target!=nullptr) && Gain<=View.GainPerSecond) continue;
            View.GainPerSecond=Gain;
            View.Focus=Hits[I].Point;
            View.Target=Recognized ? Actor : nullptr;
        }
    }
    for (auto It=Memory.CreateIterator();It;++It)
    {
        if (!It.Key().IsValid()) { It.RemoveCurrent(); continue; }
        auto& C=It.Value();
        if (C.EyeMask || C.State==EDetectState::Unnoticed) continue;
        if (C.State==EDetectState::Detected) C.State=EDetectState::Lost;
        C.Attention=FMath::Max(0.,C.Attention-Dt*DecayPerSecond);
        if (C.Attention>0.) continue;
        if (!C.bKnownMage) It.RemoveCurrent();
        else { C={}; C.bKnownMage=true; }
    }
}

FDetectContact UDetectSightComponent::ReadContact(AActor* Actor) const
{
    const auto* M=IsValid(Actor) ? Memory.Find(Actor) : nullptr;
    if (!M) return {};
    auto Snapshot=*M;
    if (Snapshot.State==EDetectState::Detected) Snapshot.Target=Actor;
    return Snapshot;
}

TArray<FDetectContact> UDetectSightComponent::ReadContacts() const
{
    TArray<FDetectContact> Result;
    for (const auto& Pair:Memory)
        if (Pair.Key.IsValid() && Pair.Value.State!=EDetectState::Unnoticed)
            Result.Add(ReadContact(Pair.Key.Get()));
    return Result;
}

FDetectView UDetectSightComponent::ReadView(int32 Slot) const
{
    return Slot>=0 && Slot<8 ? Views[Slot] : FDetectView{};
}

void UDetectSightComponent::EndCombat()
{
    Memory.Reset();
    for (auto& V:Views) V={};
}

void UDetectSightComponent::EndPlay(const EEndPlayReason::Type Reason)
{
    FWorldDelegates::OnWorldTickEnd.Remove(SightTick);
    SightTick.Reset();
    EndCombat();
    Candidates.Reset();
    Lights.Reset();
    Super::EndPlay(Reason);
}

bool UDetectSightComponent::LookAt(FVector Origin,FVector Axis,FVector& Direction) const
{
    double Best=0.;
    for (const auto& Pair:Memory)
    {
        const auto& C=Pair.Value;
        if (!Pair.Key.IsValid() || !C.EyeMask) continue;
        const FVector Aim=(C.LastSeen-Origin).GetSafeNormal();
        if ((Axis|Aim)<.5) continue;
        const double Score=C.Attention/C.Threshold+(C.State==EDetectState::Detected ? 1. : 0.)+(C.bKnownMage ? 2. : 0.);
        if (Score>Best) { Best=Score; Direction=Aim; }
    }
    return Best>0.;
}

void UDetectSightComponent::VisibleMages(TArray<FVector>& Positions) const
{
    for (const auto& Pair:Memory)
    {
        const auto& C=Pair.Value;
        if (Pair.Key.IsValid() && C.bKnownMage && C.State==EDetectState::Detected) Positions.Add(C.LastSeen);
    }
}

FString UDetectSightComponent::Status(double& Progress) const
{
    Progress=0.;
    FString Active;
    for (int I=0;I<8;++I) if (Views[I].HalfAngle>0.) Active+=FString::Printf(TEXT(" %d"),I);
    FString Text=TEXT("DetectSys  |  Глаза:")+(Active.IsEmpty() ? FString(TEXT(" закрыты")) : Active);
    const FDetectContact* Best=nullptr;
    int Count=0;
    for (const auto& Pair:Memory)
    {
        const auto& C=Pair.Value;
        if (!Pair.Key.IsValid() || C.State==EDetectState::Unnoticed) continue;
        if (C.State==EDetectState::Detected) ++Count;
        if (!Best || (C.State==EDetectState::Detected && Best->State!=EDetectState::Detected) ||
            (Best->State!=EDetectState::Detected && C.EyeMask && !Best->EyeMask) ||
            (C.State==Best->State && (C.EyeMask!=0)==(Best->EyeMask!=0) &&
             C.Attention/C.Threshold>Best->Attention/Best->Threshold))
            Best=&C;
    }
    if (!Best) return Text+TEXT("  |  Поиск");
    const TCHAR* Label=Best->State==EDetectState::Lost ? TEXT("Цель потеряна") :
        Best->State==EDetectState::Detected ? TEXT("Обнаружено") : TEXT("Подозрение");
    Text+=FString::Printf(TEXT("  |  %s"),Label);
    if (Count) Text+=FString::Printf(TEXT(": %d"),Count);
    Progress=Best->Attention/Best->Threshold;
    Text+=FString::Printf(TEXT("  |  Внимание %d%%"),int32(100.*Progress));
    if (Best->EyeMask)
    {
        Text+=TEXT("  |  Видят:");
        for (int I=0;I<8;++I) if (Best->EyeMask&(1<<I)) Text+=FString::Printf(TEXT(" %d"),I);
    }
    if (Best->bKnownMage) Text+=TEXT("  |  Маг");
    return Text;
}
