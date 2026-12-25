#include "BeholderEyeControl.h"
#include "BeholderGaitMathLibrary.h"
#include "DetectSightComponent.h"
#include "GaitBindings.h"
#include "GaitSurface.h"
#include "Components/ChildActorComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Kismet/GameplayStatics.h"
#include "TimerManager.h"
#include "UObject/ConstructorHelpers.h"
#include "UObject/StructOnScope.h"

namespace
{
using namespace GaitBindings;
using ERole = EBeholderLimbRole;
constexpr double Reach = 3000.;
constexpr double BeamAlignmentCos = 0.9998476951563913; // one degree
bool Upper(int32 Slot) { return Slot >= 0 && Slot < 8 && (Slot & 1); }

UChildActorComponent* SocketOf(AActor* Body, int32 Slot)
{
    if (!IsValid(Body) || Slot < 0 || Slot >= 8) return nullptr;
    auto* Socket = ObjectField<UChildActorComponent>(Body, *FString::Printf(TEXT("Driver%d"),Slot));
    return Socket && Socket->GetOwner()==Body ? Socket : nullptr;
}

const FVector* VectorOf(AActor* Actor, FName Name)
{
    auto* P = Field<FStructProperty>(Actor,Name);
    return P && P->Struct==TBaseStructure<FVector>::Get() ? P->ContainerPtrToValuePtr<FVector>(Actor) : nullptr;
}

bool OpenLid(AActor* Driver)
{
    UFunction* Fn = Driver->FindFunction("SetLeg7HeadAngles");
    if (!Fn || Fn->NumParms!=4) return false;
    FStructOnScope Args(Fn);
    auto* Data = Args.GetStructMemory();
    for (FName Key : {FName("First"),FName("Second"),FName("Third")})
    {
        auto* Angle = FindFProperty<FDoubleProperty>(Fn,Key);
        if (!Angle || !Angle->HasAnyPropertyFlags(CPF_Parm)) return false;
        Angle->SetPropertyValue_InContainer(Data,90.);
    }
    Driver->ProcessEvent(Fn,Data);
    const auto* Goal = VectorOf(Driver,"Leg7ZLidGoal");
    return Goal && *Goal==FVector(90.);
}

bool TraceEye(AActor* Body, AActor* Leg, FVector Start, FVector End, FHitResult& Hit)
{
    FCollisionQueryParams Params(SCENE_QUERY_STAT(BeholderSight),true,Leg);
    if (auto* Head = ObjectField<UChildActorComponent>(Leg,"HeadModule"))
        Params.AddIgnoredActor(Head->GetChildActor());
    return Body->GetWorld()->LineTraceSingleByChannel(Hit,Start,End,ECC_Visibility,Params);
}
}

UBeholderEyeControl* UBeholderGaitMathLibrary::EyeControl(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body) || !Body->HasActorBegunPlay() ||
        !Body->GetWorld() || !Body->GetWorld()->IsGameWorld()) return nullptr;
    if (auto* Existing=Body->FindComponentByClass<UBeholderEyeControl>()) return Existing;
    for (int I=0; I<8; ++I)
    {
        auto* Socket=SocketOf(Body,I);
        if (!Socket || IndexOf(Socket->GetChildActor(),"SocketIndex")!=I) return nullptr;
    }
    auto* Control=NewObject<UBeholderEyeControl>(Body,NAME_None,RF_Transient);
    Control->RegisterComponent();
    return Control;
}

bool UBeholderGaitMathLibrary::ManagedEyeLid(AActor* Driver)
{
    if (!IsInGameThread() || !IsValid(Driver)) return false;
    auto* Shell=ObjectField<USceneComponent>(Driver,"HostShell");
    auto* Owner=Shell ? Shell->GetOwner() : nullptr;
    auto* Component=IsValid(Owner) ? Owner->FindComponentByClass<UBeholderEyeControl>() : nullptr;
    return Component && Component->OwnsLid(Driver);
}

UBeholderEyeControl::UBeholderEyeControl()
{
    PrimaryComponentTick.bCanEverTick=true;
    PrimaryComponentTick.TickGroup=TG_PostPhysics;
    Eyes.SetNum(8);
    static ConstructorHelpers::FObjectFinder<UStaticMesh> Asset(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    Cylinder=Asset.Object;
}

bool UBeholderEyeControl::OwnsLid(AActor* Driver) const
{
    const int Slot=IndexOf(Driver,"SocketIndex");
    if (!Upper(Slot)) return false;
    const auto& Watch=Watches[Slot];
    const auto* Goal=VectorOf(Driver,"Leg7ZLidGoal");
    return Watch.Driver.Get()==Driver && Watch.Stamp==IndexOf(Driver,"NudgeCommandStamp") &&
        Goal && *Goal==FVector(90.) && !Flag(Driver,"FootLocked");
}

bool UBeholderEyeControl::Observe(int32 Slot, const TArray<AActor*>& Candidates)
{
    if (RollGuard || !Upper(Slot) || Candidates.IsEmpty() || Candidates.Num()>64 || Watches[Slot].Charging) return false;
    auto* Socket=SocketOf(GetOwner(),Slot);
    auto* Driver=Socket ? Socket->GetChildActor() : nullptr;
    if (!IsValid(Driver) || IndexOf(Driver,"SocketIndex")!=Slot || Flag(Driver,"FootLocked") ||
        Flag(Driver,"Leg7ZRunning") || Flag(Driver,"Leg7ZContactLatched") || Flag(Driver,"Leg7ZMeleeActive")) return false;
    for (auto* Target:Candidates)
        if (!IsValid(Target) || Target->GetWorld()!=GetWorld() || Target==GetOwner() ||
            Target->IsOwnedBy(GetOwner()) || Target->IsAttachedTo(GetOwner())) return false;
    if (!OpenLid(Driver)) return false;
    GaitSurface::YieldSeat(GetOwner(),Slot);
    auto& Watch=Watches[Slot];
    Watch.Candidates.Reset();
    for (auto* Target:Candidates) Watch.Candidates.AddUnique(Target);
    Watch.Driver=Driver;
    Watch.Stamp=IndexOf(Driver,"NudgeCommandStamp");
    Eyes[Slot].Target=nullptr;
    Eyes[Slot].LastSeen=FVector::ZeroVector;
    Refresh(Slot);
    return true;
}

// The gait owns the lid pose. A seated eye can sample the lane inside its
// aperture, but cannot slew its mount, acquire a firing lock or fire.
void UBeholderEyeControl::ScanLane(FBeholderEyeState& Eye,AActor* Leg,double Opening)
{
    Eye.Role=ERole::Observe;
    const FVector Side=FVector::VectorPlaneProject(RollDirection,Eye.Axis).GetSafeNormal();
    const double Angle=FMath::Min(FMath::Acos(Eye.Axis|RollDirection),FMath::DegreesToRadians(Opening*.85));
    const FVector Ray=Side.IsZero() ? Eye.Axis : Eye.Axis*FMath::Cos(Angle)+Side*FMath::Sin(Angle);
    const FVector End=Eye.Origin+Ray*Reach;
    FHitResult Hit;
    Eye.Visible=TraceEye(GetOwner(),Leg,Eye.Origin,End,Hit);
    Eye.LastSeen=Eye.Visible ? Hit.ImpactPoint : End;
    Eye.Target=Eye.Visible ? Hit.GetActor() : nullptr;
}

static bool EyeBasis(AActor* Body,int32 Slot,FBeholderEyeState& Eye,AActor*& Driver,AActor*& Leg)
{
    auto* Socket=SocketOf(Body,Slot);
    Driver=Socket ? Socket->GetChildActor() : nullptr;
    Leg=ObjectField<AActor>(Driver,"Leg7ZLeg");
    auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
    auto* Array=Field<FArrayProperty>(Leg,"Points");
    auto* Inner=Array ? CastField<FStructProperty>(Array->Inner) : nullptr;
    if (!Root || !Inner || Inner->Struct!=TBaseStructure<FVector>::Get() ||
        IndexOf(Driver,"SocketIndex")!=Slot || !Flag(Leg,"bReady") || !Flag(Leg,"bAllSectionsValid")) return false;
    const auto& Points=*Array->ContainerPtrToValuePtr<TArray<FVector>>(Leg);
    if (Points.Num()!=41) return false;
    const auto Frame=Root->GetComponentTransform();
    Eye.Origin=Frame.TransformPosition(Points.Last());
    const FVector Edge=Frame.TransformVector(Points[40]-Points[39]);
    Eye.Extended=Edge.Size()>1.e-6 && FVector::Dist(Eye.Origin,Socket->GetComponentLocation())>1.e-4;
    Eye.Axis=Eye.Extended ? Edge.GetSafeNormal() : Socket->GetForwardVector();
    return !Eye.Origin.ContainsNaN() && Eye.Axis.IsNormalized();
}

AActor* UBeholderEyeControl::SightPose(int32 Slot,double Dt,FVector& Origin,FVector& Axis,double& HalfAngle)
{
    if (!Eyes.IsValidIndex(Slot)) return nullptr;
    AActor *Driver,*Leg;
    FBeholderEyeState Pose;
    if (!EyeBasis(GetOwner(),Slot,Pose,Driver,Leg) || Flag(Driver,"FootLocked") ||
        Flag(Driver,"Leg7ZCarrying") || Flag(Driver,"Leg7ZRunning") || Flag(Driver,"Leg7ZContactLatched") ||
        Flag(Driver,"Leg7ZMeleeActive") || Watches[Slot].Charging) return nullptr;
    if (RollGuard)
    {
        if (Pose.Extended) return nullptr;
    }
    else if (!OwnsLid(Driver))
    {
        if (Pose.Extended || !GaitSurface::WatchFromSeat(GetOwner(),Slot,Dt)) return nullptr;
    }
    const auto* Angles=VectorOf(Driver,"Leg7ZLidCurrent");
    if (!Angles || Angles->GetMin()<15.) return nullptr;
    Origin=Pose.Origin;
    Axis=Pose.Axis;
    HalfAngle=FMath::Min(60.,Angles->GetMin()*(RollGuard ? .85 : .95));
    return Leg;
}

bool UBeholderEyeControl::Refresh(int32 Slot)
{
    auto& Eye=Eyes[Slot];
    auto& Watch=Watches[Slot];
    Eye.Visible=false;
    Eye.Extended=false;
    Eye.Role=ERole::Free;
    if (RollGuard) Eye.Target=nullptr;
    AActor *Driver,*Leg;
    if (!EyeBasis(GetOwner(),Slot,Eye,Driver,Leg)) return false;
    if (Flag(Driver,"FootLocked") || (!Upper(Slot) && Flag(GetOwner(),"WalkActive")))
    {
        Eye.Role=ERole::Support;
        return false;
    }
    if (Flag(Driver,"Leg7ZRunning"))
    {
        Eye.Role=IndexOf(Driver,"Leg7ZMotionMode")==0 ? ERole::Aim : ERole::Retracting;
        return false;
    }
    if (RollGuard)
    {
        const auto* Angles=VectorOf(Driver,"Leg7ZLidCurrent");
        if (!Eye.Extended && Angles && Angles->GetMin()>=15.) ScanLane(Eye,Leg,Angles->GetMin());
        return false;
    }
    if (Watch.Candidates.IsEmpty() || !OwnsLid(Driver) || Flag(Driver,"Leg7ZContactLatched") || Flag(Driver,"Leg7ZMeleeActive")) return false;
    Eye.Role=ERole::Observe;
    const FVector* Current=VectorOf(Driver,"Leg7ZLidCurrent");
    if (!Current || !Current->Equals(FVector(90.),1.e-5)) return false;
    if (Watch.Charging) Eye.Role=ERole::Beam;
    if (Eye.Locked && Watch.Charging) return true;
    double Best=Reach+1.;
    AActor* Selected=nullptr;
    for (const auto& Weak:Watch.Candidates)
    {
        auto* Target=Weak.Get();
        if (!Target || (Watch.Charging && Target!=Eye.Target)) continue;
        const FVector P=Target->GetActorLocation();
        const FVector Offset=P-Eye.Origin;
        const double Distance=Offset.Size();
        if (!(Distance>0. && Distance<=Reach && Distance<Best && (Offset|Eye.Axis)>=.5*Distance)) continue;
        FHitResult Hit;
        if (TraceEye(GetOwner(),Leg,Eye.Origin,P,Hit) && Hit.GetActor()!=Target) continue;
        Selected=Target;
        Eye.LastSeen=P;
        Best=Distance;
    }
    Eye.Visible=Selected!=nullptr;
    if (!Watch.Charging) Eye.Target=Selected;
    if (!Watch.Charging && Selected && Eye.Extended) Eye.Role=ERole::Aim;
    return true;
}

FBeholderEyeState UBeholderEyeControl::ReadEye(int32 Slot)
{
    if (!Eyes.IsValidIndex(Slot)) return {};
    if (!Refresh(Slot) && Watches[Slot].Charging) StopCharge(Slot);
    auto Eye=Eyes[Slot];
    if (!RollGuard && Eye.Role==ERole::Free && Watches[Slot].Candidates.IsEmpty())
        if (auto* Sight=GetOwner()->FindComponentByClass<UDetectSightComponent>())
        {
            const auto View=Sight->ReadView(Slot);
            if (View.HalfAngle>0.)
            {
                Eye.Role=ERole::Observe;
                Eye.Visible=View.GainPerSecond>0.;
                Eye.Target=View.Target;
                Eye.LastSeen=View.Focus;
            }
        }
    return Eye;
}

int32 UBeholderEyeControl::ChargingCount() const
{
    int32 N=0;
    for (const auto& Watch:Watches) if (Watch.Charging) ++N;
    return N;
}

void UBeholderEyeControl::SetAntimagic(bool Open, FVector Origin, FVector Direction)
{
    if (RollGuard) return;
    ExternalCone=true;
    ConeOpen=Open;
    ConeOrigin=Origin;
    ConeAxis=Direction.GetSafeNormal();
}

bool UBeholderEyeControl::IsAntimagicActive() const
{
    FVector Origin,Axis;
    return ExternalCone ? ConeOpen : MainEyeCone(Origin,Axis);
}

bool UBeholderEyeControl::Blocked(FVector Start, FVector End) const
{
    FVector Origin=ConeOrigin,Axis=ConeAxis;
    if (ExternalCone ? !ConeOpen : !MainEyeCone(Origin,Axis)) return false;
    if (!Axis.IsNormalized() || Origin.ContainsNaN()) return true;
    // Clip to axial range, then maximize 2*z² - |P|² on the remaining segment.
    const FVector P=Start-Origin, D=End-Start;
    const double Z=P|Axis, Dz=D|Axis;
    double L=0., H=1.;
    if (FMath::Abs(Dz)<1.e-9)
    {
        if (Z<0 || Z>1500) return false;
    }
    else
    {
        const double A=-Z/Dz, B=(1500.-Z)/Dz;
        L=FMath::Max(L,FMath::Min(A,B));
        H=FMath::Min(H,FMath::Max(A,B));
        if (L>H) return false;
    }
    const double A=2.*Dz*Dz-D.SizeSquared(), B=2.*Z*Dz-(P|D), C=2.*Z*Z-P.SizeSquared();
    auto Inside=[&](double T){ return (A*T+2.*B)*T+C>=-1.e-6; };
    return Inside(L) || Inside(H) || (A<0 && Inside(FMath::Clamp(-B/A,L,H)));
}

bool UBeholderEyeControl::ChargeBeam(int32 Slot, double Seconds, double LockSeconds)
{
    if (RollGuard || !Upper(Slot) || !GetOwner()->HasAuthority() || !(Seconds>=.5 && Seconds<=2.5 &&
        LockSeconds>=0 && LockSeconds<=Seconds) || ChargingCount()>=2 || Watches[Slot].Charging ||
        !Refresh(Slot)) return false;
    auto& Eye=Eyes[Slot];
    const double Now=GetWorld()->GetTimeSeconds();
    if (!Eye.Visible || !Eye.Extended || Now<Eye.CooldownUntil ||
        ((Eye.LastSeen-Eye.Origin).GetSafeNormal()|Eye.Axis)<BeamAlignmentCos ||
        Blocked(Eye.Origin,Eye.LastSeen)) return false;
    auto& Watch=Watches[Slot];
    Watch.Charging=true;
    Watch.Duration=Seconds;
    Watch.Start=Now;
    Watch.LockAt=Now+Seconds-LockSeconds;
    Watch.LockedAxis=Eye.Axis;
    Eye.Locked=LockSeconds==Seconds;
    Eye.Role=ERole::Beam;
    auto* Light=NewObject<UPointLightComponent>(GetOwner(),NAME_None,RF_Transient);
    Light->SetMobility(EComponentMobility::Movable);
    Light->SetCastShadows(false);
    Light->SetLightColor(FLinearColor(.1f,.65f,1.f));
    Light->SetAttenuationRadius(65.f);
    Light->SetWorldLocation(Eye.Origin+Eye.Axis*10.);
    Light->SetIntensity(1500.f);
    Light->RegisterComponent();
    Watch.Light=Light;
    return true;
}

void UBeholderEyeControl::StopCharge(int32 Slot)
{
    auto& Watch=Watches[Slot];
    Watch.Charging=false;
    Eyes[Slot].Locked=false;
    if (Eyes[Slot].Role==ERole::Beam) Eyes[Slot].Role=ERole::Observe;
    if (auto* Light=Watch.Light.Get()) Light->DestroyComponent();
    Watch.Light.Reset();
}

bool UBeholderEyeControl::ReleaseEye(int32 Slot)
{
    if (!Upper(Slot)) return false;
    StopCharge(Slot);
    auto& Watch=Watches[Slot];
    Watch.Driver.Reset();
    Watch.Stamp=-1;
    Watch.Candidates.Reset();
    Eyes[Slot].Target=nullptr;
    Eyes[Slot].Visible=false;
    Eyes[Slot].Role=ERole::Free;
    return true;
}

void UBeholderEyeControl::ShowPulse(FVector Start, FVector End)
{
    const double Length=FVector::Distance(Start,End);
    if (!Cylinder || Length<.001 || GetNetMode()==NM_DedicatedServer) return;
    auto* Pulse=NewObject<UStaticMeshComponent>(GetOwner(),NAME_None,RF_Transient);
    Pulse->SetMobility(EComponentMobility::Movable);
    Pulse->SetStaticMesh(Cylinder);
    Pulse->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Pulse->SetCastShadow(false);
    Pulse->SetWorldTransform(FTransform(FQuat::FindBetweenNormals(FVector::UpVector,(End-Start)/Length),
        (Start+End)*.5,FVector(.015,.015,Length/100.)));
    Pulse->RegisterComponent();
    FTimerHandle Handle;
    GetWorld()->GetTimerManager().SetTimer(Handle,FTimerDelegate::CreateWeakLambda(Pulse,
        [Pulse](){ Pulse->DestroyComponent(); }),.12f,false);
}

void UBeholderEyeControl::Fire(int32 Slot, double Now)
{
    auto& Watch=Watches[Slot];
    auto& Eye=Eyes[Slot];
    const double Spread=3.-1.35*(Watch.Duration-.5);
    const FVector Direction=FMath::VRandCone(Watch.LockedAxis,FMath::DegreesToRadians(Spread));
    const FVector End=Eye.Origin+Direction*Reach;
    FHitResult Hit;
    const bool Contact=TraceEye(GetOwner(),ObjectField<AActor>(Watch.Driver.Get(),"Leg7ZLeg"),Eye.Origin,End,Hit);
    const FVector Impact=Contact ? Hit.ImpactPoint : End;
    StopCharge(Slot);
    if (Blocked(Eye.Origin,Impact)) return;
    Eye.LastEnd=Impact;
    Eye.LastHit=Hit.GetActor();
    Eye.LastPower=(Watch.Duration-.5)*.5;
    Eye.CooldownUntil=Now+6.;
    ++Eye.Shots;
    ShowPulse(Eye.Origin,Impact);
    if (IsValid(Hit.GetActor()) && Hit.GetActor()!=GetOwner() && !Hit.GetActor()->IsAttachedTo(GetOwner()) &&
        !Hit.GetActor()->IsOwnedBy(GetOwner()) && BeamDamage>0)
        UGameplayStatics::ApplyPointDamage(Hit.GetActor(),BeamDamage,Direction,Hit,
            GetOwner()->GetInstigatorController(),GetOwner(),nullptr);
}

void UBeholderEyeControl::TickComponent(float Dt,ELevelTick Type,FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt,Type,Tick);
    const double Now=GetWorld()->GetTimeSeconds();
    AdvanceMainEye(Now,Dt);
    if (RollGuard)
    {
        for (int Slot=0;Slot<8;++Slot) Refresh(Slot);
        return;
    }
    for (int Slot=1; Slot<8; Slot+=2)
    {
        auto& Watch=Watches[Slot];
        if (Watch.Candidates.IsEmpty()) continue;
        auto& Eye=Eyes[Slot];
        const bool Ready=Refresh(Slot);
        if (!Watch.Charging) continue;
        if (!Ready || !Eye.Extended || !IsValid(Eye.Target) || !GetOwner()->HasAuthority())
        {
            StopCharge(Slot);
            continue;
        }
        if (!Eye.Locked)
        {
            if (((Eye.LastSeen-Eye.Origin).GetSafeNormal()|Eye.Axis)<BeamAlignmentCos)
            {
                StopCharge(Slot);
                continue;
            }
            Watch.LockedAxis=Eye.Axis;
            Eye.Locked=Now>=Watch.LockAt;
        }
        if (auto* Light=Watch.Light.Get())
        {
            Light->SetWorldLocation(Eye.Origin+Eye.Axis*10.);
            Light->SetIntensity(1500.f+3500.f*FMath::Clamp((Now-Watch.Start)/Watch.Duration,0.,1.));
        }
        if (Now>=Watch.Start+Watch.Duration) Fire(Slot,Now);
    }
}
