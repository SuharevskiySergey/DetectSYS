#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitMeter.h"
#include "GaitSurface.h"
#include "GaitSectionFields.h"
#include "GaitFilm.h"
#include "Engine/TargetPoint.h"
#include "Components/ChildActorComponent.h"
#include "Components/SphereComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "Camera/PlayerCameraManager.h"
#include "Kismet/KismetMathLibrary.h"
#include "Kismet/KismetSystemLibrary.h"
#include "ProceduralMeshComponent.h"
#include "UObject/StructOnScope.h"

namespace
{
using namespace GaitBindings;
TArray<FVector>* Vectors(AActor* Owner, FName Name)
{
    auto* Array = Field<FArrayProperty>(Owner,Name);
    auto* Inner = Array ? CastField<FStructProperty>(Array->Inner) : nullptr;
    if (!Inner || Inner->Struct!=TBaseStructure<FVector>::Get()) return nullptr;
    return Array->ContainerPtrToValuePtr<TArray<FVector>>(Owner);
}

template<class T>
T* StructValue(UStruct* Type, void* Container, FName Name)
{
    auto* P = FindFProperty<FStructProperty>(Type,Name);
    return P && P->Struct==TBaseStructure<T>::Get() ? P->ContainerPtrToValuePtr<T>(Container) : nullptr;
}

struct FSectionChange
{
    AActor* Section;
    FVector Start, End;
    FRotator Rotation;
    double Length;
    double SensorWidth;

    bool Commit(FSectionFields* Native) const
    {
        static const FName SectionType("BP_BeholderSection_C");
        if (Native && IsValid(Section) && Section->GetClass()->GetFName()==SectionType)
        {
            // Exact CommitEndpoints / ApplyContactSensorGeometry contract
            // for the captured section class. Subclasses retain BP dispatch.
            if (!Native->Resolve(Section)) return false;
            auto* Mesh=Native->Mesh(Section);
            auto* Sensor=Native->Sensor(Section);
            if (!Mesh || !Sensor) return false;
            const double Width=Native->Width->GetPropertyValue_InContainer(Section)/100.;
            const FTransform Geometry(Rotation,(Start+End)*.5,FVector(Width,Width,Length/100.));
            *Native->Start->ContainerPtrToValuePtr<FVector>(Section)=Start;
            *Native->End->ContainerPtrToValuePtr<FVector>(Section)=End;
            *Native->Rot->ContainerPtrToValuePtr<FRotator>(Section)=Rotation;
            Native->Size->SetPropertyValue_InContainer(Section,Length);
            Mesh->SetRelativeTransform(Geometry);
            Mesh->SetVisibility(Length>0,false);
            if (Native->On->GetPropertyValue_InContainer(Section))
            {
                if (Length>0)
                {
                    const double Size=SensorWidth/100.;
                    Sensor->SetRelativeTransform(FTransform(Rotation,(Start+End)*.5,FVector(Size,Size,Length/100.)),
                        false,nullptr,ETeleportType::TeleportPhysics);
                }
                const auto Mode=Length>0 ? ECollisionEnabled::QueryOnly : ECollisionEnabled::NoCollision;
                if (Sensor->GetCollisionEnabled()!=Mode) Sensor->SetCollisionEnabled(Mode);
            }
            return true;
        }
        UFunction* Fn = IsValid(Section) ? Section->FindFunction("CommitEndpoints") : nullptr;
        if (!Fn || Fn->NumParms!=6) return false;
        FStructOnScope Params(Fn);
        uint8* Data = Params.GetStructMemory();
        auto* A = StructValue<FVector>(Fn,Data,"Start");
        auto* B = StructValue<FVector>(Fn,Data,"End");
        auto* Transform = StructValue<FTransform>(Fn,Data,"NewTransform");
        auto* Angles = StructValue<FRotator>(Fn,Data,"NewRotation");
        auto* Size = FindFProperty<FDoubleProperty>(Fn,"NewLength");
        auto* Visible = FindFProperty<FBoolProperty>(Fn,"Shown");
        if (!A || !B || !Transform || !Angles || !Size || !Visible) return false;
        const double Width = Scalar(Section,"RuntimeDiameter") / 100.;
        *A = Start; *B = End; *Angles = Rotation;
        *Transform = FTransform(Rotation, Start*.5+End*.5, FVector(Width,Width,Length/100.));
        Size->SetPropertyValue_InContainer(Data,Length);
        Visible->SetPropertyValue_InContainer(Data,Length>0);
        Section->ProcessEvent(Fn,Data);
        return true;
    }
};

struct FLimbChange
{
    AActor* Leg = nullptr;
    TArray<FVector> Points;
    TArray<FSectionChange> Changes;

    bool Prepare(AActor* Target, const TArray<FVector>& Next,bool Tapered=false)
    {
        Leg = Target;
        if (!IsValid(Leg) || !Leg->GetWorld() || !Leg->GetWorld()->IsGameWorld() ||
            !Flag(Leg,"bReady") || !Flag(Leg,"bAllSectionsValid") ||
            IndexOf(Leg,"RuntimePointCount")!=41 || Next.Num()!=41) return false;
        const auto* Old = Vectors(Leg,"Points");
        if (!Old || Old->Num()!=41) return false;
        Points = Next;
        FSectionFields Fields;
        const FActorRefs Sections(Leg,"Sections",40);
        if (*Old!=Next) Changes.Reserve(40);
        double Arc=0.;
        for (int32 I=0; I<40; ++I)
        {
            auto* Section = Sections[I];
            if (!Fields.Resolve(Section) || !Fields.Initialized->GetPropertyValue_InContainer(Section)) return false;
            const double Limit=Fields.Limit->GetPropertyValue_InContainer(Section);
            const double Width=Fields.Width->GetPropertyValue_InContainer(Section);
            const auto* Previous=Fields.Rot->ContainerPtrToValuePtr<FRotator>(Section);
            const auto* A=Fields.Start->ContainerPtrToValuePtr<FVector>(Section);
            const auto* B=Fields.End->ContainerPtrToValuePtr<FVector>(Section);
            if (!Previous || Previous->ContainsNaN() || !A || !B || *A!=(*Old)[I] || *B!=(*Old)[I+1] ||
                !FMath::IsFinite(Limit) || Limit<=0 || !FMath::IsFinite(Width) || Width<=0 ||
                Next[I].ContainsNaN() || Next[I+1].ContainsNaN()) return false;
            const FVector Edge = Next[I+1]-Next[I];
            const double Length = Edge.Size();
            if (!(Length<=Limit)) return false;
            const double SensorWidth=Tapered ? 2.*GaitFilm::ShaftRadius(Width,Arc) : Width;
            Arc+=Length;
            if (*A==Next[I] && *B==Next[I+1])
            {
                if (!Tapered || !Length || !Fields.On->GetPropertyValue_InContainer(Section)) continue;
                auto* Sensor=Fields.Sensor(Section);
                if (!Sensor) return false;
                if (FMath::IsNearlyEqual(Sensor->GetRelativeScale3D().X,SensorWidth/100.)) continue;
            }
            FRotator Rotation = *Previous;
            if (Length>0)
            {
                const FQuat OldQ = Previous->Quaternion();
                const FVector From = OldQ.GetAxisZ(), To = Edge/Length;
                const double W = 1.+(From|To);
                if (!(W>1.e-8)) return false;
                const FVector Axis = From^To;
                const FQuat Delta(Axis.X,Axis.Y,Axis.Z,W);
                Rotation = (Delta.GetNormalized()*OldQ).Rotator();
                if (Rotation.ContainsNaN()) return false;
            }
            Changes.Add(FSectionChange{Section, Next[I],Next[I+1],Rotation,Length,SensorWidth});
        }
        return true;
    }

    bool Commit(bool Native=false) const
    {
        FSectionFields Fields;
        for (const auto& Change : Changes) if (!Change.Commit(Native ? &Fields : nullptr)) return false;
        auto* Out = Vectors(Leg,"Points");
        if (!Out) return false;
        *Out = Points;
        return Invoke(Leg,"UpdateHeadMount");
    }
};

FVector Guide(const TArray<FVector>& Centers, int32 I, int32 Step, double Span)
{
    FVector Current = Centers[I];
    for (I+=Step; Centers.IsValidIndex(I); I+=Step)
    {
        const double Hop = (Centers[I]-Current).Size();
        if (Hop>=Span) return FMath::Lerp(Current,Centers[I],Span/Hop);
        Span -= Hop;
        Current = Centers[I];
    }
    return Current;
}
}

void UBeholderGaitMathLibrary::DeployGaitSockets(AActor* Body, AActor* Reference, bool& Ready, TArray<AActor*>& Goals)
{
    Ready=false;
    Goals.Reset();
    if (!IsInGameThread() || !IsValid(Body) || !IsValid(Reference) || !Body->GetWorld() ||
        !Body->GetWorld()->IsGameWorld() || Reference->GetWorld()!=Body->GetWorld() ||
        Flag(Body,"WalkActive") || Flag(Body,"BodyShiftSaved")) return;
    auto* Base=ObjectField<UChildActorComponent>(Body,"Driver0");
    if (!Base || Base->GetOwner()!=Body) return;
    const FVector Center=Body->GetActorLocation();
    const FVector Radial=Base->GetComponentLocation()-Center;
    UChildActorComponent* Sockets[4];
    FVector Positions[4],Targets[4];
    FQuat Rotations[4];
    for (int I=0; I<4; ++I)
    {
        auto* Socket=ObjectField<UChildActorComponent>(Body,FName(*FString::Printf(TEXT("Driver%d"),2*I+1)));
        if (!Socket || Socket->GetOwner()!=Body || Socket->GetComponentLocation().Z<=Center.Z) return;
        AActor* Driver=Socket->GetChildActor();
        auto* P=Vectors(ObjectField<AActor>(Driver,"Leg7ZLeg"),"Points");
        if (!P || P->Num()!=41 || Flag(Driver,"Leg7ZRunning") || Flag(Driver,"FootStepActive")) return;
        for (auto V:*P) if (!V.IsZero()) return;
        Sockets[I]=Socket;
        const FQuat Spin(FVector::UpVector,FMath::DegreesToRadians(-45.+90.*I));
        const FVector Offset=Spin.RotateVector(Radial);
        const FVector Out=Offset.GetSafeNormal2D()*(64.*Body->GetActorScale3D().X);
        Positions[I]=Center+Offset+Out;
        Rotations[I]=Spin*Base->GetComponentQuat();
        Targets[I]=Center+Spin.RotateVector(Reference->GetActorLocation()-Center)+Out;
    }
    FActorSpawnParameters Spawn;
    Spawn.Owner=Body;
    Spawn.ObjectFlags|=RF_Transient;
    for (int I=0; I<4; ++I)
    {
        auto* Goal=Body->GetWorld()->SpawnActor<ATargetPoint>(Targets[I],Rotations[I].Rotator(),Spawn);
        if (!Goal)
        {
            for (auto* Item:Goals) Item->Destroy();
            Goals.Reset();
            return;
        }
        Goals.Add(Goal);
    }
    for (int I=0; I<4; ++I)
        Sockets[I]->SetWorldLocationAndRotation(Positions[I],Rotations[I],false,nullptr,ETeleportType::TeleportPhysics);
    Ready=true;
}

bool UBeholderGaitMathLibrary::WalkingEyeClear(AActor* Body, FVector Head, double Radius, const TArray<AActor*>& Ignore)
{
    if (!IsInGameThread() || !IsValid(Body) || Head.ContainsNaN() || !(Radius>0 && Radius<=1000)) return false;
    auto* Socket=ObjectField<UChildActorComponent>(Body,"Driver0");
    auto* Driver=Socket ? Socket->GetChildActor() : nullptr;
    auto* FieldTypes=Field<FArrayProperty>(Driver,"Leg7InputObjectTypes");
    if (!FieldTypes || FieldTypes->Inner->GetSize()!=1) return false;
    const auto& Types=*FieldTypes->ContainerPtrToValuePtr<TArray<TEnumAsByte<EObjectTypeQuery>>>(Driver);
    TArray<UPrimitiveComponent*> Hits;
    return !Types.IsEmpty() && !UKismetSystemLibrary::SphereOverlapComponents(Driver,Head,Radius+.1,Types,nullptr,Ignore,Hits);
}

// Время изменения формы не ограничено. Длины и углы проверяются
// независимо от скорости, в том числе в старом пошаговом интерфейсе.
static bool FitsSections(AActor* Driver,TConstArrayView<FVector> Points,double Limit)
{
    const double Bend=GaitBindings::Scalar(Driver,"Leg7ZMaxBend");
    if (!(Limit>0.) || !(Bend>0.)) return false;
    FVector Prior=FVector::ZeroVector;
    for (int K=1;K<Points.Num();++K)
    {
        const auto Link=Points[K]-Points[K-1];
        if (Link.ContainsNaN() || Link.Size()>Limit) return false;
        const auto Axis=Link.GetSafeNormal();
        if (!Prior.IsZero() && !Axis.IsZero() && FMath::RadiansToDegrees(FMath::Acos(Prior|Axis))>Bend) return false;
        Prior=Axis;
    }
    return true;
}

void UBeholderGaitMathLibrary::BuildJoinedLift(AActor* Body, int32 Start, const TArray<AActor*>& Ignore,
    bool& Ready, TArray<FVector>& Candidate)
{
    Ready=false;
    Candidate.Reset();
    if (!IsInGameThread() || !Flag(Body,"GaitActive") || !Flag(Body,"CompositeReady") ||
        Flag(Body,"WalkSettling") || Start<8 || Start>28 || IndexOf(Body,"BalanceCursor")!=Start) return;
    const int Slot=IndexOf(Body,"BalanceFoot");
    if (Slot<0 || Slot>=8 || (Slot&1)) return;
    auto* Driver=ActorAt(Body,"BodyShiftDrivers",8,Slot);
    auto* Chain=ObjectField<AActor>(Driver,"Leg7ZLeg");
    const auto* Swing=Vectors(Driver,"FootStepRoute");
    const auto* Delta=StructValue<FVector>(Body->GetClass(),Body,"BalanceDelta");
    const auto* Types=Field<FArrayProperty>(Driver,"Leg7InputObjectTypes");
    if (!Chain || !Flag(Driver,"ClockOwned") || !Swing || Swing->Num()!=97*41 || !Delta ||
        Delta->ContainsNaN() || Delta->Size()<.5 || !Types || Types->Inner->GetSize()!=1) return;
    const double Limit=Scalar(Chain,"RuntimeMaxLength"), Width=Scalar(Chain,"RuntimeDiameter");
    if (!(Limit>0 && Width>0)) return;
    const TArray<FVector>* Paths[8];
    FTransform Frames[8];
    TArray<double> Tubes, Eyes;
    for (int I=0; I<8; ++I)
    {
        auto* Member=ActorAt(Body,"BodyShiftDrivers",8,I);
        auto* Leg=ObjectField<AActor>(Member,"Leg7ZLeg");
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        auto* Eye=ObjectField<USphereComponent>(Leg,"GameplayEyeCollision");
        Paths[I]=Vectors(Member,"BalanceRoute");
        if (!Root || !Eye || !Paths[I] || Paths[I]->Num()!=33*41 || IndexOf(Member,"SocketIndex")!=I) return;
        const auto* Base=StructValue<FTransform>(Member->GetClass(),Member,"BalanceRoot");
        if (!Base || !Base->IsValid()) return;
        Frames[I]=*Base;
        const double Core=Scalar(Leg,"RuntimeDiameter");
        Tubes.Add((GaitFilm::IsTracked(Member) ? GaitFilm::ShaftRadius(Core,0.) : .5*Core)*Frames[I].GetScale3D().X);
        Eyes.Add(Eye->GetScaledSphereRadius());
    }
    Candidate=*Paths[Slot];
    for (int K=0; K<41; ++K) if (Candidate[32*41+K]!=(*Swing)[K]) return;
    Paths[Slot]=&Candidate;
    auto Offset=[&](int Index)
    {
        const double T=Index/32.;
        return *Delta*(T*T*T*(10.+T*(-15.+6.*T)));
    };
    TArray<FVector> From,To,Pair,Before,After,Previous,Next;
    Before.Reserve(328);
    After.Reserve(328);
    for (int J=Start+1; J<=32; ++J)
    {
        // The swing and weight-transfer plans share an exact join pose.
        // Add only the swing deformation, ending on the cached swing sample.
        for (int K=0; K<41; ++K)
        {
            auto& P=Candidate[J*41+K];
            const auto& Q=(*Swing)[(J-Start)*41+K];
            P=J==32 ? Q : P+(Q-(*Swing)[K]);
        }
        Previous.Reset(41);
        Next.Reset(41);
        Previous.Append(Candidate.GetData()+(J-1)*41,41);
        Next.Append(Candidate.GetData()+J*41,41);
        double Turn=0;
        bool Safe=false;
        GaitFilm::Evaluate(Previous,Next,Width,Safe,Turn,Pair,GaitFilm::IsTracked(Driver));
        if (!Safe || !FitsSections(Driver,Next,Limit)) return;
        Before.Reset();
        After.Reset();
        const FVector A=Offset(J-1), B=Offset(J);
        for (int I=0; I<8; ++I)
        {
            for (int K=0; K<41; ++K)
            {
                Before.Add(Frames[I].TransformPosition((*Paths[I])[(J-1)*41+K])+A);
                After.Add(Frames[I].TransformPosition((*Paths[I])[J*41+K])+B);
            }
        }
        if (!CheckGaitTransition(Before,After,Tubes,Eyes,Slot)) return;
        From.Reset(41);
        To.Reset(41);
        From.Append(Before.GetData()+Slot*41,41);
        To.Append(After.GetData()+Slot*41,41);
        if (!GaitWorldFree(Driver,From,To,Tubes[Slot],Eyes[Slot],
            *Types->ContainerPtrToValuePtr<TArray<TEnumAsByte<EObjectTypeQuery>>>(Driver),Ignore)) return;
    }
    Ready=true;
}

void UBeholderGaitMathLibrary::CheckLiveFoot(AActor* Driver, int32 First,
    const TArray<TEnumAsByte<EObjectTypeQuery>>& Types, const TArray<AActor*>& Ignore,
    bool& Safe, TArray<FVector>& Pair)
{
    Safe=false;
    Pair.Reset();
    if (!IsInGameThread() || !Flag(Driver,"ClockOwned") || First<0 || First>=96 ||
        !Flag(Driver,"EaseMotion") || IndexOf(Driver,"ExpectedPeers")!=7) return;
    auto* Shell=ObjectField<USceneComponent>(Driver,"HostShell");
    auto* Body=Shell ? Shell->GetOwner() : nullptr;
    const int Slot=IndexOf(Driver,"SocketIndex");
    const auto* Route=Vectors(Driver,"FootStepRoute");
    if (!Flag(Body,"GaitActive") || !Route || Route->Num()<(First+2)*41 ||
        Slot<0 || Slot>=8 || ActorAt(Body,"WalkDrivers",8,Slot)!=Driver) return;
    TArray<FVector> Before,After,From,To;
    TArray<double> Tubes,Eyes;
    Before.Reserve(328);
    After.Reserve(328);
    for (int I=0; I<8; ++I)
    {
        auto* Other=ActorAt(Body,"WalkDrivers",8,I);
        auto* Leg=ObjectField<AActor>(Other,"Leg7ZLeg");
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        auto* Eye=ObjectField<USphereComponent>(Leg,"GameplayEyeCollision");
        auto* P=Vectors(Leg,"Points");
        if (!Root || !Eye || !P || P->Num()!=41 || !Flag(Leg,"bReady") || !Flag(Leg,"bAllSectionsValid") ||
            IndexOf(Other,"SocketIndex")!=I || ObjectField<USceneComponent>(Other,"HostShell")!=Shell) return;
        const FTransform Frame=Root->GetComponentTransform();
        const double Diameter=Scalar(Leg,"RuntimeDiameter");
        const bool Tapered=GaitFilm::IsTracked(Other);
        Tubes.Add((Tapered ? GaitFilm::ShaftRadius(Diameter,0.) : .5*Diameter)*Frame.GetScale3D().X);
        Eyes.Add(Eye->GetScaledSphereRadius());
        if (I==Slot)
        {
            bool Valid=false;
            double Turn=0;
            TArray<FVector> Pose,Seed;
            Seed.Append(Route->GetData()+First*41,41);
            Pose.Append(Route->GetData()+(First+1)*41,41);
            GaitFilm::Evaluate(Seed,Pose,Diameter,Valid,Turn,Pair,Tapered);
            if (!Valid || !FitsSections(Driver,Pose,Scalar(Leg,"RuntimeMaxLength"))) return;
            for (int K=0; K<41; ++K)
            {
                From.Add(Frame.TransformPosition(Seed[K]));
                To.Add(Frame.TransformPosition(Pose[K]));
            }
            Before.Append(From);
            After.Append(To);
        }
        else for (const FVector& Point:*P)
        {
            const FVector W=Frame.TransformPosition(Point);
            Before.Add(W);
            After.Add(W);
        }
    }
    if (!CheckGaitTransition(Before,After,Tubes,Eyes,Slot)) return;
    TArray<AActor*> ObstaclesIgnored=Ignore;
    ObstaclesIgnored.Remove(Body);
    Safe=GaitWorldFree(Driver,From,To,Tubes[Slot],Eyes[Slot],Types,ObstaclesIgnored);
}

// Called between segments with the eight rollback snapshots held. Transfer a
// bounded part of the terrain correction to the root, preserving the planted tips.
bool UBeholderGaitMathLibrary::FollowGaitShell(AActor* Body, const TArray<AActor*>& Ignore)
{
    if (!IsInGameThread() || !Flag(Body,"BodyShiftSaved") || Flag(Body,"GaitActive") ||
        Flag(Body,"WalkActive") || Flag(Body,"NudgeActive")) return false;
    auto* Shell=ObjectField<USceneComponent>(Body,"Shell");
    if (!Shell || Shell->GetOwner()!=Body) return false;
    const FTransform Old=Body->GetActorTransform(), Visual=Shell->GetComponentTransform();
    // Коррекция старого пошагового прототипа не должна подгонять корень
    // под визуальную оболочку между двумя физическими манёврами.
    if (GaitSurface::OwnsMotion(Body)) return Visual.Equals(Old,1.e-6);
    const double Angle=Old.GetRotation().AngularDistance(Visual.GetRotation());
    const double Fraction=Angle>0 ? FMath::Min(1.,FMath::DegreesToRadians(2.)/Angle) : 1.;
    const FTransform Next(FQuat::Slerp(Old.GetRotation(),Visual.GetRotation(),Fraction),
        Old.GetLocation()+(Visual.GetLocation()-Old.GetLocation()).GetClampedToMaxSize(1.),Old.GetScale3D());
    if (Next.Equals(Old,1.e-8)) return true;
    FLimbChange Batch[8];
    TArray<FVector> Before,After;
    TArray<double> Tubes,Eyes;
    FTransform Heads[8];
    for (int I=0; I<8; ++I)
    {
        AActor* Driver=ActorAt(Body,"BodyShiftDrivers",8,I);
        auto* Leg=ObjectField<AActor>(Driver,"Leg7ZLeg");
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        auto* Head=ObjectField<USceneComponent>(Leg,"HeadMount");
        auto* Eye=ObjectField<USphereComponent>(Leg,"GameplayEyeCollision");
        const auto* Seed=Vectors(Leg,"Points");
        if (!Root || !Head || !Eye || !Seed || Seed->Num()!=41 || !Flag(Driver,"ShiftSaved")) return false;
        const FTransform A=Root->GetComponentTransform(), B=A.GetRelativeTransform(Old)*Next;
        Heads[I]=Head->GetComponentTransform();
        const double Width=Scalar(Leg,"RuntimeDiameter");
        TArray<FVector> Pose=*Seed,From,To,Pair;
        const bool Extended=(*Seed)[39]!=(*Seed)[40];
        if (Extended)
        {
            int First=1;
            while (First<38 && (*Seed)[First]==(*Seed)[First-1]) ++First;
            if (First>=38) return false;
            for (int K=First+1; K<=40; ++K)
            {
                const FVector Fixed=B.InverseTransformPosition(A.TransformPosition((*Seed)[K]));
                Pose[K]=FMath::Lerp((*Seed)[K],Fixed,FMath::Min(1.,double(K-First)/(39-First)));
            }
        }
        else for (auto V:Pose) if (!V.IsZero()) return false;
        bool Safe=false;
        double Turn=0;
        const bool Tapered=GaitFilm::IsTracked(Driver);
        GaitFilm::Evaluate(*Seed,Pose,Width,Safe,Turn,Pair,Tapered);
        if (!Safe || !Batch[I].Prepare(Leg,Pose)) return false;
        if (Extended)
        {
            auto* Last=ActorAt(Leg,"Sections",40,39);
            auto* Prev=Last ? StructValue<FRotator>(Last->GetClass(),Last,"LastRotation") : nullptr;
            if (!Prev || Batch[I].Changes.IsEmpty() || Batch[I].Changes.Last().Section!=Last) return false;
            Batch[I].Changes.Last().Rotation=(B.GetRotation().Inverse()*A.GetRotation()*Prev->Quaternion()).Rotator();
        }
        for (int K=0; K<=40; ++K)
        {
            if (K>=2)
            {
                const FVector U=(Pose[K-1]-Pose[K-2]).GetSafeNormal(), V=(Pose[K]-Pose[K-1]).GetSafeNormal();
                if (!U.IsZero() && !V.IsZero() && FMath::RadiansToDegrees(FMath::Acos(U|V))>Scalar(Driver,"Leg7ZMaxBend")) return false;
            }
            From.Add(A.TransformPosition((*Seed)[K]));
            To.Add(B.TransformPosition(Pose[K]));
        }
        Tubes.Add((Tapered ? GaitFilm::ShaftRadius(Width,0.) : .5*Width)*A.GetScale3D().X);
        Eyes.Add(Eye->GetScaledSphereRadius());
        auto* Types=Field<FArrayProperty>(Driver,"Leg7InputObjectTypes");
        if (!Types || Types->Inner->GetSize()!=1 || !GaitWorldFree(Driver,From,To,Tubes.Last(),Eyes.Last(),
            *Types->ContainerPtrToValuePtr<TArray<TEnumAsByte<EObjectTypeQuery>>>(Driver),Ignore)) return false;
        Before.Append(From);
        After.Append(To);
    }
    if (!CheckGaitTransition(Before,After,Tubes,Eyes,-1)) return false;
    for (auto& Limb:Batch) if (!Limb.Commit()) return false;
    if (!Body->SetActorTransform(Next,false,nullptr,ETeleportType::TeleportPhysics)) return false;
    Shell->SetWorldTransform(Visual,false,nullptr,ETeleportType::TeleportPhysics);
    for (int I=0; I<8; ++I)
    {
        auto* Head=ObjectField<USceneComponent>(Batch[I].Leg,"HeadMount");
        if (!Head || (Batch[I].Points[39]!=Batch[I].Points[40] && !Head->GetComponentTransform().Equals(Heads[I],1.e-6))) return false;
    }
    return Body->GetActorTransform().Equals(Next,1.e-6);
}

bool GaitSurface::Apply(AActor* Body, const FTransform& Transform, const TArray<FVector>* Points, const FQuat* Terminal)
{
    GaitMeter::FSample Timer(GaitMeter::Pose);
    if (!Flag(Body,"BodyShiftSaved") || !Transform.IsValid()) return false;
    FLimbChange Batch[8];
    for (int I=0; I<8; ++I)
    {
        auto* Member=ActorAt(Body,"BodyShiftDrivers",8,I);
        auto* Leg=ObjectField<AActor>(Member,"Leg7ZLeg");
        if (!Flag(Member,"ShiftSaved") || !Batch[I].Prepare(Leg,Points[I],true))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Pose preparation refused slot %d"),I);
            return false;
        }
        // A fully seated lower limb retains its socket orientation too.
        if (Points[I][40]==Points[I][39] && (I%2 || !Points[I].ContainsByPredicate(
            [](const FVector& P){return !P.IsZero();}))) continue;
        auto* Last=ActorAt(Leg,"Sections",40,39);
        if (!Last || !Terminal[I].IsNormalized()) return false;
        const FVector Edge=Points[I][40]-Points[I][39];
        // У только что выдвинутой секции длина может быть меньше порога
        // GetSafeNormal. Ненулевой отрезок всё равно задаёт направление,
        // как в FLimbChange::Prepare. Точный нуль обработан выше.
        const double Length=Edge.Size();
        if (!(Length>0.) || !Terminal[I].GetAxisZ().Equals(Edge/Length,1.e-5))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Pose axis refused slot %d length %.10g"),I,Length);
            return false;
        }
        // The quaternion-to-rotator shortcut snaps near-polar pitch to 90°.
        // Keep small counter-rotations of a planted claw through the pole.
        const FRotator Rotation=FTransform(Terminal[I]).ToMatrixNoScale().Rotator();
        if (!Rotation.Quaternion().Equals(Terminal[I],1.e-7)) return false;
        auto& Changes=Batch[I].Changes;
        if (Changes.IsEmpty() || Changes.Last().Section!=Last)
            Changes.Add({Last,Points[I][39],Points[I][40],Rotation,Length});
        else Changes.Last().Rotation=Rotation;
    }
    for (const auto& Limb:Batch)
        if (!Limb.Changes.IsEmpty() && !Limb.Commit(true)) return false;
    const FVector Before=Body->GetActorLocation();
    if (!Body->SetActorTransform(Transform,false,nullptr,ETeleportType::None)) return false;
    // SceneComponent converts the quaternion back to an Euler rotator when
    // storing relative transforms. Use its exact setter at a pitch pole and
    // propagate the corrected orientation to attached eyes and claws.
    auto Exact=[](USceneComponent* C,const FQuat& Q)
    {
        if (!C) return false;
        if (!C->GetRelativeRotation().Quaternion().Equals(Q,1.e-8))
        {
            C->SetRelativeRotationExact(FTransform(Q).ToMatrixNoScale().Rotator(),false,nullptr,ETeleportType::None);
            C->UpdateComponentToWorld();
        }
        return C->GetRelativeRotation().Quaternion().Equals(Q,1.e-7);
    };
    auto* Root=Body->GetRootComponent();
    if (Body->GetAttachParentActor() || !Exact(Root,Transform.GetRotation())) return false;
    // В начале плавного подъёма смещение может быть меньше допуска
    // InternalSetWorldLocationAndRotation, но больше допуска сверки позы.
    // Уточняем только пропущенный сдвиг пустого корня. UE передаёт
    // дочерним компонентам обновление без флага SkipPhysicsUpdate.
    const FVector Target=Transform.GetLocation();
    if (!Before.Equals(Target,1.e-6) && Before.Equals(Target,UE_KINDA_SMALL_NUMBER) &&
        Root->GetComponentLocation()==Before && Root->GetClass()==USceneComponent::StaticClass() &&
        !Root->GetAttachParent() && Root->IsRegistered() && Root->Mobility==EComponentMobility::Movable)
    {
        Root->SetWorldLocationAndRotationNoPhysics(Target,Root->GetRelativeRotation());
        if (!Root->IsDeferringMovementUpdates()) Root->UpdateOverlaps();
    }
    for (int I=0; I<8; ++I)
    {
        if (Points[I][40]==Points[I][39])
        {
            // UpdateHeadMount also goes through Euler angles when the
            // last section closes. Preserve its actual pre-fold rotation,
            // including near a pitch pole during a recovery lean.
            const auto& Changes=Batch[I].Changes;
            if (!Changes.IsEmpty() && Changes.Last().Section==ActorAt(Batch[I].Leg,"Sections",40,39) &&
                !Exact(ObjectField<USceneComponent>(Batch[I].Leg,"HeadMount"),Changes.Last().Rotation.Quaternion()))
                return false;
            continue;
        }
        if (!Exact(ObjectField<USceneComponent>(Batch[I].Leg,"HeadMount"),Terminal[I])) return false;
        auto* Last=ActorAt(Batch[I].Leg,"Sections",40,39);
        if (!Exact(ObjectField<USceneComponent>(Last,"Cylinder"),Terminal[I])) return false;
        if (Flag(Last,"bContactSensorEnabled") &&
            !Exact(ObjectField<USceneComponent>(Last,"ContactCylinder"),Terminal[I])) return false;
    }
    if (Body->GetActorTransform().Equals(Transform,1.e-6)) return true;
    UE_LOG(LogTemp,Verbose,TEXT("Pose root refused displacement %.10g remainder %.10g angle %.10g"),
        (Before-Target).Size(),(Body->GetActorLocation()-Target).Size(),Body->GetActorQuat().AngularDistance(Transform.GetRotation()));
    return false;
}

bool UBeholderGaitMathLibrary::ApplyLimbPose(AActor* Leg, const TArray<FVector>& Targets)
{
    GaitMeter::FSample Timer(GaitMeter::Pose);
    FLimbChange Change;
    return IsInGameThread() && Change.Prepare(Leg,Targets) && Change.Commit();
}

bool UBeholderGaitMathLibrary::ApplyBodyPoses(AActor* Body)
{
    GaitMeter::FSample Timer(GaitMeter::Pose);
    if (!IsInGameThread() || !Flag(Body,"BalanceActive") || !Flag(Body,"BodyShiftSaved")) return false;
    FLimbChange Batch[8];
    for (int32 I=0; I<8; ++I)
    {
        auto* Driver = ActorAt(Body,"BodyShiftDrivers",8,I);
        auto* Leg = ObjectField<AActor>(Driver,"Leg7ZLeg");
        auto* Points = Vectors(Driver,"NudgePoints");
        if (!Points || !Flag(Driver,"ShiftSaved") || !Batch[I].Prepare(Leg,*Points)) return false;
        for (int32 K=0; K<I; ++K) if (Batch[K].Leg==Leg) return false;
    }
    // Caller holds all eight snapshots and rolls back on any commit/readback failure.
    for (const auto& Change : Batch) if (!Change.Commit()) return false;
    return true;
}

bool UBeholderGaitMathLibrary::PublishGaitSkin(AActor* Driver)
{
    GaitMeter::FSample Timer(GaitMeter::Skin);
    if (!IsInGameThread() || !IsValid(Driver) || !Driver->GetWorld() || !Driver->GetWorld()->IsGameWorld()) return false;
    auto* Skin = ObjectField<UProceduralMeshComponent>(Driver,"Leg7Skin");
    auto* Leg = ObjectField<AActor>(Driver,"Leg7ZLeg");
    auto* Root = ObjectField<USceneComponent>(Leg,"LegRoot");
    const auto* Points = Vectors(Leg,"Points");
    const double Width = Scalar(Leg,"RuntimeDiameter");
    if (!Skin || !Root || !Points || Points->Num()!=41 || !(Width>0) || !FMath::IsFinite(Width)) return false;
    TArray<FVector> Centers;
    Centers.Reserve(Points->Num());
    for (const FVector& P : *Points)
    {
        if (P.ContainsNaN()) return false;
        if (Centers.IsEmpty() || (P-Centers.Last()).Size()>1.e-6) Centers.Add(P);
    }
    Skin->SetWorldTransform(Root->GetComponentTransform(),false,nullptr,ETeleportType::TeleportPhysics);
    const FActorRefs Sections(Leg,"Sections",40);
    FSectionFields Fields;
    for (int32 I=0; I<40; ++I)
    {
        auto* Part=Sections[I];
        if (!Fields.Resolve(Part)) return false;
        auto* Cylinder=Fields.Mesh(Part);
        if (!Cylinder) return false;
        if (!Cylinder->bHiddenInGame) Cylinder->SetHiddenInGame(true,false);
    }
    if (Centers.Num()<2)
    {
        // The film in section 1 stays over the socket even with no visible shaft.
        if (auto* Shaft=Skin->GetProcMeshSection(0); Shaft && !Shaft->ProcVertexBuffer.IsEmpty())
            Skin->ClearMeshSection(0);
        return true;
    }
    // Keep every centre and the exact end rings in sync with the live
    // skeleton. Only change radial tessellation, with hysteresis so that
    // camera motion near the boundary doesn't recreate the mesh each tick.
    FProcMeshSection* Section = Skin->GetProcMeshSection(0);
    int Sides=16;
    if (Driver->GetWorld()->GetNetMode()==NM_Standalone)
    {
        auto* PC=Driver->GetWorld()->GetFirstPlayerController();
        auto* Camera=PC ? PC->PlayerCameraManager.Get() : nullptr;
        if (Camera)
        {
            const bool Coarse=Section && Section->ProcVertexBuffer.Num()==Centers.Num()*8;
            const auto Local=Root->GetComponentTransform().InverseTransformPosition(Camera->GetCameraLocation());
            const double Distance=Width*(Coarse ? 200. : 250.);
            if (!Centers.ContainsByPredicate([&](FVector P){return (P-Local).SizeSquared()<Distance*Distance;}))
                Sides=8;
        }
    }
    TArray<FVector> Verts, Normals;
    Verts.Reserve(Centers.Num()*Sides);
    Normals.Reserve(Centers.Num()*Sides);
    FVector Side = FVector::ZeroVector;
    const bool Tapered=GaitFilm::IsTracked(Driver);
    double Arc=0.;
    auto Unit = [](FVector V) { return UKismetMathLibrary::Normal(V); };
    for (int32 I=0; I<Centers.Num(); ++I)
    {
        const FVector P = Centers[I];
        if (I && Tapered) Arc+=FVector::Distance(P,Centers[I-1]);
        const double Radius=Tapered ? GaitFilm::ShaftRadius(Width,Arc) : .5*Width;
        const FVector Adjacent = Unit(Unit(P-Centers[FMath::Max(0,I-1)]) + Unit(Centers[FMath::Min(I+1,Centers.Num()-1)]-P));
        FVector Tangent = Unit(Unit(P-Guide(Centers,I,-1,Width)) + Unit(Guide(Centers,I,1,Width)-P));
        if (!I || I==Centers.Num()-1 || (Tangent|Adjacent)<.5) Tangent = Adjacent;
        Side -= Tangent*(Side|Tangent);
        Side = (!I || Side.Size()<.01) ? UKismetMathLibrary::GetRightVector(UKismetMathLibrary::MakeRotFromX(Tangent)) : Unit(Side);
        // All rings share the same 16 azimuths. Compute the perpendicular
        // just once per ring instead of building 16 rotation matrices.
        static const auto Circle=[]()
        {
            TStaticArray<FVector2D,16> Table;
            for (int J=0;J<16;++J)
                FMath::SinCos(&Table[J].Y,&Table[J].X,UE_DOUBLE_PI*J/8.);
            return Table;
        }();
        const FVector Across=Tangent^Side;
        for (int J=0;J<16;J+=16/Sides)
        {
            const auto& XY=Circle[J];
            const FVector Normal=Side*XY.X+Across*XY.Y;
            Normals.Add(Normal);
            Verts.Add(P + Normal*Radius);
        }
    }
    if (Section && Section->ProcVertexBuffer.Num()==Verts.Num() && Section->ProcIndexBuffer.Num()==6*Sides*(Centers.Num()-1))
    {
        for (int32 K=0; K<Verts.Num(); ++K)
        {
            const auto& Old = Section->ProcVertexBuffer[K];
            if (Old.Position!=Verts[K] || Old.Normal!=Normals[K])
            {
                Skin->UpdateMeshSection(0,Verts,Normals,{},{},{});
                break;
            }
        }
    }
    else
    {
        TArray<int32> Indices;
        Indices.Reserve(6*Sides*(Centers.Num()-1));
        for (int32 I=0; I<Centers.Num()-1; ++I)
        for (int32 J=0; J<Sides; ++J)
        {
            const int32 A = I*Sides+J, B = I*Sides+(J+1)%Sides;
            Indices.Append({A,A+Sides,B,B,A+Sides,B+Sides});
        }
        Skin->CreateMeshSection(0,Verts,Indices,Normals,{},{},{},false);
    }
    return true;
}
