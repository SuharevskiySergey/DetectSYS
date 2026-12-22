#include "GaitFilm.h"
#include "GaitBindings.h"
#include "Components/ChildActorComponent.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

namespace GaitFilm
{
namespace
{
using namespace GaitBindings;
constexpr int Rows=15, Sides=36, Stride=Sides+1, Count=Rows*Stride;

struct FPattern
{
    TArray<int32> Indices;
    TArray<FVector2D> UV[8];
    FVector Circle[Stride];

    FPattern()
    {
        for (int J=0;J<=Sides;++J)
        {
            const double Angle=2.*UE_DOUBLE_PI*(J%Sides)/Sides;
            Circle[J]={FMath::Cos(Angle),FMath::Sin(Angle),FMath::Cos(6.*Angle)};
        }
        // Duplicate the seam: positions and normals match, U spans one full turn.
        for (int I=0;I<Rows;++I)
        for (int J=0;J<=Sides;++J)
        {
            for (int K=0;K<8;++K)
                UV[K].Emplace(double(J)/Sides+FMath::Frac(K*.381966),double(I)/(Rows-1));
            if (I==Rows-1 || J==Sides) continue;
            const int A=I*Stride+J, B=A+1;
            Indices.Append({A,A+Stride,B,B,A+Stride,B+Stride});
        }
    }
};

struct FSocket
{
    TWeakObjectPtr<UProceduralMeshComponent> Mesh;
    TArray<FVector> Last, Vertices, Normals;
    FVector Centres[Rows];
    double Reach=0.;
    bool Settled=false;

    void Update(AActor* Driver,int Slot,UMaterialInterface* Material,double Dt);
};

struct FBody
{
    TWeakObjectPtr<UMaterialInterface> Material;
    FSocket Sockets[8];
};
TMap<TWeakObjectPtr<AActor>,TUniquePtr<FBody>> Bodies;

void FSocket::Update(AActor* Driver,int Slot,UMaterialInterface* Material,double Dt)
{
    auto* Skin=ObjectField<UProceduralMeshComponent>(Driver,"Leg7Skin");
    auto* Leg=ObjectField<AActor>(Driver,"Leg7ZLeg");
    auto* Array=Field<FArrayProperty>(Leg,"Points");
    auto* Inner=Array ? CastField<FStructProperty>(Array->Inner) : nullptr;
    const double Width=Scalar(Leg,"RuntimeDiameter");
    if (!Skin || !Inner || Inner->Struct!=TBaseStructure<FVector>::Get() ||
        !FMath::IsFinite(Width) || Width<=0. || Skin->GetCollisionEnabled()!=ECollisionEnabled::NoCollision) return;
    const auto& Points=*Array->ContainerPtrToValuePtr<TArray<FVector>>(Leg);
    if (Points.Num()!=41) return;
    const auto* Section=Skin->GetProcMeshSection(1);
    const bool Same=Mesh.Get()==Skin;
    const bool Exists=Same && Section && Section->ProcVertexBuffer.Num()==Count;
    if (Exists && Settled && Points==Last) return;

    // Compress coincident sections so a completely seated eye has one point.
    TArray<FVector,TInlineAllocator<41>> Path;
    TArray<double,TInlineAllocator<41>> Arc;
    for (const FVector& P:Points)
    {
        if (P.ContainsNaN()) return;
        const double DS=Path.IsEmpty() ? 0. : FVector::Distance(Path.Last(),P);
        if (!Path.IsEmpty() && DS<=1.e-6) continue;
        Arc.Add(Arc.IsEmpty() ? 0. : Arc.Last()+DS);
        Path.Add(P);
    }
    const double Length=Arc.Last();
    auto Sample=[&](double S)
    {
        if (S<=0.) return Path[0];
        if (S>=Length) return Path.Last();
        int J=1;
        while (Arc[J]<S) ++J;
        return FMath::Lerp(Path[J-1],Path[J],(S-Arc[J-1])/(Arc[J]-Arc[J-1]));
    };
    // All distances are socket-local. The cuff follows arclength, never the
    // chord through the bent limb. Limit lag as the head returns to its seat.
    const double Memory=Same ? FMath::Exp(-Dt/.15) : 0.;
    const double Target=.30*Length;
    Reach=FMath::Min3(FMath::Lerp(Target,Reach,Memory),.54*Length,
        FMath::Max(Length-29.,0.)+.3*FMath::Min(Length,42.));
    Settled=FMath::Abs(Reach-Target)<.012;
    if (Settled) Reach=Target;
    const double Stretch=FMath::SmoothStep(0.,80.,Length);
    const double Gap=FMath::Max(0.,Length-Reach-1.8);
    const double Head=FMath::Sqrt(FMath::Max(0.,26.9*26.9-Gap*Gap));
    const double Edge=FMath::Max(.86*ShaftRadius(Width,Reach),Head-.9);
    static const FPattern Pattern;
    Vertices.SetNumUninitialized(Count);
    Normals.SetNumUninitialized(Count);
    FVector Side=FVector::RightVector;
    for (int I=0;I<Rows;++I)
    {
        const double T=double(I)/(Rows-1), Bulge=FMath::Sin(UE_DOUBLE_PI*T);
        const double S=Reach*(.18*T+.82*FMath::Pow(T,1.42));
        FVector Centre=Sample(S);
        Centre.X+=-2.*FMath::Pow(1.-T,9.)+1.8*(1.-Stretch)*T+(4.6-1.4*Stretch)*Bulge;
        if (Same && I>0 && I<Rows-1)
        {
            FVector Drag=Centres[I]-Centre;
            Drag.X=0.;
            Drag=(Drag*(.88*Memory*Bulge)).GetClampedToMaxSize(4.5);
            Centre+=Drag;
            if (Drag.SizeSquared()>.0001) Settled=false;
        }
        Centres[I]=Centre;
        const double D=12.+12.*(1.-T);
        const FVector Axis=(Sample(S+D)-Sample(S-D)).GetSafeNormal();
        const FVector Tangent=FMath::Lerp(FVector::ForwardVector,Axis,
            Stretch*FMath::SmoothStep(.1,.95,T)).GetSafeNormal(UE_SMALL_NUMBER,FVector::ForwardVector);
        if (FMath::Abs(Side|Tangent)>.995)
            Side=FMath::Abs(Tangent.Y)<.9 ? FVector::RightVector : FVector::UpVector;
        Side=(Side-Tangent*(Tangent|Side)).GetSafeNormal();
        const FVector Across=Tangent^Side;
        // The wide rim overlaps the shell behind its 60 cm cutout.
        const double Radius=Edge+(63.-Edge)*FMath::Pow(1.-T,1.+.85*Stretch)+Bulge*(.95+.9*Stretch);
        for (int J=0;J<=Sides;++J)
        {
            const auto& Q=Pattern.Circle[J];
            Vertices[I*Stride+J]=Centre+(Side*Q.X+Across*Q.Y)*(Radius+Bulge*(.95-.48*Stretch)*Q.Z);
        }
    }
    for (int I=0;I<Rows;++I)
    for (int J=0;J<=Sides;++J)
    {
        const int A=I*Stride, K=A+J;
        const FVector Around=Vertices[A+(J+1)%Sides]-Vertices[A+(J+Sides-1)%Sides];
        const FVector Along=Vertices[I==Rows-1 ? K : K+Stride]-Vertices[I ? K-Stride : K];
        Normals[K]=I ? (Around^Along).GetSafeNormal(UE_SMALL_NUMBER,FVector::ForwardVector) :
            FVector(190.,Vertices[K].Y,Vertices[K].Z).GetSafeNormal();
    }
    if (Exists)
        Skin->UpdateMeshSection(1,Vertices,Normals,Pattern.UV[Slot],{},{});
    else
    {
        Skin->SetMaterial(1,Material);
        Skin->CreateMeshSection(1,Vertices,Pattern.Indices,Normals,Pattern.UV[Slot],{},{},false);
    }
    Mesh=Skin;
    Last=Points;
}
}

void Track(AActor* Body)
{
    if (Body->GetNetMode()==NM_DedicatedServer || Bodies.Contains(Body)) return;
    auto* Material=LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Game/BeholderPrototype/Materials/M_BeholderSocketFilm.M_BeholderSocketFilm"));
    if (Material) Bodies.Add(Body,MakeUnique<FBody>())->Material=Material;
}

bool IsTracked(AActor* Driver)
{
    auto* Shell=GaitBindings::ObjectField<USceneComponent>(Driver,"HostShell");
    return Shell && Bodies.Contains(Shell->GetOwner());
}

void Tick(UWorld* World,double Dt)
{
    static const FName Names[]={"Driver0","Driver1","Driver2","Driver3","Driver4","Driver5","Driver6","Driver7"};
    for (auto It=Bodies.CreateIterator();It;++It)
    {
        auto* Body=It.Key().Get();
        auto* Material=It.Value()->Material.Get();
        if (!Body || !Material) { It.RemoveCurrent(); continue; }
        if (Body->GetWorld()!=World) continue;
        for (int I=0;I<8;++I)
        {
            auto* Mount=GaitBindings::ObjectField<UChildActorComponent>(Body,Names[I]);
            if (Mount) It.Value()->Sockets[I].Update(Mount->GetChildActor(),I,Material,Dt);
        }
    }
}

void Forget(UWorld* World)
{
    for (auto It=Bodies.CreateIterator();It;++It)
        if (!World || !It.Key().IsValid() || It.Key()->GetWorld()==World) It.RemoveCurrent();
}
}
