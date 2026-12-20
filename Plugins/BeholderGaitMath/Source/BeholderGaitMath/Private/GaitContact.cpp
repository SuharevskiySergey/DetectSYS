#include "GaitContact.h"
#include "GaitClaws.h"
#include "Chaos/Convex.h"
#include "Engine/World.h"
#include "Physics/GenericPhysicsInterface.h"

namespace GaitClaws
{
struct FHulls
{
    TUniquePtr<Chaos::FConvex> Shapes[3];
    FVector Pivot;
};

TSharedPtr<FHulls> MakeHulls(double Scale)
{
    auto Result=MakeShared<FHulls>();
    Result->Pivot=FVector(0.,.000004025,0.)*Scale;
    for (int I=0;I<3;++I)
    {
        TArray<Chaos::FConvex::FVec3Type> V;
        for (int J=0;J<4;++J) V.Emplace(FVector3f(Vertex(I,J,0.,Scale)-Result->Pivot));
        Result->Shapes[I]=MakeUnique<Chaos::FConvex>(V,0.);
    }
    return Result;
}

bool Sweep(const FHulls& Hulls,int Digit,double Angle,FQuat Head,const UWorld* World,
    const FCollisionQueryParams& Query,FVector From,FVector To,FHitResult& Hit)
{
    const FVector Offset=Head.RotateVector(Hulls.Pivot);
    const FQuat Q=(Head*Orbit(Digit,Angle)).GetNormalized();
    return FGenericPhysicsInterface::GeomSweepSingle<FPhysicsGeometry>(World,*Hulls.Shapes[Digit],
        Q,Hit,From+Offset,To+Offset,ECC_Visibility,Query,FCollisionResponseParams::DefaultResponseParam);
}
}
