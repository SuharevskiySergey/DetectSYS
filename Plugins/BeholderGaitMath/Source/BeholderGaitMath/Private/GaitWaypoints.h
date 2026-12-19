#pragma once

#include "CoreMinimal.h"

namespace GaitSurface
{
// A waypoint represents the body centre AND the supporting face. Two
// poses at the same location can require an entire corner transfer.
struct FWaypoint
{
    FVector Point,Normal;
    // Ground detour: retain the stance used to admit the corridor.
    // Zero for face transfers and routes without a prescribed footprint.
    double HalfSpan=0.;
};

template<class CanStand,class CanCross>
bool SearchFaces(FWaypoint Start,FVector Target,FVector FinishNormal,bool GroundOnly,
    CanStand Stand,CanCross Cross,TArray<FWaypoint>& Path)
{
    constexpr double Cell=40.;
    const FVector Axes[]={FVector::UpVector,FVector::ForwardVector,-FVector::ForwardVector,
        FVector::RightVector,-FVector::RightVector,-FVector::UpVector};
    struct FNode
    {
        FWaypoint Pose;
        int Parent;
        double Cost,Estimate;
        bool Closed=false;
    };
    TArray<FNode> Nodes;
    Nodes.Add({Start,-1,0.,(Start.Point-Target).Size()});
    for (int Expansion=0;Expansion<384;++Expansion)
    {
        int Best=-1;
        for (int I=0;I<Nodes.Num();++I)
            if (!Nodes[I].Closed && (Best<0 || Nodes[I].Estimate<Nodes[Best].Estimate)) Best=I;
        if (Best<0) break;
        Nodes[Best].Closed=true;
        const FNode Here=Nodes[Best];
        const auto& A=Here.Pose;
        const FVector Delta=Target-A.Point;
        if (Delta.Size()<.01 && (FinishNormal.IsZero() || (A.Normal|FinishNormal)>.999))
        {
            for (int I=Best;I>0;I=Nodes[I].Parent) Path.Add(Nodes[I].Pose);
            return !Path.IsEmpty(); // reverse order for popping at arrival
        }
        auto Visit=[&](FVector P,FVector N,double Price)
        {
            // Equal Manhattan paths otherwise alternate axes at every
            // cell on the return leg. Prefer a few deliberate turns.
            if (GroundOnly && Here.Parent>=0)
            {
                const FVector Incoming=(A.Point-Nodes[Here.Parent].Pose.Point).GetSafeNormal();
                if ((Incoming|(P-A.Point).GetSafeNormal())<.99) Price+=8.;
            }
            const double Cost=Here.Cost+Price;
            const int Id=Nodes.IndexOfByPredicate([&](const FNode& B){
                return B.Pose.Point.Equals(P,.01) && (B.Pose.Normal|N)>.999;
            });
            if (Id>=0 && (Nodes[Id].Closed || Nodes[Id].Cost<=Cost)) return;
            if (!Cross(A.Point,P) || !Stand(P,N)) return;
            const FNode New{{P,N},Best,Cost,Cost+(P-Target).Size()};
            if (Id>=0) Nodes[Id]=New;
            else Nodes.Add(New);
        };
        if (Delta.Size()<=Cell*1.75 && Delta.Size()>.01) Visit(Target,A.Normal,Delta.Size());
        for (const FVector& Axis:Axes)
        {
            if (FMath::Abs(Axis|A.Normal)<.01)
                Visit(A.Point+Axis*Cell,A.Normal,Cell);
            if (!GroundOnly && (Axis|A.Normal)>-.01 && (Axis|A.Normal)<.999)
                Visit(A.Point,Axis,65.);
        }
        if (!GroundOnly && !FinishNormal.IsZero() &&
            (FinishNormal|A.Normal)>-.01 && (FinishNormal|A.Normal)<.999)
            Visit(A.Point,FinishNormal,65.);
    }
    return false;
}
}
