#pragma once

#include "CoreMinimal.h"

namespace GaitTerrain
{
// A station is a longitudinal coordinate, not a height shared by the feet.
// The two lanes and the two sockets in each lane are tested independently.
struct FStation
{
    double X;
    double Z;
    int Patch;
    bool Rear,Front;
};

struct FMove
{
    int Row,Station;
};

// Shortest path in (rear station, front station). Both coordinates only
// increase, so a single sweep in topological order suffices. Cost favours
// a usable stance, smaller reaches and fewer changes of support.
inline bool Search(const TArray<FStation>& Sites,int FrontStart,int RearEnd,
    double Span,double Reach,TArray<FMove>& Moves)
{
    const int N=Sites.Num();
    if (N<4 || N>64) return false;
    struct FNode { double Cost=BIG_NUMBER; int Parent=-1; };
    TArray<FNode> Nodes;
    Nodes.SetNum(N*N);
    Nodes[FrontStart].Cost=0.;
    for (int R=0;R<N-1;++R)
    for (int F=R+1;F<N;++F)
    {
        const int From=R*N+F;
        if (Nodes[From].Parent<0 && From!=FrontStart) continue;
        for (int Row=0;Row<2;++Row)
        {
            const int Old=Row ? F : R;
            for (int I=Old+1;I<(Row ? N : F);++I)
            {
                const auto& Site=Sites[I];
                const double Step=Site.X-Sites[Old].X;
                if (Step>Reach) break;
                if (Step<18. || !(Row ? Site.Front : Site.Rear)) continue;
                const int A=Row ? R : I,B=Row ? I : F;
                const double Width=Sites[B].X-Sites[A].X;
                if (Width<48. || Width>264.) continue;
                // Don't straddle an entire load-bearing terrace. Establish
                // a four-foot stance there before leaving the far edge.
                bool Skipped=false;
                for (int J=A+1;J<B;++J)
                    if (Sites[J].Patch>=0 && Sites[J].Patch!=Sites[A].Patch &&
                        Sites[J].Patch!=Sites[B].Patch) { Skipped=true; break; }
                if (Skipped) continue;
                const double Dz=Site.Z-Sites[Old].Z;
                const double Cost=Nodes[From].Cost+1.+FMath::Square((Width-Span)/75.)+
                    FMath::Square(Step/105.)+FMath::Square(Dz/90.);
                auto& Next=Nodes[A*N+B];
                if (Cost<Next.Cost) Next={Cost,From};
            }
        }
    }
    Moves.Reset();
    for (int I=RearEnd*N+N-1;I!=FrontStart;)
    {
        const int Parent=Nodes[I].Parent;
        if (Parent<0) return false;
        const bool Front=I%N!=Parent%N;
        Moves.Insert(FMove{Front,Front ? I%N : I/N},0);
        I=Parent;
    }
    return true;
}

// Shape-preserving Hermite interpolation. The velocity of a knot is shared
// by the two adjoining phases, even when their durations differ.
struct FKnot
{
    FVector Center;
    double Pitch,Seconds;
    FVector Velocity=FVector::ZeroVector;
    double PitchRate=0.;
    int Count=0;

    void Join(const FKnot& A,const FKnot& B)
    {
        auto Slope=[&](double Before,double After)
        {
            if (Before*After<=0.) return 0.;
            return 2.*Before*After/(Before*B.Seconds+After*Seconds);
        };
        for (int I=0;I<3;++I) Velocity[I]=Slope(Center[I]-A.Center[I],B.Center[I]-Center[I]);
        PitchRate=Slope(Pitch-A.Pitch,B.Pitch-Pitch);
    }

    void Evaluate(const FKnot& A,double T,FVector& P,double& Angle) const
    {
        const double U=1.-T,H=T*T*(3.-2.*T),L=Seconds*T*U*U,R=Seconds*T*T*U;
        P=FMath::Lerp(A.Center,Center,H)+L*A.Velocity-R*Velocity;
        Angle=FMath::Lerp(A.Pitch,Pitch,H)+L*A.PitchRate-R*PitchRate;
    }
};
}
