#pragma once

#include "CoreMinimal.h"

namespace GaitFootholds
{
// Coordinates are relative to the entry stance, in the travel frame.
struct FSite
{
    FVector P;
    double Penalty;
    int Anchor;
};

// Each socket has its own acyclic graph. Include the current contact and
// the required exit in the graph so a good-looking dead end cannot win.
inline bool Select(TArray<FSite>& Sites,double Preferred)
{
    if (Sites.Num()<2) return false;
    Sites.Sort([](const FSite& A,const FSite& B){ return A.P.X<B.P.X; });
    struct FLink { double Cost=BIG_NUMBER; int Parent=-1; };
    TArray<FLink> Links;
    Links.SetNum(Sites.Num());
    Links[0].Cost=0.;
    for (int I=1;I<Sites.Num();++I)
    for (int J=I-1;J>=0;--J)
    {
        const FVector D=Sites[I].P-Sites[J].P;
        if (D.X>145.) break;
        if (D.X<32. || D.Size()>150. || FMath::Abs(D.Z)>58. || Links[J].Cost>=BIG_NUMBER) continue;
        const double Cost=Links[J].Cost+Sites[I].Penalty+.65+FMath::Square((D.X-Preferred)/43.)+
            FMath::Square(D.Y/42.)+FMath::Square(D.Z/45.);
        if (Cost<Links[I].Cost) Links[I]={Cost,J};
    }
    if (Links.Last().Parent<0) return false;
    TArray<FSite> Path;
    for (int I=Sites.Num()-1;I>=0;I=Links[I].Parent) Path.Insert(Sites[I],0);
    Sites=MoveTemp(Path);
    return true;
}

// Interleave the four paths. A state has one cursor per foot, plus the
// previous swing. Keep the cheapest entries at each depth, favouring small
// shifts of the loaded diagonal and a usable stance on both sides.
inline bool Sequence(const TArray<FSite> (&Paths)[4],int Last,TArray<int>& Order)
{
    struct FNode
    {
        int Index[4]={};
        int Foot=-1,Parent=-1;
        double Cost=0.,Center=0.;
    };
    int Total=0;
    for (const auto& Path:Paths)
    {
        if (Path.Num()<2 || Path.Num()>32) return false;
        Total+=Path.Num()-1;
    }
    TArray<FNode> Nodes;
    Nodes.AddDefaulted();
    Nodes[0].Foot=Last;
    int Begin=0;
    for (int Depth=0;Depth<Total;++Depth)
    {
        TArray<FNode> Layer;
        TMap<uint32,int> Seen;
        for (int J=Begin;J<Nodes.Num();++J)
        for (int K=0;K<4;++K)
        {
            FNode Next=Nodes[J];
            if (K==Next.Foot || ++Next.Index[K]>=Paths[K].Num()) continue;
            uint32 Key=K;
            double X=0.,Low=BIG_NUMBER,High=-BIG_NUMBER;
            bool Valid=true;
            for (int I=0;I<4;++I)
            {
                Key=(Key<<5)|Next.Index[I];
                const auto& P=Paths[I][Next.Index[I]].P;
                if (I!=K)
                {
                    Low=FMath::Min(Low,P.X);
                    High=FMath::Max(High,P.X);
                    if (I!=(K^3)) X+=.5*P.X;
                }
                if (I>=2) continue;
                const double Span=Paths[I+2][Next.Index[I+2]].P.X-P.X;
                if (Span<55. || Span>277.) Valid=false;
                Next.Cost+=FMath::Square((Span-161.)/110.);
            }
            if (!Valid || High-Low<55.) continue;
            const double Shift=X-Next.Center;
            Next.Cost+=FMath::Square((Shift-22.)/45.)+FMath::Square(FMath::Min(0.,Shift)/9.);
            for (int I:{0,2})
                Next.Cost+=FMath::Square((Paths[I][Next.Index[I]].P.X-Paths[I+1][Next.Index[I+1]].P.X)/110.);
            Next.Center=X;
            Next.Foot=K;
            Next.Parent=J;
            if (const int* Existing=Seen.Find(Key))
            {
                if (Next.Cost<Layer[*Existing].Cost) Layer[*Existing]=Next;
            }
            else Seen.Add(Key,Layer.Add(Next));
        }
        if (Layer.IsEmpty()) return false;
        Layer.Sort([](const FNode& A,const FNode& B){ return A.Cost<B.Cost; });
        Begin=Nodes.Num();
        Nodes.Append(Layer.GetData(),FMath::Min(96,Layer.Num()));
    }
    Order.Reset();
    for (int I=Begin;I>0;I=Nodes[I].Parent) Order.Insert(Nodes[I].Foot,0);
    return Order.Num()==Total;
}
}
