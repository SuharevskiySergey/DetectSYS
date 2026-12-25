#pragma once

#include "GaitTerrain.h"

namespace GaitScatter
{
// Travel-frame coordinates, relative to the incoming body. Slots are
// ordered rear-left, rear-right, front-left, front-right in this frame.
struct FSite
{
    FVector P,Head[4];
    int Anchor[4]={-1,-1,-1,-1};
    double Risk[4]={};
};

struct FTransfer
{
    int Foot=-1,Site=-1;
    FVector Center=FVector::ZeroVector;
    double Pitch=0.,Yaw=0.;
    uint64 Transition=0;
};

// Find a common section of the unloaded tripod and both loaded quadrangles.
// Score candidate mass centres against all five socket-to-eye distances.
inline double Corridor(const FSite* const Feet[4],const FSite& To,int K,double From,
    const FVector Roots[4],double Reach,FTransfer& Out)
{
    FVector2D Hull[4];
    double Lo=BIG_NUMBER,Hi=-BIG_NUMBER,Top=To.P.Z,Bottom=Top;
    int N=0;
    for (int I=0;I<4;++I)
    {
        const FVector A=Feet[I]->P;
        Top=FMath::Max(Top,A.Z);
        Bottom=FMath::Min(Bottom,A.Z);
        if (I==K) continue;
        Hull[N++]=FVector2D(A);
        Lo=FMath::Min(Lo,A.X);
        Hi=FMath::Max(Hi,A.X);
    }
    if (Hi<From+2. || Hi-Lo<24. || Top-Bottom>200.) return BIG_NUMBER;
    const FVector Mid=(Feet[K^1]->P+Feet[K^2]->P)*.5;
    const bool Drop=Top-Bottom>78.;
    const double Pitch=FMath::Atan2(.5*(Feet[2]->P.Z+Feet[3]->P.Z-Feet[0]->P.Z-Feet[1]->P.Z),
        FMath::Max(60.,.5*(Feet[2]->P.X+Feet[3]->P.X-Feet[0]->P.X-Feet[1]->P.X)));
    const double Angle=FMath::Clamp(Pitch,-.42,.35);
    // Turn a forward socket toward a long descending reach before
    // unloading. The frame rotates as a whole, including the rear pair.
    const double Yaw=K>=2 && To.P.Z<Top-85. && To.P.X>Hi+140. ? (K%2 ? -.39 : .39) : 0.;
    const FQuat Q=FQuat(FVector::UpVector,Yaw)*FQuat(FVector::RightVector,-Angle);
    FVector Base[5];
    for (int I=0;I<4;++I) Base[I]=Feet[I]->Head[I]-Q.RotateVector(Roots[I]);
    Base[4]=To.Head[K]-Q.RotateVector(Roots[K]);
    double Best=BIG_NUMBER;
    auto Test=[&](double X)
    {
        if (X<From+1. || X>=Hi) return;
        double L=-BIG_NUMBER,H=BIG_NUMBER;
        if (!GaitTerrain::SupportBand(MakeConstArrayView(Hull,3),X,Drop ? .043 : .067,L,H)) return;
        for (FVector V:{Feet[K]->P,To.P})
        {
            Hull[3]=FVector2D(V);
            if (!GaitTerrain::SupportBand(MakeConstArrayView(Hull,4),X,Drop ? .041 : .05,L,H)) return;
        }
        // Include both endpoints of long descents. A near edge requires
        // crouching before the first foot goes down, not after touchdown.
        const double Y=.5*(L+H);
        double Height=Top+105.;
        if (Drop)
        {
            Height=Bottom+106.;
            for (int I=0;I<5;++I)
            {
                const FVector P=I==4 ? To.P : Feet[I]->P;
                Height=FMath::Max(Height,P.Z+73.-.7*FMath::Max(0.,X-P.X-55.));
            }
        }
        const FVector C(X,Y,Height);
        double Longest=0.;
        for (const FVector& B:Base) Longest=FMath::Max(Longest,(B-C).SizeSquared());
        if (Longest>Reach*Reach) return;
        const double Cost=FMath::Square((X-Mid.X)/95.)+FMath::Square((Y-Mid.Y)/105.)+
            4.*FMath::Square(Longest/(Reach*Reach))+12./(8.+H-L);
        if (Cost<Best) { Best=Cost; Out.Center=C; Out.Pitch=Angle; Out.Yaw=Yaw; }
    };
    for (double T:{0.,.11,-.11,.22,-.22}) Test(Mid.X+(Hi-Lo)*T);
    if (Drop || Best==BIG_NUMBER)
        for (double X=Hi-3.;X>FMath::Max(Lo,From);X-=Drop ? 1. : 4.) Test(X);
    return Best;
}

// Each move advances one cursor through measured patches. A patch can
// be reused after a different foot leaves it, but never double-booked.
inline bool Search(const TArray<FSite>& Sites,int Last,const FVector Roots[4],double Reach,
    TArray<FTransfer>& Path,double SwingSpeed,TConstArrayView<uint64> Rejected={})
{
    struct FNode
    {
        int Index[4]={0,1,2,3};
        int Parent=-1;
        FTransfer Move;
        double Cost=0.,Score=0.,Seconds=0.;
    };
    TArray<FNode> Nodes;
    Nodes.AddDefaulted();
    Nodes[0].Move.Foot=Last;
    int Begin=0;
    const int End=Sites.Num()-4;
    if (End<5 || End>240) return false;
    int Winner=-1,FinishDepth=111,Options=0;
    double Best=BIG_NUMBER;
    for (int Depth=0;Depth<=FinishDepth;++Depth)
    {
        TArray<FNode> Layer;
        TMap<uint64,int> Seen;
        for (int J=Begin;J<Nodes.Num();++J)
        {
            const FNode& Prev=Nodes[J];
            const FSite* Feet[4];
            bool Done=true;
            for (int I=0;I<4;++I)
            {
                Feet[I]=&Sites[Prev.Index[I]];
                Done&=Prev.Index[I]==End+I;
            }
            if (Done)
            {
                // Arriving in fewer swings can require longer reaches and
                // a larger weight shift. Compare complete alternatives in
                // seconds, charging for tight support bands and extension.
                ++Options;
                const double Cost=Prev.Seconds+.12*Prev.Cost;
                if (Cost<Best) { Best=Cost; Winner=J; }
                FinishDepth=FMath::Min(FinishDepth,Depth+2);
                continue;
            }
            if (Depth==FinishDepth || Prev.Seconds+.12*Prev.Cost>=Best) continue;
            for (int K=0;K<4;++K)
            {
                if (K==Prev.Move.Foot || Prev.Index[K]>=End) continue;
                for (int I=4;I<Sites.Num();++I)
                {
                    const auto& To=Sites[I];
                    if (To.Anchor[K]<0) continue;
                    const FVector D=To.P-Feet[K]->P;
                    if (D.X<21. || D.X>333. || FMath::Abs(D.Y)>178. || FMath::Abs(D.Z)>176.) continue;
                    const double Span=(To.P.X-Feet[K^2]->P.X)*(K>=2 ? 1. : -1.);
                    if (Span<34. || Span>2.*Reach) continue;
                    const FVector Across=To.P-Feet[K^1]->P;
                    if (FMath::Abs(Across.X)>240. || Across.Y*(K%2 ? 1. : -1.)<12. ||
                        FMath::Abs(Across.Y)>285.) continue;
                    if ((To.P-Feet[K^3]->P).Size2D()<35.) continue;
                    FNode Next=Prev;
                    Next.Index[K]=I;
                    Next.Parent=J;
                    Next.Move.Foot=K;
                    Next.Move.Site=I;
                    const double Effort=Corridor(Feet,To,K,Prev.Move.Center.X,Roots,Reach,Next.Move);
                    if (Effort==BIG_NUMBER) continue;
                    const FVector Shift=Next.Move.Center-Prev.Move.Center;
                    const double Transfer=Shift.Size();
                    // Compare the three feet that would actually carry
                    // the swing. A marginal digit matters most on the
                    // heavily loaded side of the support triangle.
                    const int A=K^1,B=K^2,C=K^3;
                    const FVector2D U(Feet[B]->P-Feet[A]->P),V(Feet[C]->P-Feet[A]->P);
                    const FVector2D W(Next.Move.Center-Feet[A]->P);
                    const double Det=U^V;
                    if (FMath::Abs(Det)<.01) continue;
                    const double WB=(W^V)/Det,WC=(U^W)/Det,WA=1.-WB-WC;
                    const double Risk=WA*Feet[A]->Risk[A]+WB*Feet[B]->Risk[B]+WC*Feet[C]->Risk[C];
                    Next.Seconds+=(D.Size2D()+FMath::Abs(D.Z)+38.)/SwingSpeed+
                        FMath::Max3(.38,Transfer/65.,FMath::Sqrt(Transfer/32.));
                    Next.Cost+=1.5+Effort+.45*Risk+.15*To.Risk[K]+FMath::Square((Span-156.)/117.)+
                        FMath::Square(Across.X/140.)+FMath::Square((FMath::Abs(Across.Y)-155.)/115.)+
                        FMath::Square(D.Y/92.)+D.Size()/125.+Transfer/85.;
                    uint64 Key=K;
                    double Progress=0.;
                    for (int M:Next.Index) { Key=(Key<<8)|M; Progress+=Sites[M].P.X; }
                    // Ключ отказа включает и прежнюю точку переносимой лапы.
                    // Та же посадка с другой тройкой опор остаётся доступной.
                    Next.Move.Transition=(Key<<8)|Prev.Index[K];
                    if (Rejected.Contains(Next.Move.Transition)) continue;
                    Next.Score=Next.Cost+.6*Next.Seconds-.071*Progress;
                    if (int* Existing=Seen.Find(Key))
                    {
                        if (Next.Score<Layer[*Existing].Score) Layer[*Existing]=Next;
                    }
                    else Seen.Add(Key,Layer.Add(Next));
                }
            }
        }
        if (Layer.IsEmpty())
        {
            if (Winner>=0) break;
            UE_LOG(LogTemp,Warning,TEXT("Scatter exhausted depth %d after %s"),Depth,*Nodes[Begin].Move.Center.ToString());
            return false;
        }
        Layer.Sort([](const FNode& A,const FNode& B){return A.Score<B.Score;});
        Begin=Nodes.Num();
        Nodes.Append(Layer.GetData(),FMath::Min(192,Layer.Num()));
    }
    if (Winner<0) return false;
    Path.Reset();
    for (int I=Winner;I>0;I=Nodes[I].Parent) Path.Insert(Nodes[I].Move,0);
    UE_LOG(LogTemp,Display,TEXT("Scatter compared %d finishes, nominal %.2fs penalty %.2f"),
        Options,Nodes[Winner].Seconds,.12*Nodes[Winner].Cost);
    return true;
}
}
