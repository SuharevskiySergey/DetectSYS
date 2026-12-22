// Standalone harness only. Unreal uses FVector and FMath::SegmentDistToSegmentSafe.
#include "../../Plugins/BeholderGaitMath/Source/BeholderGaitMath/Private/GaitSweep.h"
#include <cassert>
#include <iostream>
#include <limits>
#include <string>

struct Vec
{
    double X, Y, Z;
    Vec(double S = 0) : X(S), Y(S), Z(S) {}
    Vec(double A, double B, double C) : X(A), Y(B), Z(C) {}
    Vec operator+(Vec V) const { return {X+V.X, Y+V.Y, Z+V.Z}; }
    Vec operator-(Vec V) const { return {X-V.X, Y-V.Y, Z-V.Z}; }
    Vec operator*(double S) const { return {X*S, Y*S, Z*S}; }
    bool operator==(const Vec&) const = default;
    double Dot(Vec V) const { return X*V.X + Y*V.Y + Z*V.Z; }
    Vec ComponentMin(Vec V) const { return {std::min(X,V.X),std::min(Y,V.Y),std::min(Z,V.Z)}; }
    Vec ComponentMax(Vec V) const { return {std::max(X,V.X),std::max(Y,V.Y),std::max(Z,V.Z)}; }
    static double Distance(Vec A, Vec B) { return std::sqrt((A-B).Dot(A-B)); }
};

static double PointDistance(Vec P, Vec A, Vec B)
{
    const Vec D = B-A;
    const double T = D.Dot(D) == 0 ? 0 : std::clamp((P-A).Dot(D)/D.Dot(D), 0., 1.);
    return Vec::Distance(P, A+D*T);
}

static double Measure(Vec A, Vec B, Vec C, Vec D)
{
    const Vec U = B-A, V = D-C, W = C-A;
    const double UU = U.Dot(U), VV = V.Dot(V), UV = U.Dot(V);
    const double Det = UU*VV - UV*UV;
    if (Det > 0)
    {
        const double S = (U.Dot(W)*VV - V.Dot(W)*UV)/Det;
        const double T = (U.Dot(W)*UV - V.Dot(W)*UU)/Det;
        if (S >= 0 && S <= 1 && T >= 0 && T <= 1) return Vec::Distance(A+U*S, C+V*T);
    }
    return std::min({PointDistance(A,C,D),PointDistance(B,C,D),PointDistance(C,A,B),PointDistance(D,A,B)});
}

int main()
{
    using namespace BeholderGait;
    Vec A[Slots*Points], B[Slots*Points];
    double Tubes[Slots], Eyes[Slots];
    FInputs<Vec> Input{{A,Slots*Points},{B,Slots*Points},{Tubes,Slots},{Eyes,Slots}};
    std::string Name;
    int Cases = 0;
    while (std::cin >> Name)
    {
        double Y, XMove, YMove, ZMove, Eye;
        bool Expected;
        if (!(std::cin >> Y >> XMove >> YMove >> ZMove >> Eye >> Expected)) return 2;
        for (int Slot = 0; Slot < Slots; ++Slot)
        {
            Tubes[Slot] = 1;
            Eyes[Slot] = Eye;
            for (int K = 0; K < Points; ++K)
            {
                const int I = Slot*Points + K;
                Vec P(K, Slot == 1 ? Y : Slot*1000., 0);
                if (Name == "crossing" && Slot == 1) P = Vec(20,K-20,0);
                if (Name == "collapsed" && Slot == 0) P = Vec();
                A[I] = P;
                B[I] = Slot == 1 ? P+Vec(XMove,YMove,ZMove) : P;
            }
        }
        if (CheckPair(Input,0,1,Measure) != Expected ||
            CheckTransition(Input,-1,Measure) != Expected ||
            CheckTransition(Input,1,Measure) != Expected ||
            !CheckTransition(Input,7,Measure))
        {
            std::cerr << "Mismatch: " << Name << '\n';
            return 1;
        }
        ++Cases;
    }
    if (!Cases) return 2;
    assert(!CheckPair(Input,1,0,Measure));
    assert(!CheckTransition(Input,8,Measure));
    assert(!CheckTransition(Input,-2,Measure));
    // Two parallel limbs: stagger their sockets so a thick root faces
    // a thin shaft, then align both roots. Include the two .05 cm pads.
    double Profile[Points-1];
    for (int K=0;K<Points-1;++K) Profile[K]=K<5 ? 3.75 : 2.5;
    for (int Slot=0;Slot<Slots;++Slot)
    {
        Tubes[Slot]=3.75;
        Input.Links[Slot]=Profile;
        Eyes[Slot]=1.;
    }
    auto Parallel=[&](double Stagger,double Y,double EndY)
    {
        for (int K=0;K<Points;++K)
        {
            A[K]=B[K]=Vec(5.*K,0,0);
            A[Points+K]=Vec(5.*K+Stagger,Y,0);
            B[Points+K]=Vec(5.*K+Stagger,EndY,0);
        }
        return CheckTransition(Input,-1,Measure);
    };
    assert(Parallel(50.,6.36,6.36));
    assert(!Parallel(50.,6.34,6.34));
    assert(!Parallel(50.,8.,6.34));
    assert(!Parallel(0.,7.59,7.59));
    assert(Parallel(0.,7.61,7.61));
    Input.After.Count--;
    assert(!CheckPair(Input,0,7,Measure));
    Input.After.Count++;
    Tubes[4] = 0;
    assert(!CheckPair(Input,0,7,Measure));
    Tubes[4] = 3.75;
    A[200].Z = std::numeric_limits<double>::quiet_NaN();
    assert(!CheckPair(Input,0,7,Measure));
    std::cout << Cases << " pair/batch comparisons, 5 tapered and 6 invalid inputs passed\n";
}
