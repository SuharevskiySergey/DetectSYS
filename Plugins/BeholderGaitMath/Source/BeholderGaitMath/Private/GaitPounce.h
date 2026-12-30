#pragma once

#include "GaitCat.h"

// Локальная система плана: начало на полу под шаром, X вдоль первой
// дуги, Z вверх. В отличие от начального приближения нет зеркальных лап.
namespace GaitPounce
{
using namespace GaitDynamics;
using GaitCat::R;
using GaitCat::Group;
using GaitCat::Moment;
using GaitCat::Offset;
using GaitCat::Height;
using GaitCat::Wrist;
using GaitCat::FWork;

inline FVector Arm(int K)
{
    return FVector((K&2) ? R : -R,(K&1) ? R : -R,K<4 ? -R : R);
}

struct FRole
{
    int Front;
    double Side;
    FRole(int K,FVector Direction,bool Alternate=false)
    {
        const auto A=Arm(K);
        const bool AlongX=(FMath::Abs(Direction.X)+1.e-7>=FMath::Abs(Direction.Y))!=Alternate;
        Front=(AlongX ? A.X*Direction.X : A.Y*Direction.Y)>0.;
        Side=FMath::Sign(AlongX ? A.Y*Direction.X : -A.X*Direction.Y);
    }
};

struct FPose
{
    FVector G=FVector::ZeroVector,V=FVector::ZeroVector,L=FVector::ZeroVector;
    FQuat Q;
    FVector Hand[4],Speed[4];
    FVector Bias() const { return Q.GetAxisZ()*Offset; }
    FVector Center() const { return G-Bias(); }
    FVector Socket(int K) const { return Center()+Q.RotateVector(Arm(K)); }
    FVector Span(int K) const { return Socket(K)-Hand[K]; }
    FVector Omega() const;
    FVector Velocity() const { return V-(Omega()^Bias()); }
    FVector Travel() const { return (V*Group+(Speed[0]+Speed[1]+Speed[2]+Speed[3])*HeadMass)/Mass; }
};

struct FInterval
{
    FPose Start;
    double Dt=0.;
    int Mask=0;
    FVector Drive[4],Change[4],Push[4];
    double Impulse[4]{};
    GaitCat::FSpring Spring[4];
    FWork Work;
    double Returned=0.,Dissipated=0.;
    FVector Accel,Jerk,FirstMoment,LastMoment;
    bool Held(int K) const { return (Mask & (1<<K))!=0; }
    FVector Reaction(int K,double U) const
    {
        return Held(K) ? Drive[K]+Change[K]*U+Push[K]+FVector::UpVector*HeadWeight : FVector::ZeroVector;
    }
    void Catch(int Released);
    void Load(const FPose& End);
    FPose At(double U) const;
    FVector Torque(double U) const;
    FVector Angular(const FPose& S,double U) const;
    FWork Ledger(const FPose& Pose,double U) const;
};

struct FSeed
{
    // Узлы интегрированного прямого толчка служат только начальным приближением.
    struct FPoint
    {
        GaitCat::FBody Pose;
        FVector Drive[2];
        double Time;
    };
    struct FArc { int Leave,Lift,Touch,Land; };
    TArray<FPoint> Nodes;
    TArray<FArc> Arcs;
    GaitCat::FSpring Laws[4][2]{};
    double Unload=0.;
};

struct FRequest
{
    FPose Start;
    FVector Drive[4],Goal;
    FQuat Face;
    FVector Course[3]; // единичные направления полётов
    double Rate=0.,Limit=0.,MinAir=0.,MinApex=0.,FarEdge=0.;
    double LastAir=0.,NearEdge=0.;
    double Minimum(int Arc,int Count) const
    {
        return Arc+1==Count ? FMath::Max(LastAir,MinAir) : MinAir;
    }
    double Strength[4]{};
    // Полосы рельефа в плоскости первой дуги. Полная форма проверяется в мире.
    struct FRidge { double From,To,Top; };
    TArray<FRidge> Ridges;
};

struct FResult
{
    TArray<FInterval> Steps;
    double Score=0.,Peak=0.,PeakRate=0.,Reserve=1.,Seconds=0.,Retention=1.,Apex=0.;
    double Residual=0.,MinSpeed[2]{},Speed[3]{},Flight[3]{};
    struct FShare { double Limb[4]{},Four=0.,Total=0.; };
    FShare Thrust[3],Brake[3];
    double PeakRise=0.,CompressionTime[3]{};
    int Pattern=0;
    int Iterations=0;
};

bool Solve(const FRequest& Request,const FSeed& Seed,int Pattern,double HeightBias,FResult& Result);

struct FPath : FResult
{
    FVector Origin;
    FQuat Frame,Down[4];
    TArray<GaitCat::FSlice> Slices;
    FVector World(FVector Local) const { return Origin+Frame.RotateVector(Local)*100.; }
    FState State(const FPose& S) const
    {
        return {World(S.Center()),Frame.RotateVector(S.Velocity())*100.,Frame.RotateVector(S.Omega()),Frame*S.Q};
    }
};
}
