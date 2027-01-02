#pragma once

#include "GaitCat.h"
#include <algorithm>
#include <vector>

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
constexpr int MaxFlights=11;
constexpr double SurfaceFacing=.965; // та же граница поворота, что во внутренних узлах шага
inline bool Supported(int Count) { return Count==1 || Count==3 || Count==MaxFlights; }

inline FVector Arm(int K)
{
    return FVector((K&2) ? R : -R,(K&1) ? R : -R,K<4 ? -R : R);
}

// У ближнего шага и торможения после перехвата общая плоскость
// разделения передней и задней лап. Все расстояния здесь в метрах.
constexpr double MountGap=.105,HandGap=.145,HeadGap=.32;
inline FVector PairNormal(FVector Rear,FVector Mount,FVector Hand)
{
    // Ближайшая к нулю точка отрезка нормированных проекций даёт
    // наибольший из возможных минимумов двух относительных зазоров.
    auto Project=[&](FVector X){return X-Rear*(X|Rear);};
    const auto Start=Project(Mount)/MountGap;
    const auto Diff=Project(Hand)/HandGap-Start;
    const double U=std::clamp(-(Start|Diff)/std::max(1.e-8,Diff.SizeSquared()),0.,1.);
    return (Start+Diff*U).GetSafeNormal();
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
    void SetVelocity(FVector Ball,FVector Spin);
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
    bool UnloadWrist=false;
    FVector SupportMoment(const FPose& Pose,int K,FVector Force) const;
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
    // Узлы интегрированного толчка служат только начальным приближением.
    struct FPoint
    {
        GaitCat::FBody Pose;
        FVector Drive[4];
        double Time;
    };
    struct FArc { int Leave,Lift,Touch,Land; };
    TArray<FPoint> Nodes;
    TArray<FArc> Arcs;
    // У длинной серии даже в начальном приближении кисти независимы.
    // У плоских профилей используются только два первых канала.
    TArray<FPose> Spatial;
    GaitCat::FSpring Laws[MaxFlights+1][4]{};
    double Unload=0.;
    bool Cruise();
    FVector Center(int I) const { return Spatial.Num() ? Spatial[I].Center() : Nodes[I].Pose.Center(); }
    FVector Travel(int I) const { return Spatial.Num() ? Spatial[I].Travel() : Nodes[I].Pose.SystemVelocity(); }
    double Vertical(int I) const { return Spatial.Num() ? Spatial[I].Velocity().Z : Nodes[I].Pose.Velocity().Z; }
};

struct FRequest
{
    FPose Start;
    FVector Drive[4],Goal;
    FQuat Face;
    FVector Course[MaxFlights]; // единичные направления полётов
    double Rate=0.,Limit=0.,MinAir=0.,MinApex=0.,FarEdge=0.;
    double LastAir=0.,NearEdge=0.;
    double Approach=0.,WalkAfter=0.;
    double Cruise=0.;
    bool WalkOnly=false;
    int Swing=-1;
    bool OnStride=false;
    double ExitSpeed=0.; // скорость шара на передаче четвёрки ходьбе, м/с
    FVector ExitHand[4]{}; // центры кистей на принимающем квадрате проходной прямой
    // Выход на измеренные опоры, в том числе с разных высот после срыва.
    // Keep — пригодные старые захваты, Recent — запрет повторного отрыва.
    bool Surface=false,Single=false;
    int Keep=0,Recent=0;
    int FirstPivot=INDEX_NONE; // кисть для первого переноса после поворота пути
    // Поперечные стыки настила слева и справа от направления движения.
    TArray<double> Seams[2];
    TArray<double> Levels[2]; // поправка высоты относительно последней площадки
    double ToeBack[4]{},ToeFront[4]{}; // от центра каждой кисти до крайних кончиков вдоль пути
    // До какой границы можно выносить кисть, пока она ниже нового настила.
    struct FLip { FVector Along=FVector::ZeroVector; double Run=0.; };
    FLip Lip[4];
    int ProofFoot=-1;
    double ProofAt=0.,ProofNear=0.,ProofFar=0.;
    FWork Work;
    // Последовательность разрывов: каждой дуге соответствует свой берег.
    struct FGap { double Lip,Landing,Level; };
    TArray<FGap> Gaps;
    double Level(int Bank) const { return Bank && Gaps.Num() ? Gaps[Bank-1].Level : 0.; }
    double Minimum(int Arc,int Count) const
    {
        const double Required=Arc+1==Count ? FMath::Max(LastAir,MinAir) : MinAir;
        return Gaps.Num() ? FMath::Max(Required,Gaps[Arc].Landing-Gaps[Arc].Lip) : Required;
    }
    double Strength[4]{};
    // Полосы рельефа в плоскости первой дуги. Полная форма проверяется в мире.
    struct FRidge { double From,To,Top; };
    TArray<FRidge> Ridges;
};

struct FResult
{
    enum class EPace : unsigned char { Step, Fast, Trot, Run, Gallop };
    TArray<EPace> Pace; // по физическим интервалам, пусто у отдельного прыжка
    TArray<FInterval> Steps;
    double Score=0.,Peak=0.,PeakRate=0.,Reserve=1.,Seconds=0.,Retention=1.,Apex=0.;
    double Residual=0.,MinSpeed[MaxFlights-1]{},Speed[MaxFlights]{},Flight[MaxFlights]{};
    struct FShare { double Limb[4]{},Four=0.,Total=0.; };
    FShare Thrust[MaxFlights],Brake[MaxFlights];
    double PeakRise=0.,CompressionTime[MaxFlights]{};
    int Pattern=0;
    int Iterations=0;
    int WalkIntervals=0,ExitIntervals=0;
};

// Только начальное приближение двух систем уравнений. Не содержит
// ни исполняемых интервалов, ни привязок к поверхности.
struct FEstimate
{
    std::vector<double> Jump,Exit;
};
bool EstimateLanding(FRequest Request,const FSeed& Seed,int Pattern,double HeightBias,FEstimate& Estimate);
bool Solve(const FRequest& Request,const FSeed& Seed,int Pattern,double HeightBias,FResult& Result,
    FEstimate* Estimate=nullptr);
bool Stride(const FRequest& Request,int Pattern,FResult& Result);
bool Shorten(const FResult& Source,int Cursor,FRequest Request,int& Keep,FResult& Result);

struct FPath : FResult
{
    FVector Origin;
    FQuat Frame,Down[4];
    FVector SeatDelta[4];
    TArray<FVector> EntryBend[4];
    double WristDelta[4]{},ReleaseTime[4]{};
    FQuat EntryRotation[4];
    FVector EntryAngles[4],DownAngles[4];
    bool Linked=false,Surface=false;
    bool WalkingOut(int Cursor) const
    {
        return ExitIntervals && Slices[Cursor].Step>=Steps.Num()-ExitIntervals;
    }
    TArray<GaitCat::FSlice> Slices;
    FVector World(FVector Local) const { return Origin+Frame.RotateVector(Local)*100.; }
    FState State(const FPose& S) const
    {
        return {World(S.Center()),Frame.RotateVector(S.Velocity())*100.,Frame.RotateVector(S.Omega()),Frame*S.Q};
    }
};
}
