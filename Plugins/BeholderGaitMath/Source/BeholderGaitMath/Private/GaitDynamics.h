#pragma once

#include "CoreMinimal.h"

namespace GaitDynamics
{
// Координаты сцены и скорость — см и см/с. Плечи, силы, моменты и импульсы — СИ.
constexpr double Mass=500.,Radius=.5,Inertia=.4*Mass*Radius*Radius;
constexpr double Weight=Mass*9.8,FieldLimit=1.2*Weight,LegLimit=4910.;

struct FWrench
{
    FVector Force=FVector::ZeroVector, Torque=FVector::ZeroVector;

    void Add(FVector Arm,FVector F)
    {
        Force+=F;
        Torque+=Arm^F;
    }
};

struct FState
{
    FVector Center=FVector::ZeroVector,Velocity=FVector::ZeroVector,Omega=FVector::ZeroVector;
    FQuat Orientation=FQuat::Identity;

    void Advance(const FWrench& Applied,double Dt)
    {
        const FVector DV=(Applied.Force-FVector::UpVector*Weight)*(100.*Dt/Mass);
        const FVector DW=Applied.Torque*(Dt/Inertia);
        Center+=(Velocity+.5*DV)*Dt;
        const FVector Turn=(Omega+.5*DW)*Dt;
        const double Angle=Turn.Size();
        if (Angle>1.e-15) Orientation=(FQuat(Turn/Angle,Angle)*Orientation).GetNormalized();
        Velocity+=DV;
        Omega+=DW;
    }
};

inline FVector Turn(const FQuat& To,const FQuat& From)
{
    FQuat Q=To*From.Inverse();
    if (Q.W<0.) Q=Q*-1.;
    const FVector Axis(Q.X,Q.Y,Q.Z);
    const double Length=Axis.Size();
    return Axis*(Length<1.e-12 ? 2. : 2.*FMath::Atan2(Length,Q.W)/Length);
}

// Две точки ±R n, n перпендикулярна F и M. Силы (F ∓ n × M/R)/2
// одновременно дают нужную тягу и момент. Сумма их длин — наибольшее
// сингулярное число [F, M/R]: нижняя граница для любого набора сил,
// поскольку вклад одной точки имеет норму |f|. Раздельные тяга и пара
// завышали расход, в частности при разгоне с поворотом.
struct FField
{
    FWrench Applied;
    FVector Arm=FVector::ZeroVector,Positive=FVector::ZeroVector,Negative=FVector::ZeroVector;
    double Spent=0.;

    void Supply(FVector Force,FVector Torque,double Budget)
    {
        *this=FField{};
        if (!(Budget>0.)) return;
        const FVector G=Torque/Radius;
        const FVector Axis=(G.SizeSquared()>Force.SizeSquared() ? G : Force).GetSafeNormal(1.e-24);
        if (Axis.IsZero()) return;
        FVector N=FVector::VectorPlaneProject(Force^G,Axis).GetSafeNormal(1.e-24);
        if (N.IsZero())
        {
            FVector Other;
            Axis.FindBestAxisVectors(N,Other);
        }
        Arm=N*Radius;
        const FVector Couple=N^G;
        Positive=(Force-Couple)*.5;
        Negative=(Force+Couple)*.5;
        Spent=Positive.Size()+Negative.Size();
        if (Spent>Budget)
        {
            Positive*=Budget/Spent;
            Negative*=Budget/Spent;
            Spent=Budget;
        }
        Applied.Add(Arm,Positive);
        Applied.Add(-Arm,Negative);
    }
};

// Точки в системе гнезда. Масштаб сокращается в l/L, направление — нет.
inline double Capacity(TConstArrayView<FVector> Points,double Length,FVector Direction)
{
    if (!(Length>0.) || !FMath::IsFinite(Length) || Points.Num()<2 || Direction.ContainsNaN()) return 0.;
    const FVector Axis=Direction.GetSafeNormal(1.e-24);
    if (Axis.IsZero()) return 0.;
    double MaxSq=0.;
    for (const FVector& Point:Points)
    {
        if (Point.ContainsNaN()) return 0.;
        MaxSq=FMath::Max(MaxSq,((Point-Points[0])^Axis).SizeSquared());
    }
    return LegLimit*FMath::Max(0.,1.-FMath::Sqrt(MaxSq)/Length);
}

struct FSupport
{
    FVector Arm=FVector::ZeroVector;
    FQuat Socket=FQuat::Identity;
    TConstArrayView<FVector> Points;
    double Length=0.,Material=0.,Health=1.,Share=0.;
    double Limit(FVector Force) const
    {
        return FMath::Min(Material,Health*Capacity(Points,Length,Socket.UnrotateVector(Force)));
    }
};

struct FForces
{
    FWrench Total,Contact;
    FField Field;
    FVector Feet[8]{};
    double Limits[8]{};
    FForces() { for (auto& F:Feet) F=FVector::ZeroVector; }
};

// Распределение по гнёздам. Относительно взвешенного центра сил чистая
// пара имеет вид w_i (x × r_i); её матрица — тензор инерции набора точек.
// На двух опорах недоступная компонента остаётся телекинезу.
inline bool Allocate(const FSupport (&Legs)[8],const FWrench& Request,double Budget,FForces& Out)
{
    double Sum=0.;
    FVector Mean=FVector::ZeroVector;
    for (const auto& Leg:Legs)
    {
        Mean+=Leg.Arm*Leg.Share;
        Sum+=Leg.Share;
    }
    if (Sum>0.) Mean/=Sum;
    FVector X=FVector::ZeroVector,Y=X,Z=X;
    for (const auto& Leg:Legs)
    {
        if (!Leg.Share) continue;
        const FVector R=Leg.Arm-Mean;
        const double Sq=R.SizeSquared();
        X+=Leg.Share*(FVector(Sq,0.,0.)-R*R.X);
        Y+=Leg.Share*(FVector(0.,Sq,0.)-R*R.Y);
        Z+=Leg.Share*(FVector(0.,0.,Sq)-R*R.Z);
    }
    const bool Full=FMath::Abs(X|(Y^Z))>1.e-9;
    // На трёх углах квадрата проекция центра лежит на диагонали.
    // Не обнулять третью реакцию ради нулевого момента: часть момента
    // принимается полем. Без поля решаем полную систему без регуляризации.
    const double Compliance=!Full ? .005 : Budget>0. ? .012*Sum : 0.;
    X.X+=Compliance; Y.Y+=Compliance; Z.Z+=Compliance;
    const double Det=X|(Y^Z);
    const double Assist=Budget>0. ? FMath::Clamp(.12+.18*(4.-Sum),.12,.62) : 0.;
    auto Supply=[&]()
    {
        Out.Field.Supply(Request.Force-Out.Total.Force,Request.Torque-Out.Total.Torque,Budget);
        Out.Total.Force+=Out.Field.Applied.Force;
        Out.Total.Torque+=Out.Field.Applied.Torque;
        return (Out.Total.Force-Request.Force).Size()<1.e-6 && (Out.Total.Torque-Request.Torque).Size()<1.e-7;
    };
    auto Pair=[&](FVector Moment)
    {
        return FVector(Moment|(Y^Z),Moment|(Z^X),Moment|(X^Y))/Det;
    };
    for (double Fraction:{1.-Assist,1.,.65,.4,.2,.08,0.})
    {
        Out=FForces{};
        if (Sum>0.)
        {
            const FVector Target=Request.Force*Fraction;
            const FVector Moment=Request.Torque*Fraction-(Mean^Target);
            const FVector Twist=Pair(Moment);
            for (int K=0;K<8;++K)
            {
                const auto& Leg=Legs[K];
                if (!Leg.Share) continue;
                const FVector F=(Target/Sum+(Twist^(Leg.Arm-Mean)))*Leg.Share;
                Out.Limits[K]=Leg.Limit(F);
                Out.Feet[K]=F.GetClampedToMaxSize(Out.Limits[K]);
                Out.Total.Add(Leg.Arm,Out.Feet[K]);
            }
        }
        if (Supply()) return true;
        if (!Sum || !Budget) break;
    }
    if (!Sum) return false;
    // При насыщении одной кисти, в частности с выключенным полем,
    // одинаковое масштабирование всех усилий не перераспределяет остаток.
    // Исправляем недостающие силу и пару, каждый раз заново проверяя
    // цилиндр в НОВОМ направлении. Не принимать приближённый баланс.
    for (int Pass=0;Pass<40;++Pass)
    {
        const auto F=Request.Force-Out.Total.Force;
        const auto M=Request.Torque-Out.Total.Torque;
        const double Error=F.SizeSquared()+M.SizeSquared()/(Radius*Radius);
        const auto Twist=Pair(M-(Mean^F));
        Out.Total={};
        for (int K=0;K<8;++K)
        {
            const auto& Leg=Legs[K];
            if (!Leg.Share) continue;
            const auto Next=Out.Feet[K]+(F/Sum+(Twist^(Leg.Arm-Mean)))*Leg.Share;
            Out.Limits[K]=Leg.Limit(Next);
            Out.Feet[K]=Next.GetClampedToMaxSize(Out.Limits[K]);
            Out.Total.Add(Leg.Arm,Out.Feet[K]);
        }
        if (Supply()) return true;
        if ((Out.Total.Force-Request.Force).SizeSquared()+
            (Out.Total.Torque-Request.Torque).SizeSquared()/(Radius*Radius)>=Error*(1.-1.e-9)) break;
    }
    return false;
}

struct FSpeed
{
    FVector Linear=FVector::ZeroVector,Angular=FVector::ZeroVector;
};

// Два равных интервала постоянного ускорения. Промежуточная скорость —
// управляющий запрос, а не запись в состояние. У вращений вокруг разных
// осей второй поворот умножается слева, поэтому уточняем невязку на SO(3).
inline FSpeed Midpoint(const FState& S,FVector Position,FQuat Rotation,const FSpeed& Exit,double Dt)
{
    FSpeed Mid;
    Mid.Linear=2.*(Position-S.Center)/Dt-.5*(S.Velocity+Exit.Linear);
    Mid.Angular=2.*Turn(Rotation,S.Orientation)/Dt-.5*(S.Omega+Exit.Angular);
    for (int I=0;I<6;++I)
    {
        const FQuat Q1=FQuat::MakeFromRotationVector((S.Omega+Mid.Angular)*(.25*Dt));
        const FQuat Q2=FQuat::MakeFromRotationVector((Exit.Angular+Mid.Angular)*(.25*Dt));
        const FVector Error=Turn(Rotation,Q2*Q1*S.Orientation);
        if (Error.SizeSquared()<1.e-26) break;
        Mid.Angular+=Error*(2./Dt);
    }
    return Mid;
}

inline FWrench Demand(const FState& S,const FSpeed& Goal,double Dt)
{
    return {FVector::UpVector*Weight+(Goal.Linear-S.Velocity)*(.01*Mass/Dt),
        (Goal.Angular-S.Omega)*(Inertia/Dt)};
}
}
