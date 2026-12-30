#pragma once

#include "CoreMinimal.h"

namespace GaitDynamics
{
// Координаты сцены и скорость — см и см/с. Плечи, силы, моменты и импульсы — СИ.
constexpr double BodyMass=500.,Radius=.5,Inertia=.4*BodyMass*Radius*Radius;
// Приведённое уравнение для центра шара: M*a = ΣFвнеш − M*g − Σm*(aкисти−a).
// При расчёте тел по отдельности (InertialRig) используем только BodyMass.
constexpr double HeadMass=10.,Mass=BodyMass+8.*HeadMass;
constexpr double Gravity=9.8,Weight=Mass*Gravity,FieldLimit=1.2*Weight,LegLimit=4910.;
constexpr double HeadWeight=HeadMass*Gravity;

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

    // Линейная смена силы и момента между узлами. Вращение интегрируем
    // по вектору углового перемещения на коротком интервале.
    void AdvanceRamp(const FWrench& A,const FWrench& B,double Dt)
    {
        const auto Average=(A.Torque+B.Torque)*.5;
        const auto Start=Omega;
        Advance({(A.Force+B.Force)*.5,(A.Torque*2.+B.Torque)/3.},Dt);
        Omega=Start+Average*(Dt/Inertia);
        Center+=(A.Force-B.Force)*(100.*Dt*Dt/(12.*Mass));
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
    FVector OwnLoad=FVector::ZeroVector;
    double Limit(FVector Force) const
    {
        const auto Drive=Force-OwnLoad;
        const auto Cap=Health*Capacity(Points,Length,Socket.UnrotateVector(Drive));
        if (OwnLoad.IsZero()) return FMath::Min(Material,Cap);
        // Знак перегрузки определяется отдельно по материалу и по гнезду.
        // При масштабировании реакции направление тяги проверяется заново.
        return FMath::Min(Material,FMath::Max(0.,Force.Size()+Cap-Drive.Size()));
    }

    // При уменьшении реакции меняется направление F−m(a−g), поэтому
    // предел, найденный до масштабирования, может оказаться недостижим.
    FVector Constrain(FVector Force,double& Bound) const
    {
        Bound=Limit(Force);
        auto Result=Force.GetClampedToMaxSize(Bound);
        if (OwnLoad.IsZero() || Result==Force || Result.Size()<=Limit(Result)+1.e-8) return Result;
        double Low=0.,High=Bound;
        const auto Axis=Force.GetSafeNormal();
        for (int Pass=0;Pass<32;++Pass)
        {
            const double Trial=.5*(Low+High);
            if (Trial<=Limit(Axis*Trial)) Low=Trial;
            else High=Trial;
        }
        Bound=Low;
        return Axis*Low;
    }

    // Производная перегрузки |F| - Limit(F) при фиксированной форме
    // цепи. Поворот силы к наиболее удалённой точке уменьшает плечо.
    FVector OverloadGradient(FVector Force) const
    {
        const auto Reaction=Force;
        Force-=OwnLoad;
        const double Size=Force.Size();
        if (Size<1.e-12) return Reaction.GetSafeNormal();
        const FVector Axis=Force/Size;
        const FVector Local=Socket.UnrotateVector(Axis);
        FVector Farthest=FVector::ZeroVector;
        double MaxSq=0.,Along=0.;
        for (const FVector& Point:Points)
        {
            const auto Delta=Point-Points[0];
            const double Depth=Delta|Local;
            const FVector Offset=Delta-Local*Depth;
            if (Offset.SizeSquared()<=MaxSq) continue;
            MaxSq=Offset.SizeSquared();
            Farthest=Offset;
            Along=Depth;
        }
        const double Reach=FMath::Sqrt(MaxSq);
        if (Reaction.Size()-Material>=Size-Health*LegLimit*(1.-Reach/Length)) return Reaction.GetSafeNormal();
        if (Reach<1.e-9) return Axis;
        return Axis-Socket.RotateVector(Farthest)*(Health*LegLimit*Along/(Reach*Size*Length));
    }
};

// Индексы контактов K (нижняя четвёрка, затем верхняя), не номера гнёзд.
struct FHands
{
    FVector Velocity[8],Inertial[8]; // см/с, m*a в Н (без веса)
    FVector Seat[8]; // реакция механической посадки на корпус, не активная тяга
    FVector Passive[8]; // средняя сила троса за подшаг
    FVector Suspension[8]{}; // пружина и амортизатор; отдельно от троса и привода
    FVector Contact[8]; // удар свободной кисти о поверхность
    double Tension[8]{}; // Н·с
    bool Coupled=false;
    FHands()
    {
        for (int K=0;K<8;++K) Velocity[K]=Inertial[K]=Seat[K]=Passive[K]=Suspension[K]=Contact[K]=FVector::ZeroVector;
    }
};

struct FForces
{
    struct FImpact
    {
        TWeakObjectPtr<UPrimitiveComponent> Component;
        FVector Point,Force;
    };
    TArray<FImpact> Impacts;
    FWrench Total,Contact;
    FField Field;
    FVector Feet[8]{};
    double Limits[8]{};
    FHands Hands;
    // Feet — полная внешняя реакция, включая вес самой опорной кисти.
    FVector Drive(int K) const
    {
        return Feet[K]+Hands.Contact[K]-FVector::UpVector*HeadWeight-Hands.Inertial[K]-Hands.Seat[K]-Hands.Passive[K]-Hands.Suspension[K];
    }
    void LoseGrip(int K,FVector Arm,FVector HandArm)
    {
        if (Hands.Coupled)
        {
            // Исчезновение опоры меняет ускорение кисти, а не тягу
            // привода. Компенсирующий момент появляется сразу.
            Total.Torque+=(HandArm-Arm)^Drive(K);
            Total.Torque-=Arm^Hands.Suspension[K];
            Total.Force-=Hands.Suspension[K]*(Mass/BodyMass);
            Hands.Inertial[K]+=Hands.Suspension[K]-Feet[K];
            Hands.Suspension[K]=FVector::ZeroVector;
        }
        else Total.Add(Arm,-Feet[K]);
        Feet[K]=FVector::ZeroVector;
        Limits[K]=0.;
    }
    FForces() { for (auto& F:Feet) F=FVector::ZeroVector; }
};

// Распределение по гнёздам. Относительно взвешенного центра сил чистая
// пара имеет вид w_i (x × r_i); её матрица — тензор инерции набора точек.
// На двух опорах недоступная компонента остаётся телекинезу.
inline bool Allocate(const FSupport (&Legs)[8],const FWrench& Request,double Budget,FForces& Out,
    const FForces* Aim=nullptr)
{
    double Sum=0.;
    int Contacts=0;
    FVector Mean=FVector::ZeroVector;
    for (const auto& Leg:Legs)
    {
        Mean+=Leg.Arm*Leg.Share;
        Sum+=Leg.Share;
        if (Leg.Share>0.) ++Contacts;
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
        // В симметричной тройке вертикаль проходит через диагональ.
        // Дать разгруженному углу небольшой распор по линии двух гнёзд.
        // У такой пары нет ни результирующей силы, ни момента. Проверять
        // оба плеча: даже небольшой поворот может исчерпать запас соседа.
        if (!Aim && !Budget && Full && Contacts==3 && (Out.Total.Force-Request.Force).Size()<1.e-6 &&
            (Out.Total.Torque-Request.Torque).Size()<1.e-7)
        {
            constexpr double Brace=.01*Weight;
            for (int K=0;K<8;++K)
            {
                if (!Legs[K].Share || Out.Feet[K].SizeSquared()>=Brace*Brace) continue;
                for (int L=0;L<8;++L)
                {
                    if (L==K || !Legs[L].Share || Out.Feet[L].SizeSquared()<4.*Brace*Brace) continue;
                    const auto Line=(Legs[K].Arm-Legs[L].Arm).GetSafeNormal();
                    const auto Push=Line*((Out.Feet[K]|Line)<0. ? -Brace : Brace);
                    const auto A=Out.Feet[K]+Push,B=Out.Feet[L]-Push;
                    const double LimitA=Legs[K].Limit(A),LimitB=Legs[L].Limit(B);
                    if (A.Size()>LimitA || B.Size()>LimitB) continue;
                    Out.Feet[K]=A; Out.Feet[L]=B;
                    Out.Limits[K]=LimitA; Out.Limits[L]=LimitB;
                    Out.Total.Add(Legs[K].Arm,Push);
                    Out.Total.Add(Legs[L].Arm,-Push);
                    break;
                }
            }
        }
        Out.Field.Supply(Request.Force-Out.Total.Force,Request.Torque-Out.Total.Torque,Budget);
        Out.Total.Force+=Out.Field.Applied.Force;
        Out.Total.Torque+=Out.Field.Applied.Torque;
        return (Out.Total.Force-Request.Force).Size()<1.e-6 && (Out.Total.Torque-Request.Torque).Size()<1.e-7;
    };
    auto Pair=[&](FVector Moment)
    {
        return FVector(Moment|(Y^Z),Moment|(Z^X),Moment|(X^Y))/Det;
    };
    auto ShareForce=[&](int K,FVector F,FVector Twist)
    {
        const auto& Leg=Legs[K];
        return (F/Sum+(Twist^(Leg.Arm-Mean)))*Leg.Share;
    };
    // Из каждой поправки вычитаем распределение с той же силой и моментом.
    // Исправляем только внутренний распор, сохраняя точный баланс.
    auto FitInternal=[&]()
    {
        for (int Pass=0;Pass<=48;++Pass)
        {
            double Excess=0.;
            int Worst=INDEX_NONE;
            Out.Total={};
            for (int K=0;K<8;++K)
            {
                if (!Legs[K].Share) continue;
                auto& F=Out.Feet[K];
                // При касании проекция может оставить след округления на
                // ещё ненагруженной лапе. У такого вектора нет оси для
                // Capacity. Не принимать его за перегрузку и не переключать
                // из-за него несущую диагональ. Supply проверит новый итог.
                if (F.SizeSquared()<1.e-24) F=FVector::ZeroVector;
                Out.Limits[K]=Legs[K].Limit(F);
                Out.Total.Add(Legs[K].Arm,F);
                const double Over=F.Size()-Out.Limits[K];
                if (Over>Excess) { Worst=K; Excess=Over; }
            }
            if (Worst<0) return Supply();
            if (Pass==48) return false;
            const auto G=Legs[Worst].OverloadGradient(Out.Feet[Worst]);
            const auto Twist=Pair((Legs[Worst].Arm-Mean)^G);
            const double Slope=G|(G-ShareForce(Worst,G,Twist));
            if (!(Slope>1.e-10)) return false;
            // При двух почти насыщенных лапах поправки по очереди возвращают
            // соседку на границу. Перейти чуть дальше касательной плоскости;
            // допуск на силу от этого не меняется.
            const double Step=((Pass<8 ? 1.04 : 1.35)*Excess+.001)/Slope;
            for (int K=0;K<8;++K)
                if (Legs[K].Share) Out.Feet[K]+=ShareForce(K,G,Twist)*Step;
            Out.Feet[Worst]-=G*Step;
        }
        return false;
    };
    // При дроблении интервала проецируем промежуточные усилия на
    // требуемую силу и момент. Сохраняем внутренний распор между лапами.
    if (Aim && Full && !Budget)
    {
        FWrench Base;
        for (int K=0;K<8;++K) if (Legs[K].Share) Base.Add(Legs[K].Arm,Aim->Feet[K]);
        const FVector Delta=Request.Force-Base.Force;
        const FVector Twist=Pair(Request.Torque-Base.Torque-(Mean^Delta));
        Out={};
        for (int K=0;K<8;++K) if (Legs[K].Share)
            Out.Feet[K]=Aim->Feet[K]+ShareForce(K,Delta,Twist);
        // На пределе одной лапы сначала поправить её тягу. Переход сразу
        // к равным долям при торможении мог перебросить половину веса.
        if (FitInternal()) return true;
    }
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
                const FVector F=ShareForce(K,Target,Twist);
                Out.Feet[K]=Leg.Constrain(F,Out.Limits[K]);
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
            const auto Next=Out.Feet[K]+ShareForce(K,F,Twist);
            Out.Feet[K]=Leg.Constrain(Next,Out.Limits[K]);
            Out.Total.Add(Leg.Arm,Out.Feet[K]);
        }
        if (Supply()) return true;
        if ((Out.Total.Force-Request.Force).SizeSquared()+
            (Out.Total.Torque-Request.Torque).SizeSquared()/(Radius*Radius)>=Error*(1.-1.e-9)) break;
    }
    if (Budget || !Full) return false;
    // Усечение перегруженных сил может застрять, даже когда достаточно
    // немного повернуть тягу на одной диагонали. Начать с равных долей.
    const auto Start=Pair(Request.Torque-(Mean^Request.Force));
    for (int K=0;K<8;++K) if (Legs[K].Share) Out.Feet[K]=ShareForce(K,Request.Force,Start);
    return FitInternal();
}

struct FSpeed
{
    FVector Linear=FVector::ZeroVector,Angular=FVector::ZeroVector;
    // Касательная свободной кисти хранится вместе с той же сеткой
    // скоростей корпуса, в том числе при передаче из фонового расчёта.
    FVector Wrist=FVector::ZeroVector;
    int Swing=INDEX_NONE;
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
