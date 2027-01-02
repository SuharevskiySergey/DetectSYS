// По одной лапе каждой пары, в осях вдоль хода, внутрь исходной
// грани и вдоль ребра. Вторая половина отражается поперёк хода.
struct FTriple { double X,Y,Z; };
struct FLoad
{
    double Dt;
    FTriple Socket[4],Seat[3],Hold,Brake;
};
// Силы и момент одной половины. Седьмой узел нужен для плеча
// вращающегося гнезда, которое не меняется линейно вместе с тягой.
struct FWrenchCurve { FTriple Term[7]; };
struct FProfile
{
    const FLoad* Loads;
    const FWrenchCurve* Curves;
    int Release,Extend,Stow,Grip,OpenBalance,CloseBalance,End;
    double Inset,Back,Depth,Width,RearWidth,HookWidth,X,Y,In,Out;
};
#include "GaitEdgeLoads.inl"

struct FRim
{
    const FProfile* Profile;
    FVector Lip,D,N,Side;
    FQuat Start,Seat[8];
    FAnchor Push[2],Catch[2];
    int Keys[4][2];
    TArray<double> AcrossForce;
    FVector World(FTriple V,int J) const
    {
        return (D*V.X-N*V.Y+Side*(J ? V.Z : -V.Z))*1000.;
    }
};

// Один интервал между соседними узлами сил, в том числе односторонние
// значения ускорений при отрыве и касании. Дробление по геометрии и
// границам кадров не меняет полином скорости и не повторяет событие.
struct FSling
{
    TSharedPtr<const FRim> Rim;
    const FLoad* L;
    int Index;
    GaitDynamics::FState Start;
    FVector X[8],V[8];
    double Dt() const { return L[1].Dt; }
    FVector Force(int Role,int J,int End) const
    {
        auto F=Rim->World(L[End].Socket[Role],J);
        if (Role==2 && Free(Role) && !Rim->AcrossForce.IsEmpty())
            F+=Rim->Side*((J ? 1. : -1.)*Rim->AcrossForce[Index-1+End]);
        return F;
    }
    FVector Shock(int Role,int J,int End) const
    {
        if (Role==0) return Rim->World(L[End].Hold,J);
        if (Role==2) return Rim->World(L[End].Brake,J);
        return FVector::ZeroVector;
    }
    // Первообразные в локальном времени. В нулевом коэффициенте
    // вычесть собственный вес шара до интегрирования.
    GaitDynamics::FWrench Net(double T,int Order=0) const
    {
        const auto& Curve=Rim->Profile->Curves[Index-1];
        FVector Sum=FVector::ZeroVector;
        for (int K=UE_ARRAY_COUNT(Curve.Term)-1;K>=0;--K)
        {
            const auto& C=Curve.Term[K];
            Sum=Sum*(T/Dt())+FVector(C.X,C.Y,C.Z)/(Order==0 ? 1 : Order==1 ? K+1 : (K+1)*(K+2));
        }
        const double Scale=Order==0 ? 1. : Order==1 ? T : T*T;
        const auto Applied=(Rim->D*Sum.X-Rim->N*Sum.Y)*2000.;
        return {Applied*Scale-FVector::UpVector*(4900.*(Order==2 ? .5 : 1.)*Scale),
            Rim->Side*(2000.*Scale*Sum.Z)};
    }
    void Advance(GaitDynamics::FState& S,double From,double To) const
    {
        const auto A=Net(From,1),B=Net(To,1),C=Net(From,2),D=Net(To,2);
        const double H=To-From;
        S.Center+=S.Velocity*H+(D.Force-C.Force-A.Force*H)*(100./GaitDynamics::BodyMass);
        const auto Turn=S.Omega*H+(D.Torque-C.Torque-A.Torque*H)/GaitDynamics::Inertia;
        if (const double Angle=Turn.Size();Angle>1.e-15)
            S.Orientation=(FQuat(Turn/Angle,Angle)*S.Orientation).GetNormalized();
        S.Velocity+=(B.Force-A.Force)*(100./GaitDynamics::BodyMass);
        S.Omega+=(B.Torque-A.Torque)/GaitDynamics::Inertia;
    }
    GaitDynamics::FState Body(double T) const
    {
        auto S=Start;
        Advance(S,0.,T);
        return S;
    }
    bool Free(int Role) const
    {
        const auto& C=*Rim->Profile;
        return (Role==1 && Index>C.Release && Index<=C.Stow) ||
            (Role==2 && Index>C.Extend && Index<=C.Grip) ||
            (Role==3 && Index>C.OpenBalance && Index<=C.CloseBalance);
    }
    void Wrist(int Role,int J,double T,FVector& Point,FVector& Speed) const
    {
        const int K=Rim->Keys[Role][J];
        const auto A=FVector::DownVector*980.-Force(Role,J,0)*(100./GaitDynamics::HeadMass);
        const auto Change=(Force(Role,J,0)-Force(Role,J,1))*(100.*T/(Dt()*GaitDynamics::HeadMass));
        Point=X[K]+(V[K]+(A+Change/3.)*(.5*T))*T;
        Speed=V[K]+(A+Change*.5)*T;
    }
    bool Pose(const FPlan& P,FSample& S,double T) const;
};
