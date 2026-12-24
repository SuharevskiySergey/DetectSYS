#pragma once

#include "CoreMinimal.h"
#include "GaitDynamics.h"

namespace GaitRoll
{
// Specific momentum (unit mass), cm and seconds. The lane constrains
// vertical travel to the support envelope; horizontal translation and
// all three components of angular momentum are independent state.
struct FMotion
{
    FVector Position=FVector::ZeroVector;
    FQuat Orientation=FQuat::Identity;
    FVector Velocity=FVector::ZeroVector;
    FVector Omega=FVector::ZeroVector;
    double Angle=0.,Slip=0.;

    double Kinetic(double Inertia) const
    {
        return .5*(Velocity.SizeSquared()+Inertia*Omega.SizeSquared());
    }

    void Advance(const FMotion& Before,double Dt)
    {
        const FVector Turn=(Before.Omega+Omega)*(.5*Dt);
        const double Radians=Turn.Size();
        if (Radians>1.e-12)
            Orientation=(FQuat(Turn/Radians,Radians)*Before.Orientation).GetNormalized();
        Angle+=FMath::RadiansToDegrees(Turn.Size2D());
        Position+=(Before.Velocity+Velocity)*(.5*Dt);
    }
};

struct FImpulse
{
    FVector Linear=FVector::ZeroVector,Angular=FVector::ZeroVector;

    void Add(FVector Arm,FVector J)
    {
        Linear+=J;
        Angular+=Arm^J;
    }

    void Apply(FMotion& M,double Inertia) const
    {
        M.Velocity+=FVector(Linear.X,Linear.Y,0.);
        M.Omega+=Angular/Inertia;
    }
};

struct FSurface
{
    double Radius,Gravity,Friction;
    double Inertia() const { return 1.e4*GaitDynamics::Inertia/GaitDynamics::Mass; }
    static constexpr double Resistance=.0075;

    // A compliant rolling contact. Normal travel follows the lowest
    // feature. Account for its rise/fall by virtual work along the actual
    // turn, rather than letting a single off-centre digit steer the body.
    // The sticking impulse cancels relative velocity, not world velocity.
    // When saturated, the residual skid carries into the following step.
    template<typename Envelope>
    FMotion Step(const FMotion& A,const FImpulse& Feet,double Dt,Envelope&& Height,
        GaitDynamics::FWrench& Contact) const
    {
        const double I=Inertia(),H=Height(A.Orientation);
        const FVector Arm(0.,0.,-H);
        const double Normal=FMath::Max(0.,Gravity*Dt-Feet.Linear.Z);
        FMotion B=A;
        Feet.Apply(B,I);
        const FVector Roll=B.Omega.GetSafeNormal2D();
        const double Delta=FMath::Max(.00001,B.Omega.Size2D()*Dt);
        const double Rise=Height(FQuat(Roll,Delta)*A.Orientation)-H;
        const double Loss=FMath::Min(Resistance*H*Gravity*Dt,I*B.Omega.Size2D());
        B.Omega-=Roll*(Gravity*Dt*Rise/Delta/I);
        const FVector Free=B.Omega;
        B.Omega-=Roll*(Loss/I);
        // Torsional friction opposes yaw without flipping its sign.
        B.Omega.Z-=FMath::Clamp(B.Omega.Z,-.025*Normal/Radius,.025*Normal/Radius);
        // Только сопротивление качению и скручиванию. Момент нормали
        // и трения исполнитель вычислит по фактической точке контакта.
        Contact.Torque=(B.Omega-Free)*(GaitDynamics::Inertia/Dt);
        const FVector Drift=B.Velocity+(B.Omega^Arm);
        const FVector Grip=(-Drift/(1.+H*H/I)).GetClampedToMaxSize(Friction*Normal);
        Contact.Force=Grip*(.01*GaitDynamics::Mass/Dt);
        B.Velocity+=Grip;
        B.Omega+=(Arm^Grip)/I;
        B.Slip=(B.Velocity+(B.Omega^Arm)).Size2D();
        B.Advance(A,Dt);
        return B;
    }
};
}
