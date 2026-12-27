#pragma once

#include "BeholderInertialRig.h"
#include "GaitDynamics.h"

namespace GaitDynamics
{
// Один решатель скоростей для автономного стенда и реальных лап.
// До переноса ограничиваем прогноз расстояния, после — скорость удаления.
// Накопленный импульс троса неотрицателен, усилие посадки двустороннее.
inline void ConstrainHands(TArrayView<FBeholderInertialHand> Hands,FVector Center,
    FVector& BodyVelocity,FVector& Omega,double Drift,uint8 Seated=0)
{
    double Applied[8]{};
    for (int Pass=0;Pass<48;++Pass)
    {
        double Worst=0.;
        for (int I=0;I<8;++I)
        {
            auto& H=Hands[I];
            const auto Arm=H.Socket-Center;
            if (Seated&(1<<I))
            {
                const auto Error=(H.Velocity-BodyVelocity-(Omega^Arm))*.01;
                const auto R=Arm*.01;
                const double Inv=1./BodyMass+1./HeadMass;
                const FVector Impulse=(Error+R*((R|Error)/(Inv*Inertia)))/(Inv+R.SizeSquared()/Inertia);
                BodyVelocity+=Impulse*(100./BodyMass);
                Omega+=(R^Impulse)/Inertia;
                H.Velocity-=Impulse*(100./HeadMass);
                Worst=FMath::Max(Worst,Impulse.Size());
                continue;
            }
            const auto Ray=H.Position-H.Socket;
            const double Distance=Ray.Size();
            if (Distance<1.e-9) continue;
            const auto Axis=Ray/Distance;
            double Speed;
            if (Drift>0.)
            {
                const FVector TurnVector=Omega*Drift;
                const double Angle=TurnVector.Size();
                const auto Rotated=Angle>1.e-15 ? FQuat(TurnVector/Angle,Angle).RotateVector(Arm) : Arm;
                const auto End=Ray+(H.Velocity-BodyVelocity)*Drift+Arm-Rotated;
                Speed=(End.Size()-H.Reach)/Drift;
            }
            else
            {
                if (Distance<H.Reach-1.e-7) continue;
                Speed=(H.Velocity-BodyVelocity-(Omega^Arm))|Axis;
            }
            if (Speed<=0. && !Applied[I]) continue;
            const auto Lever=(Arm*.01)^Axis;
            const double Inverse=1./BodyMass+Lever.SizeSquared()/Inertia+(H.Anchored ? 0. : 1./HeadMass);
            const double Delta=FMath::Max(-Applied[I],.01*Speed/Inverse);
            Applied[I]+=Delta;
            BodyVelocity+=Axis*(100.*Delta/BodyMass);
            Omega+=Lever*(Delta/Inertia);
            if (H.Anchored) H.SupportImpulse+=Axis*Delta;
            else H.Velocity-=Axis*(100.*Delta/HeadMass);
            Worst=FMath::Max(Worst,FMath::Abs(Delta));
        }
        if (Worst<1.e-10) break;
    }
    for (int I=0;I<8;++I) Hands[I].TensionImpulse+=Applied[I];
}
}
