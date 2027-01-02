#pragma once

#include "BeholderInertialRig.h"
#include "GaitDynamics.h"

namespace GaitDynamics
{
// Одно ребро или две параллельные кромки одной плиты. Разворачиваем
// путь поперёк рёбер; вдоль них у всех ветвей одинаковый наклон.
struct FTetherGuide
{
    FVector Edge,Axis,Near,Far;
    double HalfSpan=0.,Depth=0.;
    FVector EdgeImpulse=FVector::ZeroVector,LowerImpulse=FVector::ZeroVector;
    // Закреплённая кисть удерживает направление последней секции.
    // Оставшаяся часть троса кончается у её основания.
    FVector Wrist=FVector::ZeroVector;

    // При полном вылете ребро может оказаться между двумя шарнирами.
    // Оставить место для хорды секции в том же расчёте, что и для капсулы.
    double Offset(FVector Lip,FVector Socket,FVector Tip,double Tube,double Link)
    {
        const auto Bend=Lip+(Near+Far)*(Tube+.35);
        // Центр коробки вдоль ребра произволен: он не должен менять
        // ни угол перегиба, ни зазор у левой и правой кисти.
        const auto In=FVector::VectorPlaneProject(Bend-Socket,Axis);
        const auto Out=FVector::VectorPlaneProject(Tip-Bend,Axis);
        const double Cosine=In.GetSafeNormal()|Out.GetSafeNormal();
        const double Pad=Cosine>.85 ? Tube+.35 :
            FMath::Max(Tube+.35,(Tube+.15)*UE_DOUBLE_INV_SQRT_2+.25*Link);
        Edge=Lip+(Near+Far)*Pad;
        return Pad;
    }

    double Path(FVector A,FVector B,FVector& Point,FVector* Last=nullptr) const
    {
        B-=Wrist;
        const auto U=FVector::VectorPlaneProject(A-Edge,Axis);
        const auto V=FVector::VectorPlaneProject(B-Edge,Axis);
        const double Side=(U|Near)<0. ? Depth : 0.;
        if ((V|Far)<0. || (Side>0. ? (U|Far)>-Side || (V|Near)>0. :
            (U|Near)<0. || ((U^V)|Axis)>=0.)) return 0.;
        const double L=(U+Far*Side).Size(),R=V.Size(),Total=L+Side+R;
        if (L<1.e-8 || R<1.e-8) return 0.;
        const double In=(FMath::Lerp(A,B,L/Total)-Edge)|Axis;
        const double Out=(FMath::Lerp(A,B,(L+Side)/Total)-Edge)|Axis;
        if (FMath::Max(FMath::Abs(In),FMath::Abs(Out))>HalfSpan) return 0.;
        Point=Edge+In*Axis-Side*Far;
        if (Last) *Last=Edge+Out*Axis;
        return FMath::Sqrt(Total*Total+FMath::Square((A-B)|Axis))+Wrist.Size();
    }

    bool Unwrapped(FVector Start,FVector End,FVector Tip) const
    {
        // Нулевая длина Path сама по себе не доказывает распрямление:
        // контакт мог выйти за конечную кромку или за соседнюю грань.
        FVector Point;
        const auto U=End-Edge,V=Tip-Wrist-Edge;
        return Path(Start,Tip,Point)>0. && (U|Near)>=0. && (V|Far)>=0. && ((U^V)|Axis)>=0.;
    }
};

// Один решатель скоростей для автономного стенда и реальных лап.
// До переноса ограничиваем прогноз расстояния, после — скорость удаления.
// Накопленный импульс троса неотрицателен, усилие посадки двустороннее.
inline void ConstrainHands(TArrayView<FBeholderInertialHand> Hands,FVector Center,
    FVector& BodyVelocity,FVector& Omega,double Drift,uint8 Seated=0,FTetherGuide* Guides=nullptr,
    double* CoupledImpulses=nullptr)
{
    double Local[8]{};
    double* Applied=CoupledImpulses ? CoupledImpulses : Local;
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
            auto Axis=Ray/Distance;
            FVector Point,Last;
            auto* Guide=Guides && Guides[I].HalfSpan>0. ? Guides+I : nullptr;
            const double Length=Guide ? Guide->Path(H.Socket,H.Position,Point,&Last) : 0.;
            if (Length>0.) Axis=(Point-H.Socket).GetSafeNormal();
            bool Wrapped=Length>0.;
            double Speed;
            if (Drift>0.)
            {
                const FVector TurnVector=Omega*Drift;
                const double Angle=TurnVector.Size();
                const auto Rotated=Angle>1.e-15 ? FQuat(TurnVector/Angle,Angle).RotateVector(Arm) : Arm;
                const auto End=Ray+(H.Velocity-BodyVelocity)*Drift+Arm-Rotated;
                const auto Tip=H.Position+H.Velocity*Drift;
                const auto Socket=Tip-End;
                FVector Next=FVector::ZeroVector,Outer=FVector::ZeroVector;
                const double Span=Guide ? Guide->Path(Socket,Tip,Next,&Outer) : 0.;
                // Гнездо может зайти за ребро и выбрать остаток длины
                // за один подшаг. Направление импульса, реакцию когтей
                // и нагрузку ребра брать из того же пути, что и длину.
                if (Span>0. && !Wrapped)
                {
                    Point=Next;
                    Last=Outer;
                    Axis=(Point-Socket).GetSafeNormal();
                    Wrapped=true;
                }
                else if (!Span && Wrapped && Guide->Unwrapped(H.Socket,Socket,Tip))
                {
                    // На выходе за касательную длина уже прямая. Ребро
                    // не принимает импульс, даже если трос опять натянут.
                    Axis=End.GetSafeNormal();
                    Wrapped=false;
                }
                Speed=((Span>0. ? Span : End.Size())-H.Reach)/Drift;
            }
            else
            {
                if (FMath::Max(Length,Distance)<H.Reach-1.e-7) continue;
                Speed=(H.Velocity-BodyVelocity-(Omega^Arm))|Axis;
            }
            if (Speed<=0. && !Applied[I]) continue;
            const auto Lever=(Arm*.01)^Axis;
            const double Inverse=1./BodyMass+Lever.SizeSquared()/Inertia+(H.Anchored ? 0. : 1./HeadMass);
            const double Delta=FMath::Max(-Applied[I],.01*Speed/Inverse);
            Applied[I]+=Delta;
            BodyVelocity+=Axis*(100.*Delta/BodyMass);
            Omega+=Lever*(Delta/Inertia);
            H.TensionImpulse+=Delta;
            if (H.Anchored)
            {
                const auto EndAxis=Wrapped ? (H.Position-Guide->Wrist-Last).GetSafeNormal() : Axis;
                H.SupportImpulse+=EndAxis*Delta;
                if (Wrapped)
                {
                    const auto Side=Last==Point ? Axis : (Last-Point).GetSafeNormal();
                    Guide->LowerImpulse+=(Axis-Side)*Delta;
                    Guide->EdgeImpulse+=(Side-EndAxis)*Delta;
                }
            }
            else H.Velocity-=Axis*(100.*Delta/HeadMass);
            Worst=FMath::Max(Worst,FMath::Abs(Delta));
        }
        if (Worst<1.e-10) break;
    }
}
}
