// Сетка качения задана с частотой расчёта контакта, но не с темпом
// приводов. При однородном растяжении времени в r раз ускорения
// уменьшаются в r² раз, рывок — в r³. Контакты и углы не сдвигаются.
static bool RollClock(FPlan& P,int Base)
{
    using namespace GaitDynamics;
    const double Rate=LegForceRate.GetValueOnGameThread();
    if (!(Rate>0.)) return false;
    FHands Prior;
    double Peak=0.;
    const int Last=P.Route.Num()-1;
    for (int J=Base+1;J<=Last;++J)
    {
        const auto& A=P.Route[J-1];
        const auto& B=P.Route[J];
        const auto* C=J<Last ? &P.Route[J+1] : nullptr;
        const double T=B.Seconds,U=C ? C->Seconds : 0.;
        const auto& R=P.RollPath[J];
        FSpeed Speed{R.Velocity,R.Omega};
        if (C)
        {
            const auto V=((P.Center(B)-P.Center(A))*(U/T)+(P.Center(*C)-P.Center(B))*(T/U))/(T+U);
            Speed.Linear.Z=V.Z;
        }
        const auto Exit=P.HandExit(A,B,C,T,U,Speed);
        const auto Start=Prior;
        for (int Half=0;Half<2;++Half)
        {
            const auto Step=HandHalf(P,A,B,Start,Exit,T,Half);
            for (int K=0;K<8;++K)
            {
                const int I=FSample::Slot(K);
                if (A.Points[I].Last().IsZero() && B.Points[I].Last().IsZero()) continue;
                Peak=FMath::Max(Peak,(Step.Inertial[K]-Prior.Inertial[K]).Size()*2./T);
            }
            Prior=Step;
        }
    }
    const double Stretch=FMath::Max(1.,FMath::Pow(1.15*Peak/Rate,1./3.));
    if (!FMath::IsFinite(Stretch)) return false;
    UE_LOG(LogTemp,Display,TEXT("Roll clock: %.1f N/s before retiming, scale %.4f"),Peak,Stretch);
    for (int J=Base+1;J<=Last;++J)
    {
        auto& R=P.RollPath[J];
        P.Route[J].Seconds*=Stretch;
        R.Velocity/=Stretch;
        R.Omega/=Stretch;
        R.Slip/=Stretch;
    }
    return true;
}
