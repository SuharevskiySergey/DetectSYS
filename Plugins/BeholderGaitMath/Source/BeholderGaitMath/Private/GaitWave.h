#pragma once

#include "CoreMinimal.h"

namespace GaitDrive
{
// Interior links form two opposing banks. Extend the bow in proportion
// to each link, so compression does not force the shortest links to turn
// sharply. Correct the net displacement along all three axes in Fit.
struct FWave
{
    static constexpr int Count=38;
    FVector Base[Count],Residual[Count],Axis,Response;
    double Gain[Count];

    bool Prepare(const TArray<FVector>& Seed,FVector Forward,FVector Up,double Scale,double Rise)
    {
        if (Seed.Num()!=41 || Seed[0]==Seed[1] || !(Scale>0.)) return false;
        const FVector Span=Seed[39]-Seed[1];
        Axis=(Span|Forward)>0. ? Forward : -Forward;
        const double Amplitude=1.72/Scale;
        double Norm=0.;
        Response=FVector::ZeroVector;
        auto Bow=[Rise,Scale](int Index)
        {
            const double T=double(Index)/Count;
            return (Rise/Scale)*16.*T*T*(1.-T)*(1.-T);
        };
        for (int J=0;J<Count;++J)
        {
            const double U=2.*UE_DOUBLE_PI*(J+.5)/Count;
            const double Wave=FMath::Tanh(3.*FMath::Sin(U));
            Norm+=Wave*Wave;
            Gain[J]=Wave;
            Base[J]=Span/Count+Axis*(Amplitude*Wave)+Up*(.4/Scale*FMath::Cos(U)+Bow(J+1)-Bow(J));
            Response+=Base[J]*Wave;
            Residual[J]=Seed[J+2]-Seed[J+1]-Base[J];
        }
        for (double& W:Gain) W/=Norm*Amplitude;
        Response/=Norm*Amplitude;
        return true;
    }

    bool Fit(const TArray<FVector>& Seed,FVector Delta,double Blend,double Limit,TArray<FVector>& Out,
        int* RejectedLink=nullptr) const
    {
        // The outward bank starts longer. Share more of an outward
        // reach across all 38 links instead of saturating that bank
        // and switching the entire limb to an arch on the next stride.
        const double Reach=Delta|Axis;
        const double Extension=(Reach>0. ? .55 : .84)*Reach;
        const FVector Drift=(Delta-Response*Extension)/Count;
        Out[0]=Seed[0];
        Out[1]=Seed[1];
        for (int J=0;J<Count;++J)
        {
            if (RejectedLink) *RejectedLink=J+2;
            const double Ratio=1.+Extension*Gain[J];
            if (!(Ratio>.12))
            {
                if (RejectedLink) *RejectedLink=-*RejectedLink;
                return false;
            }
            const FVector Link=(Base[J]+Drift)*Ratio+Residual[J]*(1.-Blend);
            if (Link.SizeSquared()>Limit*Limit || Link.IsNearlyZero()) return false;
            Out[J+2]=Out[J+1]+Link;
        }
        if (RejectedLink) *RejectedLink=0;
        if (!Out[39].Equals(Seed[39]+Delta,1.e-6)) return false;
        Out[39]=Seed[39]+Delta;
        Out[40]=Seed[40]+Delta;
        if (RejectedLink) *RejectedLink=39;
        return (Out[39]-Out[38]).Size()<=Limit;
    }
};
}
