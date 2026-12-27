#pragma once

#include <algorithm>
#include <cmath>

namespace BeholderGait
{
constexpr int Slots = 8;
constexpr int Points = 41;

template<class T>
struct TView
{
    const T* Data;
    int Count;
};

template<class V>
struct FInputs
{
    TView<V> Before, After;
    TView<double> Tubes, Eyes;
    // Optional per-link narrow phase. Tubes still encloses the whole shaft.
    const double* Links[Slots]={};

    bool Valid() const
    {
        for (const auto& Radii : {Tubes, Eyes})
        {
            if (!Radii.Data || Radii.Count != Slots) return false;
            for (int I = 0; I < Slots; ++I)
            {
                if (!(Radii.Data[I] > 0 && Radii.Data[I] <= 1000)) return false;
            }
        }
        for (const auto& Positions : {Before, After})
        {
            if (!Positions.Data || Positions.Count != Slots * Points) return false;
            for (int I = 0; I < Positions.Count; ++I)
            {
                const V& P = Positions.Data[I];
                if (!(std::abs(P.X) <= 1e8 && std::abs(P.Y) <= 1e8 && std::abs(P.Z) <= 1e8))
                    return false;
            }
        }
        return true;
    }
};

template<class V>
struct TChain
{
    struct FCapsule { V A, B; double Radius; };
    FCapsule Capsules[Points];
    int Count = 0;
    V Low, High;

    void Build(const FInputs<V>& Input, int Slot)
    {
        const V* From = Input.Before.Data + Slot * Points;
        const V* To = Input.After.Data + Slot * Points;
        Low = High = From[0];
        Count = 0;
        double MaxMotion = 0;
        V PreviousMid = From[0];
        double PreviousMotion = 0;
        for (int I = 0; I < Points; ++I)
        {
            const V& A = From[I];
            const V& B = To[I];
            Low = Low.ComponentMin(A).ComponentMin(B);
            High = High.ComponentMax(A).ComponentMax(B);
            const V Mid = A + (B - A) * 0.5;
            const double Motion = V::Distance(A, B);
            MaxMotion = std::max(MaxMotion, Motion);
            // A collapsed section can be skipped only if collapsed at both ends.
            if (I && !(From[I-1] == A && To[I-1] == B))
            {
                const double Tube = Input.Links[Slot] ? Input.Links[Slot][I-1] : Input.Tubes.Data[Slot];
                const double Radius = Tube + 0.5 * std::max(Motion, PreviousMotion);
                Capsules[Count++] = {PreviousMid, Mid, 0.05 + Radius};
            }
            PreviousMid = Mid;
            PreviousMotion = Motion;
        }
        Capsules[Count++] = {PreviousMid, PreviousMid, 0.05 + (Input.Eyes.Data[Slot] + 0.5 * PreviousMotion)};
        const double Pad = 0.050001 + (std::max(Input.Tubes.Data[Slot], Input.Eyes.Data[Slot]) + 0.5 * MaxMotion);
        Low = Low - V(Pad);
        High = High + V(Pad);
    }

    template<class Distance>
    bool Clear(const TChain& Other, Distance Measure) const
    {
        if (High.X < Other.Low.X || Other.High.X < Low.X ||
            High.Y < Other.Low.Y || Other.High.Y < Low.Y ||
            High.Z < Other.Low.Z || Other.High.Z < Low.Z) return true;

        for (int I = 0; I < Count; ++I)
        {
            const auto& A = Capsules[I];
            for (int J = 0; J < Other.Count; ++J)
            {
                const auto& B = Other.Capsules[J];
                if (!(Measure(A.A, A.B, B.A, B.B) > A.Radius + B.Radius)) return false;
            }
        }
        return true;
    }
};

template<class V, class Distance>
bool CheckPair(const FInputs<V>& Input, int First, int Second, Distance Measure)
{
    if (First < 0 || First >= Second || Second >= Slots || !Input.Valid()) return false;
    TChain<V> A, B;
    A.Build(Input, First);
    B.Build(Input, Second);
    return A.Clear(B, Measure);
}

template<class V, class Distance>
bool CheckTransition(const FInputs<V>& Input, int MovingSlot, Distance Measure, int* Conflict = nullptr)
{
    if (MovingSlot < -1 || MovingSlot >= Slots || !Input.Valid()) return false;
    TChain<V> Chains[Slots];
    for (int I = 0; I < Slots; ++I) Chains[I].Build(Input, I);
    for (int I = 0; I < Slots; ++I)
    {
        for (int J = I + 1; J < Slots; ++J)
        {
            if (MovingSlot != -1 && MovingSlot != I && MovingSlot != J) continue;
            if (!Chains[I].Clear(Chains[J], Measure))
            {
                if (Conflict) *Conflict = (1 << I) | (1 << J);
                return false;
            }
        }
    }
    return true;
}
}
