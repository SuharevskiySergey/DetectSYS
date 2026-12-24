#include "BeholderGaitMathLibrary.h"
#include "GaitSweep.h"
#include "GaitSurface.h"
#include "GaitFilm.h"
#include "Kismet/KismetMathLibrary.h"

namespace
{
using BeholderGait::Points;

bool SeparatedCaps(FVector A, FVector B, FVector C, FVector D, double Width)
{
    const FVector U = UKismetMathLibrary::Normal(B - A);
    const FVector V = UKismetMathLibrary::Normal(D - C);
    if ((U | V) < 0 || U.SizeSquared() < 0.99999 || V.SizeSquared() < 0.99999) return false;
    const double Gap = 0.001 + 0.5 * Width * (U ^ V).Size();
    return ((C - B) | U) > Gap && ((C - B) | V) > Gap;
}

bool ClearSample(const TArray<FVector>& Pair, double Alpha, double Width, bool Tapered)
{
    FVector P[Points];
    for (int I = 0; I < Points; ++I)
        P[I] = UKismetMathLibrary::VLerp(Pair[I], Pair[I + Points], Alpha);

    const FVector Axis = UKismetMathLibrary::Normal(P[Points - 1] - P[0]);
    // A folded terminal link need not disqualify the whole projected
    // broad phase. Bound every later segment by its lowest endpoint.
    double Suffix[Points];
    Suffix[Points-1] = (P[Points-1]-P[0]) | Axis;
    double Length[Points - 1];
    for (int I = Points - 1; I > 0; --I)
    {
        const FVector Link = P[I] - P[I - 1];
        Length[I - 1] = Link.Size();
        Suffix[I-1] = FMath::Min(Suffix[I], (P[I-1]-P[0]) | Axis);
    }

    double Radius[Points-1], Distance=0.;
    for (int I=0;I<Points-1;++I)
    {
        Radius[I]=Tapered ? GaitFilm::ShaftRadius(Width,Distance) : .5*Width;
        Distance+=Length[I];
    }
    for (int I = 0; I < Points - 2; ++I)
    {
        const FVector A = P[I], B = P[I + 1];
        if (Length[I] <= 1e-5) continue;
        const double Far = FMath::Max((A-P[0]) | Axis, (B-P[0]) | Axis);
        double Arc = 0;
        for (int J = I + 2; J < Points - 1; ++J)
        {
            const FVector C = P[J], D = P[J + 1];
            const double Clearance=Radius[I]+Radius[J];
            if (Suffix[J] - Far > Clearance + 0.0001) break;
            Arc += Length[J - 1];
            if (Length[J] <= 1e-5 || FVector::Distance(B, C) >= Clearance + 50.001) continue;
            FVector X, Y;
            FMath::SegmentDistToSegmentSafe(A, B, C, D, X, Y);
            if (FVector::Distance(X, Y) < Clearance - 0.0001 &&
                Arc + (FVector::Distance(X, B) + FVector::Distance(Y, C)) >= Clearance &&
                !SeparatedCaps(A, B, C, D, 2.*Radius[I]))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Shaft overlap %d/%d: %.4f cm against %.4f cm"),I,J,FVector::Distance(X,Y),Clearance);
                return false;
            }
        }
    }
    return true;
}
}

void UBeholderGaitMathLibrary::SolveGaitChain(const TArray<FVector>& Seed, const FTransform& Frame,
    FVector Delta, double Limit, bool& Ready, TArray<FVector>& Pose)
{
    Ready = false;
    Pose.Reset();
    if (Seed.Num() != Points || !Frame.IsValid() || Delta.ContainsNaN() || Delta.Size() > 64 ||
        !FMath::IsFinite(Limit) || Limit <= 0 || Frame.GetScale3D().GetAbsMin() <= UE_SMALL_NUMBER) return;
    for (const FVector& P : Seed) if (P.ContainsNaN()) return;

    int First = 1;
    while (First < 38 && FVector::Distance(Seed[First], Seed[First - 1]) == 0) ++First;
    if (First >= 38) return;
    const FVector Origin = Frame.GetLocation();
    const FVector Local = Frame.InverseTransformPosition(Origin + Delta) - Frame.InverseTransformPosition(Origin);
    Pose.Reserve(Points);
    for (int I = 0; I < Points; ++I)
    {
        FVector P = Seed[I];
        // Both terminal points receive the same shift to preserve the head direction.
        if (I >= Points - 2) P -= Local;
        else if (I > First)
        {
            if (FVector::Distance(P, Seed[I - 1]) == 0) P = Pose.Last();
            else P -= Local * (double(I - First) / (Points - 2 - First));
        }
        if (P.ContainsNaN()) return;
        Pose.Add(P);
    }
    for (int I = 1; I < Points; ++I)
    {
        const double Length = FVector::Distance(Pose[I], Pose[I - 1]);
        if (Length > Limit || (Length > 0 && FVector::Distance(Seed[I], Seed[I - 1]) == 0)) return;
    }
    Ready = true;
}

void UBeholderGaitMathLibrary::FitWalkingArch(const TArray<FVector>& Seed, const FTransform& Frame,
    FVector Delta, double Limit, double Blend, double Swing, bool& Ready, TArray<FVector>& Pose)
{
    Ready = false;
    Pose.Reset();
    if (Seed.Num()!=Points || !Frame.IsValid() || Frame.GetScale3D().GetMin()<=UE_SMALL_NUMBER ||
        Delta.ContainsNaN() || Delta.Size()>64 || !(Limit>0 && FMath::IsFinite(Limit)) ||
        !(Blend>=0 && Blend<=1 && Swing>=0 && Swing<=1)) return;
    Ready=GaitSurface::Arch(Seed,Frame.InverseTransformVector(Delta),Seed.Last()-Seed[39],
        Frame.InverseTransformVectorNoScale(FVector::UpVector),Limit,Blend,Swing,Pose);
}

bool GaitSurface::Arch(const TArray<FVector>& Seed, FVector Shift, FVector Terminal, FVector Up,
    double Limit, double Blend, double Swing, TArray<FVector>& Pose,bool Extended,double FoldScale,double FoldTurn)
{
    constexpr int Tip = Points-2;
    if (Seed.Num()!=Points || Shift.ContainsNaN() || Terminal.ContainsNaN() || Up.ContainsNaN() ||
        !(Terminal.Size()>0 && Terminal.Size()<=Limit)) return false;
    int First=1;
    for (int I=0; I<Points; ++I)
        if (Seed[I].ContainsNaN() || (I && (Seed[I]-Seed[I-1]).Size()>Limit)) return false;
    while (First<Tip && Seed[First]==Seed[First-1]) ++First;
    if (First>=Tip-2 || Seed.Last()==Seed[Tip]) return false;
    // Compressed interior links require the original topology-preserving solver.
    for (int I=First+1; I<=Tip; ++I)
        if (Seed[I]==Seed[I-1]) return false;
    const FVector A=Seed[First], B=Seed.Last()-Shift-Terminal;
    const int Count=Tip-First;
    const double Span=(B-A).Size();
    if (Span>Limit*Count || Span<UE_SMALL_NUMBER) return false;
    if (Blend==0 && Shift.IsZero() && Swing==0) { Pose=Seed; return true; }

    // Clamped cubic Hermite backbone plus an outward/upward quartic bow.
    // Blend absolute shapes, not incremental bends: a closed stride cannot
    // accumulate another arch each cycle. Preserve the two end directions.
    const FVector Start=(Seed[First]-Seed[First-1]).GetSafeNormal()*Span;
    const FVector End=Terminal.GetSafeNormal()*Span;
    const FVector Axis=(B-A)/Span;
    const FVector Bow=(Up-Axis*(Axis|Up)).GetSafeNormal();
    const double Rest=(Seed[First]-Seed[First-1]).Size()*Count;
    const double Height=Span*FMath::Clamp(.145+.35*(Rest-Span)/Span+.055*Swing,.065,.24);
    Pose=Seed;
    Pose[Tip]=B;
    Pose.Last()=Seed.Last()-Shift;
    if (Extended)
    {
        // Share the available length across links even near full reach.
        // An equal-parameter cubic otherwise exhausts the middle links
        // first and leaves excess slack on either side of the bend.
        constexpr int N=128;
        FVector Curve[N+1];
        double Arc[N+1]={};
        const double Slack=FMath::Clamp((Limit*Count-Span)/(.46*Span),0.,1.);
        const double Tangent=.095+.75*Slack;
        const double Fold=FMath::Clamp((.51-Span/(Limit*Count))/.28,0.,1.);
        // When the eye folds under its own socket, turn outwards before
        // doubling back. A tiny scaled arch can kink at the socket.
        // A short but straight reach does not need a return loop. Avoid
        // overshooting the eye and coming back through the previous links.
        const double Straight=FMath::Clamp(((Start|Axis)/Span-.72)/.2,0.,1.);
        FVector ReachBow=FMath::Lerp(Bow*Height,
            (Start/Span-End/Span*.55).GetSafeNormal()*(FoldScale*FMath::Lerp(5.*Limit,.23*Span,Straight)),Fold);
        // Отвести середину сжатой цепи в сторону, сохраняя обе концевые
        // касательные. Угол один для всей фазы, на её краях Blend гасит отвод.
        if (FoldTurn!=0.) ReachBow=FQuat(Axis,FoldTurn).RotateVector(ReachBow);
        Curve[0]=A;
        for (int I=1;I<=N;++I)
        {
            const double T=double(I)/N,U=1.-T;
            Curve[I]=A+(B-A)*(T*T*(3.-2.*T))+(Start*U-End*T)*(T*U*Tangent)+
                ReachBow*(16.*T*T*U*U*Slack);
            Arc[I]=Arc[I-1]+(Curve[I]-Curve[I-1]).Size();
        }
        int Index=1;
        for (int I=First+1;I<Tip;++I)
        {
            const double T=double(I-First)/Count,At=Arc[N]*T;
            while (Index<N && Arc[Index]<At) ++Index;
            const FVector Guide=FMath::Lerp(Curve[Index-1],Curve[Index],
                (At-Arc[Index-1])/FMath::Max(UE_SMALL_NUMBER,Arc[Index]-Arc[Index-1]));
            Pose[I]=FMath::Lerp(Seed[I]-Shift*(T*T*(3.-2.*T)),Guide,Blend);
        }
    }
    else
    for (int I=First+1; I<Tip; ++I)
    {
        const double T=double(I-First)/Count, S=1.-T, H=T*T*(3.-2.*T);
        const FVector Guide=A+(B-A)*H+(Start*S-End*T)*(T*S)+Bow*(Height*16.*T*T*S*S);
        Pose[I]=FMath::Lerp(Seed[I]-Shift*H,Guide,Blend);
    }
    // FABRIK-style two-sided projection onto upper bounds, never force a
    // shortened section to full extension. Neither endpoint can drift.
    auto Trim=[&](int I, int Anchor)
    {
        const FVector V=Pose[I]-Pose[Anchor];
        if (V.SizeSquared()>Limit*Limit)
            Pose[I]=Pose[Anchor]+V.GetSafeNormal()*(Limit*(1.-1.e-10));
    };
    for (int Pass=0; Pass<12; ++Pass)
    {
        for (int I=Tip-1; I>First; --I) Trim(I,I+1);
        for (int I=First+1; I<Tip; ++I) Trim(I,I-1);
        if ((Pose[Tip]-Pose[Tip-1]).Size()<=Limit) break;
    }
    for (int I=First+1; I<Points; ++I)
        if (Pose[I].ContainsNaN() || (Pose[I]-Pose[I-1]).Size()>Limit || Pose[I]==Pose[I-1]) return false;
    return true;
}

double GaitSurface::PeakTurn(TConstArrayView<FVector> Before,TConstArrayView<FVector> After)
{
    check(Before.Num()==Points && After.Num()==Points);
    double Peak=0.,Previous=0.;
    for (int I=1;I<Points;++I)
    {
        const FVector A=Before[I]-Before[I-1],B=After[I]-After[I-1];
        const double Product=A.Size()*B.Size();
        if (Product<=0.) continue;
        const double Angle=UKismetMathLibrary::DegAcos(FMath::Clamp((A|B)/Product,-1.,1.));
        Peak=FMath::Max(Peak,Previous+Angle);
        Previous=Angle;
    }
    return Peak;
}

void UBeholderGaitMathLibrary::EvaluateGaitSlice(const TArray<FVector>& Route, const TArray<FVector>& Pose,
    double Diameter, bool& Safe, double& Turn, TArray<FVector>& Pair)
{
    GaitFilm::Evaluate(Route,Pose,Diameter,Safe,Turn,Pair,false);
}

void GaitFilm::Evaluate(const TArray<FVector>& Route,const TArray<FVector>& Pose,
    double Diameter,bool& Safe,double& Turn,TArray<FVector>& Pair,bool Tapered)
{
    Safe = false;
    Turn = 0;
    Pair.Reset();
    if (Route.Num() < Points || Route.Num() % Points || Pose.Num() != Points ||
        !FMath::IsFinite(Diameter) || Diameter <= 0) return;
    Pair.Reserve(2 * Points);
    Pair.Append(Route.GetData() + Route.Num() - Points, Points);
    Pair.Append(Pose);
    for (const FVector& P : Pair)
        if (P.ContainsNaN() || P.GetAbsMax() > 1e8) return;

    Turn = GaitSurface::PeakTurn(MakeConstArrayView(Pair.GetData(),Points),Pose);
    Safe = ClearSample(Pair,0,Diameter,Tapered) && ClearSample(Pair,.5,Diameter,Tapered) &&
        ClearSample(Pair,1,Diameter,Tapered);
}
