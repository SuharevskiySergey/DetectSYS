#include "BeholderGaitMathLibrary.h"
#include "GaitSurface.h"

bool UBeholderGaitMathLibrary::BalanceSurfaceContacts(FVector Center, const TArray<FVector>& Contacts,
    const TArray<FVector>& Normals, const TArray<double>& Grip, TArray<FVector>& Reactions)
{
    return GaitSurface::ResolveLoads(Center,Contacts,Normals,Grip,FVector::UpVector,Reactions);
}

bool GaitSurface::ResolveLoads(FVector Center,const TArray<FVector>& Contacts,
    const TArray<FVector>& Normals,const TArray<double>& Grip,FVector Load,TArray<FVector>& Reactions,FVector TargetMoment)
{
    Reactions.Reset();
    const int N=Contacts.Num();
    if (Center.ContainsNaN() || Load.ContainsNaN() || TargetMoment.ContainsNaN() ||
        N<3 || N>8 || Normals.Num()!=N || Grip.Num()!=N) return false;
    // Each column block maps one contact reaction to (force, moment about
    // the shell). Scale the lever arms in metres for conditioning.
    FVector Rows[6][8];
    double Rhs[6]={Load.X,Load.Y,Load.Z,.01*TargetMoment.X,.01*TargetMoment.Y,.01*TargetMoment.Z};
    const FVector Axis[]={FVector::ForwardVector,FVector::RightVector,FVector::UpVector};
    for (int I=0; I<N; ++I)
    {
        if (Contacts[I].ContainsNaN() || !Normals[I].IsUnit() || !(Grip[I]>=0 && Grip[I]<=100) ||
            (Grip[I]==0 && Normals[I].Z<.85)) return false;
        const FVector R=(Contacts[I]-Center)*.01;
        for (int J=0; J<3; ++J)
        {
            Rows[J][I]=Axis[J];
            Rows[J+3][I]=Axis[J]^R;
        }
    }
    // Orthonormalize the six constraints once. Projection then requires
    // six dot products, even in mixed floor / penetrating-claw stances.
    for (int J=0; J<6; ++J)
    {
        for (int K=0; K<J; ++K)
        {
            double D=0;
            for (int I=0; I<N; ++I) D+=Rows[K][I]|Rows[J][I];
            for (int I=0; I<N; ++I) Rows[J][I]-=Rows[K][I]*D;
            Rhs[J]-=Rhs[K]*D;
        }
        double Q=0;
        for (int I=0; I<N; ++I) Q+=Rows[J][I].SizeSquared();
        if (!(Q>1.e-6)) return false;
        const double Inv=1./FMath::Sqrt(Q);
        for (int I=0; I<N; ++I) Rows[J][I]*=Inv;
        Rhs[J]*=Inv;
    }
    FVector F[8]={};
    for (auto& V:F) V=FVector::ZeroVector;
    for (int Pass=0; Pass<96; ++Pass)
    {
        for (int J=0; J<6; ++J)
        {
            double D=Rhs[J];
            for (int I=0; I<N; ++I) D-=Rows[J][I]|F[I];
            for (int I=0; I<N; ++I) F[I]+=Rows[J][I]*D;
        }
        FVector Net=-Load, Moment=-TargetMoment;
        for (int I=0; I<N; ++I)
        {
            if (Grip[I]>0)
                F[I]=F[I].GetClampedToMaxSize(.8*Grip[I]);
            else
            {
                // Unanchored feet may push, never pull. Keep a load reserve.
                const double Pressure=FMath::Max(.035,F[I]|Normals[I]);
                F[I]=Normals[I]*Pressure+FVector::VectorPlaneProject(F[I],Normals[I]).GetClampedToMaxSize(.65*Pressure);
            }
            Net+=F[I];
            Moment+=(Contacts[I]-Center)^F[I];
        }
        if (Net.Size()<1.e-6 && Moment.Size()<.0001)
        {
            Reactions.Append(F,N);
            return true;
        }
    }
    return false;
}
