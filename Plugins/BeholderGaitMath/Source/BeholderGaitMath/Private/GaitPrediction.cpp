#include "GaitPrediction.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"

namespace GaitPrediction
{
double FObstacle::Conflict(FVector From,FVector To,FVector HalfSize,double Begin,double End) const
{
    const FVector Delta=To-From-Velocity*(End-Begin);
    const FVector Start=From-Center-Velocity*Begin;
    const FVector Pad=Extent+HalfSize+FVector(2.+Drift*Begin);
    const double Growth=Drift*(End-Begin);
    double Enter=0.,Leave=1.;
    for (int I=0;I<3;++I)
    {
        // Clip both signed distances against an expanding slab. Using
        // the final margin at t=0 makes an empty crossing appear blocked.
        for (double Sign:{-1.,1.})
        {
            const double Gap=Pad[I]-Sign*Start[I],Rate=Sign*Delta[I]-Growth;
            if (Rate>1.e-8) Leave=FMath::Min(Leave,Gap/Rate);
            else if (Rate< -1.e-8) Enter=FMath::Max(Enter,Gap/Rate);
            else if (Gap<0.) return BIG_NUMBER;
            if (Enter>Leave) return BIG_NUMBER;
        }
    }
    return Begin+(End-Begin)*Enter;
}

void FTraffic::Observe(UWorld* World,FVector Center,const FCollisionQueryParams& Params)
{
    const double Now=World->GetTimeSeconds();
    if (Stamp==Now) return;
    const double DtFrame=Now-Stamp;
    if (Stamp>=0. && DtFrame>0. && DtFrame<.6)
        FrameSeconds=FrameSeconds>0. ? FMath::Lerp(FrameSeconds,DtFrame,DtFrame/(DtFrame+.15)) : DtFrame;
    else FrameSeconds=World->GetDeltaSeconds();
    Stamp=Now;
    TArray<FOverlapResult> Hits;
    World->OverlapMultiByObjectType(Hits,Center,FQuat::Identity,FCollisionObjectQueryParams::AllObjects,
        FCollisionShape::MakeSphere(3200.f),Params);
    Moving.Reset();
    bool Changed=false;
    for (const auto& Hit:Hits)
    {
        auto* C=Hit.GetComponent();
        if (!IsValid(C) || C->Mobility!=EComponentMobility::Movable ||
            C->GetCollisionResponseToChannel(ECC_Visibility)!=ECR_Block) continue;
        const FVector Pos=C->Bounds.Origin,Size=C->Bounds.BoxExtent;
        FVector V=C->GetComponentVelocity();
        const auto* Old=History.Find(C);
        if (Old && Old->Time==Now) continue; // multiple shapes on one component
        const double Dt=Old ? Now-Old->Time : 0.;
        if (Dt>1.e-5 && Dt<.6 && !C->IsSimulatingPhysics())
        {
            // Kinematic actors moved via SetActorLocation can report zero
            // velocity. A teleport is not a useful velocity observation.
            const FVector Measured=(Pos-Old->Position)/Dt;
            V=Measured.SizeSquared()<=FMath::Square(1800.) ? Measured : FVector::ZeroVector;
            // Actor and sensor ticks may be on opposite sides of a frame.
            // Smooth jitter in speed, never smear a stop or a reversal.
            if (V.SizeSquared()>=1. && (V|Old->Velocity)>.94*V.Size()*Old->Velocity.Size())
                V=FMath::Lerp(Old->Velocity,V,Dt/(Dt+.10));
        }
        if (V.ContainsNaN() || V.SizeSquared()<1.) V=FVector::ZeroVector;
        FVector Reference=V;
        if (!V.IsZero())
        {
            const double Error=Old && !Old->Velocity.IsZero() ? (V-Old->Velocity).Size() : 0.;
            if (!Old || Old->Velocity.IsZero() || !Old->Extent.Equals(Size,1.) ||
                (V-Old->Reference).Size()>FMath::Max(5.,.07*V.Size())) Changed=true;
            else Reference=Old->Reference;
            Moving.Add({C,Pos,Size,V,4.+FMath::Min(40.,.2*Error)});
        }
        else Changed|=Old && !Old->Velocity.IsZero();
        History.Add(C,{Pos,V,Size,Reference,Now});
    }
    for (auto It=History.CreateIterator();It;++It)
        if (It.Value().Time!=Now)
        {
            Changed|=!It.Value().Velocity.IsZero();
            It.RemoveCurrent();
        }
    if (Changed) ++Revision;
}

double FTravel::Advance(double Until)
{
    while (Time<Until && Distance<Range)
    {
        const double Dt=FMath::Min(.05,Until-Time);
        const double Target=FMath::Min(Cruise,FMath::Sqrt(600.*(Range-Distance)));
        const double Next=FMath::Clamp(Target,Speed-300.*Dt,Speed+240.*Dt);
        Distance=FMath::Min(Range,Distance+.5*(Speed+Next)*Dt);
        Speed=Distance<Range ? Next : 0.;
        Time+=Dt;
    }
    Time=Until;
    return Distance;
}
}
