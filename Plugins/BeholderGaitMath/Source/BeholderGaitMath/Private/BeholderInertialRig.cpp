#include "BeholderInertialRig.h"
#include "Components/SceneComponent.h"
#include "DrawDebugHelpers.h"
#include "GaitDynamics.h"
#include "GaitConstraints.h"
#include "GaitSurface.h"

using namespace GaitDynamics;

ABeholderInertialRig::ABeholderInertialRig()
{
    PrimaryActorTick.bCanEverTick=true;
    RootComponent=CreateDefaultSubobject<USceneComponent>(TEXT("SphereCenter"));
    SetActorEnableCollision(false);
}

bool ABeholderInertialRig::RequestDrive(int32 Slot,FVector ForceOnBody)
{
    if (!Hands.IsValidIndex(Slot) || ForceOnBody.ContainsNaN()) return false;
    Limbs[Slot].Target=ForceOnBody;
    return true;
}

bool ABeholderInertialRig::RequestField(FVector Force,FVector Torque)
{
    if (Force.ContainsNaN() || Torque.ContainsNaN()) return false;
    RequestedForce=Force;
    RequestedTorque=Torque;
    return true;
}

bool ABeholderInertialRig::SetFixedGrip(int32 Slot,bool Hold,FVector& ContactImpulse)
{
    ContactImpulse=FVector::ZeroVector;
    if (!Hands.IsValidIndex(Slot)) return false;
    auto& H=Hands[Slot];
    if (H.Anchored==Hold) return true;
    if (Hold)
    {
        // Неупругий удар о неподвижную опору. Импульс опоры противоположен.
        ContactImpulse=-H.Velocity*(.01*HeadMass);
        H.Velocity=FVector::ZeroVector;
    }
    H.Anchored=Hold;
    Limbs[Slot].Target=FVector::ZeroVector;
    return true;
}

void ABeholderInertialRig::Shape(int32 Slot)
{
    auto& L=Limbs[Slot];
    auto& H=Hands[Slot];
    H.Socket=Center+Rotation.RotateVector(L.Mount);
    const int N=L.Points.Num()-1;
    const auto Line=Rotation.UnrotateVector(H.Position-H.Socket)/N;
    // Переносим исходный изгиб относительно хорды. Находим наибольший
    // единый коэффициент, при котором ни одна секция не длиннее предела.
    const double Slack=FMath::Max(0.,FMath::Square(H.Reach/N)-Line.SizeSquared());
    double Scale=1.;
    for (int J=1;J<=N;++J)
    {
        const auto D=L.Bow[J]-L.Bow[J-1];
        const double A=D.SizeSquared(),B=Line|D;
        if (Scale*(Scale*A+2.*B)<=Slack || A<1.e-20) continue;
        const double Root=FMath::Sqrt(B*B+A*Slack);
        Scale=B>0. ? Slack/(B+Root) : (Root-B)/A;
    }
    for (int J=0;J<=N;++J)
        L.Points[J]=Rotation.RotateVector(Line*J+L.Bow[J]*Scale);
}

void ABeholderInertialRig::Kick(double Dt,double Rate)
{
    FWrench Body{FieldForce-FVector::UpVector*(BodyMass*Gravity),FieldTorque};
    const FVector Down=-FVector::UpVector*(HeadMass*Gravity);
    for (int I=0;I<8;++I)
    {
        auto& H=Hands[I];
        const auto& L=Limbs[I];
        const auto Limit=[&](FVector F){ return L.Health*Capacity(L.Points,H.Reach,F); };
        const FVector Goal=L.Target.GetClampedToMaxSize(Limit(L.Target));
        auto Next=H.Drive+(Goal-H.Drive).GetClampedToMaxSize(Rate*Dt);
        H.DriveLimit=Limit(Next);
        // При смене направления радиус цилиндра меняется. Если поворот
        // пока недоступен, сначала разгружаем лапу вдоль прежней оси.
        if (Next.Size()>H.DriveLimit+1.e-8)
        {
            Next=H.Drive.GetClampedToMaxSize(FMath::Max(0.,H.Drive.Size()-Rate*Dt));
            H.DriveLimit=Limit(Next);
            Next=Next.GetClampedToMaxSize(H.DriveLimit);
        }
        const FVector F=(H.Drive+Next)*.5;
        PeakDriveRate=FMath::Max(PeakDriveRate,(Next-H.Drive).Size()/Dt);
        H.Drive=Next;
        Body.Add((H.Socket-Center)*.01,F);
        if (H.Anchored)
            H.SupportImpulse+=(F-Down)*Dt;
        else
        {
            H.Velocity+=(Down-F)*(100.*Dt/HeadMass);
            Body.Torque+=((H.Position-H.Socket)*.01)^F;
        }
    }
    BodyVelocity+=Body.Force*(100.*Dt/BodyMass);
    Omega+=Body.Torque*(Dt/Inertia);
}

void ABeholderInertialRig::Constrain(double Drift)
{
    ConstrainHands(Hands,Center,BodyVelocity,Omega,Drift);
}

void ABeholderInertialRig::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!Source.IsValid()) { Destroy(); return; }
    if (!(DeltaSeconds>0.)) return;
    GaitDynamics::FField Field;
    Field.Supply(RequestedForce,RequestedTorque,
        GaitSurface::IsTelekinesisSuppressed(Source.Get()) ? 0. : FieldLimit);
    FieldForce=Field.Applied.Force;
    FieldTorque=Field.Applied.Torque;
    FieldSpent=Field.Spent;
    const double Rate=GaitSurface::ActiveForceRate();
    for (auto& H:Hands)
    {
        H.TensionImpulse=0.;
        H.SupportImpulse=FVector::ZeroVector;
    }
    StepSeconds=DeltaSeconds;
    const int Steps=FMath::CeilToInt(StepSeconds*240.);
    const double Dt=StepSeconds/Steps;
    for (int J=0;J<Steps;++J)
    {
        Kick(.5*Dt,FMath::Max(0.,Rate));
        Constrain(Dt);
        Center+=BodyVelocity*Dt;
        const auto TurnVector=Omega*Dt;
        const double Angle=TurnVector.Size();
        if (Angle>1.e-15)
            Rotation=(FQuat(TurnVector/Angle,Angle)*Rotation).GetNormalized();
        for (int I=0;I<8;++I)
        {
            auto& H=Hands[I];
            if (!H.Anchored) H.Position+=H.Velocity*Dt;
            Shape(I);
            MaxStretchCm=FMath::Max(MaxStretchCm,(H.Position-H.Socket).Size()-H.Reach);
        }
        Kick(.5*Dt,FMath::Max(0.,Rate));
        Constrain(0.);
    }
    Elapsed+=StepSeconds;
    SetActorLocationAndRotation(Center,Rotation);
    if (!DrawRig) return;
    DrawDebugSphere(GetWorld(),Center+DrawOffset,Radius*100.,24,FColor::White);
    DrawDebugCoordinateSystem(GetWorld(),Center+DrawOffset,Rotation.Rotator(),70.);
    for (int I=0;I<8;++I)
    {
        const auto& H=Hands[I];
        const auto Color=H.Anchored ? FColor::Green : FColor::Cyan;
        DrawDebugSphere(GetWorld(),H.Position+DrawOffset,6.,8,Color);
        const auto& Chain=Limbs[I].Points;
        for (int J=1;J<Chain.Num();++J)
            DrawDebugLine(GetWorld(),H.Socket+Chain[J-1]+DrawOffset,H.Socket+Chain[J]+DrawOffset,Color);
    }
}
