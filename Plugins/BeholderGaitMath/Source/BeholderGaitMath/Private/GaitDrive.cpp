#include "GaitDrive.h"
#include "BeholderEyeControl.h"
#include "BeholderCombatDummy.h"
#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitFilm.h"
#include "GaitStands.h"
#include "GaitSurface.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "Kismet/GameplayStatics.h"

namespace GaitDrive
{
// Project onto the shrunken triangle. The .065 reserve is for EACH
// remaining foot, including at lift-off and just before touchdown.
static bool Project(FSupport& S,FVector Desired)
{
    int Id[3],N=0;
    if (S.Swing<0 || S.Swing>3) return false;
    FVector Total=FVector::ZeroVector;
    for (int I=0;I<4;++I) if (I!=S.Swing)
    {
        Id[N++]=I;
        Total+=S.Point[I];
    }
    constexpr double Margin=.065;
    FVector V[3];
    for (int I=0;I<3;++I) V[I]=S.Point[Id[I]]*(1.-3.*Margin)+Total*Margin;
    Desired.Z=V[0].Z;
    auto Cross=[](FVector A,FVector B){return A.X*B.Y-A.Y*B.X;};
    const double Area=Cross(V[1]-V[0],V[2]-V[0]);
    if (FMath::Abs(Area)<100.) return false;
    auto Bary=[&](int I,FVector P){return Cross(V[(I+1)%3]-P,V[(I+2)%3]-P)/Area;};
    S.Pressure=Desired;
    if (Bary(0,Desired)<0 || Bary(1,Desired)<0 || Bary(2,Desired)<0)
    {
        double Best=BIG_NUMBER;
        for (int I=0;I<3;++I)
        {
            const FVector P=FMath::ClosestPointOnSegment(Desired,V[I],V[(I+1)%3]);
            const double Cost=(P-Desired).SizeSquared();
            if (Cost<Best) { Best=Cost; S.Pressure=P; }
        }
    }
    return true;
}

double FStride::Schedule(double Length,TArray<FSupport>& Supports) const
{
    // Forward and backward speed envelopes in arc length. Keep braking
    // over several cycles when there isn't room to slow in a single one.
    const double Ds=Length/(Supports.Num()-1);
    const double Entry=Incoming.Size();
    double Speed=Entry;
    for (int J=1;J<Supports.Num();++J)
    {
        const double Distance=J*Ds;
        const double Approach=FMath::Sqrt(FMath::Max(0.,Entry*Entry-600.*Distance));
        const double Reach=FMath::Sqrt(Entry*Entry+480.*Distance);
        const double Brake=FMath::Sqrt(600.*FMath::Max(0.,Remaining-Distance));
        const double Next=FMath::Min(Brake,FMath::Clamp(Cruise,Approach,Reach));
        Supports[J].Seconds=2.*Ds/(Speed+Next);
        Speed=Next;
    }
    return Speed;
}

bool Preview(FVector Origin,FVector Travel,FVector Incoming,TArray<FSupport>& Supports,TArray<FVector>& Centers,
    FVector Outgoing)
{
    const int Last=Supports.Num()-1;
    if (Last<4 || Travel.Z!=0) return false;
    Centers.SetNum(Last+1);
    Centers[0]=Origin;
    Centers[Last]=Origin+Travel;
    Centers[Last].Z+=Supports[Last].Rise;
    TArray<double> Upper;
    Upper.SetNumZeroed(Last);
    // Solve c - h/(g+z'') * c'' = pressure in XY. The tri-diagonal solve propagates
    // the upcoming support changes backwards into the current swing.
    const FVector Dir=Travel.GetSafeNormal();
    const FVector Tangent=FVector::VectorPlaneProject(Incoming.GetSafeNormal(),Dir)*Travel.Size();
    const FVector ExitTangent=FVector::VectorPlaneProject(Outgoing,Dir)*Travel.Size();
    auto Reference=[&](int J)
    {
        const double T=double(J)/Last;
        return Origin+Travel*T+Tangent*(T*(1.-T)*(1.-T))-ExitTangent*(T*T*(1.-T))+
            FVector::UpVector*Supports[J].Rise;
    };
    for (int J=1;J<Last;++J)
    {
        auto& S=Supports[J];
        const double A=S.Seconds,B=Supports[J+1].Seconds;
        const double H=Origin.Z+S.Rise-S.Point[0].Z;
        if (H<1. || !(A>0. && B>0.)) return false;
        const FVector Here=Reference(J);
        const FVector Acc=Acceleration(Reference(J-1),Here,Reference(J+1),A,B);
        const double G=980.+Acc.Z;
        if (!(G>0.)) return false;
        const FVector Desired=Here-FVector(Acc.X,Acc.Y,0.).GetClampedToMaxSize(300.)*(H/G);
        if (S.Swing<0) S.Pressure=Here;
        else if (!Project(S,Desired)) return false;
        const double L=2.*H/(G*A*(A+B)),R=2.*H/(G*B*(A+B));
        const double Inv=1./(1.+L+R-L*Upper[J-1]);
        Upper[J]=R*Inv;
        Centers[J]=(FVector(S.Pressure.X,S.Pressure.Y,Origin.Z)+Centers[J-1]*L)*Inv;
    }
    for (int J=Last-1;J>0;--J)
    {
        Centers[J]+=Centers[J+1]*Upper[J];
        Centers[J].Z=Origin.Z+Supports[J].Rise;
        if (((Centers[J+1]-Centers[J])|Travel)<=0) return false;
    }
    return ((Centers[1]-Origin)|Travel)>0;
}

struct FDisplay
{
    TWeakObjectPtr<AActor> Navigator,Body;
    FVector Last;
    double Seconds=0.,Distance=0.,Speed=0.;
    TWeakObjectPtr<UBeholderEyeControl> Eyes;
};
static TMap<TWeakObjectPtr<UWorld>,FDisplay> Displays;
static FDelegateHandle DrawHandle;
static const TCHAR* FaceNames[]={TEXT("+X"),TEXT("-X"),TEXT("+Y"),TEXT("-Y"),TEXT("+Z"),TEXT("-Z")};
static FAutoConsoleCommandWithWorldAndArgs EyeCommand(TEXT("beholder.Eye"),
    TEXT("Local face +X -X +Y -Y +Z -Z, optional opening 0..1"),
    FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args,UWorld* W)
    {
        auto* D=Displays.Find(W);
        auto* Eyes=D ? D->Eyes.Get() : nullptr;
        double Opening=1.;
        if (!Eyes || Args.IsEmpty() || Args.Num()>2 ||
            (Args.Num()==2 && !LexTryParseString(Opening,*Args[1]))) return;
        for (int I=0;I<6;++I)
            if (Args[0].Equals(FaceNames[I],ESearchCase::IgnoreCase)) Eyes->SetMainEye(I,Opening);
    }));

void Track(AActor* Navigator,AActor* Host)
{
    if (!Host->GetWorld()) return;
    GaitFilm::Track(Host);
    if (GaitStands::OtherBody(Host)) return;
    auto& D=Displays.FindOrAdd(Host->GetWorld());
    if (D.Navigator==Navigator && D.Body==Host) return;
    D={Navigator,Host,Host->GetActorLocation()};
    if (auto* Eyes=UBeholderGaitMathLibrary::EyeControl(Host))
    {
        // Show the eye towards the initial spectator, then retain body-local orientation.
        if (Eyes->RequestedFace<0) Eyes->SetMainEye(3);
        D.Eyes=Eyes;
    }
}

void Tick(UWorld* World,float Dt)
{
    GaitStands::Tick(World,Dt);
    auto* D=Displays.Find(World);
    if (!D) return;
    auto* Nav=D->Navigator.Get();
    auto* Host=D->Body.Get();
    if (!Nav || !Host) { Displays.Remove(World); return; }
    const FVector P=Host->GetActorLocation();
    D->Distance+=(P-D->Last).Size();
    D->Last=P;
    D->Seconds+=Dt;
    if (D->Seconds>=.25)
    {
        D->Speed=D->Distance/D->Seconds;
        D->Seconds=D->Distance=0.;
    }
    auto* Player=World->GetFirstPlayerController();
    if (!Player || !Player->IsLocalController()) return;
    const bool Heavy=Player->WasInputKeyJustPressed(EKeys::J);
    if (Heavy || Player->WasInputKeyJustPressed(EKeys::H))
    {
        FVector Start;
        FRotator View;
        Player->GetPlayerViewPoint(Start,View);
        FHitResult Hit;
        FCollisionQueryParams Query;
        Query.AddIgnoredActor(Player->GetPawnOrSpectator());
        if (World->LineTraceSingleByChannel(Hit,Start,Start+View.Vector()*1800.,ECC_Visibility,Query) &&
            Hit.GetActor() && Hit.GetActor()->FindComponentByClass<UBeholderCombatDummy>())
            UGameplayStatics::ApplyPointDamage(Hit.GetActor(),Heavy ? 400.f : 50.f,View.Vector(),
                Hit,Player,Player->GetPawnOrSpectator(),nullptr);
    }
    if (auto* Eyes=D->Eyes.Get(); Eyes && Eyes->RequestedFace>=0)
    {
        if (Player->WasInputKeyJustPressed(EKeys::M))
            Eyes->SetMainEye(Eyes->RequestedFace,Eyes->RequestedOpening>0. ? 0. : 1.);
        if (Player->WasInputKeyJustPressed(EKeys::N))
            Eyes->SetMainEye((Eyes->RequestedFace+1)%6);
    }
    if (!GaitBindings::Flag(Nav,"Active")) return;
    const FKey Keys[]={EKeys::Zero,EKeys::One,EKeys::Two,EKeys::Three,EKeys::Four};
    for (int I=0;I<5;++I)
        if (Player->WasInputKeyJustPressed(Keys[I]))
            if (auto* Pace=GaitBindings::Field<FIntProperty>(Nav,"Pace")) Pace->SetPropertyValue_InContainer(Nav,I);
}

static void Draw(AHUD* Hud,UCanvas* Canvas)
{
    if (!Canvas || !Hud || !GEngine) return;
    GaitStands::Draw(Hud->GetWorld(),Canvas);
    auto* D=Displays.Find(Hud->GetWorld());
    auto* Nav=D ? D->Navigator.Get() : nullptr;
    if (!Nav || !D->Body.IsValid()) return;
    const int Requested=GaitBindings::IndexOf(Nav,"Pace");
    const int Active=GaitBindings::Flag(Nav,"Active") ? GaitBindings::IndexOf(Nav,"ActivePace") : 0;
    if (Active<0 || Active>4 || Requested<0 || Requested>4) return;
    const TCHAR* Labels[]={TEXT("Стоп"),TEXT("Осторожный"),TEXT("Обычный"),TEXT("Быстрый"),TEXT("Преследование")};
    FString Text=FString::Printf(TEXT("%s  |  %s  |  %.1f см/с"),Requested ? *FString::FromInt(Requested) : TEXT("Авто"),Labels[Active],D->Speed);
    if (D->Body->ActorHasTag("BeholderRollStand")) Text=TEXT("R  Повторить");
    if (auto* Eyes=D->Eyes.Get(); Eyes && Eyes->MainEyeFace>=0)
    {
        if (Eyes->ProtectingEye())
            Text+=FString::Printf(TEXT("    |    Главный глаз %.0f%%    Обзор: малые глаза"),100.*Eyes->MainEyeOpening);
        else
            Text+=FString::Printf(TEXT("    |    M  Глаз %s %.0f%%    N  Сторона"),
                FaceNames[Eyes->MainEyeFace],100.*Eyes->MainEyeOpening);
    }
    Canvas->K2_DrawText(GEngine->GetMediumFont(),GaitSurface::Status(D->Body.Get(),Nav),{24.,Canvas->SizeY-90.});
    Canvas->K2_DrawText(GEngine->GetMediumFont(),Text,{24.,Canvas->SizeY-64.},{1.1,1.1},FLinearColor::White);
    Canvas->K2_DrawText(GEngine->GetSmallFont(),TEXT("0  Авто     1–4  Темп     5  Скорость     6  Ступени     7  Стена     8  Разрыв     9  Потеря опоры     R  Качение"),{24.,Canvas->SizeY-40.});
}

void Forget(UWorld* World) { Displays.Remove(World); GaitStands::Forget(World); GaitFilm::Forget(World); }
void Register() { DrawHandle=AHUD::OnHUDPostRender.AddStatic(Draw); }
void Unregister() { AHUD::OnHUDPostRender.Remove(DrawHandle); Displays.Empty(); GaitFilm::Forget(nullptr); }
}
