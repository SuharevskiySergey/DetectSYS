#include "GaitDrive.h"
#include "BeholderEyeControl.h"
#include "BeholderCombatDummy.h"
#include "BeholderGaitMathLibrary.h"
#include "BeholderInertialRig.h"
#include "GaitDynamics.h"
#include "DetectSightComponent.h"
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
static TAutoConsoleVariable<float> RateOverride(TEXT("beholder.MovementSpeedMultiplier"),0.f,
    TEXT("Walking and climbing rate request, 1..5. Zero uses the body setting."));

struct FDisplay
{
    TWeakObjectPtr<AActor> Navigator,Body;
    FVector Last;
    double Seconds=0.,Distance=0.,Speed=0.;
    TWeakObjectPtr<UBeholderEyeControl> Eyes;
    TWeakObjectPtr<ABeholderInertialRig> Inertia;
    int Selection=INDEX_NONE;
    // Новая сессия начинает ход на лапах. K сохраняет выбор при смене стенда.
    bool FieldOff=true;
    bool PendingOff=false;

    void SelectField(bool Suppress)
    {
        // A fresh stand unfolds in mid-air. Keep the initial lift only until
        // the first stance; later loss of contact must never delay K.
        const bool Defer=Suppress && GaitSurface::AwaitingFirstStance(Body.Get());
        if (Defer || UBeholderGaitMathLibrary::SuppressTelekinesis(Body.Get(),Suppress))
        {
            FieldOff=Suppress;
            PendingOff=Defer;
        }
    }

    void ApplySpeed() const
    {
        // The navigator accepts 0..4 only. Preset 5 is pursuit at full rate.
        if (Selection==INDEX_NONE || !Navigator.IsValid()) return;
        if (auto* Pace=GaitBindings::Field<FIntProperty>(Navigator.Get(),"Pace"))
            Pace->SetPropertyValue_InContainer(Navigator.Get(),FMath::Min(Selection,4));
    }
};
static TMap<TWeakObjectPtr<UWorld>,FDisplay> Displays;

bool PendingFieldOff(AActor* Body)
{
    const auto* D=Displays.Find(Body->GetWorld());
    return D && D->Body==Body && D->PendingOff;
}

static FAutoConsoleCommandWithWorldAndArgs InertiaCommand(TEXT("beholder.Inertia"),
    TEXT("Independent nine-body rig above a stationary stance: stand, hang, pair, off"),
    FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args,UWorld* W)
    {
        auto* D=Displays.Find(W);
        if (!D || !W || W->GetNetMode()!=NM_Standalone || Args.Num()!=1) return;
        const auto Mode=Args[0].ToLower();
        if (Mode!="stand" && Mode!="hang" && Mode!="pair" && Mode!="off") return;
        if (auto* Previous=D->Inertia.Get()) Previous->Destroy();
        if (Mode=="off") return;
        auto* Rig=ABeholderInertialRig::FromStance(D->Body.Get());
        if (!Rig)
        {
            UE_LOG(LogTemp,Display,TEXT("beholder.Inertia: wait for a stationary stance"));
            return;
        }
        D->Inertia=Rig;
        Rig->DrawOffset=FVector(0.,0.,550.);
        Rig->DrawRig=true;
        if (Mode=="stand") return;
        // Стенд задаёт только начальные захваты и запрос поля. Никакой
        // предписанной траектории падения или оси вращения.
        for (int I=0;I<8;++I)
        {
            FVector Impulse;
            Rig->SetFixedGrip(I,I==1 || (I==5 && Mode=="pair"),Impulse);
            Rig->RequestDrive(I,FVector::ZeroVector);
        }
        Rig->RequestField(FVector::UpVector*GaitDynamics::FieldLimit,FVector::ZeroVector);
    }));

void SelectSpeed(UWorld* World,int Speed)
{
    auto& D=Displays.FindOrAdd(World);
    D.Selection=Speed;
    D.ApplySpeed();
}

double MovementRate(AActor* Body,AActor* Navigator)
{
    // A local boost must not overwrite the keypad/console or Blueprint rate.
    if (Body)
        if (auto* D=Displays.Find(Body->GetWorld()); D && D->Body==Body && D->Selection==5) return 5.;
    double Rate=RateOverride.GetValueOnGameThread();
    if (Rate==0.)
    {
        auto* Setting=GaitBindings::Field<FDoubleProperty>(Body,"MovementSpeedMultiplier");
        Rate=Setting ? Setting->GetPropertyValue_InContainer(Body) : 1.;
    }
    Rate=FMath::IsFinite(Rate) ? FMath::Clamp(Rate,1.,5.) : 1.;
    // Obstacle planners select a safe local gait (often 1) independently
    // of the user's pace. Scale the extra cadence by the requested pace,
    // not by that fallback. Auto leaves the full range to the planner.
    const int Mode=GaitBindings::IndexOf(Navigator,"Pace");
    return Mode>0 && Mode<4 ? 1.+(Rate-1.)*(Speeds[Mode]/Speeds[4]) : Rate;
}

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
    // A pivot has no forward axis. The pressure transfer can sway around
    // the stationary reference, with both endpoints fixed at Origin.
    const bool Pivot=Travel.IsZero();
    for (int J=Last-1;J>0;--J)
    {
        Centers[J]+=Centers[J+1]*Upper[J];
        Centers[J].Z=Origin.Z+Supports[J].Rise;
        if (!Pivot && ((Centers[J+1]-Centers[J])|Travel)<=0) return false;
    }
    return Pivot || ((Centers[1]-Origin)|Travel)>0;
}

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
    const bool NewBody=D.Body!=Host;
    if (NewBody && D.Inertia.IsValid()) D.Inertia->Destroy();
    D.Navigator=Navigator;
    D.Body=Host;
    D.Last=Host->GetActorLocation();
    D.Seconds=D.Distance=D.Speed=0.;
    D.Eyes.Reset();
    D.ApplySpeed();
    if (NewBody) D.SelectField(D.FieldOff);
    if (auto* Eyes=UBeholderGaitMathLibrary::EyeControl(Host))
    {
        // Show the eye towards the initial spectator, then retain body-local orientation.
        if (Eyes->RequestedFace<0) Eyes->SetMainEye(3);
        D.Eyes=Eyes;
    }
}

void Tick(UWorld* World,float Dt)
{
    auto* Player=World->GetFirstPlayerController();
    const bool J=Player && Player->WasInputKeyJustPressed(EKeys::J);
    const bool Heavy=J && (Player->IsInputKeyDown(EKeys::LeftShift) || Player->IsInputKeyDown(EKeys::RightShift) ||
        Player->WasInputKeyJustPressed(EKeys::LeftShift) || Player->WasInputKeyJustPressed(EKeys::RightShift));
    GaitStands::Tick(World,Dt,J && !Heavy);
    auto* D=Displays.Find(World);
    if (!D) return;
    auto* Nav=D->Navigator.Get();
    auto* Host=D->Body.Get();
    // Keep a preselected speed while a stand is streaming in.
    if (!Nav || !Host) return;
    const FVector P=Host->GetActorLocation();
    D->Distance+=(P-D->Last).Size();
    D->Last=P;
    D->Seconds+=Dt;
    if (D->Seconds>=.25)
    {
        D->Speed=D->Distance/D->Seconds;
        D->Seconds=D->Distance=0.;
    }
    if (!Player || !Player->IsLocalController()) return;
    if (World->GetNetMode()==NM_Standalone && !GaitStands::OtherBody(Host) && !Host->ActorHasTag("BeholderJumpStand"))
    {
        if (Player->WasInputKeyJustPressed(EKeys::K))
            D->SelectField(!D->PendingOff && !GaitSurface::IsTelekinesisSuppressed(Host));
        else if (D->PendingOff) D->SelectField(true);
    }
    const FKey Rates[]={EKeys::NumPadOne,EKeys::NumPadTwo,EKeys::NumPadThree,EKeys::NumPadFive,EKeys::NumPadZero};
    constexpr int Values[]={1,2,3,5,0};
    for (int I=0;I<UE_ARRAY_COUNT(Rates);++I)
        if (Player->WasInputKeyJustPressed(Rates[I]))
            RateOverride.AsVariable()->Set(float(Values[I]),ECVF_SetByConsole);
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
}

const TCHAR* PaceName(FName Method)
{
    return Method=="FastWalk" ? TEXT("Быстрый шаг") : Method=="Trot" ? TEXT("Рысь") :
        Method=="Run" ? TEXT("Бег") : Method=="Gallop" ? TEXT("Галоп") : Method=="Walk" ? TEXT("Шаг") : nullptr;
}

static void Draw(AHUD* Hud,UCanvas* Canvas)
{
    if (!Canvas || !Hud || !GEngine) return;
    const bool Showcase=GaitStands::Draw(Hud,Canvas);
    auto* D=Displays.Find(Hud->GetWorld());
    auto* Nav=D ? D->Navigator.Get() : nullptr;
    if (!Nav || !D->Body.IsValid()) return;
    const int Requested=GaitBindings::IndexOf(Nav,"Pace");
    const int Active=GaitBindings::Flag(Nav,"Active") ? GaitBindings::IndexOf(Nav,"ActivePace") : 0;
    if (Active<0 || Active>4 || Requested<0 || Requested>4) return;
    const TCHAR* Labels[]={TEXT("Стоп"),TEXT("Осторожный"),TEXT("Обычный"),TEXT("Быстрый"),TEXT("Преследование")};
    const FString Preset=D->Selection==5 ? TEXT("5 Макс") : Requested ? FString::FromInt(Requested) : TEXT("Авто");
    FString Text=FString::Printf(TEXT("%s  |  %s  |  Запрос ×%g  |  %.1f см/с"),*Preset,Labels[Active],MovementRate(D->Body.Get()),D->Speed);
    const bool Trail=D->Body->ActorHasTag("BeholderWalkStand");
    if (D->Body->ActorHasTag("BeholderRollStand")) Text=TEXT("6 / R  Повторить");
    if (auto* Eyes=D->Eyes.Get(); Eyes && Eyes->MainEyeFace>=0)
    {
        if (Eyes->ProtectingEye())
            Text+=FString::Printf(TEXT("    |    Главный глаз %.0f%%    Обзор: малые глаза"),100.*Eyes->MainEyeOpening);
        else
            Text+=FString::Printf(TEXT("    |    M  Глаз %s %.0f%%    N  Сторона"),
                FaceNames[Eyes->MainEyeFace],100.*Eyes->MainEyeOpening);
    }
    // Keep the shortcuts legible over the light-coloured test decks.
    const FString Controls=TEXT("Ctrl+0  Авто     Ctrl+1–4  Темп     Ctrl+5  Максимум ×5     C  Камера     Backspace  Арена");
    const FString Stands=TEXT("1  Скорость   2  Ступени   3  Стена   4  Разрыв   5  Плитка   6  Качение   7  Трасса   8  Угол   9  Плита   0  Уступ   L  Лианы   J  Прыжки   P  Разрыв 3 м");
    auto* Small=GEngine->GetSmallFont();
    const double Width=Canvas->K2_TextSize(Small,Stands).X;
    const double Scale=FMath::Clamp((Canvas->SizeX-48.)/FMath::Max(1.,Width),.5,1.);
    const double Bottom=Canvas->SizeY-8.;
    // Read the live field, not the last key press: the motion API can change it too.
    const bool Suppressed=GaitSurface::IsTelekinesisSuppressed(D->Body.Get());
    const FLinearColor Accent(.46f,1.f,.76f);
    const FLinearColor FieldColor=Suppressed ? FLinearColor(1.f,.64f,.24f) : Accent;
    const FLinearColor Panel(.008f,.016f,.032f,.88f);
    // Сообщения принадлежат конкретному телу, включая смену стенда в том же мире.
    const double HeaderY=Bottom-(Trail ? 66. : 136.);
    double NoticeY=Showcase ? Bottom-38. : HeaderY-2.;
    const auto Notices=GaitSurface::MovementNotices(D->Body.Get());
    for (int I=Notices.Num()-1;I>=0 && NoticeY>=130.;--I)
    {
        const auto& Notice=Notices[I];
        if (Notice.Until<=Hud->GetWorld()->GetTimeSeconds()) continue;
        const double W=FMath::Max(1.,Canvas->K2_TextSize(Small,Notice.Text).X);
        const double Fit=FMath::Clamp((Canvas->SizeX-48.)/W,0.,1.);
        NoticeY-=25.;
        Hud->DrawRect(Panel,12.,NoticeY,W*Fit+24.,24.);
        Hud->DrawText(Notice.Text,{1.f,.72f,.21f},24.,NoticeY+3.,Small,Fit);
    }
    const TCHAR* FieldLabel=Suppressed ? TEXT("Телекинез: ВЫКЛ") :
        D->PendingOff ? TEXT("Телекинез: ВКЛ до опоры") : TEXT("Телекинез: ВКЛ");
    if (Showcase)
    {
        const bool Jump=D->Body->ActorHasTag("BeholderJumpStand");
        const FString Keys=Jump ? TEXT("P  Разрыв 3 м     Shift+P  Серия     O  Скорость     C  Камера     Backspace  Арена") :
            TEXT("J  Сначала      O  Скорость      C  Камера      Backspace  Арена");
        const FString Field=Jump ? FString(FieldLabel) : FString(TEXT("K  "))+FieldLabel;
        const double KeysWidth=Canvas->K2_TextSize(Small,Keys).X+30.;
        const double Total=KeysWidth+Canvas->K2_TextSize(Small,Field).X;
        const double Fit=FMath::Clamp((Canvas->SizeX-48.)/Total,0.,1.);
        Hud->DrawRect(Panel,12,Bottom-32,Total*Fit+24.,32);
        Hud->DrawText(Keys,FLinearColor::White,24,Bottom-24,Small,Fit);
        Hud->DrawText(Field,FieldColor,24+KeysWidth*Fit,Bottom-24,Small,Fit);
        return;
    }
    const double FieldWidth=Canvas->K2_TextSize(Small,D->PendingOff ? FieldLabel : TEXT("Телекинез: ВЫКЛ")).X+28.;
    auto* Sight=D->Body->FindComponentByClass<UDetectSightComponent>();
    double Progress=0.;
    const FString Status=Sight ? Sight->Status(Progress) : FString();
    constexpr double Gap=28.; // Two 12 px panel insets and a 4 px gutter.
    const double HeaderScale=FMath::Min(Scale,(Width*Scale-Gap)/(Canvas->K2_TextSize(Small,Status).X+FieldWidth));
    const double Bar=Width*Scale-Gap-FieldWidth*HeaderScale;
    const double FieldX=Sight ? 24.+Bar+Gap : 24.;
    const double FieldY=HeaderY+19.-8.*HeaderScale;
    Hud->DrawRect(Panel,FieldX-12.,HeaderY,FieldWidth*HeaderScale+24.,38.);
    Hud->DrawRect(FieldColor,FieldX,FieldY-2.*HeaderScale,20.*HeaderScale,20.*HeaderScale);
    Hud->DrawText(TEXT("K"),FLinearColor::Black,FieldX+6.*HeaderScale,FieldY,Small,HeaderScale);
    Hud->DrawText(FieldLabel,FieldColor,FieldX+28.*HeaderScale,FieldY,Small,HeaderScale);
    if (Sight)
    {
        Hud->DrawRect(Panel,12.,HeaderY,Bar+24.,38.);
        Hud->DrawText(Status,Accent,24.,HeaderY+4.,Small,HeaderScale);
        Hud->DrawRect({.10f,.16f,.19f,.9f},24.,HeaderY+28.,Bar,4.);
        if (Progress>0.) Hud->DrawRect(Accent,24.,HeaderY+28.,Bar*Progress,4.);
    }
    if (Trail)
    {
        const FString Keys=FString::Printf(TEXT("Темп: %s     Ctrl+0  Авто     Ctrl+3  Шаг     O  Замедление     C  Камера     T  Сначала     Backspace  Арена"),*Preset);
        const double Fit=FMath::Min(1.,Width*Scale/FMath::Max(1.,Canvas->K2_TextSize(Small,Keys).X));
        Hud->DrawRect(Panel,12.,Bottom-26.,Width*Scale+24.,26.);
        Hud->DrawText(Keys,FLinearColor::White,24.,Bottom-22.,Small,Fit);
        return;
    }
    Canvas->K2_DrawTexture(nullptr,{12.,Bottom-96.},{Width*Scale+24.,96.},{0,0},{1,1},{.008f,.016f,.032f,.78f});
    Canvas->K2_DrawText(GEngine->GetMediumFont(),GaitSurface::Status(D->Body.Get(),Nav),{24.,Bottom-90.});
    Canvas->K2_DrawText(GEngine->GetMediumFont(),Text,{24.,Bottom-67.},{1.1,1.1},FLinearColor::White);
    Canvas->K2_DrawText(Small,Controls,{24.,Bottom-43.},{Scale,Scale},{.5f,.9f,1.f});
    Canvas->K2_DrawText(Small,Stands,{24.,Bottom-23.},{Scale,Scale});
}

void Forget(UWorld* World) { Displays.Remove(World); GaitStands::Forget(World); GaitFilm::Forget(World); }
void Register() { DrawHandle=AHUD::OnHUDPostRender.AddStatic(Draw); }
void Unregister() { AHUD::OnHUDPostRender.Remove(DrawHandle); Displays.Empty(); GaitFilm::Forget(nullptr); }
}
