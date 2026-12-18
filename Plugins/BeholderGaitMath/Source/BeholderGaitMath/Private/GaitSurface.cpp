#include "GaitSurface.h"
#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GaitDrive.h"
#include "GaitMeter.h"
#include "GaitWave.h"
#include "GaitWaypoints.h"
#include "Components/ChildActorComponent.h"
#include "Components/SphereComponent.h"
#include "Engine/World.h"
#include "Kismet/KismetSystemLibrary.h"
#include "UObject/StructOnScope.h"

namespace GaitSurface
{
using namespace GaitBindings;
using Math=UBeholderGaitMathLibrary;

static void SetFlag(UObject* O,FName Name,bool Value)
{
    if (auto* P=Field<FBoolProperty>(O,Name)) P->SetPropertyValue_InContainer(O,Value);
}

static void SetIndex(UObject* O,FName Name,int Value)
{
    if (auto* P=Field<FIntProperty>(O,Name)) P->SetPropertyValue_InContainer(O,Value);
}

template<class T>
static const T* ValueOf(UObject* Object,FName Name)
{
    auto* P=Field<FStructProperty>(Object,Name);
    return P && P->Struct==TBaseStructure<T>::Get() ? P->ContainerPtrToValuePtr<T>(Object) : nullptr;
}

static const TArray<FVector>* Chain(AActor* Leg)
{
    auto* P=Field<FArrayProperty>(Leg,"Points");
    auto* V=P ? CastField<FStructProperty>(P->Inner) : nullptr;
    if (!V || V->Struct!=TBaseStructure<FVector>::Get()) return nullptr;
    const auto* Data=P->ContainerPtrToValuePtr<TArray<FVector>>(Leg);
    return Data->Num()==41 ? Data : nullptr;
}

// Call the existing Blueprint guards, including their output-only functions.
static bool Query(AActor* Actor,FName Name,FVector* Point=nullptr)
{
    auto* Fn=IsValid(Actor) ? Actor->FindFunction(Name) : nullptr;
    if (!Fn) return false;
    FStructOnScope Params(Fn);
    uint8* Data=Params.GetStructMemory();
    FBoolProperty* Result=nullptr;
    FStructProperty* Vector=nullptr;
    for (TFieldIterator<FProperty> It(Fn); It; ++It)
    {
        if (!It->HasAnyPropertyFlags(CPF_Parm)) continue;
        if (!It->HasAnyPropertyFlags(CPF_OutParm|CPF_ReturnParm)) return false;
        if (auto* B=CastField<FBoolProperty>(*It)) { if (!Result) Result=B; }
        else if (auto* V=CastField<FStructProperty>(*It); V && V->Struct==TBaseStructure<FVector>::Get()) Vector=V;
    }
    if (!Result || (Point && !Vector)) return false;
    Actor->ProcessEvent(Fn,Data);
    if (Point) *Point=*Vector->ContainerPtrToValuePtr<FVector>(Data);
    return Result->GetPropertyValue_InContainer(Data);
}

static AActor* DriverAt(AActor* Body,int Slot)
{
    auto* Socket=ObjectField<UChildActorComponent>(Body,FName(*FString::Printf(TEXT("Driver%d"),Slot)));
    auto* Driver=Socket ? Socket->GetChildActor() : nullptr;
    return IndexOf(Driver,"SocketIndex")==Slot ? Driver : nullptr;
}

struct FAnchor
{
    TWeakObjectPtr<UPrimitiveComponent> Component;
    FTransform Frame;
    FVector Point=FVector::ZeroVector, Normal=FVector::UpVector;
    // Actual closed-claw landmark relative to the eye and the terminal link.
    FVector Offset=FVector::ZeroVector;
    FQuat Rotation=FQuat::Identity;
    double Grip=0;
    FVector Head() const { return Point-Offset-Normal*(Grip>0 ? .8 : 0.); }
};

struct FSample
{
    FTransform Body;
    TArray<FVector> Points[8];
    FQuat Last[8];
    FAnchor Feet[4];
    FVector Acceleration=FVector::ZeroVector;
    FVector ExitVelocity=FVector::ZeroVector;
    double Drop=0.; // cm below the unobstructed walking height
    int Swing=-1;
    double Seconds=0;
    FSample() { for (auto& Q:Last) Q=FQuat::Identity; }
};

struct FPlan
{
    TWeakObjectPtr<AActor> Owner,Target;
    TWeakObjectPtr<AActor> Drivers[8],Legs[8];
    FTransform Roots[8],Shell,Intent;
    TArray<TWeakObjectPtr<AActor>> Excluded;
    FCollisionQueryParams ContactQuery{SCENE_QUERY_STAT(BeholderContact),true};
    FCollisionQueryParams BoundsQuery{SCENE_QUERY_STAT(BeholderChainBounds),false};
    FCollisionObjectQueryParams Filters[8];
    TArray<double> Tubes,Eyes;
    TArray<TEnumAsByte<EObjectTypeQuery>> Types[8];
    double Limits[8],Widths[8],Bends[8],Rates[8];
    double Radius=0, Credit=0, LastTime=0;
    int Serial=0,Cursor=0,Checked=0;
    bool Running=false,Corner=false;
    bool Flow=false,Previewed=false;
    double StepClearance[4]={};
    bool Narrow=false;
    // A vault has several successive landings per claw. Keep all of them
    // guarded, rather than only the four contacts at the far end.
    bool Vault=false;
    TArray<FAnchor> Landings;
    bool CrossLedge(FVector Direction,double Range);
    double Remaining=0.;
    double RouteRemaining=0.;
    double DesiredDrop=0.,BrakeDistance=BIG_NUMBER;
    bool LowPass() const { return DesiredDrop>0. || Route[0].Drop>0.; }
    bool Headroom(FVector Horizon);
    bool AdjustHeight();
    int Pace=0,RequestedPace=0;
    TSharedPtr<FPlan> Ahead;
    TArray<FSample> Route;
    TArray<FVector> Reactions;
    FAnchor Goals[4];
    FTransform End;
    TWeakObjectPtr<AActor> Host;
    FVector Center(const FSample& S) const { return (Shell*S.Body).GetLocation(); }
    TArray<AActor*> Ignore() const
    {
        TArray<AActor*> List;
        for (auto Item:Excluded) if (Item.IsValid()) List.Add(Item.Get());
        return List;
    }
    bool Init(AActor* Body,const FSample* Previous);
    bool Probe(FVector From,FVector To,FAnchor& Out) const;
    bool Current(const FAnchor& A) const;
    bool Ground(FVector Move,double Lift);
    bool Bridge(FVector Direction,double Range,double Limit,int Mode);
    bool RedirectLanding();
    bool Replant(int Lost);
    TArray<FWaypoint> Waypoints;
    bool FindRoute(FVector Destination,FVector FinalNormal,bool OnGround);
    bool Follow(double Step,int Speed);
    bool Approach(FVector Move,double Lift,int Speed);
    bool Cruise(FVector Direction,double Range,double Limit,int Mode);
    bool Cycle(FVector Travel,double Speed,bool Telescopic);
    void Forecast(double FrameSeconds);
    bool SelectFace(double Step,bool SeekClimb=false);
    bool Surface(FTransform Destination,double Step);
    bool Build(double Seconds);
    bool AddPhase(int Foot,const FTransform& Destination,int Count,double Duration);
    bool Clear(const FSample& A,const FSample& B) const;
    bool Live(AActor* Body,bool CheckContacts=true) const;
    bool Commit(AActor* Body,int Next);
    bool Stance(AActor* Body);
    void Stop(AActor* Body,int Outcome);
};

static TMap<TWeakObjectPtr<AActor>,TSharedPtr<FPlan>> Plans;
void ForgetWorld(UWorld* World)
{
    GaitDrive::Forget(World);
    for (auto It=Plans.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key()->GetWorld()==World) It.RemoveCurrent();
}

static double Capacity(UPrimitiveComponent* Component)
{
    // Explicit material authoring on the collision component, in body weights.
    for (FName Tag:Component->ComponentTags)
    {
        FString Text=Tag.ToString();
        double Strength=0;
        if (Text.RemoveFromStart(TEXT("BeholderPierce=")) && LexTryParseString(Strength,*Text) &&
            Strength>0 && Strength<=100) return Strength;
    }
    return 0.;
}

bool FPlan::Probe(FVector From,FVector To,FAnchor& Out) const
{
    auto* Driver=Drivers[0].Get();
    if (!Driver || From.ContainsNaN() || To.ContainsNaN()) return false;
    auto* World=Driver->GetWorld();
    const auto& Params=ContactQuery;
    FHitResult Hit;
    if (!World->LineTraceSingleByChannel(Hit,From,To,ECC_Visibility,Params) || Hit.bStartPenetrating) return false;
    auto* C=Hit.GetComponent();
    if (!IsValid(C) || C->IsSimulatingPhysics() || C->GetComponentVelocity().Size()>.001 ||
        !Hit.ImpactNormal.IsUnit()) return false;
    Out.Component=C;
    Out.Frame=C->GetComponentTransform();
    Out.Normal=Hit.ImpactNormal;
    Out.Point=Hit.Location;
    Out.Grip=Out.Normal.Z>=.85 ? 0 : Capacity(C);
    if (Out.Grip==0) return Out.Normal.Z>=.85;
    // A penetrable patch needs a backing layer and room around the puncture.
    FVector U,V;
    Out.Normal.FindBestAxisVectors(U,V);
    for (FVector Tangent:{U,-U,V,-V})
    {
        const FVector P=Out.Point+Tangent*2.;
        FHitResult Ring;
        if (!World->LineTraceSingleByChannel(Ring,P+Out.Normal,P-Out.Normal,ECC_Visibility,Params) ||
            Ring.GetComponent()!=C || Ring.bStartPenetrating || (Ring.ImpactNormal|Out.Normal)<.99 ||
            (Ring.Location-P).Size()>.15) return false;
    }
    for (double Depth:{.4,.8,1.2})
        if (!C->OverlapComponent(Out.Point-Out.Normal*Depth,FQuat::Identity,FCollisionShape::MakeSphere(.08f))) return false;
    return true;
}

bool FPlan::Current(const FAnchor& A) const
{
    FAnchor Hit;
    return A.Component.IsValid() && Probe(A.Point+A.Normal,A.Point-A.Normal,Hit) &&
        Hit.Component==A.Component && Hit.Frame.Equals(A.Frame,1.e-6) && Hit.Grip==A.Grip &&
        (Hit.Point-A.Point).Size()<.08 && (Hit.Normal|A.Normal)>.999;
}

bool FPlan::Init(AActor* Body,const FSample* Previous)
{
    auto* Shape=ObjectField<UPrimitiveComponent>(Body,"Shell");
    if (!Shape || Shape->IsSimulatingPhysics() || !Body->GetActorTransform().IsValid()) return false;
    Host=Body;
    auto& S=Route.AddDefaulted_GetRef();
    S.Body=Body->GetActorTransform();
    if (Previous)
    {
        DesiredDrop=S.Drop=Previous->Drop;
        if (IndexOf(Owner.Get(),"CompletedSegments")>0) S.ExitVelocity=Previous->ExitVelocity;
    }
    Shell=Shape->GetComponentTransform().GetRelativeTransform(S.Body);
    Radius=Shape->Bounds.SphereRadius+(Shape->Bounds.Origin-Shape->GetComponentLocation()).Size();
    TArray<AActor*> Children;
    Body->GetAllChildActors(Children,true);
    for (auto* Child:Children) Excluded.Add(Child);
    Excluded.Add(Body);
    ContactQuery.AddIgnoredActors(Children);
    ContactQuery.AddIgnoredActor(Body);
    BoundsQuery.AddIgnoredActors(Children);
    BoundsQuery.AddIgnoredActor(Body);
    for (int I=0; I<8; ++I)
    {
        auto* D=DriverAt(Body,I);
        auto* Leg=ObjectField<AActor>(D,"Leg7ZLeg");
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        auto* Eye=ObjectField<USphereComponent>(Leg,"GameplayEyeCollision");
        auto* TypesField=Field<FArrayProperty>(D,"Leg7InputObjectTypes");
        const auto* Points=Chain(Leg);
        if (!Eye || !Root || !TypesField || TypesField->Inner->GetSize()!=1 || !Points ||
            Flag(D,"Leg7ZRunning") || Flag(D,"FootStepActive") || Flag(D,"Leg7ZMeleeActive") ||
            ObjectField<USceneComponent>(D,"HostShell")!=Shape) return false;
        Types[I]=*TypesField->ContainerPtrToValuePtr<TArray<TEnumAsByte<EObjectTypeQuery>>>(D);
        for (const auto Type:Types[I])
        {
            const auto Channel=UEngineTypes::ConvertToCollisionChannel(Type);
            if (!FCollisionObjectQueryParams::IsValidObjectQuery(Channel)) return false;
            Filters[I].AddObjectTypesToQuery(Channel);
        }
        Drivers[I]=D;
        Legs[I]=Leg;
        Roots[I]=Root->GetComponentTransform().GetRelativeTransform(S.Body);
        const FVector Scale=Root->GetComponentScale();
        Widths[I]=Scalar(Leg,"RuntimeDiameter");
        Limits[I]=Scalar(Leg,"RuntimeMaxLength");
        Bends[I]=Scalar(D,"Leg7ZMaxBend");
        Rates[I]=Scalar(D,"Leg7ZJointDegreesPerSecond");
        if (!(Scale.GetMin()>0 && Scale.GetMax()-Scale.GetMin()<1.e-6 && Limits[I]>0 &&
            Widths[I]>0 && Rates[I]>0 && Bends[I]>0) || Types[I].IsEmpty()) return false;
        Tubes.Add(.5*Widths[I]*Scale.X);
        Eyes.Add(Eye->GetScaledSphereRadius());
        S.Points[I]=*Points;
        if (I%2) continue;
        auto& A=S.Feet[I/2];
        auto* Last=ActorAt(Leg,"Sections",40,39);
        const auto* Rotation=ValueOf<FRotator>(Last,"LastRotation");
        if (!Rotation) return false;
        S.Last[I]=Rotation->Quaternion();
        const auto Q=Root->GetComponentQuat()*S.Last[I];
        const FVector Head=Root->GetComponentTransform().TransformPosition(Points->Last());
        if (Previous)
        {
            A=Previous->Feet[I/2];
            if (!Current(A) || !Head.Equals(A.Head(),.001) || !A.Rotation.Equals(Q,.00001)) return false;
        }
        else
        {
            FVector Tip;
            if (!Query(D,"ReadFootContact",&Tip) || !Probe(Tip+FVector::UpVector,Tip-FVector::UpVector,A)) return false;
            A.Offset=A.Point-Head;
            A.Rotation=Q;
        }
    }
    return Radius>0;
}

static bool Balance(const FSample& S,FVector Center,int Skip,TArray<FVector>* Result=nullptr)
{
    TArray<FVector> P,N,F;
    TArray<double> Strength;
    for (int K=0; K<4; ++K)
    {
        if (K==Skip) continue;
        P.Add(S.Feet[K].Point);
        N.Add(S.Feet[K].Normal);
        Strength.Add(S.Feet[K].Grip);
    }
    // On level ground the net force through the mass centre intersects
    // the support polygon at the previewed centre of pressure.
    const FVector Inertia=S.Acceleration/980.;
    if (Inertia.Size()>.65 || Inertia.ContainsNaN()) return false;
    if (!Inertia.IsZero())
    {
        // Parallel ground reactions can be moved along their own lines
        // of action without changing torque. Solve on a common plane even
        // when some contacts are on the top and others below the step.
        TArray<FVector> Projected=P;
        const FVector Slope=FVector(Inertia.X,Inertia.Y,0.)/(1.+Inertia.Z);
        for (auto& V:Projected) V+=(FVector::UpVector+Slope)*(P[0].Z-V.Z);
        if (!Math::BalanceSurfaceContacts(Center-Slope*(Center.Z-P[0].Z),Projected,N,Strength,F)) return false;
    }
    else if (!Math::BalanceSurfaceContacts(Center,P,N,Strength,F)) return false;
    if (!Inertia.IsZero())
    {
        FVector Net=-FVector::UpVector-Inertia,Moment=FVector::ZeroVector;
        for (int I=0;I<F.Num();++I)
        {
            F[I]=(FVector::UpVector+Inertia)*F[I].Z;
            if ((F[I]|N[I])<.035 || FVector::VectorPlaneProject(F[I],N[I]).Size()>.65*(F[I]|N[I])) return false;
            Net+=F[I];
            Moment+=(P[I]-Center)^F[I];
        }
        if (Net.Size()>1.e-5 || Moment.Size()>.001) return false;
    }
    if (Result)
    {
        if (Skip>=0) F.Insert(FVector::ZeroVector,Skip);
        *Result=MoveTemp(F);
    }
    return true;
}

// Short acceleration and braking intervals keep peak foot velocity close
// to its mean without striking the ground at full speed.
static double Progress(double T)
{
    constexpr double Edge=.15;
    if (T<Edge) return .5*T*T/(Edge*(1.-Edge));
    if (T>1.-Edge) return 1.-.5*(1.-T)*(1.-T)/(Edge*(1.-Edge));
    return (T-.5*Edge)/(1.-Edge);
}

bool FPlan::Cycle(FVector Travel,double Speed,bool Telescopic)
{
    const int Count=FMath::Clamp(FMath::CeilToInt(Travel.Size()*FMath::Max(.31,18./Speed)),12,32);
    const int Last=Count*4;
    Route.Reserve(Last+1);
    const auto& Start=Route[0];
    const FVector Origin=Center(Start);
    const FVector Side=FVector::UpVector^Travel;
    GaitDrive::FWave Waves[4];
    if (Telescopic) for (int K=0;K<4;++K)
    {
        const FTransform Frame=Roots[2*K]*Start.Body;
        if (!Waves[K].Prepare(Start.Points[2*K],Frame.InverseTransformVectorNoScale(Travel.GetSafeNormal()),
            Frame.InverseTransformVectorNoScale(FVector::UpVector),Frame.GetScale3D().X)) return false;
    }
    int Order[]={0,1,2,3};
    // Ipsilateral walk: the hind foot comes forward before the forefoot
    // on each side. Both diagonals are available again at each touchdown.
    auto Score=[&](int K)
    {
        const FVector R=Start.Feet[K].Point-Origin;
        return (R|Travel)+((R|Side)>0 ? 1000. : 0.)*Travel.Size();
    };
    for (int I=0;I<4;++I) for (int J=I+1;J<4;++J)
        if (Score(Order[J])<Score(Order[I])) Swap(Order[I],Order[J]);

    TArray<GaitDrive::FSupport> Supports;
    Supports.SetNum(Last+1);
    for (int J=1;J<=Last;++J)
    {
        const int Phase=(J-1)/Count;
        const FSample& PriorPose=Route.Last();
        auto& S=Route.AddDefaulted_GetRef();
        S=PriorPose;
        auto& Support=Supports[J];
        const int K=Order[Phase];
        const double T=double(J-Phase*Count)/Count;
        S.Swing=Support.Swing=(J%Count) ? K : -1;
        if (S.Swing<0) S.Feet[K]=Goals[K];
        else
        {
            const double Arc=16.*T*T*(1.-T)*(1.-T);
            const FVector From=Start.Feet[K].Point,To=Goals[K].Point;
            S.Feet[K].Point=FMath::Lerp(From,To,Progress(T))+FVector::UpVector*(5.*Arc);
            if (StepClearance[K]>0.)
            {
                // Raise before crossing the leading edge, lower only after
                // clearing it. Both ends of the stroke have zero velocity.
                const double W=FMath::Min(1.,4.*FMath::Min(T,1.-T));
                const double Blend=W*W*(3.-2.*W);
                S.Feet[K].Point=FMath::Lerp(From,To,Progress(FMath::Clamp((T-.16)/.68,0.,1.)));
                S.Feet[K].Point.Z=FMath::Lerp(FMath::Lerp(From.Z,To.Z,T*T*(3.-2.*T)),
                    FMath::Max(From.Z,To.Z)+StepClearance[K],Blend);
            }
        }
        for (int I=0;I<4;++I) Support.Point[I]=I==S.Swing ? Start.Feet[I].Point : S.Feet[I].Point;
    }
    const FVector Entry=Start.ExitVelocity;
    GaitDrive::FStride Stride{Entry,Speed,FMath::Max(Travel.Size(),FMath::Min(Remaining,BrakeDistance))};
    const double Exit=Stride.Schedule(Travel.Size(),Supports);
    double Stretch=1.;
    if (DesiredDrop!=Start.Drop)
    {
        // Ease by elapsed time, independent of horizontal acceleration.
        // A quintic has peak |z''| < 6 |dz| / duration².
        double Total=0.,Elapsed=0.;
        for (const auto& Support:Supports) Total+=Support.Seconds;
        const double Dz=Start.Drop-DesiredDrop;
        Stretch=FMath::Max(1.,FMath::Sqrt(6.*FMath::Abs(Dz)/220.)/Total);
        for (int J=1;J<=Last;++J)
        {
            auto& S=Supports[J];
            Elapsed+=S.Seconds;
            const double T=Elapsed/Total;
            S.Rise=Dz*T*T*T*(10.+T*(-15.+6.*T));
            S.Seconds*=Stretch;
            Route[J].Drop=Start.Drop-S.Rise;
        }
        Route.Last().Drop=DesiredDrop;
    }
    for (int Pass=0;Pass<4;++Pass)
    {
        TArray<FVector> Centers;
        if (!GaitDrive::Preview(Origin,Travel,Entry,Supports,Centers)) return false;
        double Needed=1.,Duration=0.;
        TArray<FVector4d> Loads;
        Loads.Init(FVector4d(.25,.25,.25,.25),Last+1);
        for (int J=1;J<=Last;++J)
        {
            auto& S=Route[J];
            Duration+=S.Seconds=Supports[J].Seconds;
            S.Body=Start.Body;
            S.Body.AddToTranslation(Centers[J]-Origin);
            if (J<Last) S.Acceleration=GaitDrive::Acceleration(Centers[J-1],Centers[J],Centers[J+1],
                S.Seconds,Supports[J+1].Seconds);
            TArray<FVector> Load;
            if (!Balance(S,Centers[J],S.Swing,&Load)) return false;
            for (int K=0;K<4;++K) Loads[J][K]=Load[K].Z;
        }
        const FVector Forward=Travel.GetSafeNormal(),Lateral=Side.GetSafeNormal();
        const double Steering=Entry.GetSafeNormal()|Lateral;
        for (int J=1;J<=Last;++J)
        {
            auto& S=Route[J];
            const double T=double(J)/Last;
            const double Envelope=16.*T*T*(1.-T)*(1.-T);
            // Anticipate the change in contact load, rather than snapping
            // the shell and all its sockets on the actual touchdown.
            FVector4d Load(0.,0.,0.,0.);
            const int Window=Count/2;
            for (int H=-Window;H<=Window;++H)
                Load+=Loads[FMath::Clamp(J+H,0,Last)]*double(Window+1-FMath::Abs(H));
            Load/=double((Window+1)*(Window+1));
            FVector Transfer=FVector::ZeroVector;
            for (int K=0;K<4;++K)
                Transfer+=(Start.Feet[K].Point-Origin).GetSafeNormal2D()*(Load[K]-.25);
            const FVector Tilt=(Transfer*.06-Lateral*(.085*Steering)+
                Forward*(.024*(Exit-Entry.Size())/100.)).GetClampedToMaxSize(.095)*Envelope;
            const FQuat Lean=FQuat::FindBetweenNormals(FVector::UpVector,(FVector::UpVector+Tilt).GetSafeNormal());
            S.Body.SetRotation((Lean*Start.Body.GetRotation()).GetNormalized());
            S.Body.AddToTranslation(Centers[J]-Center(S));
            for (int K=0;K<4;++K)
            {
                const int I=2*K;
                const auto Frame=Roots[I]*S.Body;
                const auto& Seed=Start.Points[I];
                const auto& Previous=Route[J-1].Points[I];
                const FVector Shift=Seed.Last()-Frame.InverseTransformPosition(S.Feet[K].Head());
                S.Last[I]=(Frame.GetRotation().Inverse()*S.Feet[K].Rotation).GetNormalized();
                const FVector Terminal=S.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
                const FVector Up=Frame.InverseTransformVectorNoScale(FVector::UpVector);
                const double Compression=FMath::Clamp((Seed.Last().Size()-(Seed.Last()-Shift).Size())/Limits[I],0.,1.);
                auto& P=S.Points[I];
                const double Blend=T*T*(3.-2.*T);
                const double Flex=(Load[K]-.25)*Envelope;
                if (Telescopic)
                {
                    const FVector Delta=Seed.Last()-Shift-Terminal-Seed[39];
                    if (!Waves[K].Fit(Seed,Delta,Blend,Limits[I],P)) return false;
                    P[40]=Seed.Last()-Shift;
                    for (int L=2;L<39;++L)
                    {
                        const double U=double(L-1)/38.;
                        P[L]+=Up*(Flex*16.*U*U*(1.-U)*(1.-U)*2./Frame.GetScale3D().X);
                    }
                }
                else if (!Arch(Seed,Shift,Terminal,Up,Limits[I],Blend,.2*Compression+Flex,P)) return false;
                double Prior=0;
                for (int L=1;L<41;++L)
                {
                    FVector A=Previous[L]-Previous[L-1],B=P[L]-P[L-1];
                    if (B.Size()>Limits[I]) return false;
                    if (!A.Normalize() || !B.Normalize()) continue;
                    const double Turn=FMath::RadiansToDegrees(FMath::Acos(A|B));
                    Needed=FMath::Max(Needed,(Turn+Prior)/(Rates[I]*S.Seconds));
                    Prior=Turn;
                }
            }
        }
        if (Needed<=1.)
        {
            Route.Last().ExitVelocity=Forward*(Exit/Stretch);
            End=Route.Last().Body;
            UE_LOG(LogTemp,Verbose,TEXT("Drive mode %d stride %.2f duration %.4f target %.1f wave %d"),Pace,Travel.Size(),Duration,Speed,Telescopic);
            return true;
        }
        Stretch*=Needed*1.025;
        for (auto& Support:Supports) Support.Seconds*=Needed*1.025;
    }
    return false;
}

// Test the full local corridor from normal ride height, including when
// already crouched. A wall or a passage too low goes to route search.
bool FPlan::Headroom(FVector Horizon)
{
    const auto& Start=Route[0];
    const FVector Up=FVector::UpVector;
    const FVector Nominal=Center(Start)+Up*Start.Drop;
    auto* World=Host->GetWorld();
    const auto Envelope=FCollisionShape::MakeSphere(Radius+3.);
    auto Blocked=[&](double Drop,FHitResult& Hit)
    {
        const FVector From=Nominal-Up*Drop;
        if (World->OverlapBlockingTestByChannel(From,FQuat::Identity,ECC_Visibility,Envelope,ContactQuery))
        {
            Hit.Distance=0.;
            return true;
        }
        return !Horizon.IsNearlyZero() && World->SweepSingleByChannel(Hit,From,From+Horizon,
            FQuat::Identity,ECC_Visibility,Envelope,ContactQuery);
    };
    DesiredDrop=0.;
    FHitResult Hit;
    if (!Blocked(0.,Hit)) return true;
    const double Distance=Hit.Distance;
    // Leave at least 6 cm below the shell at the highest planted foot.
    // The final world sweeps still check every link and all eight eyes.
    double Floor=Start.Feet[0].Point.Z;
    for (const auto& Foot:Start.Feet) Floor=FMath::Max(Floor,Foot.Point.Z);
    const int MaxDrop=FMath::Min(45,FMath::FloorToInt(Nominal.Z-Floor-Radius-6.));
    int ClearDrop=MaxDrop;
    if (MaxDrop<1 || Blocked(MaxDrop,Hit))
    {
        DesiredDrop=Start.Drop;
        return false;
    }
    int BlockedDrop=0;
    while (ClearDrop-BlockedDrop>1)
    {
        const int Mid=(ClearDrop+BlockedDrop)/2;
        if (Blocked(Mid,Hit)) BlockedDrop=Mid;
        else ClearDrop=Mid;
    }
    if (Distance>125.)
    {
        // Aim for 30 cm/s around 75 cm before the inflated shell hits.
        BrakeDistance=Distance-75.+30.*30./600.;
        return true;
    }
    DesiredDrop=FMath::Max(Start.Drop,double(ClearDrop));
    return true;
}

// If there is no room to lower while advancing, squat on all four feet.
// This also restores ride height for a goal just past the exit.
bool FPlan::AdjustHeight()
{
    const auto Start=Route[0];
    const double Rise=Start.Drop-DesiredDrop;
    if (FMath::Abs(Rise)<.001) return false;
    End=Start.Body;
    End.AddToTranslation(FVector::UpVector*Rise);
    for (int K=0;K<4;++K) Goals[K]=Start.Feet[K];
    const double Duration=FMath::Max(.6,FMath::Sqrt(6.*FMath::Abs(Rise)/220.));
    constexpr int Count=48;
    if (!AddPhase(-1,End,Count,Duration)) return false;
    for (int J=1;J<=Count;++J)
    {
        auto& S=Route[J];
        S.Drop=Start.Drop+Center(Start).Z-Center(S).Z;
        if (J<Count) S.Acceleration=GaitDrive::Acceleration(Center(Route[J-1]),Center(S),Center(Route[J+1]),
            S.Seconds,Route[J+1].Seconds);
        if (!Balance(S,Center(S),-1)) return false;
    }
    Route.Last().Drop=DesiredDrop;
    Pace=1;
    RequestedPace=IndexOf(Owner.Get(),"Pace");
    Flow=true;
    return true;
}

bool FPlan::Cruise(FVector Direction,double Range,double Limit,int Mode)
{
    if ((Limit<=20. && !LowPass()) || Limit>80. || Range<(LowPass() ? .1 : 1.) || Mode<0 || Mode>4 ||
        Route[0].Body.GetRotation().GetAxisZ().Z<.99999) return false;
    Remaining=FMath::Max(Range,RouteRemaining);
    RequestedPace=Mode;
    const int Requested=LowPass() ? 1 : Mode ? Mode : Range>40. ? 3 : 2;
    const double Preferred[]={0.,32.,40.,48.,52.};
    double Max=FMath::Min(Limit,Preferred[Requested]);
    // Share the last few centimetres over two cycles rather than handing
    // a sub-centimetre remainder back to the slow short-step planner.
    if (Range>Max && Range-Max<12. && Range<2.*Max) Max=Range*.5;
    const double Lift=Scalar(Owner.Get(),"MaxLift");
    const FVector Up=FVector::UpVector;
    const FVector Incoming=Route[0].ExitVelocity.GetSafeNormal2D();
    if (Waypoints.IsEmpty() && Range>2.*Max && !Incoming.IsZero())
    {
        // A retargeted open stretch can round the turn over multiple
        // cycles. Never cut a corner across an explicit route waypoint.
        const double Angle=FMath::Atan2((Incoming^Direction).Z,Incoming|Direction);
        const double Turn=FMath::Clamp(Angle,-.42,.42);
        if (FMath::Abs(Angle)>.42 && FMath::Abs(Angle)<1.8)
            Direction=FQuat(Up,Turn).RotateVector(Incoming);
    }
    const auto* World=Host->GetWorld();
    // Shorten the cycle before a narrowing, a tall step or a body obstruction.
    for (double Length=FMath::Min(Max,Range);Length>=FMath::Min3(12.,Range,Max);Length*=.7)
    {
        const auto& Start=Route[0];
        Pace=Requested;
        const FVector Travel=Direction*Length;
        const FVector C=Center(Start);
        bool Safe=!World->SweepTestByChannel(C,C+Travel,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(Radius+.5),ContactQuery);
        for (int K=0;Safe && K<4;++K)
        {
            const auto& A=Start.Feet[K];
            const double H=A.Point.Z;
            StepClearance[K]=0.;
            if (A.Normal.Z<.999999 || FMath::Abs(H-Start.Feet[0].Point.Z)>6.01) return false;
            const FVector Root=(Roots[2*K]*Start.Body).GetLocation();
            const double Reach=Limits[2*K]*40.*Roots[2*K].GetScale3D().X*Start.Body.GetScale3D().X;
            if (FMath::Max((A.Head()-Root+Travel).Size(),(A.Head()-Root-Travel).Size())>.92*Reach)
            { Safe=false; break; }
            const FVector Look=Direction*FMath::Min(Range,Length+75.);
            if (World->SweepTestByChannel(A.Point+Up*52.,A.Point+Up*52.+Look,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(6.),ContactQuery))
            { Safe=false; break; }
            auto& B=Goals[K];
            const FVector To=A.Point+Travel;
            Safe=Probe(To+Up*Lift,To-Up*Lift,B) && B.Normal.Z>.999999 &&
                FMath::Abs(B.Point.Z-H)<=6.01 && FMath::Abs(B.Point.Z+105.-C.Z-Start.Drop)<=6.01;
            if (!Safe) break;
            B.Offset=A.Offset;
            B.Rotation=A.Rotation;
            if (!Math::WalkingEyeClear(Host.Get(),B.Head(),Eyes[2*K],Ignore())) { Safe=false; break; }
            const double Rise=FMath::Abs(B.Point.Z-H);
            if (Rise>.001 || World->SweepTestByChannel(A.Point+Up*2.,To+Up*2.,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(1.95f),ContactQuery))
            {
                const double Height=FMath::Min(H,B.Point.Z)+Lift;
                FVector ATop=A.Point,BTop=B.Point;
                ATop.Z=BTop.Z=Height;
                if (Lift<Rise+2. || World->SweepTestByChannel(ATop,BTop,FQuat::Identity,
                    ECC_Visibility,FCollisionShape::MakeSphere(1.95f),ContactQuery))
                { Safe=false; break; }
                StepClearance[K]=Lift-Rise;
                if (!Mode) Pace=1;
            }
        }
        if (Safe && Cycle(Travel,GaitDrive::Speeds[Pace],true)) { Flow=true; return true; }
        Route.SetNum(1,EAllowShrinking::No);
        if (Safe && Cycle(Travel,GaitDrive::Speeds[Pace],false)) { Flow=true; return true; }
        Route.SetNum(1,EAllowShrinking::No);
    }
    return false;
}

void FPlan::Forecast(double FrameSeconds)
{
    auto* Nav=Owner.Get();
    if (!Nav || !Flow || !Target.IsValid()) return;
    if (Flag(Nav,"Pursuing") && !Target->GetActorTransform().Equals(Intent,.001))
    {
        Intent=Target->GetActorTransform();
        Waypoints.Reset();
        Ahead.Reset();
        Previewed=false;
    }
    if (!Target->GetActorTransform().Equals(Intent,.001)) return;
    if (!Previewed)
    {
        Previewed=true;
        const auto ToGoal=(Intent.GetLocation()-End.GetLocation())*FVector(1,1,0);
        const double Available=ToGoal.Size()-Scalar(Nav,"AttackRange");
        if (Waypoints.IsEmpty() && (Available<1. || Intent.GetLocation().Z-End.GetLocation().Z-Route.Last().Drop>12.)) return;
        auto Next=MakeShared<FPlan>();
        Next->Owner=Owner; Next->Target=Target; Next->Host=Host; Next->Intent=Intent;
        Next->Shell=Shell; Next->Radius=Radius; Next->Excluded=Excluded;
        Next->ContactQuery=ContactQuery; Next->Tubes=Tubes; Next->Eyes=Eyes;
        Next->BoundsQuery=BoundsQuery;
        for (int I=0;I<8;++I)
        {
            Next->Roots[I]=Roots[I]; Next->Drivers[I]=Drivers[I]; Next->Legs[I]=Legs[I];
            Next->Types[I]=Types[I]; Next->Widths[I]=Widths[I]; Next->Limits[I]=Limits[I];
            Next->Filters[I]=Filters[I];
            Next->Bends[I]=Bends[I]; Next->Rates[I]=Rates[I];
        }
        Next->Route.Add(Route.Last());
        const FVector Direction=ToGoal.GetSafeNormal();
        const int Mode=IndexOf(Nav,"Pace");
        const double Limit=Scalar(Nav,"TravelLimit");
        bool Spread=true;
        for (int K=0; K<4; ++K)
        {
            const FVector Axis=(Roots[2*K]*End).GetLocation()-End.GetLocation();
            const FVector Rest=End.GetLocation()+Axis.GetSafeNormal2D()*(105.*FMath::Sqrt(2.));
            if ((Route.Last().Feet[K].Point-Rest).Size2D()>1.) Spread=false;
        }
        if (Mode<0 || Mode>4) return;
        if (!Waypoints.IsEmpty())
        {
            Next->Waypoints=Waypoints;
            if (Next->Follow(Scalar(Nav,"MaxStep"),Mode) && Next->Flow) Ahead=Next;
            return;
        }
        const FVector Horizon=Direction*FMath::Min(Available,600.);
        if (!Next->Headroom(Horizon))
        {
            if (!Next->LowPass() && Next->FindRoute(End.GetLocation()+Horizon,FVector::UpVector,true) &&
                Next->Follow(Scalar(Nav,"MaxStep"),Mode) && Next->Flow) Ahead=Next;
            return;
        }
        if (Spread && (Next->Cruise(Direction,Available,Limit,Mode) ||
            (Next->LowPass() ? Next->AdjustHeight() : Next->Bridge(Direction,Available,Limit,Mode)))) Ahead=Next;
        else if (Narrow && !Spread && !Next->LowPass() && Available>=20. && Limit>20. &&
                 Next->Approach(Direction*20.,Scalar(Nav,"MaxLift"),Mode) && Next->Flow) Ahead=Next;
        return;
    }
    if (!Ahead || Ahead->Checked+1>=Ahead->Route.Num()) return;
    // Spread the sweeps over the remaining swing frames, instead of
    // spending the full 2 ms on the first few frames of a slow stride.
    // Reserve a frame for handoff; a late preview is simply discarded.
    double RemainingSeconds=-Credit;
    for (int J=Cursor+1;J<Route.Num();++J) RemainingSeconds+=Route[J].Seconds;
    const int Frames=FMath::Max(1,FMath::FloorToInt(RemainingSeconds/FMath::Max(1./60.,FrameSeconds))-1);
    const int Batch=FMath::DivideAndRoundUp(Ahead->Route.Num()-1-Ahead->Checked,Frames);
    const int StopAt=Ahead->Checked+Batch;
    const double Until=FPlatformTime::Seconds()+.002;
    while (Ahead->Checked<StopAt && FPlatformTime::Seconds()<Until)
    {
        if (!Ahead->Clear(Ahead->Route[Ahead->Checked],Ahead->Route[Ahead->Checked+1]))
        { Ahead.Reset(); break; }
        ++Ahead->Checked;
    }
}

bool FPlan::Bridge(FVector Direction,double Range,double Limit,int Mode)
{
    if (Limit<=20. || Range<1. || Route.Num()!=1) return false;
    if (Route[0].Body.GetRotation().GetAxisZ().Z<.99999) return false;
    const auto IgnoreList=Ignore();
    const double Lift=Scalar(Owner.Get(),"MaxLift");
    const FVector Up=FVector::UpVector;
    for (double Length:{FMath::Min(Range,32.),FMath::Min(Range,16.)})
    {
        if (Length>Limit) continue;
        const auto& Start=Route[0];
        bool Complete=true,Gap=false;
        const FVector Move=Direction*Length;
        for (int K=0;K<4;++K)
        {
            const auto& A=Start.Feet[K];
            const FVector Axis=(Roots[2*K]*Start.Body).GetLocation()-Center(Start);
            const FVector Rest=Center(Start)+Move+Axis.GetSafeNormal2D()*(105.*FMath::Sqrt(2.));
            const FVector Desired(Rest.X,Rest.Y,A.Point.Z);
            bool Found=false;
            for (int J=0;J<=30;++J)
            {
                // Search both lips independently. Retain the near lip for
                // another cycle if the opposite bank is still out of reach.
                const double D=((J+1)/2)*4.*(J%2 ? 1. : -1.);
                const FVector P=Desired+Direction*D;
                if ((P-A.Point).Size()>Limit || ((P-A.Point)|Direction)<-1.) continue;
                FAnchor B;
                if (!Probe(P+Up*Lift,P-Up*Lift,B))
                {
                    if (J==0 && !Host->GetWorld()->LineTraceTestByChannel(P+Up*Lift,P-Up*Lift,
                        ECC_Visibility,ContactQuery)) Gap=true;
                    continue;
                }
                if (B.Normal.Z<.99999 || FMath::Abs(B.Point.Z-A.Point.Z)>.1) continue;
                FAnchor Edge;
                if (!Probe(B.Point+Up+Direction*2.,B.Point-Up+Direction*2.,Edge) ||
                    !Probe(B.Point+Up-Direction*2.,B.Point-Up-Direction*2.,Edge)) continue;
                B.Offset=A.Offset;
                B.Rotation=A.Rotation;
                if (!Math::WalkingEyeClear(Host.Get(),B.Head(),Eyes[2*K],IgnoreList)) continue;
                Goals[K]=B;
                Found=true;
                break;
            }
            if (!Found) { Complete=false; break; }
        }
        if (!Complete || !Gap) continue;
        for (double& Height:StepClearance) Height=FMath::Min(6.,Lift);
        Remaining=Range;
        Pace=1;
        RequestedPace=Mode;
        if (Cycle(Move,GaitDrive::Speeds[1],false))
        {
            Flow=Narrow=true;
            UE_LOG(LogTemp,Display,TEXT("Beholder gap at %s, stride %.1f"),*Center(Route[0]).ToString(),Length);
            return true;
        }
        Route.SetNum(1,EAllowShrinking::No);
        if (Length<=16.) break;
    }
    return false;
}

bool FPlan::FindRoute(FVector Destination,FVector FinalNormal,bool OnGround)
{
    const auto& Start=Route[0];
    const FVector Origin=Center(Start),Up=Start.Body.GetRotation().GetAxisZ();
    auto* World=Host->GetWorld();
    auto Stand=[&](FVector P,FVector N)
    {
        FAnchor Hit;
        if (!Probe(P,P-N*155.,Hit) || (Hit.Normal|N)<.995 ||
            (Hit.Point-P).Size()<65. || (OnGround && FMath::Abs(P.Z-Hit.Point.Z-105.)>6.1)) return false;
        if (!OnGround && N.Z>.9999 && FMath::Abs(P.Z-Hit.Point.Z-105.)>12.) return false;
        FVector U,V;
        N.FindBestAxisVectors(U,V);
        const double Width=OnGround ? 105. : 60.;
        FSample StanceSample;
        int Contact=0;
        for (const auto& D:{U+V,U-V,V-U,-U-V})
        {
            const FVector Ray=P+D*Width;
            if (!Probe(Ray,Ray-N*155.,Hit) || (Hit.Normal|N)<.995 ||
                (Hit.Point-Ray).Size()<65.) return false;
            StanceSample.Feet[Contact++]=Hit;
        }
        return Balance(StanceSample,P,-1);
    };
    auto Cross=[&](FVector A,FVector B)
    {
        if (World->SweepTestByChannel(A,B,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(Radius+2.),ContactQuery)) return false;
        if (OnGround) for (int K=0;K<4;++K)
        {
            const FVector Offset=Start.Feet[K].Head()-Origin;
            for (double Ratio:{.5,1.})
                if (World->SweepTestByChannel(A+Offset*Ratio,B+Offset*Ratio,FQuat::Identity,
                    ECC_Visibility,FCollisionShape::MakeSphere(Eyes[2*K]+2.),ContactQuery)) return false;
        }
        return true;
    };
    Waypoints.Reset();
    if (!SearchFaces({Origin,Up},Destination,FinalNormal,OnGround,Stand,Cross,Waypoints)) return false;
    UE_LOG(LogTemp,Display,TEXT("Beholder route: %d waypoints from %s to %s"),Waypoints.Num(),
        *Origin.ToString(),*Destination.ToString());
    return true;
}

bool FPlan::Follow(double Step,int Speed)
{
    const auto& Start=Route[0];
    const FVector Up=Start.Body.GetRotation().GetAxisZ();
    while (!Waypoints.IsEmpty())
    {
        const auto& W=Waypoints.Last();
        const FVector D=W.Point-Center(Start);
        if (D.Size()<.01 && (Up|W.Normal)>.999) { Waypoints.Pop(); continue; }
        const double Limit=Scalar(Owner.Get(),"TravelLimit");
        if (Limit>20. && Up.Z>.99999 && W.Normal.Z>.99999 && FMath::Abs(D.Z)<.01)
        {
            const FVector Dir=D.GetSafeNormal2D();
            RouteRemaining=D.Size2D();
            for (int I=Waypoints.Num()-1;I>0;--I)
            {
                const FVector Segment=Waypoints[I-1].Point-Waypoints[I].Point;
                if ((Segment.GetSafeNormal()|Dir)<.99) { RouteRemaining+=10.; break; }
                RouteRemaining+=Segment.Size();
            }
            if (Cruise(Dir,D.Size2D(),Limit,Speed)) return true;
            return Approach(Dir*FMath::Min(Step,D.Size2D()),Scalar(Owner.Get(),"MaxLift"),Speed);
        }
        FTransform Goal=Start.Body;
        Goal.AddToTranslation(D);
        Goal.SetRotation((FQuat::FindBetweenNormals(Up,W.Normal)*Goal.GetRotation()).GetNormalized());
        return Surface(Goal,Step);
    }
    return false;
}

bool FPlan::Ground(FVector Move,double Lift)
{
    const auto& Start=Route[0];
    auto* World=Drivers[0]->GetWorld();
    FCollisionQueryParams Q(SCENE_QUERY_STAT(BeholderLookahead),true);
    const auto IgnoreList=Ignore();
    Q.AddIgnoredActors(IgnoreList);
    const FVector Up=FVector::UpVector;
    const FVector Direction=Move.GetSafeNormal2D();
    const FVector Side=Up^Direction;
    const FVector Goal=Center(Start)+Move;
    double Height=0;
    for (int K=0; K<4; ++K)
    {
        const auto& A=Start.Feet[K];
        const FVector Radial=(Roots[2*K]*Start.Body).GetLocation()-Center(Start);
        const FVector Rest=Goal+Radial.GetSafeNormal2D()*(FMath::Sqrt(2.)*105.);
        const double Sign=((Rest-Goal)|Side)>0 ? 1. : -1.;
        double Best=BIG_NUMBER;
        // Look through four successive placements of this foot. Prefer the
        // least lateral change that still leaves a reachable next foothold.
        for (int J=0; J<=8; ++J)
        {
            const FVector Wanted=Rest-Side*(Sign*J*8.);
            const FVector XY=A.Point+Move+((Wanted-A.Point-Move)*FVector(1,1,0)).GetClampedToMaxSize(22.);
            FAnchor Hit;
            if (!Probe(XY+Up*Lift,XY-Up*Lift,Hit) || Hit.Normal.Z<.99 ||
                FMath::Abs(Hit.Point.Z-A.Point.Z)>Lift-2.) continue;
            Hit.Offset=A.Offset;
            Hit.Rotation=A.Rotation;
            if (!Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],IgnoreList)) continue;
            const auto Size=FCollisionShape::MakeSphere(Eyes[2*K]+1.);
            const FVector Raise=Up*FMath::Min(6.,Lift);
            if (World->SweepTestByChannel(A.Head()+Raise,Hit.Head()+Raise,FQuat::Identity,ECC_Visibility,Size,Q) ||
                World->SweepTestByChannel(A.Point+Raise,Hit.Point+Raise,FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(1.),Q)) continue;
            double Score=J+.08*(Hit.Point-A.Point-Move).Size()+.04*(Hit.Head()-Goal).Size();
            FVector Previous=Hit.Point;
            for (int H=1; H<=3; ++H)
            {
                // Continue the inward reach on future strides; a narrowing wider
                // than one lateral step otherwise penalizes every option equally.
                const FVector Future=Previous+Move+((Wanted+Move*H-Previous-Move)*FVector(1,1,0)).GetClampedToMaxSize(22.);
                FAnchor Next;
                if (!Probe(Future+Up*Lift,Future-Up*Lift,Next) || Next.Normal.Z<.99 ||
                    World->SweepTestByChannel(Previous+Up*5.,Future+Up*5.,FQuat::Identity,ECC_Visibility,
                        FCollisionShape::MakeSphere(4.),Q) ||
                    World->SweepTestByChannel(Previous-Hit.Offset,Future-Hit.Offset,FQuat::Identity,ECC_Visibility,Size,Q))
                    Score+=64./H;
                Previous=Future;
            }
            if (Score<Best) { Best=Score; Goals[K]=Hit; }
        }
        if (Best>=BIG_NUMBER)
        {
            UE_LOG(LogTemp,Warning,TEXT("Surface slot %d cannot advance from %s"),K*2,*A.Point.ToString());
            return false;
        }
        Height+=Goals[K].Point.Z*.25;
    }
    End=Start.Body;
    End.AddToTranslation(Move+Up*FMath::Clamp(Height+105.-Goal.Z,-4.,4.));
    return true;
}

bool FPlan::Approach(FVector Move,double Lift,int Speed)
{
    for (double& Height:StepClearance) Height=0.;
    if (!Ground(Move,Lift)) return false;
    if (Scalar(Owner.Get(),"TravelLimit")<=20. || Move.Size()<=1.) return true;
    // Translate the shell along the route even as each foot independently
    // changes its lateral reach. Keep the slower static plan as a fallback.
    Pace=Speed ? Speed : 1;
    RequestedPace=Speed;
    Narrow=true;
    Remaining=(Intent.GetLocation()-Center(Route[0])).Size2D()-Scalar(Owner.Get(),"AttackRange");
    const FTransform Destination=End;
    if (Cycle(Move,FMath::Min(45.,GaitDrive::Speeds[Pace]),false))
    {
        Flow=true;
        return true;
    }
    End=Destination;
    Route.SetNum(1,EAllowShrinking::No);
    return true;
}

// Cross a finite flat-topped ledge, in a local frame based on the travel
// direction. The vertical faces locate the lips; they never carry a load.
bool FPlan::CrossLedge(FVector Direction,double Range)
{
    if (Route.Num()!=1 || LowPass() || Range<300. || !Direction.IsUnit()) return false;
    const auto Start=Route[0];
    const FVector Up=FVector::UpVector,Side=Up^Direction;
    const FVector Origin=Center(Start);
    const double Floor=Start.Feet[0].Point.Z;
    if (FMath::Abs(Origin.Z-Floor-105.)>.1 || Start.Body.GetRotation().GetAxisZ().Z<.99999) return false;
    int Feet[2][2]={{-1,-1},{-1,-1}};
    for (int K=0;K<4;++K)
    {
        const auto& A=Start.Feet[K];
        const FVector Offset=A.Point-Origin;
        const double X=Offset|Direction,Y=Offset|Side;
        if (A.Normal.Z<.99999 || FMath::Abs(A.Point.Z-Floor)>.1 ||
            FMath::Abs(FMath::Abs(X)-105.)>8. || FMath::Abs(FMath::Abs(Y)-105.)>8.) return false;
        int& Slot=Feet[X>0.][Y>0.];
        if (Slot!=-1) return false;
        Slot=K;
    }
    const FVector Ray(Origin.X,Origin.Y,Floor+12.);
    auto* World=Host->GetWorld();
    FHitResult Near,Far;
    if (!World->LineTraceSingleByChannel(Near,Ray,Ray+Direction*148.,ECC_Visibility,ContactQuery) ||
        Near.bStartPenetrating || Near.Distance<105. || (Near.ImpactNormal|Direction)>-.999) return false;
    const FVector Lip=Near.Location-Up*12.;
    if (!World->LineTraceSingleByChannel(Far,Near.Location+Direction*165.,Near.Location,ECC_Visibility,ContactQuery) ||
        Far.bStartPenetrating || Far.GetComponent()!=Near.GetComponent() || (Far.ImpactNormal|Direction)<.999) return false;
    const double Depth=(Far.Location-Near.Location)|Direction;
    if (Depth<80. || Depth>150. || Range<Near.Distance+Depth+132.) return false;
    FAnchor Top;
    const FVector Middle=Lip+Direction*(Depth*.5);
    if (!Probe(Middle+Up*75.,Middle,Top) || Top.Component.Get()!=Near.GetComponent() ||
        Top.Normal.Z<.99999) return false;
    const double Height=Top.Point.Z-Floor;
    if (Height<=12. || Height>65.) return false;

    // Each station moves a pair one at a time. Shorten the stance on
    // the deck, then reverse the sequence to extend it on the far side.
    const double Inset=FMath::Min(24.,Depth*.23);
    struct FStation { int Front; double X,Elevation,BodyRise; };
    const FStation Stations[]={
        {1,Inset,Height,.20}, {0,-155.,0.,.60}, {1,Depth-Inset,Height,1.},
        {0,-75.,0.,1.}, {0,Inset,Height,1.},
        {1,Depth+75.,0.,1.}, {1,Depth+155.,0.,1.}, {0,Depth-Inset,Height,1.},
        {1,Depth+237.,0.,.60}, {0,Depth+27.,0.,.20}
    };
    const auto IgnoreList=Ignore();
    TArray<int> Order;
    TArray<FAnchor> Patches;
    int FirstLane=0;
    for (const auto& Station:Stations)
    {
        for (int Pass=0;Pass<2;++Pass)
        {
            const int Lane=FirstLane^Pass;
            const int K=Feet[Station.Front][Lane];
            const FVector P=Lip+Direction*Station.X+Side*(Lane ? 105. : -105.)+Up*Station.Elevation;
            FAnchor Hit;
            if (!Probe(P+Up*3.,P-Up*3.,Hit) || Hit.Normal.Z<.99999 || !P.Equals(Hit.Point,.08) ||
                (Station.Elevation>0. && Hit.Component!=Top.Component)) return false;
            // Reserve support on both sides of the claw, including at the exit.
            for (FVector D:{Direction,-Direction,Side,-Side})
            {
                FAnchor Rim;
                const FVector Edge=P+D*5.;
                if (!Probe(Edge+Up,Edge-Up,Rim) || Rim.Component!=Hit.Component ||
                    Rim.Normal.Z<.99999 || !Edge.Equals(Rim.Point,.08)) return false;
            }
            Hit.Offset=Start.Feet[K].Offset;
            Hit.Rotation=Start.Feet[K].Rotation;
            if (!Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],IgnoreList)) return false;
            Order.Add(Lane);
            Patches.Add(Hit);
        }
        // Keep the load on the same side across station boundaries.
        FirstLane=1-FirstLane;
    }
    Vault=true;
    Landings=MoveTemp(Patches);
    constexpr int TransferCount=32,SwingCount=72;
    Route.Reserve(1+TransferCount+(SwingCount+TransferCount)*Landings.Num());
    for (int Index=0;Index<Landings.Num();++Index)
    {
        const auto& Station=Stations[Index/2];
        const int Lane=Order[Index];
        const int K=Feet[Station.Front][Lane];
        const auto& A=Route.Last();
        const FVector Mate=A.Feet[Feet[Station.Front][1-Lane]].Point;
        const FVector Across=A.Feet[Feet[1-Station.Front][Lane]].Point;
        const FVector Third=A.Feet[Feet[1-Station.Front][1-Lane]].Point;
        // Bias the diagonal toward the third support. The half-weight
        // longitudinal split puts successive transfers at the same X
        // when switching from one pair to the other, without backing up.
        FVector Load=Mate*.5+Across*.43+Third*.07;
        Load.Z=Origin.Z+Height*Station.BodyRise;
        FTransform Shift=Start.Body;
        Shift.AddToTranslation(Load-Origin);
        Goals[K]=Landings[Index];
        const FVector Delta=Goals[K].Head()-A.Feet[K].Head();
        const double Reach=Delta.Size2D()+FMath::Abs(Delta.Z)+16.;
        const double Transfer=(Load-Center(A)).Size();
        if ((Transfer>.001 && !AddPhase(-1,Shift,TransferCount,FMath::Max(.32,Transfer/65.))) ||
            !AddPhase(K,Shift,SwingCount,FMath::Max(.55,Reach/110.)))
        {
            UE_LOG(LogTemp,Warning,TEXT("Ledge transfer %d refused at pose %d"),Index+1,Route.Num());
            return false;
        }
    }
    End=Start.Body;
    End.AddToTranslation(Direction*(Near.Distance+Depth+132.));
    if (!AddPhase(-1,End,TransferCount,.65)) return false;
    Flow=Narrow=true;
    Pace=1;
    UE_LOG(LogTemp,Display,TEXT("Beholder ledge %.2f high %.2f deep, %d landings"),Height,Depth,Landings.Num());
    return true;
}

// Scan from the predicted body position. The ray supplies a candidate
// normal only: every claw must subsequently find its own load-bearing patch.
bool FPlan::SelectFace(double Step,bool SeekClimb)
{
    const auto& S=Route[0];
    const FVector Delta=Intent.GetLocation()-S.Body.GetLocation();
    const FVector Direction=Delta.GetSafeNormal();
    const FVector Origin=Center(S)+Delta.GetClampedToMaxSize(Step);
    const FVector Up=S.Body.GetRotation().GetAxisZ();
    TArray<FVector> Candidates;
    for (int X=-1; X<=1; ++X)
    for (int Y=-1; Y<=1; ++Y)
    for (int Z=-1; Z<=1; ++Z)
    {
        if (!X && !Y && !Z) continue;
        const FVector Ray=S.Body.GetRotation().RotateVector(FVector(X,Y,Z).GetSafeNormal());
        FAnchor Hit;
        if (!Probe(Origin,Origin+Ray*210.,Hit) || (Hit.Normal|Up)<-.01 ||
            Candidates.ContainsByPredicate([&](FVector N){ return (N|Hit.Normal)>.999; })) continue;
        Candidates.Add(Hit.Normal);
    }
    struct FFace { double Cost; FVector Normal; };
    TArray<FFace> Faces;
    for (const FVector& N:Candidates)
    {
        if (SeekClimb && N.Z>.85) continue;
        FAnchor Face;
        if (!Probe(Origin,Origin-N*155.,Face) || (Face.Normal|N)<.995) continue;
        const double Clearance=(Origin-Face.Point)|N;
        if (Clearance<65.) continue;
        // Prefer travel tangent to a surface, with working room for
        // retraction. Hysteresis avoids switching faces at every corner.
        const double Cost=FMath::Abs(Clearance-105.)+40.*FMath::Abs(N|Direction)+5.*(1.-(N|Up));
        Faces.Add({Cost,N});
    }
    Faces.Sort([](const FFace& A,const FFace& B){ return A.Cost<B.Cost; });
    for (const auto& Face:Faces)
    {
        FTransform Destination=Intent;
        Destination.SetRotation((FQuat::FindBetweenNormals(Up,Face.Normal)*S.Body.GetRotation()).GetNormalized());
        if (Surface(Destination,Step)) return true;
    }
    return false;
}

bool FPlan::Surface(FTransform Destination,double Step)
{
    const auto& S=Route[0];
    const FVector Up=S.Body.GetRotation().GetAxisZ();
    const FVector Normal=Destination.GetRotation().GetAxisZ();
    const FVector Delta=Destination.GetLocation()-S.Body.GetLocation();
    if ((Up|Normal)<-.01) return false; // route an inversion through a side face
    Corner=(Up|Normal)<.99;
    const FQuat Turn=FQuat::FindBetweenNormals(Up,Normal);
    End=S.Body;
    End.SetRotation((Turn*S.Body.GetRotation()).GetNormalized());
    End.AddToTranslation(Delta.GetClampedToMaxSize(Step));
    const FVector CenterGoal=Center(S)+End.GetLocation()-S.Body.GetLocation();
    for (int K=0; K<4; ++K)
    {
        const auto& A=S.Feet[K];
        const FVector RadiusVector=(Roots[2*K]*End).GetLocation()-End.GetLocation();
        const FVector Tangent=FVector::VectorPlaneProject(RadiusVector,Normal).GetSafeNormal();
        bool Found=false;
        for (double Reach:{108.,95.,82.,70.})
        {
            const FVector Ray=CenterGoal+Tangent*Reach;
            FAnchor Hit;
            if (!Probe(Ray,Ray-Normal*155.,Hit) || (Hit.Normal|Normal)<.995 ||
                (Hit.Point-Ray).Size()<65.) continue;
            const FQuat Rotate=FQuat::FindBetweenNormals(A.Normal,Hit.Normal);
            Hit.Offset=Rotate.RotateVector(A.Offset);
            Hit.Rotation=(Rotate*A.Rotation).GetNormalized();
            if (!Math::WalkingEyeClear(Host.Get(),Hit.Head(),Eyes[2*K],Ignore())) continue;
            Goals[K]=Hit;
            Found=true;
            break;
        }
        if (!Found) return false;
    }
    return true;
}

bool FPlan::AddPhase(int Foot,const FTransform& Destination,int Count,double Duration)
{
    const int Base=Route.Num()-1;
    const FTransform Origin=Route[Base].Body;
    // SceneComponent ignores a translation below its equality tolerance.
    // For a short settling shift choose a cubic ease with larger first and
    // last increments. Both curves still have zero endpoint velocity.
    const bool Short=Foot<0 && (Destination.GetLocation()-Origin.GetLocation()).GetAbsMax()<2.;
    for (int J=1; J<=Count; ++J)
    {
        auto& S=Route.AddDefaulted_GetRef();
        const auto& A=Route[Base];
        const double T=double(J)/Count;
        const double W=Short ? T*T*(3.-2.*T) : T*T*T*(10.+T*(-15.+6.*T));
        S.Seconds=Duration/Count;
        if (Foot>=0) S.Body=Origin;
        else S.Body.Blend(Origin,Destination,W);
        S.Swing=J==Count ? -1 : Foot;
        for (int K=0; K<4; ++K)
        {
            S.Feet[K]=A.Feet[K];
            if (K==Foot)
            {
                if (J==Count) S.Feet[K]=Goals[K];
                else
                {
                    auto& P=S.Feet[K];
                    const auto& B=Goals[K];
                    // Withdraw along the old normal, insert along the new one.
                    // Keep both ends of a corner transfer outside the solid.
                    const double Arc=16.*T*T*(1.-T)*(1.-T);
                    const FVector N=FMath::Lerp(P.Normal,B.Normal,W).GetSafeNormal();
                    if (Vault)
                    {
                        const FVector From=P.Head(),To=B.Head();
                        const double Apex=FMath::Max(From.Z,To.Z)+8.;
                        const double Length=Apex-From.Z+(To-From).Size2D()+Apex-To.Z;
                        const double Lift=(Apex-From.Z)/Length,Lower=(Apex-To.Z)/Length;
                        auto Ease=[](double X){ return Progress(FMath::Clamp(X,0.,1.)); };
                        P.Point=FMath::Lerp(From,To,Ease((T-Lift)/(1.-Lift-Lower)));
                        P.Point.Z=From.Z+(Apex-From.Z)*Ease(T/Lift)-(Apex-To.Z)*Ease((T-1.+Lower)/Lower);
                    }
                    else P.Point=FMath::Lerp(P.Head(),B.Head(),W)+N*(Arc*(Corner ? 18. : 6.));
                    P.Offset=FVector::ZeroVector;
                    P.Grip=0;
                    P.Normal=N;
                    P.Rotation=FQuat::Slerp(P.Rotation,B.Rotation,W);
                }
            }
        }
        if (!Balance(S,Center(S),Foot) || (J==Count && !Balance(S,Center(S),-1))) return false;
        for (int I=0; I<8; ++I)
        {
            const auto& Seed=A.Points[I];
            if (I%2 || (Foot>=0 && I/2!=Foot))
            {
                S.Points[I]=Seed;
                S.Last[I]=A.Last[I];
                continue;
            }
            const auto& P=S.Feet[I/2];
            const auto Frame=Roots[I]*S.Body;
            S.Last[I]=(Frame.GetRotation().Inverse()*P.Rotation).GetNormalized();
            const FVector Terminal=S.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
            const FVector Shift=Seed.Last()-Frame.InverseTransformPosition(P.Head());
            const FVector Up=Frame.InverseTransformVectorNoScale(S.Body.GetRotation().GetAxisZ());
            if (!Arch(Seed,Shift,Terminal,Up,Limits[I],Vault && Base>0 ? 1. : W,0,S.Points[I])) return false;
        }
    }
    if (Vault && Foot<0)
    {
        // Transfers start and finish at rest. Slow the whole transfer
        // until the actual 3D acceleration fits the mixed-height stance.
        for (int Pass=0;Pass<6;++Pass)
        {
            bool Stable=true;
            for (int J=Base+1;J<Base+Count;++J)
            {
                auto& S=Route[J];
                S.Acceleration=GaitDrive::Acceleration(Center(Route[J-1]),Center(S),Center(Route[J+1]),
                    S.Seconds,Route[J+1].Seconds);
                if (S.Acceleration.Size()>240. || !Balance(S,Center(S),-1)) { Stable=false; break; }
            }
            if (Stable) return true;
            for (int J=Base+1;J<=Base+Count;++J) Route[J].Seconds*=1.4;
        }
        return false;
    }
    return true;
}

bool FPlan::Build(double Seconds)
{
    const FTransform Start=Route[0].Body;
    const FVector Forward=-End.GetRotation().GetAxisZ();
    bool Used[4]={};
    // Re-evaluate each support triangle after the preceding independent landing.
    for (int Step=0; Step<4; ++Step)
    {
        const auto& A=Route.Last();
        FTransform Next;
        Next.Blend(Start,End,(Step+.5)/4.);
        double Best=BIG_NUMBER;
        FTransform Shift;
        int Foot=-1;
        for (int K=0; K<4; ++K)
        {
            if (Used[K]) continue;
            FVector Total=FVector::ZeroVector;
            for (int L=0; L<4; ++L) if (L!=K) Total+=A.Feet[L].Point;
            const FVector Desired=(Shell*Next).GetLocation();
            FVector Toward=Total/3.-Desired;
            Toward.Z=0;
            for (double F:{0.,.10,.20,.30,.45,.6,.8})
            {
                const FVector Offset=Toward*F;
                if (Offset.Size()>34. || !Balance(A,Desired+Offset,K)) continue;
                const double Priority=Corner ? -((A.Feet[K].Point-Center(A))|Forward) : 0.;
                const double Score=Priority+Offset.Size()+.25*(Desired+Offset-Center(A)).Size()
                    -.08*(A.Feet[K].Point-Desired).Size();
                if (Score<Best)
                {
                    Best=Score;
                    Shift=Next;
                    Shift.AddToTranslation(Offset);
                    Foot=K;
                }
                break;
            }
        }
        if (Foot<0) return false;
        Used[Foot]=true;
        const double Travel=(Goals[Foot].Head()-A.Feet[Foot].Head()).Size();
        const double Transfer=FMath::Max(Seconds,(Shift.GetLocation()-A.Body.GetLocation()).Size()/45.);
        if (!AddPhase(-1,Shift,32,Transfer)) return false;
        if (!AddPhase(Foot,Shift,96,FMath::Max(Seconds*2.,Travel/48.))) return false;
    }
    return AddPhase(-1,End,32,Seconds);
}

bool FPlan::Clear(const FSample& A,const FSample& B) const
{
    auto* Driver=Drivers[0].Get();
    if (!Driver) return false;
    const auto IgnoreList=Ignore();
    TArray<UPrimitiveComponent*> Hits;
    if (UKismetSystemLibrary::SphereOverlapComponents(Driver,(Center(A)+Center(B))*.5,
        Radius+.05+.5*(Center(A)-Center(B)).Size(),Types[0],nullptr,IgnoreList,Hits)) return false;
    TArray<FVector> Before,After,From,To,Pair;
    Before.Reserve(328);
    After.Reserve(328);
    for (int I=0; I<8; ++I)
    {
        auto* D=Drivers[I].Get();
        if (!D) return false;
        const auto FrameA=Roots[I]*A.Body, FrameB=Roots[I]*B.Body;
        const auto& P=B.Points[I];
        // With both endpoints folded at the socket all tube lengths,
        // bends and angular changes are zero. Its eye still sweeps the
        // world, and the peer test still gets the complete 41-point pose.
        if (I%2 && P.Num()==41 && A.Points[I].Num()==41 &&
            !P.ContainsByPredicate([](const FVector& V){return !V.IsZero();}) &&
            !A.Points[I].ContainsByPredicate([](const FVector& V){return !V.IsZero();}))
        {
            const FVector U=FrameA.GetLocation(), V=FrameB.GetLocation();
            const auto Bound=FCollisionShape::MakeSphere(Eyes[I]+.06+.5*(U-V).Size());
            if (D->GetWorld()->OverlapAnyTestByObjectType((U+V)*.5,FQuat::Identity,Filters[I],Bound,BoundsQuery))
            {
                From.Init(U,41);
                To.Init(V,41);
                if (!Math::GaitWorldFree(D,From,To,Tubes[I],Eyes[I],Types[I],IgnoreList)) return false;
            }
            for (int J=0;J<41;++J) { Before.Add(U); After.Add(V); }
            continue;
        }
        bool Safe=false;
        double Turn=0;
        Math::EvaluateGaitSlice(A.Points[I],P,Widths[I],Safe,Turn,Pair);
        if (!Safe || Turn>Rates[I]*B.Seconds)
        {
            UE_LOG(LogTemp,Warning,TEXT("Surface self/turn slot %d safe %d angle %.3f budget %.3f"),I,Safe,Turn,Rates[I]*B.Seconds);
            return false;
        }
        From.Reset(41);
        To.Reset(41);
        for (int J=0; J<41; ++J)
        {
            if (J>=2)
            {
                const auto U=(P[J-1]-P[J-2]).GetSafeNormal(),V=(P[J]-P[J-1]).GetSafeNormal();
                if (!U.IsZero() && !V.IsZero() && FMath::RadiansToDegrees(FMath::Acos(U|V))>Bends[I]) return false;
            }
            From.Add(FrameA.TransformPosition(A.Points[I][J]));
            To.Add(FrameB.TransformPosition(P[J]));
        }
        // One empty object-query box proves all 40 swept capsules and
        // the eye sphere empty. Any overlap retains the exact narrow phase.
        FBox Bounds(ForceInit);
        for (int J=0;J<=40;++J)
        {
            const int K=FMath::Min(40,J+1);
            const double Motion=FMath::Max((To[J]-From[J]).Size(),(To[K]-From[K]).Size());
            const FVector Pad((J==40 ? Eyes[I] : Tubes[I])+.06+.5*Motion);
            const FVector U=(From[J]+To[J])*.5,V=(From[K]+To[K])*.5;
            Bounds+=U.ComponentMin(V)-Pad;
            Bounds+=U.ComponentMax(V)+Pad;
        }
        if (D->GetWorld()->OverlapAnyTestByObjectType(Bounds.GetCenter(),FQuat::Identity,Filters[I],
            FCollisionShape::MakeBox(Bounds.GetExtent()),BoundsQuery) &&
            !Math::GaitWorldFree(D,From,To,Tubes[I],Eyes[I],Types[I],IgnoreList))
        {
            UE_LOG(LogTemp,Warning,TEXT("Surface world slot %d at %s"),I,*To.Last().ToString());
            return false;
        }
        Before.Append(From);
        After.Append(To);
    }
    return Math::CheckGaitTransition(Before,After,Tubes,Eyes,-1);
}

// A loaded foot may drop out at a four-foot transfer only if the other
// three can hold the *stationary* centre unaided. Keep the body fixed,
// land again, then let navigation plan from the new four-contact stance.
bool FPlan::Replant(int Lost)
{
    const auto& Held=Route[Cursor];
    if (Held.Swing>=0 || !Held.Acceleration.IsNearlyZero()) return false;
    FSample Base=Held;
    Base.Swing=Lost;
    Base.ExitVelocity=FVector::ZeroVector;
    if (!Balance(Base,Center(Base),Lost)) return false;
    const auto& Old=Base.Feet[Lost];
    FVector U,V;
    Old.Normal.FindBestAxisVectors(U,V);
    const auto IgnoreList=Ignore();
    FPlan Repair;
    Repair.Route.Reserve(97);
    Repair.Route.Add(Base);
    Repair.Host=Host;
    Repair.Shell=Shell;
    for (int I=0;I<8;++I)
    {
        Repair.Roots[I]=Roots[I];
        Repair.Limits[I]=Limits[I];
    }
    for (double D:{4.,8.,12.,16.,24.})
    for (FVector Direction:{U,-U,V,-V})
    {
        const FVector P=Old.Point+Direction*D;
        auto& Patch=Repair.Goals[Lost];
        if (!Probe(P+Old.Normal*4.,P-Old.Normal*4.,Patch) ||
            !Patch.Normal.Equals(Old.Normal,1.e-5) || Patch.Grip<Old.Grip) continue;
        Patch.Offset=Old.Offset;
        Patch.Rotation=Old.Rotation;
        if (!Math::WalkingEyeClear(Host.Get(),Patch.Head(),Eyes[2*Lost],IgnoreList)) continue;
        Repair.Route.SetNum(1,EAllowShrinking::No);
        if (!Repair.AddPhase(Lost,Base.Body,96,1.)) continue;
        bool Safe=true;
        for (int J=1;J<Repair.Route.Num();++J)
            if (!Clear(Repair.Route[J-1],Repair.Route[J])) { Safe=false; break; }
        if (!Safe) continue;
        Route=MoveTemp(Repair.Route);
        for (int K=0;K<4;++K) Goals[K]=Route.Last().Feet[K];
        Cursor=0;
        Checked=Route.Num()-1;
        Flow=false;
        Ahead.Reset();
        Credit=0.;
        LastTime=Host->GetWorld()->GetTimeSeconds();
        UE_LOG(LogTemp,Display,TEXT("Beholder replanted slot %d by %.1f cm"),2*Lost,D);
        return Stance(Host.Get());
    }
    return false;
}

// Re-route a free foot. A missing loaded contact during somebody else's
// swing would leave only two supports and must stop the gait.
bool FPlan::RedirectLanding()
{
    if (Cursor+1>=Route.Num() || !Host.IsValid()) return false;
    const auto& Held=Route[Cursor];
    int K=-1,Lost=-1;
    for (int I=0;I<4;++I)
    {
        if (I!=Held.Swing && !Current(Held.Feet[I]))
        {
            if (Lost>=0) return false;
            Lost=I;
        }
        if (!Current(Goals[I]))
        {
            if (K>=0) return false;
            K=I;
        }
    }
    if (Lost>=0) return Replant(Lost);
    if (K<0) return false;
    int First=Cursor+1;
    while (First<Route.Num() && Route[First].Swing!=K) ++First;
    if (Held.Swing==K) First=Cursor+1;
    int Land=First;
    while (Land<Route.Num() && Route[Land].Swing==K) ++Land;
    if (Land>=Route.Num() || Land-First<2) return false;
    const auto& Goal=Goals[K];
    FVector U,V;
    Goal.Normal.FindBestAxisVectors(U,V);
    const auto IgnoreList=Ignore();
    for (double Distance:{4.,8.,12.,16.,24.})
    for (const FVector& Axis:{U,-U,V,-V})
    {
        const FVector P=Goal.Point+Axis*Distance;
        FAnchor Patch;
        if (!Probe(P+Goal.Normal*3.,P-Goal.Normal*3.,Patch) ||
            !Patch.Normal.Equals(Goal.Normal,1.e-5) || Patch.Grip<Goal.Grip) continue;
        Patch.Offset=Goal.Offset;
        Patch.Rotation=Goal.Rotation;
        if (!Math::WalkingEyeClear(Host.Get(),Patch.Head(),Eyes[2*K],IgnoreList)) continue;
        TArray<FSample> Revised=Route;
        bool Valid=true;
        for (int J=First;J<Revised.Num();++J)
        {
            auto& S=Revised[J];
            const FVector Original=S.Feet[K].Head();
            if (J>=Land) S.Feet[K]=Patch;
            else
            {
                const double T=double(J-First+1)/(Land-First+1);
                S.Feet[K].Point+=(Patch.Head()-Goal.Head())*(T*T*(3.-2.*T));
            }
            const int I=2*K;
            const auto Frame=Roots[I]*S.Body;
            const FVector Offset=Frame.InverseTransformVector(S.Feet[K].Head()-Original);
            auto& Points=S.Points[I];
            for (int L=2;L<=40;++L)
            {
                const double T=FMath::Min(1.,double(L-1)/38.);
                Points[L]+=Offset*(T*T*(3.-2.*T));
                if ((Points[L]-Points[L-1]).Size()>Limits[I]) Valid=false;
            }
            if (!Valid || !Balance(S,Center(S),S.Swing) || !Clear(Revised[J-1],S))
            { Valid=false; break; }
        }
        if (!Valid) continue;
        Goals[K]=Patch;
        Route=MoveTemp(Revised);
        Ahead.Reset();
        Previewed=false;
        Checked=Cursor;
        Credit=0.;
        UE_LOG(LogTemp,Display,TEXT("Beholder replaced landing %d by %.1f cm"),2*K,Distance);
        return true;
    }
    return false;
}

bool FPlan::Live(AActor* Body,bool CheckContacts) const
{
    const auto& S=Route[Cursor];
    auto* Shape=ObjectField<USceneComponent>(Body,"Shell");
    if (!Shape || !Body->GetActorTransform().Equals(S.Body,1.e-6) ||
        !Shape->GetComponentTransform().Equals(Shell*S.Body,1.e-6) ||
        !Flag(Body,"GaitActive") || IndexOf(Body,"GaitCommandSerial")!=Serial ||
        Flag(Body,"BodyShiftSaved") || !Target.IsValid() ||
        (!Flag(Owner.Get(),"Pursuing") && !Target->GetActorTransform().Equals(Intent,.001))) return false;
    if (Vault && CheckContacts)
        for (const auto& A:Landings) if (!Current(A)) return false;
    for (int I=0; I<8; ++I)
    {
        auto* D=Drivers[I].Get();
        auto* Leg=Legs[I].Get();
        auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
        const auto* Points=Chain(Leg);
        if (!Root || !Points || *Points!=S.Points[I] || DriverAt(Body,I)!=D ||
            !Root->GetComponentTransform().Equals(Roots[I]*S.Body,1.e-6) ||
            ObjectField<AActor>(D,"Leg7ZLeg")!=Leg || !Flag(D,"ClockOwned") ||
            !Query(D,"WalkCommandCurrent")) return false;
        if (I%2) continue;
        const auto& A=S.Feet[I/2];
        if (CheckContacts && ((I/2!=S.Swing && !Current(A)) || !Current(Goals[I/2]))) return false;
        auto* Head=ObjectField<USceneComponent>(Leg,"HeadMount");
        if (!Head || !Head->GetComponentLocation().Equals(A.Head(),.001) ||
            !Head->GetComponentQuat().Equals(A.Rotation,.00001)) return false;
    }
    return true;
}

bool FPlan::Commit(AActor* Body,int Next)
{
    const auto& B=Route[Next];
    if (!Live(Body)) return false;
    // Validate every intervening swept pose even when only one mesh upload
    // is visible this frame. Never coalesce across a contact boundary.
    for (int J=Cursor;J<Next;++J)
        if (!Clear(Route[J],Route[J+1])) return false;
    if (!Query(Body,"CaptureBodyShiftState"))
    {
        UE_LOG(LogTemp,Warning,TEXT("Surface capture refused"));
        return false;
    }
    bool Ok=true;
    for (int I=0; I<8; ++I)
        if (!Math::VerifyGaitSections(Drivers[I].Get(),false)) Ok=false;
    if (Ok) Ok=Apply(Body,B.Body,B.Points,B.Last);
    if (!Ok) UE_LOG(LogTemp,Warning,TEXT("Surface pose refused"));
    for (int I=0; Ok && I<8; ++I)
    {
        auto* Leg=Legs[I].Get();
        auto* Mount=ObjectField<USceneComponent>(Leg,"HeadMount");
        const auto* Points=Chain(Leg);
        Ok=Points && *Points==B.Points[I] && Mount;
        if (Ok && !(I%2))
        {
            auto* Last=ActorAt(Leg,"Sections",40,39);
            const auto* R=ValueOf<FRotator>(Last,"LastRotation");
            Ok=R && R->Quaternion().Equals(B.Last[I],1.e-6) &&
                Mount->GetComponentQuat().Equals(B.Feet[I/2].Rotation,.00001) &&
                Mount->GetComponentLocation().Equals(B.Feet[I/2].Head(),.001);
        }
        const auto& A=Route[Cursor];
        if (Ok && (!A.Body.Equals(B.Body,0.) || A.Points[I]!=B.Points[I]))
            Ok=Math::PublishGaitSkin(Drivers[I].Get());
        if (!Ok) UE_LOG(LogTemp,Warning,TEXT("Surface readback slot %d drift %.8f angle %.8f"),I,
            Mount ? (Mount->GetComponentLocation()-B.Feet[I/2].Head()).Size() : -1.,
            Mount ? Mount->GetComponentQuat().AngularDistance(B.Feet[I/2].Rotation) : -1.);
    }
    if (!Ok)
    {
        if (!Query(Body,"RestoreBodyShiftState")) UE_LOG(LogTemp,Error,TEXT("Surface gait rollback refused"));
        return false;
    }
    for (auto D:Drivers)
    {
        SetFlag(D.Get(),"ShiftSaved",false);
        SetFlag(D.Get(),"Leg7ZOwnsPose",true);
    }
    SetFlag(Body,"BodyShiftSaved",false);
    Cursor=Next;
    return Stance(Body);
}

bool FPlan::Stance(AActor* Body)
{
    const auto& S=Route[Cursor];
    auto* P=Field<FArrayProperty>(Body,"FootShares");
    auto* Shape=ObjectField<USceneComponent>(Body,"Shell");
    if (!P || !CastField<FDoubleProperty>(P->Inner) || !Shape) return false;
    auto& Shares=*P->ContainerPtrToValuePtr<TArray<double>>(Body);
    Shares.Init(0.,8);
    bool Valid=Body->GetActorTransform().Equals(S.Body,.00001);
    for (int K=0; K<4; ++K)
    {
        if (K==S.Swing) continue;
        auto* Head=ObjectField<USceneComponent>(Legs[2*K].Get(),"HeadMount");
        if (!Head || !Head->GetComponentLocation().Equals(S.Feet[K].Head(),.001) ||
            !Current(S.Feet[K])) Valid=false;
    }
    Reactions.Reset();
    Valid=Valid && Balance(S,Shape->GetComponentLocation(),S.Swing,&Reactions);
    double Sum=0;
    for (auto F:Reactions) Sum+=F.Size();
    for (int K=0; K<4; ++K)
    {
        if (Valid) Shares[K*2]=Reactions[K].Size()/Sum;
        SetFlag(Drivers[K*2].Get(),"FootLocked",Shares[K*2]>0);
        SetFlag(Drivers[K*2].Get(),"Leg7ZCarrying",Shares[K*2]>0);
    }
    SetFlag(Body,"StanceValid",Valid);
    return Valid;
}

void FPlan::Stop(AActor* Body,int Outcome)
{
    if (!Running) return;
    Running=false;
    if (IsValid(Body) && IndexOf(Body,"GaitCommandSerial")==Serial)
    {
        for (auto D:Drivers)
        {
            SetFlag(D.Get(),"ClockOwned",false);
            SetFlag(D.Get(),"WalkGuardActive",false);
        }
        SetFlag(Body,"GaitActive",false);
        SetIndex(Body,"GaitResult",Outcome);
        Stance(Body);
    }
    Ahead.Reset();
    // A halted mid-swing keeps the exact accepted support set, not the
    // predicted landing. Drop the rest of the preflight at once.
    FSample Held=MoveTemp(Route[Cursor]);
    Route.Empty();
    Route.Add(MoveTemp(Held));
    Cursor=0;
}
}

int32 UBeholderGaitMathLibrary::RefreshSurfaceStance(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body)) return 0;
    auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan) return -1;
    if (Plan->Running && !Plan->Owner.IsValid()) Plan->Stop(Body,-1);
    return Plan->Stance(Body) ? 1 : 0;
}

FVector UBeholderGaitMathLibrary::DriveAcceleration(AActor* Body)
{
    if (!IsInGameThread() || !IsValid(Body)) return FVector::ZeroVector;
    const auto Plan=GaitSurface::Plans.FindRef(Body);
    return Plan ? Plan->Route[Plan->Cursor].Acceleration : FVector::ZeroVector;
}

void UBeholderGaitMathLibrary::SurfaceContacts(AActor* Body,TArray<FVector>& Contacts,
    TArray<FVector>& Normals,TArray<FVector>& Reactions,int32& MovingSlot,int32& Cursor)
{
    Contacts.Reset(); Normals.Reset(); Reactions.Reset();
    MovingSlot=Cursor=-1;
    if (!IsInGameThread() || !IsValid(Body)) return;
    auto Plan=GaitSurface::Plans.FindRef(Body);
    if (!Plan) return;
    const auto& S=Plan->Route[Plan->Cursor];
    for (const auto& A:S.Feet) { Contacts.Add(A.Point); Normals.Add(A.Normal); }
    Reactions=Plan->Reactions;
    if (S.Swing>=0) MovingSlot=S.Swing*2;
    Cursor=Plan->Cursor;
}

void UBeholderGaitMathLibrary::EndSurfaceGait(AActor* Navigator)
{
    if (!IsInGameThread() || !IsValid(Navigator)) return;
    for (auto& It:GaitSurface::Plans)
        if (It.Value->Owner.Get()==Navigator) It.Value->Stop(It.Key.Get(),-1);
}

int32 UBeholderGaitMathLibrary::AdvanceSurfaceGait(AActor* Navigator,AActor* Body,AActor* Goal)
{
    using namespace GaitSurface;
    if (!IsInGameThread() || !IsValid(Body) || !IsValid(Goal) || !Flag(Navigator,"Active") ||
        !Body->GetWorld() || !Body->GetWorld()->IsGameWorld() || Goal->GetWorld()!=Body->GetWorld() ||
        ObjectField<AActor>(Navigator,"CommandHost")!=Body || ObjectField<AActor>(Navigator,"CommandGoal")!=Goal ||
        IndexOf(Navigator,"Phase")!=0) return -1;
    const auto Old=Plans.FindRef(Body);
    GaitDrive::Track(Navigator,Body);
    const double Time=Body->GetWorld()->GetTimeSeconds();
    if (Old && Old->Running)
    {
        if (Old->Owner.Get()!=Navigator || Old->Target.Get()!=Goal) return -1;
        auto& P=*Old;
        if (P.Flow && P.LastTime==Time) return 1;
        GaitMeter::FSample Timer(GaitMeter::Surface);
        if (!P.Live(Body) && (P.Vault || !P.Live(Body,false) || !P.RedirectLanding() || !P.Live(Body)))
        { P.Stop(Body,-1); return -1; }
        if (P.Checked+1<P.Route.Num())
        {
            const double Until=FPlatformTime::Seconds()+.004;
            do
            {
                if (!P.Clear(P.Route[P.Checked],P.Route[P.Checked+1]))
                {
                    UE_LOG(LogTemp,Warning,TEXT("Surface preflight refused at %d"),P.Checked+1);
                    P.Stop(Body,-4);
                    if (P.Flow && !P.Narrow && !P.LowPass()) { Plans.Remove(Body); return 0; }
                    return -1;
                }
                ++P.Checked;
            } while (P.Checked+1<P.Route.Num() && FPlatformTime::Seconds()<Until);
            P.LastTime=Time;
            return 1;
        }
        const double Dt=Time-P.LastTime;
        P.LastTime=Time;
        P.Credit=FMath::Min(.35,P.Credit+FMath::Max(0.,Dt));
        if (P.Flow)
        {
            if (!P.Vault) P.Forecast(Dt);
            int Next=P.Cursor;
            const int Cap=Dt>.1 ? (P.Route.Num()-1)/8 : 16;
            while (Next+1<P.Route.Num() && P.Credit>=P.Route[Next+1].Seconds && Next-P.Cursor<Cap)
            {
                if (P.Vault && Next>P.Cursor && P.Route[Next].Swing<0 && P.Route[Next+1].Swing>=0) break;
                P.Credit-=P.Route[++Next].Seconds;
                if (P.Route[Next].Swing<0 && (!P.Vault || P.Route[Next-1].Swing>=0)) break;
            }
            if (Next>P.Cursor && !P.Commit(Body,Next))
            {
                UE_LOG(LogTemp,Warning,TEXT("Drive commit refused %d -> %d"),P.Cursor,Next);
                P.Stop(Body,-4);
                return -1;
            }
            if (P.Cursor+1<P.Route.Num()) return 1;
            if (P.Ahead && P.Ahead->Checked+1==P.Ahead->Route.Num() && Goal->GetActorTransform().Equals(P.Intent,.001) &&
                IndexOf(Navigator,"Pace")==P.Ahead->RequestedPace)
            {
                auto NextPlan=P.Ahead;
                NextPlan->Running=true;
                NextPlan->LastTime=Time;
                NextPlan->Credit=FMath::Min(P.Credit,.025);
                NextPlan->Serial=P.Serial;
                if (NextPlan->Live(Body))
                {
                    // Route[0] is exactly the touchdown just accepted by
                    // Stance(). Keep its forces visible between cycles.
                    NextPlan->Reactions=P.Reactions;
                    Plans.Add(Body,NextPlan);
                    SetIndex(Navigator,"ActivePace",NextPlan->Pace);
                    return 2;
                }
            }
            P.Stop(Body,2);
            return 2;
        }
        for (int J=0; J<(Dt>.1 ? 16 : 2) && P.Cursor+1<P.Route.Num(); ++J)
        {
            const double Seconds=P.Route[P.Cursor+1].Seconds;
            if (P.Credit<Seconds) break;
            P.Credit-=Seconds;
            if (!P.Commit(Body,P.Cursor+1))
            {
                UE_LOG(LogTemp,Warning,TEXT("Surface commit refused at %d"),P.Cursor+1);
                P.Stop(Body,-4);
                return -1;
            }
        }
        if (P.Cursor+1<P.Route.Num()) return 1;
        P.Stop(Body,2);
        return 2;
    }
    GaitMeter::FSample Timer(GaitMeter::Surface);
    if (Flag(Body,"GaitActive") || Flag(Body,"WalkActive") || Flag(Body,"BalanceActive") ||
        Flag(Body,"BodyShiftSaved") || Flag(Body,"NudgeActive") || (Old && Old->Route[0].Swing>=0)) return -1;
    const bool Manual=Goal->ActorHasTag("BeholderSurface");
    const bool Tagged=Goal->ActorHasTag("BeholderAutoSurface");
    const double CurrentDrop=Old ? Old->Route[0].Drop : 0.;
    const bool SeekClimb=!Manual && !Tagged && Body->GetActorUpVector().Z>=.99 &&
        Goal->GetActorLocation().Z-Body->GetActorLocation().Z-CurrentDrop>12.;
    const bool Auto=Tagged || (!Manual && Body->GetActorUpVector().Z<.99);
    bool Explicit=Auto || Manual;
    const double Step=Scalar(Navigator,"MaxStep"), Lift=Scalar(Navigator,"MaxLift");
    if (!(Step>=2 && Step<=20 && Lift>=4 && Lift<=12)) return -1;
    FVector Delta=Goal->GetActorLocation()-Body->GetActorLocation();
    if (!Explicit) Delta.Z=0;
    const double Range=Delta.Size()-Scalar(Navigator,"AttackRange");
    if (Explicit && Range<=Scalar(Navigator,"Acceptance") &&
        (Auto || (Goal->GetActorUpVector()|Body->GetActorUpVector())>.999))
        return Old && Old->Stance(Body) ? 3 : (Query(Body,"RefreshStance") ? 3 : -1);
    const FVector Move=Delta.GetSafeNormal()*FMath::Clamp(Range,0.,Step);
    const int Speed=IndexOf(Navigator,"Pace");
    if (Speed<0 || Speed>4) return -1;
    const double TravelLimit=Scalar(Navigator,"TravelLimit");
    auto Plan=MakeShared<FPlan>();
    auto& P=*Plan;
    P.Owner=Navigator;
    P.Target=Goal;
    P.Intent=Goal->GetActorTransform();
    bool Routed=false;
    const auto* Previous=Old ? &Old->Route[0] : nullptr;
    if (Old && !Old->Waypoints.IsEmpty() && Old->Target.Get()==Goal &&
        Old->Intent.Equals(P.Intent,.001) && IndexOf(Navigator,"CompletedSegments")>0)
    {
        if (!P.Init(Body,Previous)) return -1;
        P.Waypoints=Old->Waypoints;
        Routed=P.Follow(Step,Speed);
        if (!Routed && !P.Waypoints.IsEmpty()) return -1;
    }
    const bool Invert=Manual && (Body->GetActorUpVector()|Goal->GetActorUpVector())<-.01;
    const bool Distant=(Goal->GetActorLocation()-Body->GetActorLocation()).Size()>Step*2.;
    if (!Routed && (Invert || ((Explicit || SeekClimb) && Distant)))
    {
        if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return -1;
        if (P.FindRoute(P.Intent.GetLocation(),Manual ? Goal->GetActorUpVector() : FVector::ZeroVector,false))
        {
            if (!P.Follow(Step,Speed)) return -1;
            Routed=true;
        }
        else if (Invert) return -1;
    }
    if (Routed) Explicit=true;
    // A raised waypoint can request a climb without a surface tag, but
    // only when all four claws can reach a wall. Never climb empty space.
    if (SeekClimb && !Routed)
    {
        if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return -1;
        if (P.SelectFace(Step,true)) Explicit=true;
        else if (Range<=Scalar(Navigator,"Acceptance")) return -1;
        else
        {
            P=FPlan();
            P.Owner=Navigator;
            P.Target=Goal;
            P.Intent=Goal->GetActorTransform();
        }
    }
    if (!Explicit)
    {
        if (Body->GetActorUpVector().Z<.99) return -1;
        // Ordinary terrain uses the existing rolling plan. Activate adaptive
        // placements early enough to take several inward steps before a wall.
        bool Needed=false;
        FCollisionQueryParams Params(SCENE_QUERY_STAT(BeholderCorridor),true);
        TArray<AActor*> Children;
        Body->GetAllChildActors(Children,true);
        Params.AddIgnoredActors(Children);
        Params.AddIgnoredActor(Body);
        for (int K=0; K<4; ++K)
        {
            auto* D=DriverAt(Body,K*2);
            auto* Leg=ObjectField<AActor>(D,"Leg7ZLeg");
            auto* Root=ObjectField<USceneComponent>(Leg,"LegRoot");
            if (!Root) return -1;
            const FVector Radial=(Root->GetComponentLocation()-Body->GetActorLocation()).GetSafeNormal2D();
            const FVector A=Body->GetActorLocation()+Radial*(105.*FMath::Sqrt(2.))-FVector::UpVector*52.;
            // Cover the shortest cruise candidate plus its 75 cm lookout.
            // Otherwise both planners can decline in the last few cm before
            // a constriction and send one full cycle to the short-step grid.
            const double Horizon=TravelLimit>20. ? FMath::Max(100.,Step*4.) : Step*4.;
            const FVector B=A+Move.GetSafeNormal()*FMath::Clamp(Range,0.,Horizon);
            if (Body->GetWorld()->SweepTestByChannel(A,B,FQuat::Identity,ECC_Visibility,
                FCollisionShape::MakeSphere(5.),Params)) Needed=true;
            if (Old && (Old->Route[0].Feet[K].Point-A).Size2D()>1.) Needed=true;
        }
        if ((Range>=1. && Range>Scalar(Navigator,"Acceptance")) || CurrentDrop>0.)
        {
            if (P.Route.IsEmpty() && !P.Init(Body,Previous)) return -1;
            const FVector Dir=Delta.GetSafeNormal();
            const FVector From=P.Center(P.Route[0]),Horizon=Dir*FMath::Clamp(Range,0.,600.);
            if (TravelLimit>20. && P.CrossLedge(Dir,Range)) Routed=true;
            else if (P.Vault) return -1;
            const bool Fits=Routed || P.Headroom(Horizon);
            if (Routed) Explicit=true;
            else if (Range<=Scalar(Navigator,"Acceptance") && CurrentDrop>0.)
            {
                if (!Fits || P.DesiredDrop>=CurrentDrop) return P.Stance(Body) ? 3 : -1;
                if (!P.AdjustHeight()) return -1;
            }
            else if (!Fits && TravelLimit>20. && !P.LowPass() &&
                (P.FindRoute(From+Horizon,FVector::UpVector,true) || P.FindRoute(From+Horizon,FVector::UpVector,false)))
            {
                if (!P.Follow(Step,Speed)) return -1;
                Routed=true;
            }
            else if (P.LowPass())
            {
                if (!Fits || (!P.Cruise(Dir,Range,TravelLimit,Speed) && !P.AdjustHeight())) return -1;
            }
            else if (TravelLimit>20. && (Needed || !P.Cruise(Dir,Range,TravelLimit,Speed)))
                P.Bridge(Dir,Range,TravelLimit,Speed);
        }
        if (!Routed && !P.Flow && (!Needed || Range<=Scalar(Navigator,"Acceptance")))
        {
            Plans.Remove(Body);
            return 0;
        }
    }
    if (P.Route.IsEmpty() && !P.Init(Body,Old ? &Old->Route[0] : nullptr))
    {
        UE_LOG(LogTemp,Warning,TEXT("Surface initial contact or driver refused"));
        return -1;
    }
    const bool Found=Routed || P.Flow || (SeekClimb && Explicit) ||
        (Auto ? P.SelectFace(Step) : Explicit ? P.Surface(P.Intent,Step) : P.Approach(Move,Lift,Speed));
    if (!Found)
    {
        if (!Explicit && (!Old || Old->Flow)) { Plans.Remove(Body); return 0; }
        UE_LOG(LogTemp,Warning,TEXT("No reachable surface placement"));
        return -1;
    }
    const double Seconds=(Speed==1 ? .9 : Speed==2 ? .65 : Speed==4 ? .36 : .45)*(Explicit ? 2. : 1.);
    if (!P.Flow && !P.Build(Seconds))
    {
        UE_LOG(LogTemp,Warning,TEXT("Surface support/arch refused at %d"),P.Route.Num());
        return -1;
    }
    P.Serial=IndexOf(Body,"GaitCommandSerial")+1;
    SetIndex(Body,"GaitCommandSerial",P.Serial);
    SetIndex(Body,"GaitResult",1);
    SetFlag(Body,"GaitActive",true);
    SetIndex(Navigator,"ActivePace",P.Flow ? P.Pace : Speed==0 ? (Explicit ? 1 : 3) : Speed);
    P.Running=true;
    Plans.Add(Body,Plan);
    for (auto D:P.Drivers)
    {
        SetFlag(D.Get(),"ClockOwned",true);
        if (!Invoke(D.Get(),"CaptureWalkCommand")) { P.Stop(Body,-1); return -1; }
    }
    if (!P.Stance(Body)) { P.Stop(Body,-2); return -1; }
    return 1;
}
