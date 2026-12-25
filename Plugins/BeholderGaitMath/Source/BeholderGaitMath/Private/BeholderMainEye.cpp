#include "BeholderEyeControl.h"
#include "BeholderMainLid.h"
#include "DetectSightComponent.h"
#include "GaitBindings.h"
#include "GaitSurface.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"

namespace
{
const FVector Faces[] = { FVector::ForwardVector, -FVector::ForwardVector,
    FVector::RightVector, -FVector::RightVector, FVector::UpVector, -FVector::UpVector };
constexpr int Blades=8, Columns=16, Rows=20;
// In units of the shell radius, in the selected face's frame (+X outward).
constexpr double Pivot=.555, Ball=.42, Dome=.021, OpticalAngle=.60;
constexpr double Aperture=.35, LidRadius=.446;
static_assert(Pivot+Ball+Dome<1. && LidRadius>Ball+Dome && Aperture<Ball);
constexpr double OpenSeconds=.85, CloseSeconds=.65;

struct FEyePatch
{
    TArray<FVector> Points,Normals;
    TArray<FVector2D> UV;
    TArray<int32> Indices;

    void Vertex(FVector Position,FVector Normal,FVector2D Coord)
    {
        Points.Add(Position);
        Normals.Add(Normal);
        UV.Add(Coord);
    }

    void Quad(int Width)
    {
        const int D=Points.Num()-1,B=D-Width;
        Indices.Append({B-1,B,D,D,D-1,B-1});
    }
};

// Build once about the globe's own centre. The raised optical pole and its
// normals turn rigidly with the iris. The cornea joins the sclera at zero slope.
void BuildGlobe(UProceduralMeshComponent* Mesh)
{
    constexpr int Sides=Columns*Blades, Rings=64;
    FEyePatch P;
    const FVector X=FVector::ForwardVector;
    P.Vertex(X*(Ball+Dome),X,FVector2D::ZeroVector);
    for (int I=1;I<Rings;++I)
    {
        const double Theta=UE_DOUBLE_PI*I/Rings;
        const double S=FMath::Sin(Theta),C=FMath::Cos(Theta);
        const double Profile=FMath::Max(0.,1.-FMath::Square(Theta/OpticalAngle));
        const double Radius=Ball+Dome*Profile*Profile;
        const double Slope=-4.*Dome*Profile*Theta/FMath::Square(OpticalAngle);
        const double R=FMath::Min(Theta,UE_DOUBLE_PI*.5);
        const double UVRadius=FMath::Sin(R)*Ball/Aperture;
        for (int J=0;J<=Sides;++J)
        {
            const double Phi=2.*UE_DOUBLE_PI*J/Sides;
            const FVector Y(0.,FMath::Cos(Phi),FMath::Sin(Phi));
            const FVector Normal=X*C+Y*S,Tangent=Y*C-X*S;
            P.Vertex(Normal*Radius,(Normal*Radius-Tangent*Slope).GetSafeNormal(),
                FVector2D(Y.Y,Y.Z)*UVRadius);
            if (J==0) continue;
            if (I==1) P.Indices.Append({0,J+1,J});
            else P.Quad(Sides+1);
        }
    }
    const int Back=P.Points.Num();
    P.Vertex(-X*Ball,-X,{1.2,0.});
    for (int I=Back-Sides-1;I<Back-1;++I) P.Indices.Append({I,I+1,Back});
    Mesh->CreateMeshSection(0,P.Points,P.Indices,P.Normals,P.UV,{}, {},false);
}

// A short inward lip joins the moving edge to the sclera. Outside the
// optical area the lid rolls back onto the original body surface.
double LidDepth(double R)
{
    const double Skin=FMath::Sqrt(1.-R*R);
    const double DomeX=Pivot+FMath::Sqrt(FMath::Max(0.,LidRadius*LidRadius-R*R));
    return FMath::Lerp(DomeX,Skin,FMath::SmoothStep(.285,.43,R));
}

void ShapeLid(UProceduralMeshComponent* Mesh,double Opening,bool Create)
{
    FEyePatch P;
    constexpr int Count=Blades*(Rows+2)*(Columns+1);
    P.Points.Reserve(Count);
    P.Normals.Reserve(Count);
    P.UV.Reserve(Count);
    const double Inner=Aperture*Opening;
    const bool Closed=Opening==0.;
    const FVector X=FVector::ForwardVector;
    // The closed blades share one vertex above the cornea. Replace the
    // inner lip with a triangle fan instead of collapsing two rings to zero.
    if (Closed) P.Vertex(X*(LidDepth(0.)+.004),X,{2.5,.38});
    for (int K=0;K<Blades;++K)
    {
        for (int I=Closed ? 1 : -1;I<=Rows;++I)
        {
            const double T=double(FMath::Max(0,I))/Rows;
            const double R=FMath::Lerp(Inner,.505,T);
            // Embed the lip even at the high edge and between globe samples.
            const double Depth=I<0 ? Pivot+FMath::Sqrt(Ball*Ball-R*R)-.012 : LidDepth(R);
            const double Slope=(LidDepth(R+.0001)-LidDepth(R-.0001))/.0002;
            const double Twist=(1.-T)*(.94-.66*Opening+.18*T);
            const double Sink=FMath::SmoothStep(.45,.505,R)*.025;
            const double Fold=FMath::SmoothStep(0.,.075,R);
            const double SkinT=T+.38*(1.-T)*(1.-FMath::SmoothStep(0.,.18,Opening));
            for (int J=0;J<=Columns;++J)
            {
                const double U=double(J)/Columns;
                const double Phi=(K+U*1.065)*(2.*UE_DOUBLE_PI/Blades)+Twist;
                // The high edge rides over the low edge of the next blade.
                const double Relief=.004+Fold*(-.001+.0038*U+.001*FMath::Sin(UE_DOUBLE_PI*U));
                const FVector Y(0.,FMath::Cos(Phi),FMath::Sin(Phi));
                const FVector Normal=I<0 ? -Y : (X-Y*Slope-.17*Fold*FMath::Cos(UE_DOUBLE_PI*U)*(X^Y)).GetSafeNormal();
                P.Vertex(X*(Depth+Relief-Sink)+Y*R,Normal,{2.+U,SkinT});
                if (!Create || J==0 || I<0) continue;
                if (Closed && I==1) P.Indices.Append({0,P.Points.Num()-1,P.Points.Num()-2});
                else P.Quad(Columns+1);
            }
        }
    }
    if (Create) Mesh->CreateMeshSection(0,P.Points,P.Indices,P.Normals,P.UV,{}, {},false);
    else Mesh->UpdateMeshSection(0,P.Points,P.Normals,P.UV,{}, {});
}

}

UBeholderMainLid::UBeholderMainLid(const FObjectInitializer& ObjectInitializer)
    : Super(ObjectInitializer)
{
    ComponentTags.Add("BeholderMainEye");
    SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SetGenerateOverlapEvents(false);
    SetCanEverAffectNavigation(false);
    SetCastShadow(false);
}

void UBeholderMainLid::OnRegister()
{
    Super::OnRegister();
    // Also runs in the Blueprint preview and in the level before BeginPlay.
    // Re-registering an existing component must not reset an animated lid.
    if (!GetNumSections()) ShapeLid(this,0.,true);
}

bool UBeholderEyeControl::BindMainEye(int32 Face)
{
    auto* Shell=GaitBindings::ObjectField<UStaticMeshComponent>(GetOwner(),"Shell");
    if (!Shell || Shell->GetOwner()!=GetOwner() || !Shell->GetStaticMesh()) return false;
    const FVector Scale(Shell->GetStaticMesh()->GetBounds().SphereRadius);
    TInlineComponentArray<UBeholderMainLid*> Lids(GetOwner());
    static_assert(UE_ARRAY_COUNT(MainLids)==UE_ARRAY_COUNT(Faces));
    if (Lids.Num()!=UE_ARRAY_COUNT(Faces)) return false;
    for (int32 I=0;I<UE_ARRAY_COUNT(Faces);++I)
    {
        // Match the authored transforms, independent of SCS order and actor rotation.
        const FTransform Expected(Faces[I].Rotation(),FVector::ZeroVector,Scale);
        auto** Match=Lids.FindByPredicate([&](UBeholderMainLid* Lid)
        {
            return Lid->GetAttachParent()==Shell && Lid->GetRelativeTransform().Equals(Expected,1.e-4);
        });
        if (!Match || !(*Match)->GetMaterial(0) || !(*Match)->GetNumSections()) return false;
        MainLids[I]=*Match;
    }

    MainEyeFace=Face;
    Globe=NewObject<UProceduralMeshComponent>(GetOwner(),NAME_None,RF_Transient);
    Globe->ComponentTags.Add("BeholderGlobe");
    Globe->SetupAttachment(MainLids[Face]);
    Globe->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Globe->SetGenerateOverlapEvents(false);
    Globe->SetCanEverAffectNavigation(false);
    Globe->SetCastShadow(false);
    Globe->SetMaterial(0,MainLids[Face]->GetMaterial(0));
    Globe->SetRelativeLocation(FVector(Pivot,0.,0.));
    BuildGlobe(Globe);
    Globe->RegisterComponent();
    GazeRandom.Initialize(GetOwner()->GetUniqueID());
    return true;
}

bool UBeholderEyeControl::SetMainEye(int32 Face,double Opening)
{
    if (RollGuard || !IsInGameThread() || !IsRegistered() || !GetWorld() || !GetWorld()->IsGameWorld() ||
        Face<0 || Face>=UE_ARRAY_COUNT(Faces) || !(Opening>=0. && Opening<=1.)) return false;
    if (!IsValid(Globe) && !BindMainEye(Face)) return false;
    if (!IsValid(MainLids[Face])) return false;
    RequestedFace=Face;
    RequestedOpening=Opening;
    ExternalCone=false;
    return true;
}

bool UBeholderEyeControl::BeginRoll(FVector Travel)
{
    const FVector Direction=Travel.GetSafeNormal2D();
    if (Direction.IsZero() || ChargingCount() || !SetMainEye(MainEyeFace,0.)) return false;
    RollDirection=Direction;
    RollGuard=true;
    return true;
}

bool UBeholderEyeControl::RollReady() const
{
    return RollGuard && IsValid(Globe) && IsValid(MainLids[MainEyeFace]) && MainEyeOpening==0.;
}

void UBeholderEyeControl::TrackRoll(FVector Velocity)
{
    if (RollGuard && Velocity.Size2D()>1.) RollDirection=Velocity.GetSafeNormal2D();
}

void UBeholderEyeControl::FinishRoll()
{
    if (!RollReady()) return;
    // Rank the actual local faces in the stopped body's world frame. A
    // nearby obstruction can outweigh the preference for forward travel.
    TArray<AActor*> Children;
    GetOwner()->GetAllChildActors(Children,true);
    FCollisionQueryParams Query(SCENE_QUERY_STAT(BeholderReopen),false,GetOwner());
    Query.AddIgnoredActors(Children);
    const FVector Origin=GetOwner()->GetActorLocation();
    int Best=INDEX_NONE;
    double Score=-BIG_NUMBER;
    for (int I=0;I<UE_ARRAY_COUNT(Faces);++I)
    {
        const FVector Axis=GetOwner()->GetActorQuat().RotateVector(Faces[I]);
        if (Axis.Z<-.25) continue;
        FHitResult Hit;
        double Range=GetWorld()->SweepSingleByChannel(Hit,Origin,Origin+Axis*500.,
            FQuat::Identity,ECC_Visibility,FCollisionShape::MakeSphere(12.f),Query) ? Hit.Distance : 500.;
        // Include off-axis occluders seen by the seated eyes around the
        // candidate sightline, not just the centre of the face.
        for (const auto& Eye:Eyes)
        {
            if (Eye.Role!=EBeholderLimbRole::Observe || !Eye.Visible) continue;
            const FVector Offset=Eye.LastSeen-Origin;
            if ((Offset|Axis)>.85*Offset.Size()) Range=FMath::Min(Range,Offset.Size());
        }
        if (Range<60.) continue;
        const double Value=Range+180.*(Axis|RollDirection)-120.*FMath::Abs(Axis.Z)+(I==MainEyeFace ? 1. : 0.);
        if (Value>Score) { Score=Value; Best=I; }
    }
    RollGuard=false;
    for (auto& Eye:Eyes)
        if (Eye.Role==EBeholderLimbRole::Observe)
        {
            Eye.Role=EBeholderLimbRole::Free;
            Eye.Target=nullptr;
            Eye.Visible=false;
        }
    if (Best!=INDEX_NONE) SetMainEye(Best,1.);
}

// Test reachable iris directions, including a compromise between multiple
// casters. Retain the current socket when changing it would not cover more.
bool UBeholderEyeControl::CoverMages(const TArray<FVector>& Positions,FVector& Direction)
{
    if (Positions.IsEmpty()) return false;
    int BestFace=INDEX_NONE,BestCount=0;
    double BestAlignment=0.;
    for (int I=0;I<UE_ARRAY_COUNT(Faces);++I)
    {
        if (!IsValid(MainLids[I])) continue;
        const auto Frame=MainLids[I]->GetComponentTransform();
        const FVector Center=Frame.TransformPosition(FVector(Pivot,0.,0.));
        const double Pole=(Ball+Dome)*Frame.GetScale3D().X;
        auto Try=[&](FRotator Aim)
        {
            Aim.Yaw=FMath::Clamp(Aim.Yaw,-19.,19.);
            Aim.Pitch=FMath::Clamp(Aim.Pitch,-11.,11.);
            const FVector Axis=Frame.TransformVectorNoScale(Aim.Vector());
            const FVector Origin=Center+Axis*Pole;
            int Count=0;
            double Alignment=0.;
            for (const auto& P:Positions)
            {
                const FVector Offset=P-Origin;
                const double Z=Offset|Axis;
                if (Z<=0. || Z>1500. || 2.*Z*Z<Offset.SizeSquared()) continue;
                ++Count;
                Alignment+=Z/Offset.Size();
            }
            if (!Count) return;
            if (Count==BestCount)
            {
                if (BestFace==MainEyeFace && I!=MainEyeFace) return;
                if ((BestFace==MainEyeFace)==(I==MainEyeFace) && Alignment<=BestAlignment) return;
            }
            else if (Count<BestCount) return;
            BestFace=I;
            BestCount=Count;
            BestAlignment=Alignment;
            Direction=Axis;
        };
        FVector Average=FVector::ZeroVector;
        for (const auto& P:Positions)
        {
            const auto Local=Frame.InverseTransformVectorNoScale(P-Center).GetSafeNormal();
            if (Local.X<=0.) continue;
            Average+=Local;
            Try(Local.Rotation());
        }
        if (Positions.Num()>1 && !Average.IsZero())
        {
            Try(Average.Rotation());
            for (double Pitch:{-11.,0.,11.})
                for (double Yaw:{-19.,0.,19.}) Try(FRotator(Pitch,Yaw,0.));
        }
    }
    if (BestFace==INDEX_NONE) return false;
    if (BestFace!=MainEyeFace) SetMainEye(BestFace);
    return true;
}

void UBeholderEyeControl::LookAround(double Dt)
{
    // Alternate short smooth saccades and longer fixations. Use game time
    // and a private stream: looking around must not change beam dispersion.
    if (MainEyeOpening==1. && RequestedFace==MainEyeFace && RequestedOpening==1.)
    {
        FVector Direction=FVector::ZeroVector;
        const FVector Origin=Globe->GetComponentLocation();
        bool Focus=MainEyeFace==0 && GaitSurface::GazeDirection(GetOwner(),Origin,Direction);
        if (!Focus && !RollGuard && !ExternalCone && GaitSurface::CanRedirectEye(GetOwner()))
            if (auto* Sight=GetOwner()->FindComponentByClass<UDetectSightComponent>())
            {
                TArray<FVector> Mages;
                Sight->VisibleMages(Mages);
                Focus=CoverMages(Mages,Direction) ||
                    Sight->LookAt(Origin,MainLids[MainEyeFace]->GetForwardVector(),Direction);
                if (RequestedFace!=MainEyeFace) return;
            }
        if (Focus)
        {
            // Keep the iris inside its ordinary socket excursion. The
            // stance planner, not the eyeball, handles larger corrections.
            FRotator Aim=MainLids[MainEyeFace]->GetComponentQuat().UnrotateVector(Direction).Rotation();
            Aim.Yaw=FMath::Clamp(Aim.Yaw,-19.,19.);
            Aim.Pitch=FMath::Clamp(Aim.Pitch,-11.,11.);
            const auto Look=FMath::RInterpConstantTo(Globe->GetRelativeRotation(),Aim,Dt,95.);
            Globe->SetRelativeRotation(Look);
            GazeFrom=GazeTo={Look.Yaw,Look.Pitch};
            GazeTime=GazeDuration=Fixation=0.;
            return;
        }
        GazeTime+=Dt;
        if (GazeTime>=GazeDuration+Fixation)
        {
            GazeFrom=GazeTo;
            const double Side=GazeFrom.X>0. ? -1. : 1.;
            GazeTo={Side*GazeRandom.FRandRange(9.f,19.f),GazeRandom.FRandRange(-11.f,11.f)};
            GazeDuration=GazeRandom.FRandRange(.32f,.52f);
            Fixation=GazeRandom.FRandRange(.68f,1.55f);
            GazeTime=0.;
        }
        const double A=GazeDuration>0. ? FMath::SmoothStep(0.,GazeDuration,GazeTime) : 1.;
        const FVector2D Aim=FMath::Lerp(GazeFrom,GazeTo,A);
        Globe->SetRelativeRotation(FRotator(Aim.Y,Aim.X,0.));
    }
    else if (MainEyeOpening<1.)
    {
        const FRotator Aim=FMath::RInterpConstantTo(Globe->GetRelativeRotation(),
            FRotator::ZeroRotator,Dt,95.);
        Globe->SetRelativeRotation(Aim);
        // A reversed blink resumes from the actual pose rather than snapping.
        GazeFrom={Aim.Yaw,Aim.Pitch};
        GazeTo=FVector2D::ZeroVector;
        GazeTime=0.;
        GazeDuration=GazeFrom.IsNearlyZero() ? 0. : .25;
    }
}

void UBeholderEyeControl::AdvanceMainEye(double Now,double Dt)
{
    if (!IsValid(Globe) || !IsValid(MainLids[MainEyeFace]) || Dt<=0.) return;
    if (MainEyeFace!=RequestedFace && MainEyeOpening==0.)
    {
        if (RequestedOpening==0. || (ClosedAt>=0. && Now-ClosedAt<1.)) return;
        // Both sockets are sealed. Only the globe moves; the old blades stay put.
        if (!IsValid(MainLids[RequestedFace]) ||
            !Globe->AttachToComponent(MainLids[RequestedFace],FAttachmentTransformRules::KeepRelativeTransform)) return;
        MainEyeFace=RequestedFace;
    }
    const double Target=MainEyeFace==RequestedFace ? RequestedOpening : 0.;
    if (Target==MainEyeOpening)
    {
        if (MainEyeOpening>0.) LookAround(Dt);
        return;
    }
    const bool WasClosed=MainEyeOpening==0.;
    MainEyeOpening=Target>MainEyeOpening ? FMath::Min(Target,MainEyeOpening+Dt/OpenSeconds)
                                         : FMath::Max(Target,MainEyeOpening-Dt/CloseSeconds);
    LookAround(Dt);
    const bool Closed=MainEyeOpening==0.;
    if (Closed) ClosedAt=Now;
    ShapeLid(MainLids[MainEyeFace],MainEyeOpening,WasClosed!=Closed);
}

bool UBeholderEyeControl::MainEyeCone(FVector& Origin,FVector& Axis) const
{
    if (RollGuard || !IsValid(Globe) || MainEyeOpening!=1.) return false;
    Axis=Globe->GetForwardVector();
    Origin=Globe->GetComponentTransform().TransformPosition(FVector(Ball+Dome,0.,0.));
    return true;
}

void UBeholderEyeControl::EndPlay(const EEndPlayReason::Type Reason)
{
    if (IsValid(Globe)) Globe->DestroyComponent();
    Globe=nullptr;
    if (MainEyeOpening>0. && IsValid(MainLids[MainEyeFace]) && MainLids[MainEyeFace]->IsRegistered())
        ShapeLid(MainLids[MainEyeFace],0.,true);
    MainEyeOpening=0.;
    for (auto& Lid:MainLids) Lid=nullptr;
    Super::EndPlay(Reason);
}
