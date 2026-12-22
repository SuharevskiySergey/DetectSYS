#include "BeholderGaitMathLibrary.h"
#include "BeholderCombatDummy.h"
#include "GaitMeter.h"
#include "GaitSurface.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "Kismet/KismetMathLibrary.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Modules/ModuleManager.h"
#include "Tasks/Task.h"

namespace
{
bool ValidFeet(const TArray<int32>& Slots, const TArray<FVector>& Feet)
{
    if (Slots.Num() != Feet.Num() || Feet.Num() < 3 || Feet.Num() > 8) return false;
    int32 Seen = 0;
    double Low = Feet[0].Z, High = Low;
    for (int32 I = 0; I < Feet.Num(); ++I)
    {
        const int32 K = Slots[I];
        if (K < 0 || K >= 8 || (Seen & (1 << K)) || Feet[I].ContainsNaN() || Feet[I].GetAbsMax() > 1e8) return false;
        Seen |= 1 << K;
        Low = FMath::Min(Low, Feet[I].Z);
        High = FMath::Max(High, Feet[I].Z);
    }
    return High - Low <= 8.;
}

double CrossXY(FVector A, FVector B) { return A.X * B.Y - A.Y * B.X; }

bool Load(const TArray<int32>& Slots, const TArray<FVector>& Feet, FVector Center, TArray<double>* Shares = nullptr)
{
    if (!ValidFeet(Slots, Feet) || Center.ContainsNaN()) return false;
    FVector Total = FVector::ZeroVector;
    for (FVector P : Feet) Total += P;
    const double Equal = 1. / Feet.Num(), Base = .12 / Feet.Num();
    const FVector Offset = Center - Total * Equal;
    const FVector Ref = (Center - Total * Base) * (1. / .88);
    for (int32 I = 0; I < Feet.Num() - 2; ++I)
    for (int32 J = I + 1; J < Feet.Num() - 1; ++J)
    for (int32 K = J + 1; K < Feet.Num(); ++K)
    {
        const FVector A = Feet[I], B = Feet[J], C = Feet[K];
        const double Area = CrossXY(B - A, C - A);
        if (FMath::Abs(Area) <= 100.) continue;
        const double U = CrossXY(B - Ref, C - Ref) / Area;
        const double V = CrossXY(Ref - A, C - A) / Area;
        const double W = 1. - U - V;
        if (!(U >= 0 && V >= 0 && W >= 0)) continue;
        if (Shares)
        {
            Shares->Init(0., 8);
            const bool Balanced = FMath::Abs(Offset.X) < .001 && FMath::Abs(Offset.Y) < .001;
            for (int32 L = 0; L < Feet.Num(); ++L)
                (*Shares)[Slots[L]] = Balanced ? Equal : Base + .88 * (L == I ? U : L == J ? V : L == K ? W : 0.);
        }
        return true;
    }
    return false;
}

struct FSupportPlan
{
    TArray<int32> Slots;
    TArray<FVector> Feet;
    FVector Origin, Step;
    double Side, Allowance;

    double Choose(int32 Lifted, FVector Center, FVector Goal, FVector& Shift) const
    {
        Shift = FVector::ZeroVector;
        const int32 Index = Slots.Find(Lifted);
        if (Index < 0 || !ValidFeet(Slots, Feet) || Feet.Num() != 4 || Center.ContainsNaN() ||
            Goal.ContainsNaN() || Origin.ContainsNaN() || Step.ContainsNaN() || Step.Z != 0 ||
            !(Step.Size() > 0 && Step.Size() <= 20 && Side >= 0 && Side <= 8 && Allowance >= 0 && Allowance <= 12)) return BIG_NUMBER;
        auto Ids = Slots;
        auto Points = Feet;
        Ids.RemoveAt(Index);
        Points.RemoveAt(Index);
        const FVector Forward = Step * (1. / Step.Size()), Right(-Forward.Y, Forward.X, 0);
        const double Current = (Center - Origin) | Forward, Desired = (Goal - Origin) | Forward;
        const FVector Total = Points[0] + Points[1] + Points[2];
        FVector2D Vertices[3];
        for (int32 I = 0; I < 3; ++I)
        {
            const FVector P = Total * .04 + Points[I] * .88 - Origin;
            Vertices[I] = FVector2D(P | Forward, P | Right);
        }
        double Best = BIG_NUMBER;
        for (double Y : {-Side, 0., Side, (Center - Origin) | Right})
        {
            if (FMath::Abs(Y) > Side + .00001) continue;
            double Low = 1e9, High = -1e9;
            for (int32 I = 0; I < 3; ++I)
            {
                const FVector2D A = Vertices[I], B = Vertices[(I + 1) % 3];
                if (FMath::Abs(B.Y - A.Y) <= .000001)
                {
                    if (FMath::Abs(Y - A.Y) <= .000001)
                    {
                        Low = FMath::Min3(Low, A.X, B.X);
                        High = FMath::Max3(High, A.X, B.X);
                    }
                    continue;
                }
                const double T = (Y - A.Y) / (B.Y - A.Y);
                if (T < 0 || T > 1) continue;
                const double X = A.X + T * (B.X - A.X);
                Low = FMath::Min(Low, X);
                High = FMath::Max(High, X);
            }
            Low = FMath::Max(Low + .05, -Allowance);
            High = FMath::Min(High - .05, Step.Size() + Allowance);
            if (Low > High) continue;
            const double X = FMath::Clamp(FMath::Max(Current, Desired), Low, High);
            const FVector P = Origin + (Forward * X + Right * Y);
            const double Score = 4 * FMath::Abs(X - Desired) + FMath::Abs(Y) + 8 * FMath::Max(0., Current - X);
            if (Score < Best && (P - Center).Size() <= 32 && Load(Ids, Points, P))
            {
                Best = Score;
                Shift = P - Center;
            }
        }
        return Best;
    }

    // Prefer relieving a stretched stance over sending a leading foot farther
    // out. Use projected reach, not slot order, for near-equal stable choices.
    double ReachCost(int32 Slot, FVector Next) const
    {
        const FVector Relative=Feet[Slots.Find(Slot)]-Next;
        return .12*((Relative+Step).Size2D()-Relative.Size2D());
    }

    int32 Predict(int32 Current, const TArray<int32>& Used, FVector Center) const
    {
        double Best = 1e9;
        int32 Choice = -1;
        const FVector Goal = Origin + Step * ((Used.Num() + 2) / 4.);
        for (int32 Slot : Slots)
        {
            if (Slot == Current || Used.Contains(Slot)) continue;
            FVector Shift;
            double Score = Choose(Slot, Center, Goal, Shift);
            if (Score >= 1e9) continue;
            const FVector Next = Center + Shift;
            Score += ReachCost(Slot,Next);
            if (Used.Num() == 2) Score += .25 * (Next - Goal).Size();
            else
            {
                FSupportPlan Future = *this;
                Future.Feet[Slots.Find(Slot)] += Step;
                double Second = 1e9;
                for (int32 Other : Slots)
                    if (Other != Slot && Other != Current && !Used.Contains(Other))
                        Second = FMath::Min(Second, Future.Choose(Other, Next, Goal + Step * .25, Shift));
                Score += Second;
            }
            if (Score < Best) { Best = Score; Choice = Slot; }
        }
        return Choice;
    }
};

struct FPrediction
{
    int32 Serial, Current;
    TArray<int32> Used;
    FSupportPlan Snapshot;
    FVector Center;
    UE::Tasks::TTask<int32> Task;
};
// Game-thread only. Workers own numeric copies and never capture actors or components.
TMap<TWeakObjectPtr<AActor>, FPrediction> Predictions;
TArray<UE::Tasks::TTask<int32>> Retired;
void Retire(AActor* Body)
{
    Retired.RemoveAll([](const auto& Task) { return Task.IsCompleted(); });
    for (auto It = Predictions.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key().Get() == Body)
        {
            if (!It.Value().Task.IsCompleted()) Retired.Add(It.Value().Task);
            It.RemoveCurrent();
        }
}
}

void DrainGaitRoutes();
void RegisterGaitClock();
void UnregisterGaitClock();
class FBeholderGaitModule : public IModuleInterface
{
    FDelegateHandle Cleanup,Initialized;
    void StartupModule() override
    {
        RegisterGaitClock();
        Initialized=FWorldDelegates::OnWorldInitializedActors.AddLambda([](const FActorsInitializedParams& P)
        {
            UBeholderCombatDummy::AttachInWorld(P.World);
        });
        Cleanup=FWorldDelegates::OnWorldCleanup.AddLambda([](UWorld* World,bool,bool){ GaitSurface::ForgetWorld(World); });
    }
    void ShutdownModule() override
    {
        UnregisterGaitClock();
        FWorldDelegates::OnWorldInitializedActors.Remove(Initialized);
        FWorldDelegates::OnWorldCleanup.Remove(Cleanup);
        DrainGaitRoutes();
        for (auto& Job : Predictions) Job.Value.Task.Wait();
        for (auto& Task : Retired) Task.Wait();
        Predictions.Empty();
        Retired.Empty();
    }
};
IMPLEMENT_MODULE(FBeholderGaitModule, BeholderGaitMath)

void UBeholderGaitMathLibrary::SolveStance(const TArray<int32>& Slots, const TArray<FVector>& Feet,
    FVector Center, bool& Stable, TArray<double>& Shares)
{
    Shares.Reset();
    Stable = Load(Slots, Feet, Center, &Shares);
}

void UBeholderGaitMathLibrary::PlanSupport(int32 Lifted, const TArray<int32>& Slots, const TArray<FVector>& Feet,
    FVector Center, FVector Goal, FVector Origin, FVector Step, double Side, double Allowance, bool& Found, FVector& Shift)
{
    Found = FSupportPlan{Slots, Feet, Origin, Step, Side, Allowance}.Choose(Lifted, Center, Goal, Shift) < 1e9;
}

int32 UBeholderGaitMathLibrary::PredictNextFoot(AActor* Body, int32 Serial, int32 Current, const TArray<int32>& Used,
    const TArray<int32>& Slots, const TArray<FVector>& Feet, FVector Center, FVector Origin, FVector Step, double Side, double Allowance)
{
    if (!IsInGameThread() || !IsValid(Body) || !ValidFeet(Slots, Feet) || Slots.Num() != 4 ||
        !Slots.Contains(Current) || Used.Num() > 2) return -1;
    if (FPrediction* Job = Predictions.Find(Body))
        if (Job->Serial == Serial && Job->Current == Current && Job->Used == Used &&
            Job->Snapshot.Slots == Slots && Job->Snapshot.Feet == Feet && Job->Center == Center &&
            Job->Snapshot.Origin == Origin && Job->Snapshot.Step == Step &&
            Job->Snapshot.Side == Side && Job->Snapshot.Allowance == Allowance)
            return Job->Task.IsCompleted() ? Job->Task.GetResult() : -2;
    Retire(Body);
    if (Predictions.Num() + Retired.Num() >= 128) return -1;
    FSupportPlan Plan{Slots, Feet, Origin, Step, Side, Allowance};
    auto Task = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Plan, Current, Used, Center]()
    {
        return Plan.Predict(Current, Used, Center);
    });
    Predictions.Add(Body, FPrediction{Serial, Current, Used, MoveTemp(Plan), Center, MoveTemp(Task)});
    return -2;
}

void UBeholderGaitMathLibrary::ForgetPrediction(AActor* Body)
{
    if (IsInGameThread()) Retire(Body);
}

void UBeholderGaitMathLibrary::PickStablePair(const TArray<int32>& Slots, const TArray<FVector>& Feet,
    const TArray<int32>& Used, FVector Center, FVector Step, int32& First, int32& Second)
{
    First = Second = -1;
    if (!ValidFeet(Slots, Feet) || Slots.Num() < 5 || Step.ContainsNaN() || Step.Size() > 20) return;
    double Best = -1;
    for (int32 I = 0; I < Slots.Num(); ++I)
    for (int32 J = I + 1; J < Slots.Num(); ++J)
    {
        if (Used.Contains(Slots[I]) || Used.Contains(Slots[J])) continue;
        auto Ids = Slots;
        auto Points = Feet;
        Ids.RemoveAt(J); Ids.RemoveAt(I);
        Points.RemoveAt(J); Points.RemoveAt(I);
        if (!Load(Ids, Points, Center)) continue;
        auto Landed = Feet;
        Landed[I] += Step; Landed[J] += Step;
        if (!Load(Slots, Landed, Center)) continue;
        const double Span = FVector::Dist2D(Feet[I], Feet[J]);
        if (Span > Best)
        {
            Best = Span;
            First = FMath::Min(Slots[I], Slots[J]);
            Second = FMath::Max(Slots[I], Slots[J]);
        }
    }
}

bool UBeholderGaitMathLibrary::AlignGaitShell(UStaticMeshComponent* Shell, const TArray<FVector>& Feet,
    FVector Direction, double Clearance, const TArray<AActor*>& Ignore)
{
    if (!IsValid(Shell) || !Shell->GetWorld() || !Shell->GetWorld()->IsGameWorld() ||
        !IsValid(Shell->GetOwner()) || Feet.Num() < 3 || Feet.Num() > 8 || Direction.ContainsNaN() ||
        Direction.Size2D() < .001 || !(Clearance > 0 && Clearance <= 1000)) return false;
    FVector Mean = FVector::ZeroVector;
    for (FVector P : Feet)
    {
        if (P.ContainsNaN() || P.GetAbsMax() > 1e8) return false;
        Mean += P;
    }
    Mean /= Feet.Num();
    double XX = 0, XY = 0, YY = 0, XZ = 0, YZ = 0;
    for (FVector P : Feet)
    {
        const FVector D = P - Mean;
        XX += D.X * D.X; XY += D.X * D.Y; YY += D.Y * D.Y;
        XZ += D.X * D.Z; YZ += D.Y * D.Z;
    }
    const double Det = XX * YY - XY * XY;
    if (Det < 1.) return false;
    const FVector Up = FVector((XY * YZ - YY * XZ) / Det, (XY * XZ - XX * YZ) / Det, 1).GetSafeNormal();
    if (Up.Z < .99) return false;
    const FVector Old = Shell->GetComponentLocation();
    const double RootZ = Shell->GetOwner()->GetActorLocation().Z;
    FVector Target = Old;
    Target.Z = FMath::Clamp(Mean.Z + Clearance, RootZ - 4, RootZ + 4);
    const FQuat Facing = FRotationMatrix::MakeFromZX(Up, Direction.GetSafeNormal2D()).ToQuat();
    const double Radius = Shell->Bounds.SphereRadius + (Shell->Bounds.Origin - Old).Size() + .05;
    FCollisionQueryParams Params;
    Params.AddIgnoredActors(Ignore);
    Params.AddIgnoredActor(Shell->GetOwner());
    if (Shell->GetWorld()->OverlapAnyTestByObjectType((Old + Target) * .5, FQuat::Identity,
        FCollisionObjectQueryParams::AllObjects, FCollisionShape::MakeSphere(Radius + .5 * (Target - Old).Size()), Params)) return false;
    const FQuat OldRotation = Shell->GetComponentQuat();
    Shell->SetWorldLocationAndRotation(Target, Facing, false, nullptr, ETeleportType::TeleportPhysics);
    if (Shell->GetComponentLocation().Equals(Target, .00001) && Shell->GetComponentQuat().Equals(Facing, .00001)) return true;
    Shell->SetWorldLocationAndRotation(Old, OldRotation, false, nullptr, ETeleportType::TeleportPhysics);
    return false;
}

bool UBeholderGaitMathLibrary::GaitWorldFree(AActor* Driver, const TArray<FVector>& Before, const TArray<FVector>& After,
    double Tube, double Eye, const TArray<TEnumAsByte<EObjectTypeQuery>>& Types, const TArray<AActor*>& Ignore)
{
    if (!IsValid(Driver) || !Driver->GetWorld() || Before.Num() != 41 || After.Num() != 41 ||
        Types.IsEmpty() || !(Tube > 0 && Eye > 0 && Tube <= 1000 && Eye <= 1000)) return false;
    GaitMeter::FSample Timer(GaitMeter::World);
    // A sphere enclosing a group of swept capsules can only reject empty
    // space. Any potential hit falls back to the original oriented queries.
    for (int32 K = 0; K < 41; ++K)
        if (Before[K].ContainsNaN() || After[K].ContainsNaN() ||
            Before[K].GetAbsMax() > 1e8 || After[K].GetAbsMax() > 1e8) return false;
    TArray<UPrimitiveComponent*> Hits;
    for (int32 Base = 0; Base < 41; Base += 10)
    {
    const int32 End = FMath::Min(Base + 10, 41);
    if (End - Base > 1)
    {
        const FVector Center = (Before[Base] + After[End]) * .5;
        double Bound = 0;
        for (int32 K = Base; K < End; ++K)
        {
            const FVector P = FMath::Lerp(Before[K], After[K], .5);
            const FVector Q = FMath::Lerp(Before[K+1], After[K+1], .5);
            const double Motion = FMath::Max((Before[K]-After[K]).Size(), (Before[K+1]-After[K+1]).Size());
            Bound = FMath::Max(Bound, (Center - (P+Q)*.5).Size() + .5*((Q-P).Size()+Motion) + Tube + .05);
        }
        Hits.Reset();
        if (!UKismetSystemLibrary::SphereOverlapComponents(Driver, Center, Bound*1.00001+.01, Types, nullptr, Ignore, Hits)) continue;
    }
    for (int32 I = Base; I < End; ++I)
    {
        const int32 J = FMath::Min(I + 1, 40);
        const FVector A = Before[I], B = Before[J], C = After[I], D = After[J];
        if (A.ContainsNaN() || B.ContainsNaN() || C.ContainsNaN() || D.ContainsNaN()) return false;
        if (I < 40 && A == B && C == D) continue;
        const FVector P = FMath::Lerp(A, C, .5), Q = FMath::Lerp(B, D, .5);
        const double Radius = .05 + ((I == 40 ? Eye : Tube) + .5 * FMath::Max((A - C).Size(), (B - D).Size()));
        Hits.Reset();
        if (UKismetSystemLibrary::CapsuleOverlapComponentsWithOrientation(Driver, FMath::Lerp(P, Q, .5),
            Radius, Radius + .5 * (Q - P).Size(), UKismetMathLibrary::MakeRotFromZ(Q - P),
            Types, nullptr, Ignore, Hits)) return false;
    }
    }
    return true;
}
