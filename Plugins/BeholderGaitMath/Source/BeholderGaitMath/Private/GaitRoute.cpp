#include "BeholderGaitMathLibrary.h"
#include "GaitBindings.h"
#include "GameFramework/Actor.h"
#include "Tasks/Task.h"

namespace
{
constexpr int32 ChainSize = 41;
double EaseUnit(double T)
{
    T=FMath::Clamp(T,0.,1.);
    return T*T*T*(10.+T*(-15.+6.*T));
}

struct FRouteInput
{
    TArray<FVector> Seed;
    FTransform Frame;
    FVector Delta;
    double Lift;
    bool Eased;
    double Limit, Diameter;
    bool Curved;

    bool Matches(const FRouteInput& B) const
    {
        return Seed == B.Seed && Frame.GetTranslation() == B.Frame.GetTranslation() &&
            Frame.GetRotation() == B.Frame.GetRotation() && Frame.GetScale3D() == B.Frame.GetScale3D() &&
            Delta == B.Delta && Lift == B.Lift && Eased == B.Eased && Limit == B.Limit &&
            Diameter == B.Diameter && Curved == B.Curved;
    }

    int32 Count() const { return (Eased ? 32 : 8) * (Lift > 0 ? 3 : 1); }
    FVector Displacement(int32 Index) const
    {
        const int32 N = Eased ? 32 : 8;
        const int32 Phase = (Index - 1) / N;
        const double T = double(Index - Phase * N) / N;
        const double Alpha = Eased ? T*T*T*(10. + T*(-15. + 6.*T)) : T;
        if (Lift == 0) return Delta * Alpha;
        if (Curved) return -UBeholderGaitMathLibrary::WalkingOffset(Delta,Lift,Index);
        const FVector High(0, 0, Lift);
        if (Phase == 0) return -High * Alpha;
        if (Phase == 1) return -(High + Delta * Alpha);
        return -(Delta + High * (1. - Alpha));
    }
};

struct FRouteData
{
    TArray<FVector> Points;
    TArray<double> Turns;
};

// Numeric routines only. Never capture a Driver or query physics from a worker.
FRouteData BuildRoute(const FRouteInput& Input)
{
    FRouteData Data;
    const bool Folded = Input.Lift == 0 && FVector::Dist(Input.Seed[39], Input.Seed[40]) <= 1.e-6;
    if (Folded)
        for (const auto& Point : Input.Seed) if (!Point.IsZero()) return Data;
    Data.Points.Reserve((Input.Count()+1)*ChainSize);
    Data.Points.Append(Input.Seed);
    TArray<FVector> Pose, Pair;
    for (int32 I = 1; I <= Input.Count(); ++I)
    {
        bool Safe = false;
        if (Folded) Pose = Input.Seed;
        else if (Input.Curved)
        {
            const double T=double(I)/Input.Count();
            const double Swing=Input.Lift>0 ? 16.*T*T*(1.-T)*(1.-T) : 0.;
            UBeholderGaitMathLibrary::FitWalkingArch(Input.Seed,Input.Frame,Input.Displacement(I),
                Input.Limit,EaseUnit(T),Swing,Safe,Pose);
            if (!Safe) return {};
        }
        else
        {
            UBeholderGaitMathLibrary::SolveGaitChain(Input.Seed, Input.Frame, Input.Displacement(I), Input.Limit, Safe, Pose);
            if (!Safe) return {};
        }
        double Turn = 0;
        UBeholderGaitMathLibrary::EvaluateGaitSlice(Data.Points, Pose, Input.Diameter, Safe, Turn, Pair);
        if (!Safe) return {};
        Data.Points.Append(Pose);
        Data.Turns.Add(Turn);
    }
    return Data;
}

using FRouteTask = UE::Tasks::TTask<FRouteData>;
struct FRouteJob { FRouteInput Input; FRouteTask Task; };
TMap<TWeakObjectPtr<AActor>, FRouteJob> Routes;
TArray<FRouteTask> RetiredRoutes;
}

FVector UBeholderGaitMathLibrary::WalkingOffset(FVector Delta, double Lift, int32 Index)
{
    // Overlap horizontal travel and lift at both corners, with C2 stops.
    // Hold full clearance over the central part, even on a descending step.
    const double Travel=EaseUnit((Index-22.)/52.);
    const double Rise=EaseUnit(Index/32.), Fall=EaseUnit((Index-64.)/32.);
    return FVector(Delta.X*Travel,Delta.Y*Travel,
        (Lift+FMath::Min(0.,Delta.Z))*(Rise-Fall)+Delta.Z*Fall);
}

void DrainGaitRoutes()
{
    for (auto& Job : Routes) Job.Value.Task.Wait();
    for (auto& Task : RetiredRoutes) Task.Wait();
    Routes.Empty();
    RetiredRoutes.Empty();
}

void UBeholderGaitMathLibrary::ReleaseRoute(AActor* Driver)
{
    if (!IsInGameThread()) return;
    RetiredRoutes.RemoveAll([](const auto& Task) { return Task.IsCompleted(); });
    for (auto It = Routes.CreateIterator(); It; ++It)
        if (!It.Key().IsValid() || It.Key().Get() == Driver)
        {
            if (!It.Value().Task.IsCompleted()) RetiredRoutes.Add(It.Value().Task);
            It.RemoveCurrent();
        }
}

void UBeholderGaitMathLibrary::RouteSlice(AActor* Driver, const TArray<FVector>& Seed, const FTransform& Frame,
    FVector Delta, double Lift, bool Eased, double Limit, double Diameter, const TArray<FVector>& Accepted,
    int32 Index, int32& Status, double& Turn, TArray<FVector>& Pair, TArray<FVector>& Pose)
{
    Status = -1;
    Turn = 0;
    Pair.Reset();
    Pose.Reset();
    if (!IsInGameThread() || !IsValid(Driver) || Seed.Num()!=ChainSize || !Frame.IsValid() ||
        Delta.ContainsNaN() || Delta.Size()>64 || !(Lift>=0 && Lift<=12) ||
        !FMath::IsFinite(Limit) || Limit<=0 || !FMath::IsFinite(Diameter) || Diameter<=0) return;
    const int Slot=GaitBindings::IndexOf(Driver,"SocketIndex");
    const bool Curved=Eased && Slot>=0 && Slot<8 && !(Slot&1) && GaitBindings::Flag(Driver,"ClockOwned")
        && !GaitBindings::Flag(Driver,"Leg7ZRunning") && Driver->FindFunction("WalkingArcOffset");
    FRouteInput Input{Seed, Frame, Delta, Lift, Eased, Limit, Diameter, Curved};
    if (Index<1 || Index>Input.Count() || Accepted.Num()!=Index*ChainSize) return;
    for (const auto& P : Seed) if (P.ContainsNaN()) return;
    FRouteJob* Job = Routes.Find(Driver);
    if (!Job || !Job->Input.Matches(Input))
    {
        if (Index != 1 || Accepted != Seed) return;
        ReleaseRoute(Driver);
        if (Routes.Num()+RetiredRoutes.Num() >= 128) return;
        auto Task = UE::Tasks::Launch(UE_SOURCE_LOCATION, [Input]() { return BuildRoute(Input); });
        Routes.Add(Driver, FRouteJob{MoveTemp(Input), MoveTemp(Task)});
        Status = 0;
        return;
    }
    if (!Job->Task.IsCompleted()) { Status = 0; return; }
    const FRouteData& Data = Job->Task.GetResult();
    if (Data.Turns.Num()!=Input.Count()) return;
    const int32 Offset = (Index-1)*ChainSize;
    for (int32 K=0; K<ChainSize; ++K)
        if (Accepted[Offset+K] != Data.Points[Offset+K]) return;
    Turn = Data.Turns[Index-1];
    Pair.Append(Data.Points.GetData()+Offset, 2*ChainSize);
    Pose.Append(Data.Points.GetData()+Offset+ChainSize, ChainSize);
    Status = 1;
}

void UBeholderGaitMathLibrary::ReadGaitTransition(const TArray<FVector>& Route, int32 First, const FTransform& Frame,
    FVector StartOffset, FVector EndOffset, bool& Valid, TArray<FVector>& Pose, TArray<FVector>& Before, TArray<FVector>& After)
{
    Valid = false;
    Pose.Reset(); Before.Reset(); After.Reset();
    if (First<0 || First>=Route.Num()/ChainSize-1 || Route.Num()%ChainSize || !Frame.IsValid() ||
        StartOffset.ContainsNaN() || EndOffset.ContainsNaN()) return;
    for (int32 K=0; K<ChainSize; ++K)
    {
        const int32 I = First*ChainSize+K;
        const FVector A = Route[I], B = Route[I+ChainSize];
        if (A.ContainsNaN() || B.ContainsNaN()) return;
        Pose.Add(B);
        Before.Add(Frame.TransformPosition(A)+StartOffset);
        After.Add(Frame.TransformPosition(B)+EndOffset);
    }
    Valid = true;
}

void UBeholderGaitMathLibrary::PackGaitPeers(const TArray<FVector>& Peers, int32 Slot,
    const TArray<FVector>& FromPoints, const TArray<FVector>& ToPoints,
    bool& Valid, TArray<FVector>& Before, TArray<FVector>& After)
{
    Valid = false;
    Before.Reset(); After.Reset();
    if (Peers.Num()!=8*ChainSize || Slot<0 || Slot>=8 || FromPoints.Num()!=ChainSize || ToPoints.Num()!=ChainSize) return;
    Before = Peers;
    After = Peers;
    for (int32 K=0; K<ChainSize; ++K)
    {
        Before[Slot*ChainSize+K] = FromPoints[K];
        After[Slot*ChainSize+K] = ToPoints[K];
    }
    Valid = true;
}
