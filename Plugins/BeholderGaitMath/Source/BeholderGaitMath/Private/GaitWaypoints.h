#pragma once

#include "CoreMinimal.h"

namespace GaitSurface
{
// A waypoint represents the body centre AND the supporting face. Two
// poses at the same location can require an entire corner transfer.
struct FWaypoint
{
    FVector Point,Normal;
    // Ground detour: retain the stance used to admit the corridor.
    // Zero for face transfers and routes without a prescribed footprint.
    double HalfSpan=0.;
    // Tangent and curvature at the end of a ground stride. A straight
    // has zero curvature, an unsmoothed corner requires a full stop.
    FVector Tangent=FVector::ZeroVector;
    double Curvature=0.;
    double TargetSpan=0.;
    bool OpenExit=false;
};

template<class CanStand,class CanCross>
void RoundGroundPath(FVector Origin,double Width,TArray<FWaypoint>& Path,
    CanStand Stand,CanCross Cross,double MaxCut=134.,double Stride=0.);

// Поиск на горизонтали между окнами движения. Узел — место для корпуса
// и всех четырёх треног. В очереди остаются только координаты и цены:
// ни один результат зондирования не передаётся исполнителю как захват.
struct FGroundSearch
{
    struct FNode
    {
        FIntPoint Cell;
        int Parent;
        double Cost;
        bool Closed=false;
    };
    struct FOpen
    {
        int Id;
        double Cost,Estimate;
        bool operator<(const FOpen& B) const
        {
            if (Estimate!=B.Estimate) return Estimate<B.Estimate;
            return Cost!=B.Cost ? Cost>B.Cost : Id<B.Id;
        }
    };
    TArray<FNode> Nodes;
    TArray<FOpen> Queue;
    TMap<FIntPoint,int> Index;
    TArray<FWaypoint> Route,Grid;
    FVector Start,Goal;
    FTransform Pose,Intent;
    TWeakObjectPtr<AActor> Owner,Target;
    uint32 Revision;
    int Serial,Visited=0,Slices=0,Retry=0,Check=INDEX_NONE;
    double Width=80.,PeakMs=0.,Cut=0.,Stride=0.;
    bool More=true;

    void Restart()
    {
        Index.Reset();
        Nodes.Reset();
        Queue.Reset();
        Route.Reset();
        Grid.Reset();
        Cut=0.;
        Check=INDEX_NONE;
        Index.Add(FIntPoint::ZeroValue,0);
        Nodes.Add({FIntPoint::ZeroValue,INDEX_NONE,0.});
        Queue.HeapPush(FOpen{0,0.,(Goal-Start).Size()});
    }

    // Сначала только геометрия. Проверять все новые хорды и площади
    // треног тем же бюджетом, что и поиск. Не раскрывать стойку до
    // проверки всего остатка пути до выхода.
    void Sketch(double Trim)
    {
        Cut=Trim;
        Route=Grid;
        if (Cut>0.)
        {
            auto Defer=[](FVector,FVector){return true;};
            RoundGroundPath(Start,Width,Route,Defer,Defer,Cut,Stride);
        }
        Check=Route.Num()-1;
    }

    template<class CanStand,class CanCross,class CanOpen>
    bool Advance(CanStand Stand,CanCross Cross,CanOpen Open,double Until)
    {
        constexpr double Step=40.;
        auto Point=[&](FIntPoint C){return Start+FVector(C.X*Step,C.Y*Step,0.);};
        const auto Up=FVector::UpVector;
        ++Slices;
        // Ограничены и число обращений к миру, и время. Из одной клетки
        // выходы проверяются вместе. Удалять старые цены тоже порциями.
        for (int Work=0;Work<32 && (!Work || FPlatformTime::Seconds()<Until);++Work)
        {
            if (Check>=0)
            {
                // Пока искали дальний конец, проход или пол могли измениться.
                const FVector A=Check+1==Route.Num() ? Start : Route[Check+1].Point;
                const FVector B=Route[Check].Point;
                if (!Cross(A,B) || !Stand(B,Up))
                {
                    if (Cut>0.)
                    {
                        // Перед уменьшением радиуса проверить тот же поворот
                        // с более короткими хордами в тесном проходе.
                        if (Stride>48.) { Stride=0.; Sketch(Cut); }
                        else Sketch(Cut>=48. ? Cut*.5 : 0.);
                        return false;
                    }
                    if (++Retry>2) { More=false; return false; }
                    UE_LOG(LogTemp,Display,TEXT("Ground survey invalidated at %s"),*B.ToString());
                    Restart();
                    return false;
                }
                // Даже от ширины 64 до 105 см хватает четырёх обычных
                // циклов. Не добавлять перестановок ради расширения.
                if (Check<4) Route[Check].OpenExit=Open(A,B);
                if (--Check<0)
                {
                    int Free=0;
                    while (Free<Route.Num() && Route[Free].OpenExit) ++Free;
                    for (int I=0;I<Free;++I)
                        Route[I].TargetSpan=FMath::Min(105.,Width+12.*(Free-I));
                    More=false;
                    return true;
                }
                continue;
            }
            if (Queue.IsEmpty() || Nodes.Num()>=8192)
            {
                if (Width>64.) { Width=64.; Restart(); return false; }
                More=false;
                return false;
            }
            FOpen Best;
            Queue.HeapPop(Best,EAllowShrinking::No);
            if (Nodes[Best.Id].Closed || Nodes[Best.Id].Cost!=Best.Cost) continue;
            Nodes[Best.Id].Closed=true;
            ++Visited;
            const auto Here=Nodes[Best.Id];
            const FVector A=Point(Here.Cell);
            const double Distance=(Goal-A).Size();
            if (Distance<=Step*1.5 && (Distance<.01 || (Cross(A,Goal) && Stand(Goal,Up))))
            {
                if (Distance>=.01) Grid.Add({Goal,Up,Width});
                for (int I=Best.Id;I>0;I=Nodes[I].Parent)
                    Grid.Add({Point(Nodes[I].Cell),Up,Width});
                Sketch(Grid.Num()<=256 ? 112. : 0.);
                UE_LOG(LogTemp,Verbose,TEXT("Ground survey candidate %d cells, %d expanded"),Grid.Num(),Visited);
                return false;
            }
            for (FIntPoint Dir:{FIntPoint(1,0),FIntPoint(-1,0),FIntPoint(0,1),FIntPoint(0,-1)})
            {
                if (Nodes.Num()>=8192) break;
                const auto Cell=Here.Cell+Dir;
                const double Cost=Here.Cost+Step+
                    (Here.Parent>=0 && Here.Cell-Nodes[Here.Parent].Cell!=Dir ? 8. : 0.);
                const int* Known=Index.Find(Cell);
                if (Known && (Nodes[*Known].Closed || Nodes[*Known].Cost<=Cost)) continue;
                const FVector B=Point(Cell);
                if (!Cross(A,B) || !Stand(B,Up)) continue;
                const int Id=Known ? *Known : Nodes.Num();
                if (Known) Nodes[Id]={Cell,Best.Id,Cost};
                else
                {
                    Index.Add(Cell,Id);
                    Nodes.Add({Cell,Best.Id,Cost});
                }
                Queue.HeapPush(FOpen{Id,Cost,Cost+(Goal-B).Size()});
            }
        }
        return false;
    }
};

// The search grid establishes clearance, not cadence. Replace collinear
// cells with runs and trim adjacent runs by the same tangent distance.
// Admit only arcs whose sampled footprints AND swept chords fit.
template<class CanStand,class CanCross>
void RoundGroundPath(FVector Origin,double Width,TArray<FWaypoint>& Path,
    CanStand Stand,CanCross Cross,double MaxCut,double Stride)
{
    const FVector Up=FVector::UpVector;
    TArray<FVector> Corners={Origin};
    for (int I=Path.Num()-1;I>=0;--I)
    {
        const FVector P=Path[I].Point;
        if (Corners.Num()>1 && ((P-Corners.Last()).GetSafeNormal()|
            (Corners.Last()-Corners.Last(1)).GetSafeNormal())>.99999) Corners.Pop();
        Corners.Add(P);
    }
    if (Corners.Num()<2) return;
    // Where space permits, return to the travel line *before* the local
    // exit. This leaves a straight for acceleration instead of a final kink.
    const FVector Forward=(Corners.Last()-Origin).GetSafeNormal2D();
    if (Corners.Num()>=5 && !Forward.IsZero())
    {
        const int N=Corners.Num();
        const int Top=(Corners.Last()-Corners.Last(1)).Size()<75. ? N-3 : N-2;
        const FVector A=Corners[Top-1],B=Corners[Top];
        if (((B-A).GetSafeNormal()|Forward)>.99)
        {
            for (double Lead:{144.,112.,80.})
            {
                const FVector Return=Corners.Last()-Forward*Lead;
                const FVector Turn=B-Forward*((B-Return)|Forward);
                if (((Turn-A)|Forward)<80. || !Cross(A,Turn) || !Cross(Turn,Return) ||
                    !Cross(Return,Corners.Last()) || !Stand(Turn,Up) || !Stand(Return,Up)) continue;
                const FVector End=Corners.Last();
                Corners.SetNum(Top);
                Corners.Add(Turn);
                Corners.Add(Return);
                Corners.Add(End);
                break;
            }
        }
    }
    TArray<FWaypoint> Curve;
    FVector Here=Origin;
    auto Append=[&](const FWaypoint& W)
    {
        if (!Cross(Here,W.Point) || !Stand(W.Point,Up)) return false;
        Curve.Add(W);
        Here=W.Point;
        return true;
    };
    auto Run=[&](FVector To,FVector Tangent,double Curvature,double Step)
    {
        const FVector From=Here;
        const double Length=(To-From).Size();
        const int Count=FMath::CeilToInt(Length/FMath::Max(48.,Step));
        for (int J=1;J<=Count;++J)
            if (!Append({FMath::Lerp(From,To,double(J)/Count),Up,Width,Tangent,J==Count ? Curvature : 0.}))
                return false;
        return true;
    };
    for (int I=1;I+1<Corners.Num();++I)
    {
        const FVector P=Corners[I],A=P-Corners[I-1],B=Corners[I+1]-P;
        const FVector In=A.GetSafeNormal(),Out=B.GetSafeNormal();
        const double Angle=FMath::Acos(In|Out);
        const FVector Axis=(In^Out).GetSafeNormal();
        const double Trim=FMath::Min3(MaxCut,A.Size()*(I==1 ? .75 : .46),
            B.Size()*(I+2==Corners.Num() ? .72 : .46));
        bool Rounded=false;
        if (!Axis.IsZero() && Angle>.01 && Angle<2.95)
        for (double Cut=Trim;!Rounded && Cut>=17.;Cut*=.73)
        for (double Step=Stride;;Step=0.)
        {
            const double Radius=Cut/FMath::Tan(Angle*.5);
            const FVector Start=P-In*Cut,Radial=(In^Axis)*Radius;
            const int Count=FMath::Max(FMath::CeilToInt(Angle/(Step>48. ? .8 : .55)),
                FMath::CeilToInt(Angle*Radius/FMath::Max(42.,Step)));
            const int Saved=Curve.Num();
            const FVector Original=Here;
            bool Fits=Run(Start,In,1./Radius,Step);
            for (int J=1;Fits && J<=Count;++J)
            {
                const FQuat Q(Axis,Angle*J/Count);
                const FVector Point=J==Count ? P+Out*Cut : Start-Radial+Q.RotateVector(Radial);
                Fits=Append({Point,Up,Width,Q.RotateVector(In),1./Radius});
            }
            if (Fits) { Rounded=true; break; }
            Curve.SetNum(Saved,EAllowShrinking::No);
            Here=Original;
            if (Step<=48.) break;
        }
        if (!Rounded && !Run(P,Out,BIG_NUMBER,Stride)) return;
    }
    if (!Run(Corners.Last(),(Corners.Last()-Here).GetSafeNormal(),0.,Stride)) return;
    Path.Reset();
    for (int I=Curve.Num()-1;I>=0;--I) Path.Add(Curve[I]);
}

template<class CanStand,class CanCross>
bool SearchFaces(FWaypoint Start,FVector Target,FVector FinishNormal,bool GroundOnly,
    CanStand Stand,CanCross Cross,TArray<FWaypoint>& Path,TConstArrayView<FVector> Faces={},
    bool AllowPartial=false)
{
    constexpr double Cell=40.;
    const FVector Axes[]={FVector::UpVector,FVector::ForwardVector,-FVector::ForwardVector,
        FVector::RightVector,-FVector::RightVector,-FVector::UpVector};
    struct FNode
    {
        FWaypoint Pose;
        int Parent;
        double Cost,Estimate;
        bool Closed=false;
    };
    TArray<FNode> Nodes;
    Nodes.Add({Start,-1,0.,(Start.Point-Target).Size()});
    for (int Expansion=0;Expansion<384;++Expansion)
    {
        int Best=-1;
        for (int I=0;I<Nodes.Num();++I)
            if (!Nodes[I].Closed && (Best<0 || Nodes[I].Estimate<Nodes[Best].Estimate)) Best=I;
        if (Best<0) break;
        Nodes[Best].Closed=true;
        const FNode Here=Nodes[Best];
        const auto& A=Here.Pose;
        const FVector Delta=Target-A.Point;
        if (Delta.Size()<.01 && (FinishNormal.IsZero() || (A.Normal|FinishNormal)>.999))
        {
            for (int I=Best;I>0;I=Nodes[I].Parent) Path.Add(Nodes[I].Pose);
            return !Path.IsEmpty(); // reverse order for popping at arrival
        }
        auto Visit=[&](FVector P,FVector N,double Price)
        {
            // Equal Manhattan paths otherwise alternate axes at every
            // cell on the return leg. Prefer a few deliberate turns.
            if (GroundOnly && Here.Parent>=0)
            {
                const FVector Incoming=(A.Point-Nodes[Here.Parent].Pose.Point).GetSafeNormal();
                if ((Incoming|(P-A.Point).GetSafeNormal())<.99) Price+=8.;
            }
            const double Cost=Here.Cost+Price;
            const int Id=Nodes.IndexOfByPredicate([&](const FNode& B){
                return B.Pose.Point.Equals(P,.01) && (B.Pose.Normal|N)>.999;
            });
            if (Id>=0 && (Nodes[Id].Closed || Nodes[Id].Cost<=Cost)) return;
            if (!Cross(A.Point,P) || !Stand(P,N)) return;
            const FNode New{{P,N},Best,Cost,Cost+(P-Target).Size()};
            if (Id>=0) Nodes[Id]=New;
            else Nodes.Add(New);
        };
        if (Delta.Size()<=Cell*1.75 && Delta.Size()>.01) Visit(Target,A.Normal,Delta.Size());
        for (const FVector& Axis:Axes)
        {
            if (FMath::Abs(Axis|A.Normal)<.01)
                Visit(A.Point+Axis*Cell,A.Normal,Cell);
            if (!GroundOnly && FMath::Abs(Axis|A.Normal)<.999)
                Visit(A.Point,Axis,65.);
        }
        if (!GroundOnly)
        {
            for (const FVector& N:Faces)
                if (FMath::Abs(N|A.Normal)<.999) Visit(A.Point,N,65.);
            // A rotated wall may have no horizontal tangent in the
            // cardinal lattice. Follow its own tangent basis instead.
            if (A.Normal.GetAbsMax()<.999)
            {
                FVector U,V;
                A.Normal.FindBestAxisVectors(U,V);
                for (const FVector& Axis:{U,-U,V,-V})
                    Visit(A.Point+Axis*Cell,A.Normal,Cell);
            }
        }
        if (!GroundOnly && !FinishNormal.IsZero() && FMath::Abs(FinishNormal|A.Normal)<.999)
            Visit(A.Point,FinishNormal,65.);
    }
    // A far-away goal can lie beyond this floor. Keep a verified frontier
    // stance, never an untested edge to the obstructed end of the window.
    if (GroundOnly && AllowPartial)
    {
        int Best=0;
        double Score=(Target-Start.Point).Size()-Cell+.01;
        for (int I=1;I<Nodes.Num();++I)
        {
            const auto& Node=Nodes[I];
            const double Distance=(Target-Node.Pose.Point).Size();
            if (Node.Closed && Distance<Score)
            {
                Best=I;
                Score=Distance;
            }
        }
        for (int I=Best;I>0;I=Nodes[I].Parent) Path.Add(Nodes[I].Pose);
        return Best>0;
    }
    return false;
}
}
