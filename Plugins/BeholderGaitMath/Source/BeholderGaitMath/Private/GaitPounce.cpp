#include "GaitPounce.h"
#include "PounceFit.h"
#include <algorithm>
#include <cmath>
#include <vector>

namespace GaitPounce
{
// Вокруг оси Z смещение центра группы относительно шара не меняет J.
static FVector Spin(FVector L,FVector Z)
{
    constexpr double Polar=Inertia+8.*HeadMass*R*R;
    return L/Moment+Z*((Z|L)*(1./Polar-1./Moment));
}

FVector FPose::Omega() const { return Spin(L,Q.GetAxisZ()); }

void FPose::SetVelocity(FVector Ball,FVector W)
{
    const auto Z=Q.GetAxisZ();
    V=Ball+(W^Bias());
    L=W*Moment+Z*((Z|W)*Group*Offset*Offset);
}

FVector FInterval::Angular(const FPose& S,double U) const
{
    // d(J⁻¹ L)/dt, включая перенос главной оси четырёх верхних масс.
    const auto Z=S.Q.GetAxisZ(),W=S.Omega();
    return Spin(Torque(U)-(W^S.L),Z);
}

// Условие одновременного подхвата: скорость удлинения каждой последней
// опоры после импульсов всех остальных. Действие и противодействие вдоль
// хорды сохраняют и поступательный, и угловой импульс системы.
void FInterval::Catch(int Released)
{
    if (!Released) return;
    auto& S=Start;
    FVector Axis[4],Line[4],Lever[4];
    double Matrix[4][5]{};
    for (int K=0;K<4;++K)
    {
        Axis[K]=S.Span(K).GetSafeNormal();
        Line[K]=S.Span(K)-FVector::UpVector*Wrist;
        Lever[K]=(S.Socket(K)-S.G)^Axis[K];
    }
    for (int I=0;I<4;++I)
    {
        Matrix[I][I]=1.;
        if (!(Released&(1<<I))) continue;
        const FVector A=S.Socket(I)-S.G;
        Matrix[I][4]=1.035*(Line[I]|(S.V+(S.Omega()^A)-S.Speed[I]));
        for (int K=0;K<4;++K)
            Matrix[I][K]=Line[I]|(Axis[K]*(1./Group+(K==I ? 1./HeadMass : 0.))+
                (Spin(Lever[K],S.Q.GetAxisZ())^A));
    }
    for (int I=0;I<4;++I)
        for (int K=0;K<4;++K)
            if (K!=I)
            {
                const double Ratio=Matrix[K][I]/Matrix[I][I];
                for (int J=I;J<=4;++J) Matrix[K][J]-=Ratio*Matrix[I][J];
            }
    const auto Energy=[&]()
    {
        double E=Group*S.V.SizeSquared()+(S.L|S.Omega());
        for (auto V:S.Speed) E+=HeadMass*V.SizeSquared();
        return .5*E;
    };
    const double Before=Energy();
    for (int K=0;K<4;++K)
    {
        Impulse[K]=Matrix[K][4]/Matrix[K][K];
        S.V-=Axis[K]*(Impulse[K]/Group);
        S.L-=Lever[K]*Impulse[K];
        S.Speed[K]+=Axis[K]*(Impulse[K]/HeadMass);
        Work.Caught+=Impulse[K];
    }
    Work.Lost+=Before-Energy();
}

FVector FInterval::SupportMoment(const FPose& Pose,int K,FVector Force) const
{
    const auto Socket=Pose.Socket(K);
    auto M=(Socket-Pose.G)^Force;
    if (UnloadWrist)
    {
        // В конце разгрузки остаток веса кисти несёт сама лапа.
        // Без этого при нулевой сумме реакций ещё оставалась бы пара
        // сил на когтях. В пределе берём момент свободного навершия.
        const auto WeightForce=FVector::UpVector*HeadWeight;
        const double Free=std::max(0.,1.-(Force+WeightForce).SizeSquared()/(HeadWeight*HeadWeight));
        M+=((Pose.Hand[K]-Socket)^Force)*Free;
    }
    return M;
}

void FInterval::Load(const FPose& End)
{
    Accel=-FVector::UpVector*Gravity;
    FirstMoment=LastMoment=Jerk=FVector::ZeroVector;
    for (int K=0;K<4;++K)
    {
        Push[K]=FVector::ZeroVector;
        if (Held(K))
        {
            const auto& S=Spring[K];
            const auto A=Start.Span(K),B=End.Span(K);
            const double L=A.Size(),M=B.Size(),V=FMath::Max(0.,(L-M)/Dt);
            const double X=S.Stroke(L)+S.Stroke(M);
            const double Press=.5*S.K*X*X/(FMath::Abs(S.Rest-L)+FMath::Abs(S.Rest-M)+1.e-12);
            const double Damping=S.C*V*V*V/(V*V+.04);
            Dissipated+=Damping*V*Dt;
            Returned+=.5*FMath::Max(0.,S.Stored(L)-S.Stored(M));
            Push[K]=(A+B)*((Press+Damping)/(L+M));
            FirstMoment+=SupportMoment(Start,K,Drive[K]+Push[K]);
            LastMoment+=SupportMoment(End,K,Drive[K]+Change[K]+Push[K]);
        }
        Accel+=(Drive[K]+Push[K])/Group;
        Jerk+=Change[K]/Group;
    }
}

FVector FInterval::Torque(double U) const
{
    auto Sum=FirstMoment+(LastMoment-FirstMoment)*U;
    const double T=Dt*U;
    for (int K=0;K<4;++K)
        if (!Held(K))
        {
            // Для свободной кисти момент берётся до её центра. Вместе
            // с отдачей это устраняет момент от пары внутренних сил.
            const auto A=-Drive[K]/HeadMass-FVector::UpVector*Gravity-Accel;
            const auto B=-Change[K]/HeadMass-Jerk;
            const auto Lever=Start.Hand[K]-Start.G+(Start.Speed[K]-Start.V)*T+(A+B*(U/3.))*(T*T*.5);
            Sum+=Lever^(Drive[K]+Change[K]*U);
        }
    return Sum;
}

FPose FInterval::At(double U) const
{
    const double T=Dt*U;
    FPose S=Start;
    auto Ramp=[&](FVector& P,FVector& V,FVector A,FVector B)
    {
        P+=V*T+(A+B*(U/3.))*(T*T*.5);
        V+=(A+B*(U*.5))*T;
    };
    Ramp(S.G,S.V,Accel,Jerk);
    for (int K=0;K<4;++K)
        if (!Held(K)) Ramp(S.Hand[K],S.Speed[K],-Drive[K]/HeadMass-FVector::UpVector*Gravity,-Change[K]/HeadMass);
    // Точная квадратура момента четвёртой степени. Для поворота берём
    // тензор на середине дуги, пересчитав его ось по первому приближению.
    constexpr double D=.38729833462074169;
    const auto A=Torque(U*(.5-D))*5./18.,B=Torque(.5*U)*4./9.,C=Torque(U*(.5+D))*5./18.;
    const auto Mean=S.L+(A*(.5+D)+B*.5+C*(.5-D))*T;
    const auto Z=S.Q.GetAxisZ();
    const auto Mid=FQuat::MakeFromRotationVector(Spin(Mean,Z)*(.5*T)).RotateVector(Z);
    S.Q=(FQuat::MakeFromRotationVector(Spin(Mean,Mid)*T)*S.Q).GetNormalized();
    S.L+=(A+B+C)*T;
    return S;
}

FWork FInterval::Ledger(const FPose& Pose,double U) const
{
    FWork Out=Work;
    Out.Stored=Out.Compression=0.;
    double Retained=0.;
    for (int K=0;K<4;++K)
    {
        const double L=Pose.Span(K).Size();
        Retained+=.5*Spring[K].Stored(Start.Span(K).Size());
        Out.Stored+=.5*Spring[K].Stored(L);
        Out.Compression=FMath::Max(Out.Compression,Spring[K].Stroke(L));
    }
    Out.Lost+=Work.Stored-Retained+U*Dissipated;
    Out.Returned+=U*Returned;
    if (!Mask) Out.StrokePeak=0.;
    else if (U>=1.) Out.StrokePeak=FMath::Max(Out.StrokePeak,Out.Stored);
    return Out;
}

namespace
{
struct FCruisePhase { int Count; double Dt; int Mask; };
#include "GaitCruiseDrive.inl"
}

// Длинная серия чувствительна к рассогласованию пружин уже на втором
// приёме. Для начальной линеаризации интегрируем тягу с оценкой суммарной
// нагрузки. В самом решении Step заново вычисляет подхват и каждую пружину
// из состояний двух соседних узлов, без доступа к этим оценкам.
bool FSeed::Cruise()
{
    static_assert(std::size(CruiseCatch)==MaxFlights);
    static_assert(std::size(CruiseSprings)==4*(MaxFlights+1));
    for (int J=0;J<=MaxFlights;++J)
        for (int K=0;K<4;++K) Laws[J][K]=CruiseSprings[J*4+K];
    Unload=.11;
    Nodes.Reserve(int(std::size(CruiseDrive))+1);
    Spatial.Reserve(int(std::size(CruiseDrive))+1);
    auto& Initial=Nodes.AddDefaulted_GetRef();
    Initial.Time=0.;
    FPose Body;
    Body.Q=FQuat::Identity;
    Body.G=FVector::UpVector*(GaitCat::Raised.Z+Offset);
    for (int K=0;K<4;++K)
    {
        Body.Hand[K]=GaitCat::Raised.Contact(K>=2,K%2 ? 1. : -1.);
        Body.Speed[K]=FVector::ZeroVector;
        Initial.Drive[K]=FVector::UpVector*(Group*Gravity*.25);
    }
    Spatial.Add(Body);
    auto Vector=[](const double* V){return FVector(V[0],V[1],V[2]);};
    int I=0,Load=0;
    for (const auto& Phase:CruiseTiming)
    {
        if (Phase.Mask==3) Arcs.Add({I,0,0,0});
        if (!Phase.Mask) Arcs.Last().Lift=I;
        if (Phase.Mask==12) Arcs.Last().Touch=I;
        if (Phase.Mask==15 && I) Arcs.Last().Land=I;
        for (int M=0;M<Phase.Count;++M,++I)
        {
            FInterval T;
            T.Dt=Phase.Dt;
            T.Mask=Phase.Mask;
            if (!T.Mask && !M)
                for (int K=0;K<2;++K)
                {
                    const auto J=Body.Span(K).GetSafeNormal()*CruiseCatch[Arcs.Num()-1][K];
                    Body.V-=J/Group;
                    Body.L-=(Body.Socket(K)-Body.G)^J;
                    Body.Speed[K]+=J/HeadMass;
                }
            T.Start=Body;
            auto& Next=Nodes.AddDefaulted_GetRef();
            Next.Time=Nodes[I].Time+T.Dt;
            for (int K=0;K<4;++K)
            {
                Next.Drive[K]=Vector(CruiseDrive[I]+3*K);
                T.Drive[K]=Nodes[I].Drive[K];
                T.Change[K]=Next.Drive[K]-T.Drive[K];
            }
            T.Load(Body);
            if (T.Mask)
            {
                const auto* Support=CruiseSupport[Load++];
                T.Accel+=Vector(Support)/Group;
                T.FirstMoment=Vector(Support+3);
                T.LastMoment=Vector(Support+6);
            }
            Body=T.At(1.);
            Spatial.Add(Body);
        }
    }
    return Arcs.Num()==MaxFlights && I==int(std::size(CruiseDrive)) &&
        Load==int(std::size(CruiseSupport)) && Body.V.Size()<.0001 && Body.Omega().Size()<.0001;
}

namespace
{
using FValues=std::vector<double>;
struct FContact
{
    int From=0,To=0,Parameters=0;
    bool LastPush=false;
    double Z=Height;
};

struct FKnot
{
    int First=0,End=0,Body=-1,Phase=0,Arc=0,Grip=-1;
    int Foot[4]{},Drive[4]{},Free[4]{};
    int Mask=0,Release=0,Arrival=0;
    double Dt=0.;
    std::vector<int> Variables;
};

static FVector Read(const FValues& X,int I) { return FVector(X[I],X[I+1],X[I+2]); }
static int Append(FValues& X,FVector V)
{
    X.insert(X.end(),{V.X,V.Y,V.Z});
    return int(X.size())-3;
}

struct FProblem
{
    const FRequest& Request;
    const FSeed& Seed;
    const int Count,Last;
    int Local=0,DurationIndex=0,LaunchIndex=0;
    int Transfer[MaxFlights]{},Bottom[MaxFlights]{};
    bool Carry=false;
    FContact Contact[MaxFlights+1][4];
    int Pair[4]{};
    double Side[4]{};
    FValues X;
    std::vector<FKnot> Nodes;
    FProblem(const FRequest& In,const FSeed& Guess):
        Request(In),Seed(Guess),Count(Guess.Arcs.Num()),Last(Guess.Nodes.Num()-1),Nodes(Last+1) {}

    FVector Along(int Arc) const { return Request.Course[Arc]; }
    FVector Across(int Arc) const { return FVector::UpVector^Along(Arc); }

    // Назначение по проекции гнезда. При равенстве боковых плеч пробуем
    // оба порядка. Маска интервала определяет, какие уравнения действуют
    // на каждую кисть, а не сколько лап принято считать передними.
    void Layout(int Pattern)
    {
        const auto Front=Request.Start.Q.UnrotateVector(Along(0));
        for (int K=0;K<4;++K)
        {
            const auto A=Arm(K);
            const FRole Role(K,Front,Pattern==2);
            Pair[K]=Role.Front;
            Side[K]=Role.Side;
            for (int J=0;J<=Count;++J)
            {
                auto& C=Contact[J][K];
                C.From=0;
                C.To=Last;
                if (!J) C.Z=Request.Start.Hand[K].Z;
                if (J)
                {
                    C.Z=Height+Request.Level(J);
                    const auto B=Seed.Arcs[J-1];
                    const double Rank=(Request.Start.Q.RotateVector(A)|Along(J-1));
                    C.From=Pair[K] ? B.Touch : B.Land;
                    if (Pattern==1 && !Pair[K] && Rank>-.265) C.From=B.Touch+(B.Land-B.Touch)/2;
                    if (Pattern==3 && !Pair[K] && Rank>-.265) C.From=B.Touch;
                }
                if (J<Count)
                {
                    const auto B=Seed.Arcs[J];
                    const double Rank=(Request.Start.Q.RotateVector(A)|Along(J));
                    C.To=Pair[K] ? B.Leave : B.Lift;
                    if (Pattern==1 && Pair[K] && Rank<.265) C.To=B.Leave+(B.Lift-B.Leave)/2;
                    if (Pattern==3 && Pair[K] && Rank<.265) C.To=B.Lift;
                    C.LastPush=C.To==B.Lift;
                }
            }
        }
    }

    void Setup(int Pattern,double HeightBias)
    {
        Layout(Pattern);
        Carry=Count>1 && HeightBias>0.;
        const bool Spatial=Seed.Spatial.Num()!=0;
        const auto Target=Seed.Center(Last);
        const double Length=Target.X;
        const auto Facing=Request.Start.Q;
        for (int J=1;J<Count;++J)
        {
            int& Slow=Transfer[J];
            Slow=Seed.Arcs[J-1].Land;
            for (int I=Slow+1;I<Seed.Arcs[J].Leave;++I)
                if (Seed.Travel(I).X<Seed.Travel(Slow).X) Slow=I;
            int& Low=Bottom[J];
            Low=Seed.Arcs[J-1].Land;
            while (Low<Seed.Arcs[J].Leave && Seed.Vertical(Low+1)<0.) ++Low;
        }
        for (int I=0;I<=Last;++I)
        {
            const auto& Base=Seed.Nodes[I];
            const auto& S=Base.Pose;
            auto& B=Nodes[I];
            while (B.Arc+1<Count && I>Seed.Arcs[B.Arc].Land) ++B.Arc;
            const auto A=Seed.Arcs[B.Arc];
            B.Phase=4*B.Arc+(I>A.Leave)+(I>A.Lift)+(I>A.Touch)+(I>A.Land);
            if (Pattern==1)
            {
                // Отдельные часы до и после каждого одиночного шага.
                const int Extra=4*Count+1+2*B.Arc;
                if (I>(A.Leave+A.Lift)/2 && I<=A.Lift) B.Phase=Extra;
                if (I>(A.Touch+A.Land)/2 && I<=A.Land) B.Phase=Extra+1;
            }
            B.Dt=I ? Base.Time-Seed.Nodes[I-1].Time : 0.;
            B.First=int(X.size());
            const double U=Seed.Center(I).X/Length;
            const auto Shift=(Request.Goal-Target)*U;
            if (I && I<Last)
            {
                const auto Twist=Spatial ? Turn(Seed.Spatial[I].Q,FQuat::Identity) : FVector(0.,S.Q,0.);
                B.Body=Append(X,(Spatial ? Seed.Spatial[I].G : S.G)+Shift);
                Append(X,(Spatial ? Seed.Spatial[I].V : S.V)*.2);
                Append(X,Twist+Turn(Request.Face,Facing)*U);
                Append(X,Spatial ? Seed.Spatial[I].L*(.2/Moment) : FVector(0.,S.W*.2,0.));
            }
            for (int K=0;K<4;++K)
            {
                const int P=Spatial ? K : Pair[K];
                int J=0;
                while (J<Count && I>Contact[J][K].To) ++J;
                B.Foot[K]=J;
                const auto& C=Contact[J][K];
                const bool Free=I<C.From;
                if (I>C.From) B.Mask|=1<<K;
                if (I==C.From) B.Arrival|=1<<K;
                if (C.LastPush && I==C.To) B.Release|=1<<K;
                B.Drive[K]=B.Free[K]=-1;
                if (I && I<Last && I!=C.From && (I!=C.To || C.LastPush))
                    B.Drive[K]=Append(X,Base.Drive[P]*.001);
                if (Free)
                {
                    auto H=(Spatial ? Seed.Spatial[I].Hand[K] : S.Hand[P])+Shift;
                    if (!Spatial) H.Y+=S.Hand[P].Y*(Side[K]-1.);
                    B.Free[K]=Append(X,H);
                    Append(X,(Spatial ? Seed.Spatial[I].Speed[K] : S.Speed[P])*.1);
                }
            }
            if (B.Mask)
            {
                B.Grip=int(X.size());
                X.resize(X.size()+5);
            }
            B.End=int(X.size());
        }
        Local=DurationIndex=int(X.size());
        for (int P=0;P<=4*Count;++P)
            X.push_back((P%4)==2 ? 1.+HeightBias : 1.);
        if (Pattern==1) X.insert(X.end(),2*Count,1.);
        LaunchIndex=int(X.size());
        for (const auto& A:Seed.Arcs)
        {
            X.insert(X.end(),{Seed.Travel(A.Lift).X,Seed.Center(A.Lift).X*(Spatial ? Request.Goal.X/Length : 1.)});
        }
        for (int J=0;J<=Count;++J)
            for (int K=0;K<4;++K)
            {
                auto& C=Contact[J][K];
                C.Parameters=int(X.size());
                const int P=Spatial ? K : Pair[K];
                auto Hand=Spatial ? Seed.Spatial[C.From].Hand[K] : Seed.Nodes[C.From].Pose.Hand[P];
                if (!Spatial) Hand.Y*=Side[K];
                Hand+=(Request.Goal-Target)*(Seed.Center(C.From).X/Length);
                if (!J) Hand=Request.Start.Hand[K];
                const auto Law=Seed.Laws[J][P];
                X.insert(X.end(),{Hand.X,Hand.Y,Law.Rest,Law.K*.00005,Law.C*.001});
            }
        for (int I=1;I<=Last;++I)
        {
            auto& B=Nodes[I];
            auto& Indices=B.Variables;
            for (int J=Nodes[I-1].First;J<B.End;++J) Indices.push_back(J);
            Indices.push_back(DurationIndex+B.Phase);
            if (B.Arc && I==Bottom[B.Arc])
            {
                Indices.push_back(DurationIndex+B.Phase-1);
                if (Pattern==1) Indices.push_back(DurationIndex+4*Count+2*B.Arc);
            }
            // Скорость предыдущего отрыва нужна только на приёме и
            // следующем толчке. Ширина Якобиана не зависит от длины серии.
            for (int J=2*std::max(0,B.Arc-1);J<2*(B.Arc+1);++J) Indices.push_back(LaunchIndex+J);
            for (int K=0;K<4;++K)
                for (int J=Nodes[I-1].Foot[K];J<=B.Foot[K];++J)
                {
                    const auto& C=Contact[J][K];
                    if (I<C.From || I-1>C.To) continue;
                    for (int D=J ? 0 : 2;D<5;++D) Indices.push_back(C.Parameters+D);
                }
            std::sort(Indices.begin(),Indices.end());
            if (B.Mask)
            {
                FInterval T;
                T.Start=Pose(X,I-1);
                Step(X,I,Pose(X,I),T);
                FResidual Init;
                Grip(X,I,T,Init);
                for (int K=0;K<5;++K) X[B.Grip+K]-=Init.Values[K];
            }
        }
    }

    FPose Pose(const FValues& Values,int I) const
    {
        if (I==0) return Request.Start;
        const auto& B=Nodes[I];
        FPose S;
        if (I==Last)
        {
            S.Q=Request.Face;
            S.G=Request.Goal+S.Bias();
            S.V=Along(Count-1)*Request.ExitSpeed;
            S.L=FVector::ZeroVector;
        }
        else
        {
            S.G=Read(Values,B.Body);
            S.V=Read(Values,B.Body+3)*5.;
            S.Q=FQuat::MakeFromRotationVector(Read(Values,B.Body+6))*Request.Start.Q;
            S.L=Read(Values,B.Body+9)*(5.*Moment);
        }
        for (int K=0;K<4;++K)
        {
            const auto& C=Contact[B.Foot[K]][K];
            const int D=C.Parameters;
            const int J=B.Free[K];
            S.Hand[K]=J>=0 ? Read(Values,J) : FVector(Values[D],Values[D+1],C.Z);
            S.Speed[K]=J>=0 ? Read(Values,J+3)*10. : FVector::ZeroVector;
        }
        return S;
    }

    FVector Force(const FValues& Values,int I,int K) const
    {
        if (!I) return Request.Drive[K];
        if (I==Last) return FVector::UpVector*(Group*Gravity*.25);
        const int D=Nodes[I].Drive[K];
        return D<0 ? -FVector::UpVector*HeadWeight : Read(Values,D)*1000.;
    }

    void Step(const FValues& Values,int I,const FPose& End,FInterval& Out) const
    {
        const auto& B=Nodes[I];
        Out.Dt=B.Dt*Values[DurationIndex+B.Phase];
        Out.Mask=B.Mask;
        if (!B.Mask && Nodes[I-1].Release) Out.Catch(Nodes[I-1].Release);
        for (int K=0;K<4;++K)
        {
            Out.Drive[K]=Force(Values,I-1,K);
            Out.Change[K]=Force(Values,I,K)-Out.Drive[K];
            if (!Out.Held(K)) continue;
            const auto& C=Contact[B.Foot[K]][K];
            const int D=C.Parameters;
            const double Left=double(C.To-I)/(C.To-C.From);
            const double Scale=I==C.To ? 0. : C.LastPush ? 1. : FMath::Min(1.,FMath::Square(Left/Seed.Unload));
            Out.Spring[K]={Values[D+2],Values[D+3]*20000.*Scale,Values[D+4]*1000.*Scale};
        }
        Out.Load(End);
    }

    // Импульсы по ходу, кН·с. Отдельный счётчик с момента последнего
    // перехода торможение/разгон, а не с начала всей серии. Состояние
    // локальное: два соседних узла и один закон контакта.
    void Grip(const FValues& Values,int I,const FInterval& T,FResidual& E) const
    {
        const auto& B=Nodes[I];
        const auto& A=Seed.Arcs[B.Arc];
        const bool Receive=I>A.Touch;
        const bool Brake=Receive || I<=Transfer[B.Arc];
        const int Arc=B.Arc-(!Receive && Brake);
        const bool Finish=Brake ? (Arc+1==Count ? I==Last : I==Transfer[Arc+1]) : I==A.Lift;
        const auto Axis=Along(Arc)*(Brake ? -1. : 1.);
        const int Prev=I==Transfer[B.Arc]+1 ? -1 : Nodes[I-1].Grip;
        double Total=0.,Shared=0.,Lead=0.,Other=0.;
        double Best=-1.;
        int Main=0;
        for (int K=0;K<4;++K)
        {
            const double J=(T.Reaction(K,.5)|Axis)*(.001*T.Dt);
            const double Gain=Values[B.Grip+K];
            E.Equal(Gain-J-(Prev<0 ? 0. : Values[Prev+K]));
            if (B.Mask==15) Shared+=J;
            Total+=Gain;
            const double Rank=-(Request.Start.Q.RotateVector(Arm(K))|Axis);
            if (Rank>Best) { Main=K; Best=Rank; }
            if (Rank>0.) Lead+=Gain; else Other+=Gain;
        }
        const double Four=Values[B.Grip+4];
        E.Equal(Four-Shared-(Prev<0 ? 0. : Values[Prev+4]));
        if (!Finish) return;
        E.Below(.52*Total-Four);
        E.Below(.001+Four-Total);
        E.Below(.005+Other-Lead);
        if (Best>.365)
        {
            // Вдоль диагонали боковые лапы стабилизируют; крайняя лапа
            // получает наибольшую долю, отдельно от обеих боковых.
            for (int K=0;K<4;++K)
                if (K!=Main) E.Below(Values[B.Grip+K]+.065*Total-Values[B.Grip+Main]);
        }
        else E.Below((Count==1 ? .001 : Count>3 ? .002 : Carry ? .008 : .006)-Other);
    }

    void Equations(const FValues& Values,int I,FResidual& E) const
    {
        const auto& B=Nodes[I];
        const auto A=Seed.Arcs[B.Arc];
        const auto End=Pose(Values,I);
        FInterval T;
        T.Start=Pose(Values,I-1);
        Step(Values,I,End,T);
        const auto Predicted=T.At(1.);
        const auto Up=FVector::UpVector;
        auto Match=[&](FVector Error){ E.Equal(Error.X); E.Equal(Error.Y); E.Equal(Error.Z); };
        Match((Predicted.G-End.G)*4.);
        Match((Predicted.V-End.V)*.5);
        Match(Turn(Predicted.Q,End.Q)*2.);
        Match((Predicted.L-End.L)*(.25/Moment));
        const auto Course=Along(B.Arc);
        const int Launch=LaunchIndex+2*B.Arc;
        const auto Velocity=End.Velocity(),System=End.Travel();
        const double Duration=Values[DurationIndex+B.Phase];
        const bool Crossing=Request.LastAir>0. || Request.MinAir>3.01 || Request.Start.Center().Z<1.5;
        const bool Cruise=Count>3;
        E.Below(.76-Duration);
        E.Below(Duration-1.28);
        E.Below(End.Omega().Size()-Request.Limit+.08);
        E.Below(.65-End.Q.GetAxisZ().Z);
        const double Floor=Request.Level(B.Arc+(I>=A.Touch));
        E.Below(.655+Floor-End.Center().Z);
        if (Cruise && B.Mask) E.Below(.655+Floor-T.At(.5).Center().Z);
        if (I<Last)
        {
            E.Below(.0004-(Velocity|Course));
            E.Below(.0004-(System|Course));
            if (B.Arc==0 && I<=A.Lift && (Request.Start.V|Course)>.001)
            {
                // Не тратить скорость последнего шага на подготовку.
                // Средний коэффициент Безье ограничивает и просадку
                // между узлами при линейном изменении реакций.
                const double Entry=Request.Start.Travel()|Course;
                E.Below(Entry-(System|Course));
                E.Below(Entry-((T.At(.5).Travel()*2.-(T.Start.Travel()+System)*.5)|Course));
                E.Below(.95*(Request.Start.Velocity()|Course)-(Velocity|Course));
            }
            if (B.Mask)
            {
                const double Target=Seed.Vertical(I);
                E.Below(.0005-FMath::Sign(Target)*Velocity.Z);
                const double Initial=Seed.Vertical(I-1);
                if (Initial*Target>0.) E.Below(-FMath::Sign(Target)*T.At(.5).Velocity().Z);
            }
        }
        if ((Crossing || Cruise) && B.Mask)
        {
            // На длинном приёме возможен откат между двумя положительными
            // узловыми скоростями. Для центра масс берём средний коэффициент
            // квадратичной кривой Безье, для шара учитываем ещё вращение.
            const auto Middle=T.At(.5);
            // На краях нет запаса для барьерного метода: начинаем и
            // заканчиваем в покое. Экстремумы проверяем и там в Finish.
            if (I>1 && I<Last) E.Below(-((Middle.Travel()*2.-(T.Start.Travel()+System)*.5)|Course));
            E.Below(.0001-(Middle.Velocity()|Course));
            const double Z=Seed.Vertical(I);
            const double Prev=Seed.Vertical(I-1);
            if (I==1 || I==Last || Z*Prev>0.)
                E.Below(.00005-FMath::Sign(I==Last ? Prev : Z)*Middle.Velocity().Z);
        }
        if (B.Mask) Grip(Values,I,T,E);
        if (Request.ExitSpeed>0. && I>A.Touch)
        {
            // Не давать торможению пройти через остановку, чтобы затем
            // снова набрать скорость для первого шага.
            const auto Middle=T.At(.5).Travel()*2.-(T.Start.Travel()+System)*.5;
            E.Below(Request.ExitSpeed*Group/Mass-.00001-(Middle|Course));
            if (I<Last) E.Below(Request.ExitSpeed*Group/Mass-(System|Course));
        }
        if (InTransfer(I,B))
        {
            // Ограничиваем ускорение самой группы, а не скорость анимации.
            const double Ceiling=Carry || Cruise ? 80. : 75.;
            E.Below((T.Accel.Z+FMath::Max(T.Jerk.Z,0.)-Ceiling)*.01);
            if (I==Bottom[B.Arc])
            {
                const auto Prev=Seed.Arcs[B.Arc-1];
                double Wait=(Seed.Nodes[I].Time-Seed.Nodes[Prev.Land].Time)*Duration;
                for (int N=Prev.Touch+1;N<=Prev.Land;++N)
                    Wait+=Nodes[N].Dt*Values[DurationIndex+Nodes[N].Phase];
                E.Below((Cruise ? .182 : .19)-Wait);
            }
            // На приёме изменение модуля скорости задаёт проекция реакции
            // на текущую скорость. Поперечная составляющая меняет курс.
            const bool Braking=I>A.Touch || I<=Transfer[B.Arc];
            for (double U:{0.,1.})
            {
                auto V=U>0. ? System : T.Start.Travel();
                V.Z=0.;
                auto Reaction=FVector::ZeroVector;
                for (int K=0;K<4;++K) Reaction+=T.Reaction(K,U);
                E.Below((V|Reaction)*(Braking ? .0001 : -.0001));
            }
        }
        if (I==A.Lift)
        {
            E.Equal((System|Across(B.Arc))*.5);
            E.Equal(((System|Course)-Values[Launch])*.5);
            E.Equal((End.Center()|Course)-Values[Launch+1]);
            if (B.Arc) E.Below(Values[Launch-2]+(Cruise ? .11 : .12)-Values[Launch]);
            E.Below(.8-System.Z);
            E.Below(2.45-(System|Course));
        }
        // Поступательная скорость системы квадратична внутри интервала.
        // Нижняя оценка по трём коэффициентам Бернштейна сохраняется
        // между узлами, включая фазу на первых принявших вес кистях.
        const int In=I>A.Touch ? B.Arc : B.Arc-1;
        if (In>=0 && In+1<Count && B.Mask)
        {
            const double Threshold=(Cruise ? .865 : Carry ? .88 : .876)*Values[LaunchIndex+2*In];
            auto V=T.Start.Travel();
            for (int K=0;K<4;++K) V+=T.Reaction(K,0.)*(T.Dt*.5/Mass);
            E.Below(Threshold-(V|Along(In)));
            E.Below(Threshold-(System|Along(In)));
        }
        if (I==(A.Lift+A.Touch)/2) E.Below(Request.MinApex-End.Center().Z);
        auto Clearance=[&](FVector At,double Margin)
        {
            if (!Request.Ridges.Num()) return;
            double Shortfall=-1.;
            for (const auto& Ridge:Request.Ridges)
            {
                const double Gap=FMath::Max(0.,FMath::Max(Ridge.From-At.X,At.X-Ridge.To)-Margin);
                Shortfall=FMath::Max(Shortfall,Ridge.Top+Margin-At.Z-3.*Gap*Gap);
            }
            E.Below(Shortfall);
        };
        Clearance(End.Center(),.57);
        if (I==A.Touch)
        {
            E.Below(Velocity.Z+.2);
            E.Below(Values[Launch+1]+Request.Minimum(B.Arc,Count)+.002-(End.Center()|Course));
        }
        for (int K=0;K<4;++K)
        {
            const int J=B.Foot[K];
            const auto& C=Contact[J][K];
            const auto D=End.Span(K);
            const auto H=End.Hand[K]-End.Center();
            const auto F=Force(Values,I,K);
            const auto Prev=T.Drive[K];
            const double Length=(D-Up*Wrist).Size()+Wrist;
            const bool Release=(B.Release&(1<<K))!=0;
            if (!T.Held(K))
            {
                Match((Predicted.Hand[K]-End.Hand[K])*2.);
                Match((Predicted.Speed[K]-End.Speed[K])*.15);
                if (B.Free[K]>=0)
                {
                    Clearance(End.Hand[K],.19);
                    Clearance((End.Socket(K)+End.Hand[K])*.5,.12);
                    double Edge=std::min(I-Contact[J-1][K].To,C.From-I);
                    // В короткой фазе между захватами запас высоты растёт
                    // с кубом времени до контакта при ограниченной скорости тяги.
                    if (Cruise) Edge*=std::min(1.,T.Dt/.009);
                    // Задняя кисть начинает полёт ещё на высоте ближней
                    // плиты. Порог растёт только по мере переброса кисти.
                    const double U=std::clamp(double(I-A.Lift)/(A.Touch-A.Lift),0.,1.);
                    const double Deck=Request.Level(J-1)+(Request.Level(J)-Request.Level(J-1))*U*U*(3.-2.*U);
                    E.Below(Deck+Height+FMath::Min(.045,(Cruise ? .000007 : .000023)*Edge*Edge*Edge)-End.Hand[K].Z);
                }
                if (Nodes[I-1].Release&(1<<K)) E.Below((.1-T.Impulse[K])*.01);
            }
            else if (I==C.From+1)
            {
                const int P=C.Parameters;
                if (Request.Gaps.Num())
                {
                    if (J) E.Below(Request.Gaps[J-1].Landing+.15-End.Hand[K].X);
                    if (J<Count) E.Below(End.Hand[K].X+.15-Request.Gaps[J].Lip);
                }
                if (J==Count && Request.FarEdge>0.) E.Below(Request.FarEdge+.15-End.Hand[K].X);
                if (J<Count && Request.NearEdge>0.) E.Below(End.Hand[K].X+.15-Request.NearEdge);
                if (J==Count && Crossing)
                {
                    // В покое проекция центра должна лежать между парами.
                    const double Ahead=(End.Hand[K]-Request.Goal)|Course;
                    E.Below(.07+(Pair[K] ? -Ahead : Ahead));
                }
                E.Below(Values[P+2]-T.Start.Span(K).Size()+.000001);
                E.Below(-Values[P+2]);
                E.Below(-Values[P+3]);
                E.Below(-Values[P+4]);
                E.Below(Values[P+3]-4.);
                E.Below(Values[P+4]-4.);
            }
            if (T.Held(K))
            {
                E.Below(-T.Reaction(K,0.).Z*.001);
                E.Below(-T.Reaction(K,1.).Z*.001);
                E.Below((T.Reaction(K,0.).Size()-15000.)*.0002);
                E.Below((T.Reaction(K,1.).Size()-15000.)*.0002);
            }
            auto Capacity=[&](FVector Span,FVector Drive)
            {
                const double Mag=Drive.Size();
                const double Reach=(Span^Drive).Size()/FMath::Max(Mag,1.e-8);
                E.Below((Mag/(LegLimit*Request.Strength[K])+(Reach+.065)/2.5-1.)*
                    FMath::Min(1.,Mag*.01));
            };
            const auto Base=T.Start.Span(K);
            Capacity(D,F);
            Capacity((D+Base)*.5,(Prev+F)*.5);
            // При повороте тяги поперёк почти полностью вытянутой лапы
            // минимум запаса может попасть между двумя узлами и серединой.
            if (I>=A.Leave && I<=A.Touch)
            {
                const double Dot=Base|Prev,Change=(D|F)-Dot;
                const double U=std::abs(Change)<1.e-12 ? .5 : std::clamp(-Dot/Change,0.,1.);
                Capacity(Base+(D-Base)*U,Prev+(F-Prev)*U);
                for (double Part:{.25,.75}) Capacity(Base+(D-Base)*Part,Prev+(F-Prev)*Part);
                if (!T.Held(K))
                {
                    const auto Mid=T.At(.5).Span(K);
                    const double Half=(Mid-Up*Wrist).Size()+Wrist;
                    E.Below(Half-(I==A.Lift+1 ? 2.49999 : 2.497));
                    if (((Request.LastAir>0. && I==A.Lift+1) || Cruise) && !(Nodes[I-1].Release&(1<<K)))
                    {
                        // Подхват задних меняет скорость гнезда уже свободной
                        // кисти. По трём длинам оценить время максимума, затем
                        // проверить саму интегральную кривую, а не параболу.
                        const double Start=(Base-Up*Wrist).Size()+Wrist;
                        const double LastLength=(Predicted.Span(K)-Up*Wrist).Size()+Wrist;
                        const double Bend=2.*Half-Start-LastLength;
                        const double Peak=Bend>1.e-9 ? std::clamp(.5+.25*(LastLength-Start)/Bend,0.,1.) : .5;
                        E.Below((T.At(Peak).Span(K)-Up*Wrist).Size()+Wrist-2.4998);
                    }
                }
            }
            E.Below(((F-Prev).Size()-Request.Rate*.9975*T.Dt)*.001);
            E.Below(.649-H.Size());
            // На длинной серии кисти одной пары могут обменяться местами
            // даже с большим расстоянием между ними. Сохраняем их порядок
            // вдоль оси гнёзд. Полные проверки секций остаются в Validate.
            if (Cruise && (K&1))
                E.Below(.20-((End.Hand[K]-End.Hand[K-1])|End.Q.GetAxisY()));
            E.Below(.017+(End.Q.RotateVector(Arm(K))|D));
            if (Release) E.Equal(Length-2.499997);
            else E.Below(Length-(I==A.Lift+1 ? 2.4996 : 2.495));
            if (I==A.Leave) E.Below(.025-(D|Course));
            if (I==A.Land) E.Below(.025+(D|Course));
            for (int M=0;M<K;++M) E.Below(.23-(End.Hand[K]-End.Hand[M]).Size());
        }
    }

    bool InTransfer(int I,const FKnot& B) const
    {
        return B.Mask && (I>Seed.Arcs[B.Arc].Touch ? B.Arc+1<Count : B.Arc>0);
    }

    template<class T>
    static bool Fit(T& Model,FResult& Out)
    {
        const int Size=Model.Last;
        auto& Data=Model.X;
        auto Measure=[&](const FValues& Values)
        {
            FError Error;
            for (int I=1;I<=Size;++I)
            {
                FResidual Rhs;
                Model.Equations(Values,I,Rhs);
                Error.Add(I,Rhs);
            }
            return Error;
        };
        const auto& Grid=Model.Nodes;
        for (int I=1;I<=Size;++I)
            if (Grid[I].End-Grid[I-1].First>FNormal::Band ||
                Grid[I].Variables.size()>FJacobian::Columns) return false;
        auto Error=Measure(Data);
        double Damping=.00004;
        FValues Delta,Trial=Data;
        std::vector<FJacobian> Derivatives(1);
        std::vector<FBarrier> Walls(Size+1);
        double Mu=std::max(1.e-22,std::min(1.e-7,Error.Sum*1.e-6));
        for (int I=1;I<=Size;++I)
        {
            FResidual Base;
            Model.Equations(Data,I,Base);
            Walls[I].Start(Base,Mu);
        }
        for (int Pass=0;Pass<=125;++Pass)
        {
            Out.Iterations=Pass;
            Out.Residual=Error.Peak;
            if (!std::isfinite(Error.Sum)) return false;
            if (Error.Peak<1.e-11) return true;
            if (Pass>=85 && Error.Peak>.0005) return false;
            FNormal System(Model.Local,int(Data.size()));
            Mu=std::max(1.e-26,Mu*.35);
            for (int I=1;I<=Size;++I)
            {
                const auto Evaluate=[&](FResidual& Rhs){ Model.Equations(Data,I,Rhs); };
                FResidual Base;
                Evaluate(Base);
                Derivatives[0].Accumulate(System,Data,Base,Grid[I].Variables,Evaluate,Mu,Walls[I]);
                for (int K=0;K<4;++K)
                {
                    const int Prev=Grid[I-1].Drive[K],Cur=Grid[I].Drive[K];
                    if (Prev<0 && Cur<0) continue;
                    const auto Diff=(Model.Force(Data,I,K)-Model.Force(Data,I-1,K))*.001;
                    const double Length=Diff.Size();
                    const double Rate=Grid[I].Dt*Data[Model.DurationIndex+Grid[I].Phase]*.001*Model.Request.Rate*.9975;
                    const double Excess=Length-Rate;
                    const double Curvature=std::max(0.,Excess)*.03/
                        std::max(1.e-5,Length);
                    const double G[]={-1.,1.};
                    for (int M=0;M<3;++M)
                    {
                        const int Id[]={Prev+M,Cur+M};
                        System.Add(Id+(Prev<0),G,Prev<0 || Cur<0 ? 1 : 2,0.,Damping*10.+Curvature);
                    }
                }
            }
            if (!System.Solve(Damping,Delta)) return false;
            double Alpha=1.;
            FError Next;
            for (;;Alpha*=.5)
            {
                for (int J=0;J<int(Data.size());++J) Trial[J]=Data[J]+Alpha*Delta[J];
                Next=Measure(Trial);
                if (Next.Sum<Error.Sum*1.2 || Alpha<=.0625) break;
            }
            for (int I=1;I<=Size;++I)
            {
                FResidual Base,After;
                Model.Equations(Data,I,Base);
                Model.Equations(Trial,I,After);
                auto& W=Walls[I];
                for (int K=0;K<Base.Count;++K)
                {
                    if (!Base.Limit[K]) continue;
                    auto& S=W.Slack[K];
                    auto& Z=W.Price[K];
                    const double DS=-After.Values[K]+(1.-Alpha)*(S+Base.Values[K])-S;
                    const double DZ=Alpha*(Mu/S-Z)-Z*DS/S;
                    S=std::max(1.e-13,std::max(.1*S,S+DS));
                    Z=std::max(1.e-18,std::max(.1*Z,Z+DZ));
                    Z=std::min(Z,.3*S);
                }
            }
            Data.swap(Trial);
            Error=Next;
            Damping=std::max(1.e-12,Damping*(Alpha>.9 ? .4 : Alpha<.4 ? 1.8 : .8));
        }
        return false;
    }

    bool Finish(FResult& Result) const
    {
        Result.Steps.Reserve(Last);
        FWork Work;
        double Prior=0.,Cost=0.;
        double LowAt[MaxFlights]{},ContactTime=0.;
        for (int I=1;I<=Last;++I)
        {
            auto& T=Result.Steps.AddDefaulted_GetRef();
            T.Start=Pose(X,I-1);
            T.Work=Work;
            Step(X,I,Pose(X,I),T);
            const auto S=T.At(1.);
            if (T.Work.Lost<Work.Lost-1.e-6) return false;
            Work=T.Ledger(S,1.);
            if (Work.Lost<T.Work.Lost-1.e-5) return false;
            Result.Seconds+=T.Dt;
            if (!T.Mask) Result.Apex=FMath::Max(Result.Apex,S.Center().Z);
            Result.PeakRise=FMath::Max(Result.PeakRise,T.Accel.Z+FMath::Max(T.Jerk.Z,0.));
            for (int K=0;K<4;++K)
            {
                const double Rate=T.Change[K].Size()/T.Dt;
                Result.PeakRate=FMath::Max(Result.PeakRate,Rate);
                Result.Peak=FMath::Max(Result.Peak,FMath::Max(T.Reaction(K,0.).Size(),T.Reaction(K,1.).Size()));
                const auto F=T.Drive[K]+T.Change[K];
                const double Cap=LegLimit*Request.Strength[K]*(1.-(S.Span(K)^F.GetSafeNormal()).Size()/2.5);
                Result.Reserve=FMath::Min(Result.Reserve,1.-F.Size()/FMath::Max(Cap,1.));
                Cost+=T.Dt*(Rate*Rate*1.e-9+F.SizeSquared()*1.e-8);
            }
            const auto& B=Nodes[I];
            const auto A=Seed.Arcs[B.Arc];
            if (T.Mask)
            {
                // Внутренние силы, включая подхват, в сумме сокращаются.
                // Минимум проекции скорости либо на границе, либо при
                // смене знака внешней реакции с минуса на плюс.
                const auto Axis=Along(B.Arc);
                double Left=0.,Right=0.;
                for (int K=0;K<4;++K)
                {
                    Left+=T.Reaction(K,0.)|Axis;
                    Right+=T.Reaction(K,1.)|Axis;
                }
                if (Left<0. && Right>0. && (T.At(-Left/(Right-Left)).Travel()|Axis)<-1.e-5) return false;
            }
            if (I==A.Lift)
            {
                if (S.Travel().Size2D()<Prior+.1) return false;
                Result.Speed[B.Arc]=Prior=S.Travel().Size2D();
            }
            if (I==A.Touch)
            {
                ContactTime=Result.Seconds;
                const auto Lift=Result.Steps[A.Lift-1].At(1.);
                Result.Flight[B.Arc]=(S.Center()-Lift.Center()).Size2D();
                if (Result.Flight[B.Arc]<Request.Minimum(B.Arc,Count)) return false;
                LowAt[B.Arc]=I;
                if (B.Arc+1<Count) Result.MinSpeed[B.Arc]=Prior;
            }
            const int In=I>A.Touch ? B.Arc : B.Arc-1;
            if (In>=0 && T.Mask && T.Start.Velocity().Z<=0. && S.Velocity().Z>0.)
            {
                double L=0.,U=1.;
                for (int M=0;M<36;++M)
                {
                    const double Mid=.5*(L+U);
                    if (T.At(Mid).Velocity().Z>0.) U=Mid; else L=Mid;
                }
                Result.CompressionTime[In]=Result.Seconds-ContactTime-(1.-U)*T.Dt;
            }
            if (In>=0 && In+1<Count && B.Mask)
            {
                auto& Low=Result.MinSpeed[In];
                FVector V=T.Start.Travel(),A1=FVector::ZeroVector,A2=FVector::ZeroVector;
                for (int K=0;K<4;++K)
                    if (T.Held(K))
                    {
                        A1+=T.Reaction(K,0.)*(T.Dt/Mass);
                        A2+=T.Change[K]*(T.Dt*.5/Mass);
                    }
                V.Z=A1.Z=A2.Z=0.;
                // d(|v|²/2)/du — кубический полином. Отделяем корни
                // его экстремумами, чтобы не потерять второй минимум.
                auto Derivative=[&](double U){return (V+(A1+A2*U)*U)|(A1+A2*(2.*U));};
                const double C=6.*A2.SizeSquared(),D=3.*(A1|A2),E=A1.SizeSquared()+2.*(V|A2);
                double Cuts[4]={0.};
                int N=1;
                if (C>0. && D*D>C*E)
                    for (double Sign:{-1.,1.})
                    {
                        const double U=(-D+Sign*std::sqrt(D*D-C*E))/C;
                        if (U>0. && U<1.) Cuts[N++]=U;
                    }
                Cuts[N++]=1.;
                auto Consider=[&](double U)
                {
                    const double Speed=(V+(A1+A2*U)*U).Size2D();
                    if (Speed<Low) { Low=Speed; LowAt[In]=I-1+U; }
                };
                Consider(1.);
                for (int J=1;J<N;++J)
                {
                    double L=Cuts[J-1],Rhs=Cuts[J];
                    if (Derivative(L)>=0. || Derivative(Rhs)<=0.) continue;
                    for (int M=0;M<45;++M)
                    {
                        const double U=.5*(L+Rhs);
                        if (Derivative(U)>0.) Rhs=U; else L=U;
                    }
                    Consider(L);
                }
                Result.Retention=FMath::Min(Result.Retention,Low/Result.Speed[In]);
            }
        }
        // Повторная независимая проверка по фактическому минимуму скорости,
        // включая дробный интервал. Опорная фаза поворачивает импульс между
        // двумя разными направлениями; не складываем их проекции.
        auto Share=[&](FResult::FShare& Out,double From,double To,FVector Axis)
        {
            for (int I=int(From);I<To;++I)
            {
                const auto& Step=Result.Steps[I];
                const double L=std::max(0.,From-I),U=std::min(1.,To-I);
                for (int K=0;K<4;++K)
                {
                    const double Impulse=(Step.Reaction(K,.5*(L+U))|Axis)*Step.Dt*(U-L);
                    Out.Limb[K]+=Impulse;
                    Out.Total+=Impulse;
                    if (Step.Mask==15) Out.Four+=Impulse;
                }
            }
            if (!(Out.Total>Out.Four && Out.Four>.5*Out.Total)) return false;
            double Best=-1.,Lead=0.;
            int Main=0;
            for (int K=0;K<4;++K)
            {
                const double Rank=-(Request.Start.Q.RotateVector(Arm(K))|Axis);
                if (Rank>Best) { Main=K; Best=Rank; }
                if (Rank>0.) Lead+=Out.Limb[K];
            }
            if (Best>.365)
            {
                for (int K=0;K<4;++K) if (K!=Main && Out.Limb[K]>=Out.Limb[Main]) return false;
                return true;
            }
            return Lead>.5*Out.Total && Lead<Out.Total;
        };
        LowAt[Count-1]=Last;
        for (int J=0;J<Count;++J)
        {
            const auto A=Seed.Arcs[J];
            if (!Share(Result.Thrust[J],J ? LowAt[J-1] : 0.,A.Lift,Along(J)) ||
                !Share(Result.Brake[J],A.Touch,LowAt[J],-Along(J))) return false;
        }
        Result.Score=Result.Seconds+12.*(1.-Result.Retention)+.00018*Result.Peak+
            .00004*Work.Lost+2.*(1.-Result.Reserve)+.07*Result.PeakRise+Cost;
        return Result.Retention>=.85;
    }
};

#include "GaitRunUp.inl"
#include "GaitFleet.inl"
}

bool Stride(const FRequest& Request,int Pattern,FResult& Result)
{
    const double Facing=Request.Surface ? SurfaceFacing : .99999;
    if (!(Request.Goal.X>=(Request.Surface ? .01 : 4.) && Request.Goal.X<=60.) || Request.Rate!=3500. ||
        !(Request.Cruise>0.) || std::abs(Request.Goal.Y)>.00001 ||
        std::abs(Request.Goal.Z-GaitCat::Walking.Z)>.00001 ||
        Request.Start.Q.GetAxisX().X<Facing || Request.Face.GetAxisX().X<Facing) return false;
    // Варианты различаются временем постановки, а не порогом переключения
    // походки. Скорость прохода и запас тяги оцениваются после интеграции.
    const bool Walk=Request.WalkOnly || Pattern==3;
    const bool Through=Request.ExitSpeed>0.;
    const bool Second=Pattern==1 || (Through && Pattern==3);
    const double Aim=std::min(Request.Cruise,Walk ? 2. : Second ? 2.35 : 2.4);
    const double Air=Walk ? (Second ? .78 : .79) : Second ? .82 : .83;
    const double Lag=Walk ? (Second ? .11 : .13) : Second ? .035 : .03;
    const double Gap=Walk ? (Second ? .01 : .03) : Second ? -.14 : -.16;
    FFleet Job{Request};
    Job.InitialWork=Request.Work;
    if (Request.Surface && Request.Goal.X<=1.65)
    {
        if (!Job.Approach(Pattern)) return false;
        Job.Setup();
        Result.Pattern=Pattern;
        return FProblem::Fit(Job,Result) && Job.Finish(Result);
    }
    int N=4;
    const int Layout=Pattern==2 ? 1 : 0;
    while (N<64)
    {
        const double Range=Job.Schedule(N+1,Aim,Air,Gap,Lag,Layout);
        if (!(Range>0.)) return false;
        if (Range>=Request.Goal.X) break;
        ++N;
    }
    // Принимающий квадрат шире беговой стойки. Дать последней
    // диагонали ещё одну передачу веса на разведение кистей.
    if (Through && !Walk && N<64) ++N;
    const double Expected=Job.Schedule(N,Aim,Air,Gap,Lag,Layout);
    if (!(Expected>0.)) return false;
    if (Expected*1.18<Request.Goal.X)
    {
        if (!Request.Surface || N>=64) return false;
        // На короткой прямой интерполяция между соседними расписаниями
        // груба. Сравнить прежнюю четвёрку с дополнительной передачей;
        // допустимость обоих вариантов определяет полная динамика ниже.
        if (Pattern==2 && !(Job.Schedule(N+1,Aim,Air,Gap,Lag,Layout)>0.)) return false;
    }
    Job.Setup();
    Result.Pattern=Pattern;
    if (!FProblem::Fit(Job,Result) || !Job.Finish(Result)) return false;
    if (Layout) Result.Score+=.25;
    return true;
}

bool Shorten(const FResult& Source,int Cursor,FRequest Request,int& Keep,FResult& Result)
{
    // Сопоставляем фазы по фактическим захватам. За один раз можно
    // убрать несколько полных циклов, но не уже начатый перенос.
    const auto& Steps=Source.Steps;
    const auto Shift=Steps.Last().At(1.).Center()-Request.Goal;
    if (Shift.X<=0. || std::abs(Shift.Y)>.000001 || std::abs(Shift.Z)>.000001) return false;
    struct FMatch { double Error; int A,B; };
    std::vector<FMatch> Matches;
    for (int A=Cursor+2;A<Steps.Num();++A)
    {
        const auto& L=Steps[A];
        if (L.Mask==Steps[A-1].Mask || (L.Mask!=6 && L.Mask!=9 && L.Mask)) continue;
        for (int B=A;B<Steps.Num();++B)
        {
            const auto& Rhs=Steps[B];
            if (Rhs.Mask!=L.Mask || Steps[B-1].Mask!=Steps[A-1].Mask ||
                Source.Pace[A]!=Source.Pace[B] || Source.Pace[B]==FResult::EPace::Step) continue;
            const auto Error=Rhs.Start.G-L.Start.G-Shift;
            if (Error.Size()>2. || Request.Goal.X-L.Start.G.X<6.) continue;
            double Cost=Error.SizeSquared()+.1*(Rhs.Start.V-L.Start.V).SizeSquared();
            for (int K=0;K<4;++K)
                Cost+=.05*(Rhs.Start.Speed[K]-L.Start.Speed[K]).SizeSquared()+
                    .2*(Rhs.Start.Span(K)-L.Start.Span(K)).SizeSquared();
            Matches.push_back({Cost+.001*(Steps.Num()-B),A,B});
        }
    }
    std::sort(Matches.begin(),Matches.end(),[](auto A,auto B){return A.Error<B.Error;});
    for (int I=0;I<std::min(2,int(Matches.size()));++I)
    {
        const int A=Matches[I].A,B=Matches[I].B;
        const auto& Entry=Steps[A];
        Request.Start=Entry.Start;
        for (int K=0;K<4;++K) Request.Drive[K]=Entry.Drive[K];
        FFleet Job{Request};
        Job.Brake(Source,A,B);
        FResult Trial;
        if (!FProblem::Fit(Job,Trial) || !Job.Finish(Trial)) continue;
        Keep=A;
        Result=std::move(Trial);
        return true;
    }
    return false;
}

static void Translate(FRequest& Local,FVector Shift)
{
    Local.Start.G-=Shift;
    Local.Goal-=Shift;
    if (Local.NearEdge>0.) Local.NearEdge-=Shift.X;
    if (Local.FarEdge>0.) Local.FarEdge-=Shift.X;
    for (auto& Ridge:Local.Ridges) { Ridge.From-=Shift.X; Ridge.To-=Shift.X; }
    for (auto& H:Local.Start.Hand) H-=Shift;
}

bool EstimateLanding(FRequest Request,const FSeed& Seed,int Pattern,double HeightBias,FEstimate& Estimate)
{
    if (Request.Approach<=0. || Request.WalkAfter<=0. || Seed.Arcs.Num()!=1) return false;
    // Граничные условия шага используются здесь только для начальной
    // линеаризации. На ходу решаем заново из интеграла последнего шага.
    Translate(Request,FVector(Request.Approach,Request.Goal.Y,0.));
    Request.Approach=0.;
    Request.Start.Q=FQuat::Identity;
    Request.Start.G=FVector::UpVector*(GaitCat::Normal.Z+Offset);
    Request.Start.SetVelocity(FVector(.25,0.,0.),FVector::ZeroVector);
    for (int K=0;K<4;++K)
    {
        Request.Start.Hand[K]=GaitCat::Normal.Contact(K>=2,(K&1) ? 1. : -1.);
        Request.Start.Speed[K]=FVector::ZeroVector;
        Request.Drive[K]=FVector::UpVector*(Group*Gravity*.25);
    }
    FResult Trial;
    return Solve(Request,Seed,Pattern,HeightBias,Trial,&Estimate);
}

bool Solve(const FRequest& Request,const FSeed& Seed,int Pattern,double HeightBias,FResult& Result,FEstimate* Estimate)
{
    if (!Supported(Seed.Arcs.Num()) || !Seed.Nodes.Num() || !(Seed.Unload>0.) ||
        (Request.Gaps.Num() && Request.Gaps.Num()!=Seed.Arcs.Num())) return false;
    if (Request.Approach>0.)
    {
        if (Seed.Arcs.Num()!=1 || Request.Approach<.8 || Request.Approach>2.2 || Request.Gaps.Num()) return false;
        auto Approach=Request;
        Approach.Goal=FVector(Request.Approach,Request.OnStride ? Request.Goal.Y : 0.,GaitCat::Normal.Z);
        Approach.Face=FQuat::Identity;
        FRunUp Walk{Approach};
        Walk.Setup(.25);
        if (!FProblem::Fit(Walk,Result)) return false;
        TArray<FInterval> Lead;
        for (int I=1;I<=Walk.Last;++I)
            Walk.Step(Walk.X,I,Walk.Pose(Walk.X,I),Lead.AddDefaulted_GetRef());
        const auto& End=Lead.Last();
        // Начало координат меняется, физическое состояние берём строго
        // из последнего интегрированного интервала, включая отдачу кистей.
        FRequest Launch=Request;
        Launch.Approach=0.;
        Launch.Swing=-1;
        Launch.OnStride=false;
        Launch.Start=End.At(1.);
        const FVector Shift(Launch.Start.Center().X,Approach.Goal.Y,0.);
        Translate(Launch,Shift);
        for (int K=0;K<4;++K)
            Launch.Drive[K]=End.Drive[K]+End.Change[K];
        if (!Solve(Launch,Seed,Pattern,HeightBias,Result,Estimate)) return false;
        Result.WalkIntervals=Walk.Last;
        for (const auto& T:Lead) Result.Seconds+=T.Dt;
        for (auto& T:Result.Steps)
        {
            T.Start.G+=Shift;
            for (auto& H:T.Start.Hand) H+=Shift;
            Lead.Add(T);
        }
        Result.Steps=std::move(Lead);
        return true;
    }
    if (Request.WalkAfter>0.)
    {
        if (Seed.Arcs.Num()!=1 || Request.Gaps.Num() || Request.WalkAfter<.8 || Request.WalkAfter>2.2 ||
            std::abs(Request.Goal.Y)>.00001 || std::abs(Request.Goal.Z-GaitCat::Walking.Z)>.00001) return false;
        auto Jump=Request;
        Jump.WalkAfter=0.;
        Jump.Goal.X-=Request.WalkAfter;
        Jump.ExitSpeed=.24;
        if (Jump.Goal.X<=Request.FarEdge || !Solve(Jump,Seed,Pattern,HeightBias,Result,Estimate)) return false;
        // Не начинать выбег из целевой позы. Сохраняем интеграл момента,
        // скорости, захваты, заряд пружин и тягу после амортизации.
        const auto& Last=Result.Steps.Last();
        auto Exit=Request;
        Exit.Start=Last.At(1.);
        const auto Work=Last.Ledger(Exit.Start,1.);
        const auto Shift=FVector(Jump.Goal.X,0.,0.);
        Translate(Exit,Shift);
        Exit.Approach=Request.WalkAfter;
        for (int K=0;K<4;++K)
            Exit.Drive[K]=Last.Drive[K]+Last.Change[K];
        FRunUp Walk{Exit};
        Walk.Setup(0.,true);
        if (Estimate && Estimate->Exit.size()==Walk.X.size()) Walk.X.swap(Estimate->Exit);
        if (!FProblem::Fit(Walk,Result)) return false;
        Result.ExitIntervals=Walk.Last;
        for (int I=1;I<=Walk.Last;++I)
        {
            auto& T=Result.Steps.AddDefaulted_GetRef();
            Walk.Step(Walk.X,I,Walk.Pose(Walk.X,I),T);
            T.Work=Work;
            T.Start.G+=Shift;
            for (auto& H:T.Start.Hand) H+=Shift;
            Result.Seconds+=T.Dt;
            Result.Score+=T.Dt;
        }
        if (Estimate) Estimate->Exit=std::move(Walk.X);
        return true;
    }
    FProblem Problem(Request,Seed);
    Result.Pattern=Pattern;
    Problem.Setup(Pattern,HeightBias);
    if (Estimate && Estimate->Jump.size()==Problem.X.size())
    {
        Problem.X.swap(Estimate->Jump);
        // XY уже занятых опор — известные числа, а не переменные подбора.
        for (int K=0;K<4;++K)
        {
            const int D=Problem.Contact[0][K].Parameters;
            Problem.X[D]=Request.Start.Hand[K].X;
            Problem.X[D+1]=Request.Start.Hand[K].Y;
        }
    }
    if (!FProblem::Fit(Problem,Result) || !Problem.Finish(Result)) return false;
    if (Estimate) Estimate->Jump=std::move(Problem.X);
    return true;
}
}
