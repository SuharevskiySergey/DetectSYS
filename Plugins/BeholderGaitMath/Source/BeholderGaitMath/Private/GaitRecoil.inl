// При отрыве вес свободной кисти действует с новым плечом. Нельзя сразу
// перебросить эту пару на оставшиеся захваты. На коротком первом кадре
// принимаем крен от недостающего момента, затем гасим его до конца такта.
static bool RecoilCut(const FPlan& P,int J,double Dt,FSample& Pose,GaitDynamics::FState& State,
    GaitDynamics::FForces& First,GaitDynamics::FForces& Last)
{
    using namespace GaitDynamics;
    const auto& A=P.Route[J-1];
    const auto& B=P.Route[J];
    if (B.Swing<0 || B.Partner>=0 || (A.Swing!=B.Swing && !A.Loaded(B.Swing)) || A.Count()!=4 ||
        !P.OnFeet() || !Last.Hands.Coupled ||
        A.Arrest || B.Arrest || A.Falling || B.Falling || !P.RatesOfBody.IsValidIndex(J)) return false;
    const int K=B.Swing,I=FSample::Slot(K);
    const auto Arm=(P.HandAt(A,K)-(P.Roots[I]*A.Body).GetLocation())*.01;
    const auto Twist=Last.Total.Torque+(A.Loaded(K) ? Arm^Last.Drive(K) : FVector::ZeroVector);
    const double Full=B.Seconds;
    FForces Start,End=Last;
    auto Finish=State;
    if (!P.Integrate(J,Finish,End,&Start)) return false;
    const auto V0=Last.Hands.Velocity[K];
    for (double T=FMath::Min(Dt,.5*Full);T>=.0002 && T>=.001*Full;T*=.72)
    for (double Scale:{.4,.55,.7,.85,.92,.97,1.,1.-T/Full})
    {
        const auto DV=Start.Hands.Inertial[K]*(100.*T/HeadMass);
        auto Cut=State;
        // Первую половину тянем прежней парой, во второй уже тормозим.
        // Остаток до узла должен погасить и угол, и скорость вращения.
        const auto Offset=Twist-Start.Total.Torque;
        Cut.Advance({Start.Total.Force,Start.Total.Torque+Offset*Scale},.5*T);
        Cut.Advance({Start.Total.Force,Start.Total.Torque+Offset*(2.*Scale-1.)},.5*T);
        auto S=A;
        S.TailHands=MakeShared<FHands>(End.Hands);
        S.Seconds=T;
        S.Swing=K;
        S.ExitVelocity=Cut.Velocity;
        S.MidSwing=S.OpenBeforeLoad=false;
        P.Orient(S,Cut.Orientation,Cut.Center);
        auto& Foot=S.Foot(K);
        Foot.Tripod=false;
        Foot.Point+=(V0+DV*.5)*T;
        if (!Arrest::Fit(P,A,S)) continue;
        auto Trial=State;
        auto Loads=Last;
        auto Aim=Last;
        Aim.Hands.Velocity[K]=V0+DV;
        for (int L=4;L<8;++L)
            Aim.Hands.Velocity[L]=Cut.Velocity+(Cut.Omega^(P.HandAt(S,L)-Cut.Center));
        for (int L=0;L<4;++L) Aim.Feet[L]=FMath::Lerp(Last.Feet[L],Start.Feet[L],T/Full);
        if (!P.IntegrateSpan(A,S,{Cut.Velocity,Cut.Omega},Trial,Loads,&First,J,nullptr,&Aim)) continue;
        auto Tail=B;
        Tail.Seconds-=T;
        auto AtEnd=Trial;
        auto Next=Loads;
        if (!P.IntegrateSpan(S,Tail,P.RatesOfBody[J],AtEnd,Next,nullptr,J)) continue;
        bool Safe=true;
        for (int N=J+1;N<=P.TimedThrough;++N)
        {
            Safe=P.Integrate(N,AtEnd,Next);
            if (!Safe || (P.Route[N].Swing<0 && P.Route[N-1].Swing<0)) break;
        }
        if (!Safe) continue;
        FSweepBatch Sweeps;
        if (!P.Clear(A,S,Sweeps,true) || !P.Clear(S,B,Sweeps,true)) continue;
        Pose=MoveTemp(S);
        State=Trial;
        Last=Loads;
        UE_LOG(LogTemp,VeryVerbose,TEXT("Release recoil %d dt %.6f spin %.6f"),I,T,Cut.Omega.Size());
        return true;
    }
    return false;
}
