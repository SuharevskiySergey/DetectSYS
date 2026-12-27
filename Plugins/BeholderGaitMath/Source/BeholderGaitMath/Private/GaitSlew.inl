// Разбиение меняет плечи и ускорения. Если дробление с исходной
// скоростью не проходит, продолжаем с входной силой и плавно приближаем
// её к первому запросу. Пробуем также более длинное торможение до узла.
static bool SlewCut(const FPlan& P,int J,double Dt,FSample& Pose,GaitDynamics::FState& State,
    GaitDynamics::FForces& First,GaitDynamics::FForces& Last)
{
    using namespace GaitDynamics;
    const auto& A=P.Route[J-1];
    const auto& B=P.Route[J];
    if (A.Count()!=4 || B.Count()!=4 || A.Partner>=0 || B.Partner>=0 ||
        A.Arrest || B.Arrest || A.Falling || B.Falling || A.Missing || B.Missing ||
        !Last.Hands.Coupled || !P.RatesOfBody.IsValidIndex(J)) return false;
    const int K=B.Swing<0 ? A.Swing : B.Swing;
    if (K<0 && !P.ReachLoads.IsEmpty()) return false;
    if (A.Swing>=0 && B.Swing>=0 && A.Swing!=B.Swing) return false;
    const double Full=B.Seconds;
    FForces Start,End=Last;
    auto Finish=State;
    if (!P.Integrate(J,Finish,End,&Start)) return false;
    auto Initial=Last.Total;
    if (K>=0 && A.Loaded(K))
        Initial.Torque+=((P.HandAt(A,K)-(P.Roots[2*K]*A.Body).GetLocation())*.01)^Last.Drive(K);
    int Fitted=0,Split=0,Joined=0,Checked=0;
    for (double T=FMath::Min(Dt,.66*Full);T>=.0002 && T>=.015*Full;T*=.62)
    for (double Progress:{1.,.8,.6,.4,.2,.1,.05,.02,0.})
    {
        auto Cut=State;
        auto Aim=Last;
        auto S=A;
        S.Seconds=T;
        S.Swing=K;
        S.MidSwing=S.OpenBeforeLoad=false;
        // Сохраняем скорость кисти в конце исходного интервала:
        // перевычисление касательной по укороченной хорде изменило бы
        // и уже проверенный следующий перенос.
        S.TailHands=MakeShared<FHands>(End.Hands);
        FVector Travel=FVector::ZeroVector;
        for (double U:{Progress,FMath::Min(1.,2.*Progress)})
        {
            const double H=T*.5;
            Cut.Advance({FMath::Lerp(Initial.Force,Start.Total.Force,U),
                FMath::Lerp(Initial.Torque,Start.Total.Torque,U)},H);
            if (K>=0)
            {
                const auto DV=FMath::Lerp(Last.Hands.Inertial[K],Start.Hands.Inertial[K],U)*(100.*H/HeadMass);
                Travel+=(Aim.Hands.Velocity[K]+.5*DV)*H;
                Aim.Hands.Velocity[K]+=DV;
            }
        }
        S.ExitVelocity=Cut.Velocity;
        P.Orient(S,Cut.Orientation,Cut.Center);
        if (K>=0)
        {
            auto& Foot=S.Foot(K);
            Foot.Tripod=false;
            Foot.Point+=Travel;
            Foot.Angles=GaitClaws::FreeAngles(FMath::Lerp(Foot.Angles,B.Foot(K).Angles,T/Full));
        }
        if (!Arrest::Fit(P,A,S)) continue;
        ++Fitted;
        for (int L=4;L<8;++L)
            Aim.Hands.Velocity[L]=Cut.Velocity+(Cut.Omega^(P.HandAt(S,L)-Cut.Center));
        for (int L=0;L<4;++L) Aim.Feet[L]=FMath::Lerp(Last.Feet[L],End.Feet[L],T/Full);
        auto Trial=State;
        auto Loads=Last;
        if (!P.IntegrateSpan(A,S,{Cut.Velocity,Cut.Omega},Trial,Loads,&First,J,nullptr,&Aim)) continue;
        ++Split;
        auto Tail=B;
        Tail.Seconds-=T;
        auto AtEnd=Trial;
        auto Next=Loads;
        if (!P.IntegrateSpan(S,Tail,P.RatesOfBody[J],AtEnd,Next,nullptr,J)) continue;
        ++Joined;
        bool Safe=true;
        for (int N=J+1;N<=P.TimedThrough;++N)
        {
            Safe=P.Integrate(N,AtEnd,Next);
            if (!Safe || !P.OnFeet() || (P.Route[N].Swing<0 && P.Route[N-1].Swing<0)) break;
        }
        if (!Safe) continue;
        ++Checked;
        FSweepBatch Sweeps;
        if (!P.Clear(A,S,Sweeps,true) || !P.Clear(S,B,Sweeps,true)) continue;
        Pose=MoveTemp(S);
        State=Trial;
        Last=Loads;
        return true;
    }
    UE_LOG(LogTemp,Verbose,TEXT("Slew %d fit %d cut %d join %d safe %d torque %s"),J,Fitted,Split,Joined,Checked,*Initial.Torque.ToString());
    return false;
}
