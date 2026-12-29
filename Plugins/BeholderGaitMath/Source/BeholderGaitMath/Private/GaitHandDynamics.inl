// Общая для прогноза и исполнения обратная динамика. Для каждой кисти
// подбираем два усилия, приводящие к точке B с заданной выходной скоростью.
// Усилия реально интегрируются, включая реакцию на движение корпуса.
GaitDynamics::FHands FPlan::HandExit(const FSample& A,const FSample& B,const FSample* C,
    double T,double U,const GaitDynamics::FSpeed& Exit) const
{
    GaitDynamics::FHands Result;
    Result.Coupled=true;
    for (int K=0;K<8;++K)
    {
        if (K<B.Count() && B.Loaded(K)) continue;
        const int I=FSample::Slot(K);
        const auto Point=HandAt(B,K);
        if (B.Points[I].Last().IsZero())
        {
            Result.Velocity[K]=Exit.Linear+(Exit.Angular^(Point-Center(B)));
            continue;
        }
        if (!C || !(U>0.)) continue;
        if (EdgePass && ChangingFeet && (K==B.Swing || K==B.Partner) &&
            (A.FreeSeat(I) || C->FreeSeat(I)))
        {
            // Первая/последняя скорость вылета задаётся относительно
            // вращающегося гнезда. Ограничение мировой хорды соседним
            // коротким интервалом увело бы кисть поперёк оси перед посадкой.
            const auto Reach=Point-(Roots[I]*B.Body).GetLocation();
            Result.Velocity[K]=Exit.Linear+(Exit.Angular^(Point-Center(B)))+
                Reach*(A.FreeSeat(I) ? 1.5/T : -1.5/U);
            continue;
        }
        const auto In=(Point-HandAt(A,K))/T,Out=(HandAt(*C,K)-Point)/U;
        if ((In|Out)>0.)
            Result.Velocity[K]=((In*U+Out*T)/(T+U)).GetClampedToMaxSize(1.5*FMath::Min(In.Size(),Out.Size()));
    }
    return Result;
}

static GaitDynamics::FHands HandHalf(const FPlan& P,const FSample& A,const FSample& B,
    const GaitDynamics::FHands& Start,const GaitDynamics::FHands& Exit,double Dt,int Half)
{
    using namespace GaitDynamics;
    FHands Step;
    Step.Coupled=true;
    for (int K=0;K<8;++K)
    {
        if (P.MovingDeck && K<4 && A.Loaded(K) && B.Loaded(K))
        {
            Step.Velocity[K]=P.DeckMotion.Velocity[K];
            Step.Inertial[K]=P.DeckMotion.Inertial[K];
            continue;
        }
        const auto V0=Start.Velocity[K],V1=Exit.Velocity[K];
        const auto Mid=(P.HandAt(B,K)-P.HandAt(A,K))*(2./Dt)-(V0+V1)*.5;
        Step.Inertial[K]=(Half ? V1-Mid : Mid-V0)*(.02*HeadMass/Dt);
        Step.Velocity[K]=(Half ? Mid : V0)+Step.Inertial[K]*(50.*Dt/HeadMass);
    }
    return Step;
}

static GaitDynamics::FWrench WristLoad(const FPlan& P,const FSample& A,const FSample& B,
    const GaitDynamics::FWrench& Request,const GaitDynamics::FHands& Hands)
{
    using namespace GaitDynamics;
    FWrench Cost;
    // В Request уже заложено совместное движение всех масс с центром
    // шара. Заменяем его вкладом фактических ускорений восьми кистей.
    Cost.Force=(FVector::UpVector*Weight-Request.Force)*(8.*HeadMass/Mass);
    for (int K=0;K<8;++K)
    {
        const auto Socket=P.Roots[FSample::Slot(K)]*B.Body;
        const auto Arm=(Socket.GetLocation()-P.Center(B))*.01;
        const auto F=Hands.Inertial[K]+FVector::UpVector*HeadWeight;
        Cost.Force+=Hands.Inertial[K];
        Cost.Torque+=Arm^F;
        // На свободной лапе к моменту в гнезде добавляется момент пары.
        // На опоре её вес входит во внешнюю реакцию один раз.
        if (!(K<B.Count() && B.Loaded(K) && K<A.Count() && A.Loaded(K)))
            Cost.Torque+=((P.HandAt(B,K)-Socket.GetLocation())*.01)^F;
    }
    return Cost;
}

bool FPlan::Coupled(const FSample& A,const FSample& B,const GaitDynamics::FWrench& Request,
    const GaitDynamics::FHands& Hands,GaitDynamics::FForces& Forces,int Release,
    const GaitDynamics::FForces* Aim) const
{
    using namespace GaitDynamics;
    const auto Cost=WristLoad(*this,A,B,Request,Hands);
    FWrench External{Request.Force+Cost.Force,Request.Torque+Cost.Torque};
    if (!Resolve(B,&A,External,Forces,Release,Aim,&Hands))
    {
        UE_LOG(LogTemp,VeryVerbose,TEXT("Inertia solve swing %d unload %d force %s torque %s"),
            B.Swing,Release,*External.Force.ToString(),*External.Torque.ToString());
        return false;
    }
    Forces.Total.Force-=Cost.Force;
    Forces.Total.Torque-=Cost.Torque;
    Forces.Hands=Hands;
    return true;
}

// Во время переноса длинного шага скорость корпуса постоянна. Разгон
// и торможение кисти всё равно требуют изменения реакций остальных лап.
bool FPlan::SwingLoads(const FSample& A,const FSample& B,const GaitDynamics::FHands& Exit,
    double Dt,GaitDynamics::FForces& Loads,GaitDynamics::FForces* First,int Release) const
{
    using namespace GaitDynamics;
    const auto Start=Loads.Hands;
    for (int Half=0;Half<2;++Half)
    {
        FForces Next;
        const auto Hands=HandHalf(*this,A,B,Start,Exit,Dt,Half);
        if (!Coupled(A,B,{FVector::UpVector*Weight},Hands,Next,Half ? Release : 0,&Loads) ||
            !LimitEffort(B,Loads,Next,.5*Dt)) return false;
        Loads=Next;
        if (!Half && First) *First=Next;
    }
    return true;
}

static GaitDynamics::FHands TranslatingHands(const FSample& Pose,FVector Speed,FVector Acceleration)
{
    GaitDynamics::FHands Hands;
    Hands.Coupled=true;
    for (int K=0;K<8;++K)
        if (K>=Pose.Count() || !Pose.Loaded(K))
        {
            Hands.Velocity[K]=Speed;
            Hands.Inertial[K]=Acceleration*(.01*GaitDynamics::HeadMass);
        }
    return Hands;
}
