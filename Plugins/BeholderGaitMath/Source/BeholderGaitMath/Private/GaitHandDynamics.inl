// Касательные кубического сплайна на неравномерной сетке с заданными
// начальной скоростью и остановкой в месте следующего захвата. Время
// каждого звена берём из текущей пробы, включая растянутые интервалы.
using FWristSpeeds=TArray<FVector,TInlineAllocator<128>>;
template<typename FPoint,typename FInterval>
static bool WristSpline(int End,FVector Initial,FPoint Point,FInterval Interval,FWristSpeeds& V,bool HalfSteps=false)
{
    if (End<2) return false;
    TArray<double,TInlineAllocator<128>> Upper;
    Upper.SetNumUninitialized(End);
    Upper[0]=0.;
    V.SetNumUninitialized(End+1,EAllowShrinking::No);
    V[0]=Initial;
    V[End]=FVector::ZeroVector;
    for (int J=1;J<End;++J)
    {
        const double T=Interval(J),U=Interval(J+1);
        if (!(T>0.) || !(U>0.)) return false;
        // Для двух постоянных ускорений HandHalf непрерывность на
        // стыке даёт 3 и 4 вместо 2 и 3 у кубической интерполяции.
        const double Diagonal=HalfSteps ? 3. : 2.;
        const double Pivot=Diagonal*(T+U)-U*Upper[J-1];
        Upper[J]=T/Pivot;
        const auto B=Point(J);
        V[J]=((Diagonal+1.)*((B-Point(J-1))*(U/T)+(Point(J+1)-B)*(T/U))-U*V[J-1])/Pivot;
    }
    for (int J=End-1;J>0;--J) V[J]-=Upper[J]*V[J+1];
    return true;
}

static void JoinSwings(FPlan& P,int Last,bool OnlyAfterLift=false)
{
    FWristSpeeds V;
    for (int J=P.Cursor+1;J<Last;++J)
    {
        const int K=P.Route[J].Swing;
        if (K<0 || K>=4 || P.Route[J-1].Swing>=0 || !P.Route[J-1].Loaded(K)) continue;
        int First=J-1;
        while (J<Last && P.Route[J].Swing==K && P.Route[J].Partner<0) ++J;
        if (P.Route[J].Swing>=0 || !P.Route[J].Loaded(K)) continue;
        // Если отрыв выделен в отдельный интервал, движение начинается
        // с нулевой скорости ПОСЛЕ него. Длинный интервал смены момента
        // не должен искажать касательные в первых точках короткой дуги.
        const bool Lift=First+2<J && P.HandAt(P.Route[First],K).Equals(P.HandAt(P.Route[First+1],K),1.e-8);
        if (OnlyAfterLift && !Lift) continue;
        if (Lift)
        {
            auto& Free=P.RatesOfBody[++First];
            Free.Swing=K;
            Free.Wrist=FVector::ZeroVector;
        }
        auto Point=[&](int I){ return P.HandAt(P.Route[First+I],K); };
        auto Dt=[&](int I){ return P.Route[First+I].Seconds; };
        if (!WristSpline(J-First,FVector::ZeroVector,Point,Dt,V,P.Vault)) continue;
        for (int I=1;I<J-First;++I)
        {
            auto& Exit=P.RatesOfBody[First+I];
            Exit.Swing=K;
            // Не протягивать касательную за излом между вертикальным
            // выходом когтей, горизонтальным ходом и погружением.
            const auto Before=(Point(I)-Point(I-1))/Dt(I);
            const auto After=(Point(I+1)-Point(I))/Dt(I+1);
            for (int D=0;D<3;++D)
            {
                // У дуги с отдельным отрывом начало хода по каждой оси
                // может приходиться на свой узел. Для кубического разгона
                // касательная там равна утроенной скорости хорды.
                const bool Edge=Lift && (!P.Vault || I==1 || First+I==J-1);
                const double Bound=(Edge ? 3. : 1.5)*FMath::Min(FMath::Abs(Before[D]),FMath::Abs(After[D]));
                Exit.Wrist[D]=Before[D]*After[D]>0. && Before[D]*V[I][D]>0. ?
                    FMath::Clamp(V[I][D],-Bound,Bound) : 0.;
            }
        }
    }
}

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
        if (K==Exit.Swing && K==B.Swing && B.Partner<0)
        {
            Result.Velocity[K]=Exit.Wrist;
            continue;
        }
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
    const GaitDynamics::FForces* Aim,bool GuardLift) const
{
    using namespace GaitDynamics;
    const auto Cost=WristLoad(*this,A,B,Request,Hands);
    FWrench External{Request.Force+Cost.Force,Request.Torque+Cost.Torque};
    if (!Resolve(B,&A,External,Forces,Release,Aim,&Hands,GuardLift))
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
