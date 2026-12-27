#include "GaitImpact.inl"
#include "GaitLanding.inl"

// Концы и касательная у кисти заданы. Уменьшаем остаточный изгиб
// относительно хорды ровно настолько, чтобы хватало каждой секции.
static bool FitBow(TArray<FVector>& Chain,const TArray<FVector>& Seed,double Limit)
{
    const int N=Chain.Num()-1;
    const auto Line=(Chain[N-1]-Chain[1])/(N-2);
    const auto Old=(Seed[N-1]-Seed[1])/(N-2);
    const double Slack=FMath::Square(Limit)-Line.SizeSquared();
    if (Slack<0.) return false;
    double Scale=1.;
    for (int J=2;J<N;++J)
    {
        const auto D=Seed[J]-Seed[J-1]-Old;
        const double Dot=Line|D,Size=D.SizeSquared();
        if (Scale*(Scale*Size+2.*Dot)<=Slack || Size<1.e-20) continue;
        const double R=FMath::Sqrt(Dot*Dot+Size*Slack);
        Scale=.999999*(Dot>0. ? Slack/(Dot+R) : (R-Dot)/Size);
    }
    for (int J=2;J<N-1;++J)
        Chain[J]=Chain[1]+Line*(J-1)+(Seed[J]-Seed[1]-Old*(J-1))*Scale;
    for (int J=1;J<=N;++J)
        if ((Chain[J]-Chain[J-1]).Size()>Limit) return false;
    return true;
}

// Исполнимый аварийный шаг без заданной конечной позы. Сначала интегрируем
// скорости девяти тел, затем восстанавливаем геометрию секций. Вторая
// интеграция при публикации проверяет результат из живого состояния.
static bool InertiaStep(const FPlan& P,const FSample& A,FSample& B,double Dt,
    GaitDynamics::FState& State,GaitDynamics::FForces& Loads,
    const GaitDynamics::FForces* Command=nullptr,uint8 InterceptMask=0)
{
    using namespace GaitDynamics;
    if (!(Dt>0.) || !Loads.Hands.Coupled) return false;
    const auto& Status=Conditions.FindChecked(P.Host);
    const auto Start=State;
    const auto Down=-FVector::UpVector*Gravity;
    FBeholderInertialHand Hands[8];
    uint8 Seated=0;
    const auto& Field=Command ? Command->Field : Loads.Field;
    if (Field.Spent>(Status.Suppressed ? 0. : FieldLimit)) return false;
    FWrench W=Field.Applied;
    W.Force+=Down*BodyMass;
    const double Rate=LegForceRate.GetValueOnGameThread();
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        const auto Root=P.Roots[I]*A.Body;
        auto& H=Hands[K];
        H.Socket=Root.GetLocation();
        H.Reach=P.Limits[I]*(A.Points[I].Num()-1)*Root.GetScale3D().X;
        H.Position=P.HandAt(A,K);
        H.Anchored=K<A.Count() && A.Loaded(K);
        H.Velocity=Loads.Hands.Velocity[K];
        const auto Prior=Loads.Drive(K);
        // До нового плана опорные лапы сохраняют тягу. Свободные гасят
        // относительную скорость; сорванный захват уже не даёт реакции.
        const bool Reach=(InterceptMask&(1<<K))!=0;
        const bool Seat=A.Points[I].Last().IsZero() && !H.Anchored && !Reach;
        if (Seat) Seated|=1<<K;
        const auto Drift=(H.Velocity-State.Velocity-(State.Omega^(H.Position-State.Center)))*.01;
        const auto Goal=P.BankCatch && !H.Anchored && !Seat ?
            (Down+(H.Velocity*.01+FVector::UpVector)*10.)*HeadMass :
            Command && (H.Anchored || Reach) ? Command->Drive(K) :
            H.Anchored ? Prior : Seat ? FVector::ZeroVector :
            Command ? (Down+H.Velocity*.12)*HeadMass : Drift*(6.*HeadMass);
        H.Drive=Prior+(Goal-Prior).GetClampedToMaxSize(Rate*Dt);
        auto CapacityAt=[&](FVector Drive)
        {
            return Status.Health[I]*GaitDynamics::Capacity(A.Points[I],P.Limits[I]*(A.Points[I].Num()-1),
                Root.GetRotation().UnrotateVector(Drive));
        };
        if (H.Drive.Size()>CapacityAt(H.Drive)+1.e-6 ||
            (P.BankCatch && H.Drive.Size()>.99*CapacityAt(H.Drive)))
        {
            H.Drive=Prior.GetClampedToMaxSize(FMath::Max(0.,Prior.Size()-Rate*Dt));
            if (H.Drive.Size()>CapacityAt(H.Drive)+1.e-6) return false;
        }
        W.Add(((H.Anchored ? H.Socket : H.Position)-State.Center)*.01,H.Drive);
        if (!H.Anchored) H.Velocity+=(Down-H.Drive/HeadMass)*(100.*Dt);
    }
    State.Velocity+=W.Force*(100.*Dt/BodyMass);
    State.Omega+=W.Torque*(Dt/Inertia);
    ConstrainHands(MakeArrayView(Hands),State.Center,State.Velocity,State.Omega,Dt,Seated);
    FForces Out;
    B=A;
    B.TailHands.Reset();
    if (!FreeContact(P,A,INDEX_NONE,State.Center,Dt,State.Velocity,Out)) return false;
    for (int K=0;K<A.Count();++K)
    {
        auto& H=Hands[K];
        if (H.Anchored || (Seated&(1<<K))) continue;
        FAnchor Site;
        if (P.BankCatch && LowerGrip(P,A,K,Dt,H,Site,Out))
        {
            B.Missing&=~(1<<K);
            B.Foot(K)=Site;
            H.Anchored=true;
        }
        else if (!FreeContact(P,A,K,H.Position,Dt,H.Velocity,Out)) return false;
    }
    State.Center+=State.Velocity*Dt;
    State.Orientation=(FQuat::MakeFromRotationVector(State.Omega*Dt)*State.Orientation).GetNormalized();
    B.InterceptMask=InterceptMask;
    B.OpenBeforeLoad=B.MidSwing=B.Ballistic=false;
    B.VerticalThrust=0;
    B.Seconds=Dt;
    B.Swing=B.Partner=INDEX_NONE;
    B.Falling=true;
    P.Orient(B,State.Orientation,State.Center);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        auto& H=Hands[K];
        H.Socket=(P.Roots[I]*B.Body).GetLocation();
        if (H.Anchored) { B.Falling=false; continue; }
        H.Position=Seated&(1<<K) ? H.Socket : H.Position+H.Velocity*Dt;
        if ((H.Position-H.Socket).Size()>H.Reach+1.e-6)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Coast reach slot %d excess %.8f"),I,(H.Position-H.Socket).Size()-H.Reach);
            return false;
        }
        if (K>=B.Count()) continue;
        B.Missing|=1<<K;
        auto& Foot=B.Foot(K);
        Foot.Tripod=false;
        Foot.Point+=H.Position-Foot.Head();
        if (Seated&(1<<K)) Foot.Rotation=(P.Roots[I]*B.Body).GetRotation()*B.Last[I];
    }
    ConstrainHands(MakeArrayView(Hands),State.Center,State.Velocity,State.Omega,0.,Seated);
    if (!Arrest::Fit(P,A,B))
    {
        // Изначальный изгиб мог исчерпать длину одной секции, хотя
        // запас общей длины ещё есть. Перераспределяем его между
        // внутренними звеньями, оставив последнюю касательную у кисти.
        for (int K=0;K<B.Count();++K)
        {
            if ((Seated|InterceptMask)&(1<<K)) continue;
            const int I=FSample::Slot(K);
            const auto Root=P.Roots[I]*B.Body;
            auto& Chain=B.Points[I];
            const auto& Seed=A.Points[I];
            const int N=Chain.Num()-1;
            Chain[N]=Root.InverseTransformPosition(Hands[K].Position);
            B.Last[I]=(Root.GetRotation().Inverse()*B.Foot(K).Rotation).GetNormalized();
            Chain[N-1]=Chain[N]-B.Last[I].GetAxisZ()*(Seed[N]-Seed[N-1]).Size();
            if (!FitBow(Chain,Seed,P.Limits[I])) return false;
        }
    }
    Out.Field=Field;
    Out.Hands.Coupled=true;
    Out.Total.Force=(State.Velocity-Start.Velocity)*(.01*Mass/Dt)-Down*Mass;
    Out.Total.Torque=(State.Omega-Start.Omega)*(Inertia/Dt);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        const auto Root=P.Roots[I]*B.Body;
        const auto& H=Hands[K];
        Out.Hands.Velocity[K]=H.Velocity;
        Out.Hands.Inertial[K]=(H.Velocity-Loads.Hands.Velocity[K])*(.01*HeadMass/Dt);
        Out.Hands.Tension[K]=H.TensionImpulse;
        if (H.Anchored && K<A.Count() && A.Loaded(K))
        {
            Out.Feet[K]=H.Drive-Down*HeadMass+H.SupportImpulse/Dt;
            if (Out.Feet[K].Size()>MaterialLoad(P,B.Foot(K))) return false;
        }
        // Выделяем импульс связи из полной передачи на гнездо.
        const auto Link=Out.Drive(K)-H.Drive;
        if (Seated&(1<<K)) Out.Hands.Seat[K]=Link;
        else Out.Hands.Passive[K]=Link;
        if (!(InterceptMask&(1<<K)) && H.Drive.Size()>Status.Health[I]*GaitDynamics::Capacity(B.Points[I],P.Limits[I]*(B.Points[I].Num()-1),
            Root.GetRotation().UnrotateVector(H.Drive))+1.e-6)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Coast cap slot %d drive %.4f"),I,H.Drive.Size());
            return false;
        }
    }
    Loads=Out;
    return true;
}
