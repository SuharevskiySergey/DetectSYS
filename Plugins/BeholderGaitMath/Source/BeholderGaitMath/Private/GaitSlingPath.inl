// Одинаковая форма на стыке подготовительного хода и толчка.
static bool SlingChain(const FPlan& P,FSample& S,int K,const FRim& Rim,bool Pivot,double Roll,
    bool Moving,double Blend=1.)
{
    const int I=FSample::Slot(K);
    const auto Frame=P.Roots[I]*S.Body;
    const auto Root=Frame.GetLocation(),Axis=(Root-P.Center(S)).GetSafeNormal();
    const auto Tip=S.Foot(K).Head(),Back=-S.Foot(K).Rotation.GetAxisZ();
    auto& Points=S.Points[I];
    const double Span=(Root-Tip).Size();
    if (Span<1.e-7)
    {
        Points.Init(FVector::ZeroVector,41);
        return true;
    }
    S.Guided|=1<<K;
    FVector Path[5];
    int Count=0;
    Path[Count++]=Root;
    if (Pivot)
    {
        // На свободной хорде нужны только концевые касательные.
        // Заранее открыть сгиб снаружи ребра, без контакта секций.
        const double Wrap=Smooth((Roll-119.)/45.);
        Path[Count++]=Root+Axis*FMath::Min(Span*.22,10.);
        const auto Wrist=Tip+Back*FMath::Min(Span*.28,9.+6.*Wrap);
        const FVector Corner=Rim.Lip+Rim.D*7.+Rim.N*8.+
            Rim.Side*(.5*((Root+Tip-2.*Rim.Lip)|Rim.Side));
        Path[Count++]=FMath::Lerp((Path[1]+Wrist)*.5,Corner,Wrap);
        Path[Count++]=Wrist;
    }
    else
    {
        Path[Count++]=Root+Axis*FMath::Min(28.,Span*.24);
        Path[Count++]=Tip+Back*FMath::Min(23.,Span*.24);
    }
    Path[Count++]=Tip;
    TArray<FVector,TInlineAllocator<41>> Previous;
    if (Blend<1.) Previous.Append(Points);
    const double Reserve=.16*Smooth((Span-162.)/32.);
    if (!FPlanner::Chain(P,S,K,S,1.,Path,Count,Reserve,false,Rim.Lip)) return false;
    if (Blend<1.)
    {
        // Обе формы рассчитаны для одних и тех же концов и касательных.
        for (int Link=1;Link<40;++Link)
            Points[Link]=FMath::Lerp(Previous[Link],Points[Link],Blend);
    }
    if (Moving && Span<55.)
    {
        // У гнезда на короткой лапе нет места под две дуги. Вести
        // секции прямо до запястья, сохраняя текущую ось самого глаза.
        const double Bend=Smooth((Span-19.)/36.);
        for (int Link=1;Link<39;++Link)
            Points[Link]=FMath::Lerp(Points[39]*(Link/39.),Points[Link],Bend);
    }
    return true;
}

// Взмах может перекрываться сразу с двумя другими парами. Координаты
// кистей получаем интегрированием, а не интерполяцией поз корпуса.
bool FSling::Pose(const FPlan& P,FSample& S,double T) const
{
    const auto& C=*Rim->Profile;
    const auto State=Body(T);
    const bool End=T==Dt();
    const double U=Index-1+T/Dt();
    const double Roll=FMath::RadiansToDegrees(Rim->Start.AngularDistance(State.Orientation));
    P.Orient(S,State.Orientation,State.Center);
    S.Prime=S.Airborne=0;
    S.Swing=S.Partner=-1;
    S.Guided=0;
    S.SlingTime=T;
    S.RimPivot=Index>C.Release && (Index<C.Grip || (Index==C.Grip && !End));
    S.MidSwing=S.OpenBeforeLoad=false;
    if (Index==C.Grip && End)
    {
        S.LastLanding=Rim->Keys[2][0];
        S.LastPartner=Rim->Keys[2][1];
    }
    for (int R=0;R<4;++R)
    for (int J=0;J<2;++J)
    {
        const int K=Rim->Keys[R][J],I=FSample::Slot(K);
        auto& F=S.Foot(K);
        const auto Frame=P.Roots[I]*S.Body;
        const FVector Root=Frame.GetLocation();
        if (R==2 && Index==C.Grip && End) F=Rim->Catch[J];
        else if (Free(R))
        {
            FVector H,Speed;
            Wrist(R,J,T,H,Speed);
            const bool Fold=End && ((R==1 && Index==C.Stow) || (R==3 && Index==C.CloseBalance));
            if (Fold && (!H.Equals(Root,.002) ||
                !Speed.Equals(State.Velocity+(State.Omega^(Root-State.Center)),.002))) return false;
            F={};
            F.Point=Fold ? Root : H;
            const auto Seat=Frame.GetRotation()*Rim->Seat[I];
            F.Rotation=Seat;
            if (!Fold)
            {
                S.Airborne|=1<<K;
                const FVector Ray=H-Root;
                const double Align=Smooth((Ray.Size()-.1)/5.);
                if (Align>0.)
                {
                    const auto Bend=FQuat::FindBetweenNormals(Seat.GetAxisZ(),Ray.GetSafeNormal());
                    F.Rotation=(FQuat::Slerp(FQuat::Identity,Bend,Align)*Seat).GetNormalized();
                }
                if (R!=3)
                {
                    const auto& Grip=R==1 ? Rim->Push[J] : Rim->Catch[J];
                    const double Away=(H-Grip.Head())|Grip.Normal;
                    const double Spread=(1.-Smooth((Away-23.)/30.))*Smooth((Ray.Size()-15.)/32.);
                    if (Spread>.001)
                    {
                        F.Angles=Grip.Angles*Spread;
                        F.Normal=Grip.Normal;
                        if (Away<2.)
                        {
                            F.Grip=Grip.Grip;
                            F.Offset=-Grip.Normal*.8;
                        }
                        F.Rotation=FQuat::Slerp(F.Rotation,Grip.Rotation,Spread);
                    }
                }
            }
        }
        else if (!F.Tripod)
        {
            F.Point=Root;
            F.Rotation=Frame.GetRotation()*Rim->Seat[I];
        }
        S.Last[I]=(Frame.GetRotation().Inverse()*F.Rotation).GetNormalized();
        if (!SlingChain(P,S,K,*Rim,R==0,Roll,Free(R))) return false;
    }
    if (U>C.Extend && Roll<50.) return false;
    return true;
}

bool FPlanner::Descend()
{
    using namespace GaitDynamics;
    P.ChangingFeet=true;
    // Расчёт на двух захватах нельзя подменять поочерёдным обходом.
    P.RetrySeparate=P.RetrySingles=false;
    const bool Wall=M.Z<-.99999;
    const auto& C=Wall ? FromSide : FromFloor;
    const FVector Entry=Lip+(D*C.X-N*C.Y)*100.;
    const FVector V=(D-N)*(100.*C.In);
    const FVector Leave=ExitVelocity;
    auto Rim=MakeShared<FRim>();
    Rim->Profile=&C;
    Rim->Lip=Lip;
    Rim->N=N;
    Rim->D=D;
    Rim->Side=Side;
    Rim->Start=Initial.Body.GetRotation();
    const int* Banks[]={Lead,Rear,Hands,FarHands};
    for (int J=0;J<2;++J)
    {
        if (FarHands[J]<0) return false;
        for (int R=0;R<4;++R)
        {
            const int K=Banks[R][J];
            Rim->Keys[R][J]=K;
            const int I=FSample::Slot(K);
            const auto Root=P.Roots[I]*Initial.Body;
            const auto Offset=Root.GetLocation()-From;
            const FVector Expected=(D*(R==0 || R==2 ? 1. : -1.)+N*(R<2 ? -1. : 1.)+
                Side*(J ? 1. : -1.))*27.537853240966797;
            if (!Offset.Equals(Expected,.001))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Edge sling socket %s expected %s"),*Offset.ToString(),*Expected.ToString());
                return Fail(TEXT("sling socket"),K,R);
            }
            Rim->Seat[I]=Initial.Last[I];
            if (R==1)
            {
                const auto Q=Initial.Foot(K).Rotation;
                Rim->Seat[I]=(Root.GetRotation().Inverse()*
                    FQuat::FindBetweenNormals(Q.GetAxisZ(),Root.GetRotation().GetAxisX())*Q).GetNormalized();
            }
        }
    }
    // Проверить все места до отрыва. Для подхвата проба задаёт
    // проекцию центра кисти, а не среднее положение трёх кончиков.
    auto Grip=[&](int K,FVector At,FVector Normal,FAnchor& Site)
    {
        FAnchor Patch;
        if (!P.Probe(At+Normal*8.,At-Normal*8.,Patch,true) || Patch.Component!=EdgeBox ||
            (Patch.Normal|Normal)<.99999 || Patch.Grip<=0.) return false;
        // У близкого ребра один из трёх когтей может выйти за пределы
        // грани. Развернуть всю кисть до посадки, не смещая её центр.
        auto Seed=Initial.Foot(K);
        const auto Facing=(FQuat::FindBetweenNormals(Seed.Rotation.GetAxisZ(),-Normal)*Seed.Rotation).GetNormalized();
        for (double Twist:{0.,15.,-15.,30.,-30.,45.,-45.,60.})
        {
            auto Candidate=Patch;
            Seed.Rotation=FQuat(Normal,Twist*Degree)*Facing;
            if (!P.FitClaws(Seed,Candidate,6.95,false,FVector::ZeroVector,true) ||
                !Candidate.Head().Equals(At+Normal*6.96,.001) || Candidate.SplitGrip()) continue;
            Site=Candidate;
            return true;
        }
        UE_LOG(LogTemp,Verbose,TEXT("Edge sling site %d no tripod at %s"),K,*At.ToString());
        return false;
    };
    bool FoundCatch=false;
    // Перестановка вдоль ребра симметрична: добавка к силе кистей
    // взаимно погашается и не даёт момента относительно центра.
    for (double Shift:{0.,10.,-10.,16.,-16.})
    {
        const auto Center=Lip-N*(100.*C.Depth);
        const auto Across=Side*(100.*C.HookWidth+Shift);
        if (!Grip(Hands[0],Center-Across,M,Rim->Catch[0]) ||
            !Grip(Hands[1],Center+Across,M,Rim->Catch[1])) continue;
        if (Shift!=0.)
        {
            // Центрировать добавку ускорения по длительностям интервалов:
            // даже при смене шага сетки на отрыве не останется скорости.
            auto Duration=[&](int Link){return C.Loads[Link+(Link>C.Release)].Dt;};
            double WeightSum=0.,FirstMoment=0.;
            for (int Link=C.Extend+1;Link<C.Grip;++Link)
            {
                const double U=double(Link-C.Extend)/(C.Grip-C.Extend);
                const double Basis=U*(1.-U)*(Duration(Link)+Duration(Link+1));
                WeightSum+=Basis;
                FirstMoment+=Basis*U;
            }
            double X=0.,Speed=0.,Previous=0.;
            Rim->AcrossForce.Init(0.,C.Grip+1);
            for (int Link=C.Extend+1;Link<=C.Grip;++Link)
            {
                const double U=double(Link-C.Extend)/(C.Grip-C.Extend);
                const double Acc=U*(1.-U)*(FirstMoment/WeightSum-U);
                const double H=Duration(Link);
                X+=Speed*H+H*H*(Previous*2.+Acc)/6.;
                Speed+=.5*H*(Previous+Acc);
                Rim->AcrossForce[Link]=Acc;
                Previous=Acc;
            }
            if (X<1.e-6 || FMath::Abs(Speed)>1.e-8) return false;
            for (double& Value:Rim->AcrossForce) Value*=-.01*HeadMass*Shift/X;
            UE_LOG(LogTemp,Verbose,TEXT("Edge sling lateral catch %.2f"),Shift);
        }
        FoundCatch=true;
        break;
    }
    if (!FoundCatch) return Fail(TEXT("sling catch site"),Hands[0],0);
    for (int J=0;J<2;++J)
    {
        const auto Across=Side*(J ? 100. : -100.);
        if (!Grip(Rear[J],Lip-D*(100.*C.Back)+Across*C.RearWidth,N,Rim->Push[J]))
            return Fail(TEXT("sling grip"),Rear[J],J);
    }
    FAnchor Pivots[2];
    for (int J=0;J<2;++J)
        if (!Grip(Lead[J],Lip-D*(100.*C.Inset)+Side*((J ? 100. : -100.)*C.Width),N,Pivots[J]))
            return Fail(TEXT("sling pivot grip"),Lead[J],J);
    // Вход вдоль стены уже продвинул шар. Отсчитывать обе перестановки
    // от достигнутой отметки, иначе первая тянет корпус назад.
    const auto Carry=D*FMath::Max(0.,(Guides.Last().Center-From)|D);
    // При далёкой кромке опорная диагональ растягивается. После первого
    // зацепа смещаемся к её середине и увеличиваем высоту стойки, чтобы
    // уменьшить плечи тяги обеих лап. На стене работают иные плечи.
    const double Extra=Wall ? 0. : FMath::Max(0.,((Pivots[0].Head()-From-Carry)|D)-2.8*P.Radius);
    const auto Reach=D*(.5*Extra)+N*FMath::Min(2.*Extra,.5*P.Radius);
    if (!SetPivots(100.*C.Inset,100.*C.Width,Pivots,Carry,Reach)) return Fail(TEXT("sling pivot"),-1,0);
    for (int J=0;J<2;++J)
    {
        if (!Beat(Rear[J],Rim->Push[J],{},FQuat::Identity)) return Fail(TEXT("sling push"),Rear[J],J);
        Guide(From+Carry+Reach+D*(10.+4.*J)-N*(Wall ? 6.-6.*J : 12.+2.*J));
    }
    constexpr int Input=12;
    constexpr double Dt=.15,LeadTime=.8;
    // На входе сохранить составляющую вдоль прежней грани, добавить
    // поперечную за LeadTime. Разгон начинается с хода, не из покоя.
    const FVector Approach=D*(100.*C.In);
    const FVector Ready=Entry-V*(Input*Dt)-(Approach+V)*(.5*LeadTime);
    if (!Move(Ready)) return false;
    Guide(Ready);
    ExitVelocity=Approach;
    MovingRelays();
    if (!CarryThrough()) return false;
    const int Before=P.Route.Num()-1;
    P.Route[Before].ExitVelocity=Approach;
    for (int J=0;J<=Input;++J)
    {
        auto S=P.Route.Last();
        S.Prime=Input+1-J;
        S.Seconds=J ? Dt : LeadTime;
        S.ExitVelocity=V;
        S.MidSwing=J==Input;
        P.Orient(S,Rim->Start,Entry-V*((Input-J)*Dt));
        for (int K=0;K<8;++K)
        {
            const auto Frame=P.Roots[FSample::Slot(K)]*S.Body;
            if (!S.Loaded(K)) S.Foot(K).Point=Frame.GetLocation();
            else if (!Shape(S,K,Initial,1.) ||
                !SlingChain(P,S,K,*Rim,K==Lead[0] || K==Lead[1],0.,false,Smooth(double(J)/Input))) return false;
        }
        P.Route.Add(MoveTemp(S));
    }
    for (auto& Site:Rim->Catch) Site.LandingIndex=P.Landings.Add(Site);
    FState State{Entry,V,FVector::ZeroVector,Rim->Start};
    FVector Speeds[8];
    for (int K=0;K<8;++K) Speeds[K]=P.Route.Last().Loaded(K) ? FVector::ZeroVector : V;
    double PreviousRoll=0.;
    for (int Index=1;Index<=C.End;++Index)
    {
        auto Step=MakeShared<FSling>();
        Step->Rim=Rim;
        Step->Index=Index;
        Step->L=C.Loads+Index-1+(Index>C.Release)+(Index>C.Grip);
        Step->Start=State;
        double Speed=State.Velocity.Size()+P.Radius*State.Omega.Size();
        for (int K=0;K<8;++K)
        {
            Step->X[K]=P.HandAt(P.Route.Last(),K);
            Step->V[K]=Speeds[K];
            Speed=FMath::Max(Speed,Speeds[K].Size());
        }
        State=Step->Body(Step->Dt());
        for (int R=0;R<4;++R)
        for (int J=0;J<2;++J)
        {
            const int K=Banks[R][J];
            if (Step->Free(R))
            {
                FVector Point;
                Step->Wrist(R,J,Step->Dt(),Point,Speeds[K]);
                if (R==2 && Index==C.Grip && (!Point.Equals(Rim->Catch[J].Head(),.002) ||
                    !Speeds[K].IsNearlyZero(.002))) return Fail(TEXT("sling catch"),K,Index);
            }
            else if ((R==1 && Index>C.Stow) || (R==2 && Index<=C.Extend) || R==3)
            {
                const FVector Offset=(P.Roots[FSample::Slot(K)]*Initial.Body).GetLocation()-From;
                Speeds[K]=State.Velocity+(State.Omega^(State.Orientation*Rim->Start.Inverse()).RotateVector(Offset));
            }
            else Speeds[K]=FVector::ZeroVector;
            Speed=FMath::Max(Speed,Speeds[K].Size());
        }
        const int Parts=FMath::Max(2,FMath::CeilToInt(Speed*Step->Dt()/1.8));
        for (int Part=1;Part<=Parts;++Part)
        {
            auto S=P.Route.Last();
            S.Sling=Step;
            S.Seconds=Step->Dt()/Parts;
            if (!Step->Pose(P,S,Part==Parts ? Step->Dt() : Part*S.Seconds))
                return Fail(TEXT("sling pose"),Part,Index);
            S.OpenBeforeLoad=Part==Parts && (Index==C.Grip-1 || Index==C.Grip || Index==C.Release);
            // На редком кадре не склеивать проход вертикали, обход угла
            // и первое сжатие после подхвата в одну видимую позу.
            const double Roll=Rim->Start.AngularDistance(S.Body.GetRotation())/Degree;
            S.MidSwing=Part==Parts && (Index==C.Extend || Index==C.Stow || Index==C.CloseBalance ||
                Index==C.Grip+1 || Index==C.End);
            for (double Mark:{90.,125.,165.})
                if (PreviousRoll<Mark && Roll>=Mark) S.MidSwing=true;
            PreviousRoll=Roll;
            P.Route.Add(MoveTemp(S));
        }
    }
    if (!State.Orientation.Equals(Orientation(UE_DOUBLE_PI),1.e-7) || !State.Omega.IsNearlyZero(1.e-7) ||
        !State.Velocity.Equals((D-N)*(100.*C.Out),.0001)) return Fail(TEXT("sling exit"),-1,0);
    UE_LOG(LogTemp,Display,TEXT("Edge sling %d %d..%d from %s to %s"),Wall,Before,P.Route.Num()-1,
        *Entry.ToString(),*State.Center.ToString());
    // На четырёх захватах погасить вынос от новой грани, сохранив ход
    // вдоль неё. Оставить время на перенос нагрузки перед снятием кисти.
    constexpr double BrakeTime=1.6;
    const auto Follow=-N*(100.*C.Out);
    const auto Settle=State.Center+(State.Velocity+Follow)*(.5*BrakeTime);
    auto S=P.Route.Last();
    S.Sling.Reset();
    S.MidSwing=false;
    S.Prime=-1;
    S.Seconds=BrakeTime;
    S.ExitVelocity=Follow;
    S.Guided=S.Airborne=0;
    P.Orient(S,Orientation(UE_DOUBLE_PI),Settle);
    for (int K=0;K<8;++K)
    {
        const auto Frame=P.Roots[FSample::Slot(K)]*S.Body;
        if (!S.Loaded(K)) S.Foot(K).Point=Frame.GetLocation();
        else if (!Shape(S,K,Initial,1.)) return false;
    }
    P.Route.Add(MoveTemp(S));
    FPlanner After(P,true);
    After.N=N; After.M=M; After.D=D; After.Side=Side; After.Lip=Lip; After.Far=Far;
    After.Flip=true;
    After.HalfEdge=HalfEdge;
    After.EdgeBox=EdgeBox;
    After.EdgeCenter=EdgeCenter;
    After.EntryVelocity=Follow;
    After.ExitVelocity=Leave;
    const auto Mid=FMath::Lerp(Settle,To,.22);
    if (!After.Move(Mid)) return false;
    After.Guide(Mid);
    const auto Via=Lip+(N+M)*42.;
    for (int J=0;J<2;++J)
    {
        const FVector Across=Side*(J ? 88. : -88.);
        FAnchor Site;
        if (!After.FindSite(Lead[J],Lip-N*48.+Across,M,true,Site) ||
            !After.Beat(Lead[J],Site,{},FQuat::Identity,Via+Across)) return false;
        After.Guide(FMath::Lerp(Settle,To,.36+.14*J));
    }
    if (!After.Move(To)) return false;
    if (!Leave.IsNearlyZero())
    {
        After.Guide(To-Leave);
        const auto Finish=P.Route.Last();
        for (int J=0;J<2;++J)
        {
            P.Route.Add_GetRef(Finish).Seconds=.5;
            After.SocketBias.Add(0.);
        }
    }
    After.Guide(To);
    After.MovingRelays();
    P.Route.Last().SupportNormal=M;
    return After.CarryThrough();
}
