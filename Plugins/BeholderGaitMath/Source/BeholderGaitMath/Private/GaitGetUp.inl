// Подъём после настоящего контакта оболочки с полом. Ориентируем ближайшую
// грань, а не исходную крышу: перевёрнутый корпус не разворачиваем на 180°.
static FQuat LevelFace(FQuat Q)
{
    auto Axis=Q.GetAxisZ();
    for (const auto V:{Q.GetAxisX(),Q.GetAxisY()})
        if (FMath::Abs(V.Z)>FMath::Abs(Axis.Z)) Axis=V;
    return (FQuat::FindBetweenNormals(Axis,Axis.Z<0. ? -FVector::UpVector : FVector::UpVector)*Q).GetNormalized();
}

// При малом зазоре почти радиальный выход закрыл бы когтем путь к полу.
// Сначала отвести кисть в сторону, раскрыть над площадкой и опустить по
// нормали. Длина управляющих отрезков убывает вместе с вылетом.
static bool SpreadFromShell(FaceStride::FPlanner& Rig,const FSample& Base,FSample& S,
    int K,const FAnchor& Site,double U)
{
    const auto& P=Rig.P;
    const int I=FSample::Slot(K);
    const auto Frame=P.Roots[I]*S.Body;
    const auto Root=Frame.GetLocation();
    const auto Out=(Root-P.Center(S)).GetSafeNormal();
    const auto Up=Site.Normal;
    const auto Q=Frame.GetRotation()*Base.Last[I];
    auto& Foot=S.Foot(K);
    const double Open=Smooth((U-.43)/.33);
    if (U>=1.)
    {
        Foot=Site;
        S.Missing&=~(1<<K);
    }
    else
    {
        Foot=FAnchor{};
        Foot.Normal=Site.Normal;
        Foot.Angles=GaitClaws::FreeAngles(Site.Angles*Open);
        // Для короткой толстой части у гнезда ещё нет места для изгиба.
        // Наращиваем прямой вылет, постепенно отклоняя его к площадке.
        const auto Lift=Site.Head()+Up*22.;
        const double V=Smooth(U/.78);
        const auto Path=FMath::Lerp(Out*FMath::Min(20.,(Lift-Root).Size()),Lift-Root,Smooth(U/.42));
        Foot.Point=Root+Path*V-Up*(22.*Smooth((U-.78)/.22));
        const auto Straight=(FQuat::FindBetweenNormals(Q.GetAxisZ(),Path.GetSafeNormal())*Q).GetNormalized();
        Foot.Rotation=FQuat::Slerp(Straight,Site.Rotation,Open);
        if (U>=.78 && Site.Grip>0.)
        {
            Foot.Grip=Site.Grip;
            Foot.Offset=-Up*.8;
        }
    }
    const auto Tip=Foot.Head();
    const double L=(Tip-Root).Size();
    S.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
    if (Open==0.)
    {
        auto& Chain=S.Points[I];
        const auto Local=Frame.InverseTransformPosition(Tip);
        for (int J=1;J<Chain.Num();++J) Chain[J]=Local*(double(J)/(Chain.Num()-1));
        return Local.Size()<=(Chain.Num()-1)*P.Limits[I];
    }
    const auto Wrist=Tip-Foot.Rotation.GetAxisZ()*FMath::Min(22.,L*.28);
    const auto Elbow=Root+Out*FMath::Min(12.,L*.22);
    const FVector Curve[]={Root,Elbow,Wrist,Tip};
    if (!Rig.Round(S,K,Base,1.,Curve,UE_ARRAY_COUNT(Curve))) return false;
    if (Open<1.)
    {
        auto& Chain=S.Points[I];
        for (int J=1;J<Chain.Num()-2;++J)
            Chain[J]=FMath::Lerp(Chain.Last(1)*(double(J)/(Chain.Num()-2)),Chain[J],Open);
    }
    return true;
}

static void ShareGround(FPlan& P,FSample& S,const FPatch& Deck,double Share)
{
    S.RollIndex=P.RollPath.Num();
    auto& Info=P.RollPath.AddDefaulted_GetRef();
    Info.ShellShare=Share;
    if (Share>0.) Info.Pivot=Deck;
    Info.Friction=FMath::Max(0.,double(RollGrip.GetValueOnGameThread()));
}

// При срыве в середине взлёта наконечники могут удариться раньше корпуса.
// Касание не закрепляет когти. Собираем свободные лапы на опоре оболочки;
// заново выбираем четвёрку только после фактической посадки кистей в гнёзда.
static bool GatherOnShell(FPlan& P,const FPatch& Deck)
{
    const auto Base=P.Route[0];
    const double Hz=FMath::Clamp(1./FMath::Max(.001,double(P.Host->GetWorld()->GetDeltaSeconds())),60.,240.);
    for (double T:{1.6,2.4,3.6})
    {
        Begin(P);
        P.RollPath.Reset();
        ShareGround(P,P.Route[0],Deck,1.);
        const int N=FMath::CeilToInt(T*Hz);
        bool Safe=true;
        for (int J=1;J<=N && Safe;++J)
        {
            auto& S=Append(P,Base,P.Dynamics,T/N);
            for (int K=0;K<Base.Count() && Safe;++K)
                Safe=Withdraw(P,Base,S,K,double(J)/N,P.HandAt(Base,K).Z-Deck.Point.Z<32.);
            ShareGround(P,S,Deck,1.);
        }
        if (!Safe) continue;
        const auto End=P.Route.Last();
        ShareGround(P,Append(P,End,P.Dynamics,T/N),Deck,1.);
        if (Validate(P)) return P.PrepareUpperRigs();
    }
    return false;
}

static bool StandOn(FPlan& P,const FPatch& Deck,const FAnchor (&Sites)[8],uint8 Mask,double Scale)
{
    Begin(P);
    const FSample Base=P.Route[0];
    FaceStride::FPlanner Rig(P);
    P.RollPath.Reset();
    const auto Start=P.Dynamics;
    FState End=Start;
    End.Center.Z=Deck.Point.Z+105.;
    End.Orientation=LevelFace(Start.Orientation);
    const auto Angle=Turn(End.Orientation,Start.Orientation);
    auto Ground=[&](FSample& S,double Share){ShareGround(P,S,Deck,Share);};
    Ground(P.Route[0],1.);
    // В гнезде вес кисти могла принимать механическая защёлка. Набрать
    // удерживающую тягу до выхода, не сбрасывая импульс последнего удара.
    const double Rate=LegForceRate.GetValueOnGameThread();
    if (!(Rate>0.) || 1.1*Weight/Rate>30.) return false;
    double Prepare=0.;
    for (int K=0;K<8;++K)
        Prepare=FMath::Max(Prepare,(P.Effort.Drive(K)+FVector::UpVector*HeadWeight).Size()/Rate);
    // При контакте с оболочкой нельзя интерполировать уже рассчитанную
    // реакцию как в свободном шаге. Дробим время до расчёта сил, в том
    // числе на неподвижной фазе переключения с защёлок на приводы.
    const double Hz=FMath::Clamp(1./FMath::Max(.001,double(P.Host->GetWorld()->GetDeltaSeconds())),40.,240.);
    auto Steps=[Hz](double T){return FMath::CeilToInt(T*Hz);};
    const double Wait=FMath::Max(.01,Prepare*2.1);
    const int Pre=Steps(Wait);
    for (int J=0;J<Pre;++J) Ground(Append(P,Base,Start,Wait/Pre),1.);
    const int Reach=Steps(2.4*Scale);
    for (int J=1;J<=Reach;++J)
    {
        auto& S=Append(P,Base,Start,Scale*2.4/Reach);
        S.Missing=255;
        S.OpenBeforeLoad=J==Reach-1;
        for (int K=0;K<8;++K)
            if ((Mask&(1<<K)) && !SpreadFromShell(Rig,Base,S,K,Sites[K],double(J)/Reach)) return false;
        Ground(S,1.);
    }
    const auto Stance=P.Route.Last();
    // Первое касание не передаёт вес мгновенно. До полного снятия
    // реакции оболочки шар сохраняет положение и проверенную точку опоры.
    const double Load=Scale*FMath::Max(1.6,1.1*Weight/Rate);
    const int Transfer=Steps(Load);
    for (int J=1;J<=Transfer;++J)
    {
        auto& S=Append(P,Stance,Start,Load/Transfer);
        Ground(S,1.-Smooth(double(J)/Transfer));
    }
    const double T=1.8*Scale;
    const int N=FMath::Max(96,Steps(T));
    for (int J=1;J<=N;++J)
    {
        const double U=double(J)/N,W=Smooth(U),D=30.*U*U*(1.-U)*(1.-U)/T;
        FState State=End;
        State.Center=FMath::Lerp(Start.Center,End.Center,W);
        State.Velocity=(End.Center-Start.Center)*D;
        State.Orientation=FQuat::Slerp(Start.Orientation,End.Orientation,W);
        State.Omega=Angle*D;
        auto& S=Append(P,Stance,State,T/N);
        Ground(S,0.);
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*S.Body;
            if (S.Loaded(K))
            {
                if (!SpreadFromShell(Rig,Stance,S,K,Sites[K],1.)) return false;
            }
            else
            {
                S.Foot(K).Point=Frame.GetLocation();
                S.Foot(K).Rotation=Frame.GetRotation()*S.Last[I];
            }
        }
    }
    const auto Last=P.Route.Last();
    Ground(Append(P,Last,End,T/N),0.);
    P.Route.Last().SupportNormal=End.Orientation.GetAxisZ().Z>.99999 ? FVector::ZeroVector : FVector::UpVector;
    return Validate(P);
}

static bool GetUp(FPlan& P,bool& Gathering)
{
    const auto& A=P.Dynamics;
    const auto& Status=Conditions.FindChecked(P.Host);
    if (Status.Neutralized() || !Still(P) || Holds(P.Route[0]) || !P.Effort.Hands.Coupled) return false;
    FPatch Deck;
    if (!P.Probe(A.Center,A.Center-FVector::UpVector*(P.Radius+1.),Deck) || Deck.Normal.Z<.99999 ||
        FMath::Abs(A.Center.Z-Deck.Point.Z-P.Radius)>.21 || !P.PatchCurrent(Deck) || !UpperSeats(P)) return false;
    // Поле может подхватить вес уже на следующем подшаге после удара.
    // Для ненагруженного шара повторно проверяем именно зазор SolveImpacts.
    if (P.Effort.Contact.Force.Z<=0. && (Status.Suppressed || A.Center.Z-Deck.Point.Z>P.Radius+.058 ||
        !Math::KnowsSupport(P.Host.Get(),Deck.Component->GetOwner()))) return false;
    const auto Base=P.Route[0];
    FVector Root[8],Ray[8];
    uint8 Available=0;
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        if (!Base.FreeSeat(I))
        {
            Gathering=GatherOnShell(P,Deck);
            return Gathering;
        }
        Root[K]=(P.Roots[I]*Base.Body).GetLocation();
        Ray[K]=(Root[K]-A.Center).GetSafeNormal2D();
        if (Status.Health[I]>0. && !Ray[K].IsZero()) Available|=1<<K;
    }
    struct FSet { uint8 Mask; double Cost; };
    TArray<FSet,TInlineAllocator<70>> Sets;
    for (int Mask=15;Mask<=255;++Mask)
    {
        if ((Mask&Available)!=Mask || FMath::CountBits(Mask)!=4) continue;
        double Height=0.;
        bool Separate=true;
        for (int K=0;K<8;++K) if (Mask&(1<<K))
        {
            // У сильно ослабленной лапы может не быть запаса даже на
            // четверть веса. Оставить её запасной, если есть полная замена.
            const double Reserve=Status.Health[FSample::Slot(K)]*LegLimit;
            Height+=Root[K].Z-Deck.Point.Z+P.Radius*FMath::Max(0.,Weight/(4.*Reserve)-1.);
            for (int L=0;L<K;++L)
                if ((Mask&(1<<L)) && (Ray[K]|Ray[L])>.90) Separate=false;
        }
        if (Separate) Sets.Add({uint8(Mask),Height});
    }
    Sets.StableSort([](const FSet& L,const FSet& R){return L.Cost<R.Cost;});
    for (const auto& Set:Sets)
    for (double Width:{113.,94.,133.})
    {
        FAnchor Sites[8];
        // Сохраняем горизонтальную проекцию общего центра масс кистей:
        // при контакте одним шаром доступный момент трения невелик.
        FVector Shift=FVector::ZeroVector;
        for (int K=0;K<8;++K) if (Set.Mask&(1<<K)) Shift+=Root[K]-A.Center-Ray[K]*Width;
        Shift.Z=0.;
        bool Ready=true;
        for (int K=0;K<8 && Ready;++K) if (Set.Mask&(1<<K))
        {
            const auto X=A.Center+Ray[K]*Width+Shift*.25;
            auto& Site=Sites[K];
            Ready=P.Probe(X,X-FVector::UpVector*90.,Site) && Site.Normal.Z>.99999 &&
                FMath::Abs(Site.Point.Z-Deck.Point.Z)<4. && P.Plant(Base.Foot(K),Site,0.);
        }
        if (!Ready) continue;
        for (double Scale:{1.,1.8})
        {
            if (!StandOn(P,Deck,Sites,Set.Mask,Scale)) continue;
            UE_LOG(LogTemp,Display,TEXT("GetUp: mask %d, width %.1f, shell %.3f, duration %.3f"),
                Set.Mask,Width,A.Center.Z-Deck.Point.Z,Duration(P));
            return P.PrepareUpperRigs();
        }
    }
    return false;
}

// После сорванного переноса четвёртый контакт выбираем в свободном
// секторе. Не привязываемся к старому месту посадки: оно могло исчезнуть.
// Сначала проверяем три сохранившихся захвата, затем весь вылет и переход
// к статическому решению с новой опорой. До последнего узла она свободна.
static bool RestoreGrip(FPlan& P,const FState& End,int Avoid)
{
    const auto Base=P.Route.Last();
    if (Holds(Base)!=3) return false;
    const auto& Health=Conditions.FindChecked(P.Host).Health;
    const auto C=End.Center;
    const auto Up=Base.Up();
    struct FOption { FAnchor Site; int K; double Cost; };
    TArray<FOption> Options;
    for (int K=0;K<Base.Count();++K)
    {
        const int I=FSample::Slot(K);
        if (Base.Loaded(K) || !Base.FreeSeat(I) || Health[I]<=0.) continue;
        const auto Root=(P.Roots[I]*Base.Body).GetLocation();
        const auto Ray=FVector::VectorPlaneProject(Root-C,Up).GetSafeNormal();
        if (Ray.IsZero()) continue;
        double Penalty=I==Avoid ? 200. : 0.;
        for (int L=0;L<Base.Count();++L) if (Base.Loaded(L))
        {
            const auto Other=(P.Roots[FSample::Slot(L)]*Base.Body).GetLocation();
            Penalty+=200.*FMath::Max(0.,(Ray|FVector::VectorPlaneProject(Other-C,Up).GetSafeNormal())-.5);
        }
        auto Try=[&](FVector From,FVector Axis)
        {
            FAnchor Site;
            if (!P.Probe(From,From+Axis*210.,Site) || (Axis|Site.Normal)>-.97 ||
                !P.Plant(Base.Foot(K),Site,12.)) return;
            const double Cost=SupportCost(P,Base,Base,K,Site);
            if (Cost>=BIG_NUMBER) return;
            for (int L=0;L<Base.Count();++L)
                if (Base.Loaded(L) && (Base.Foot(L).Head()-Site.Head()).Size()<30.) return;
            Options.Add({Site,K,Cost+Penalty+(Site.Grip>0. ? 8. : 0.)});
        };
        const bool Near=((Root-C)|Up)<0.;
        for (double Width:{Near ? 134. : 118.,94.})
        {
            const auto X=C+Ray*Width;
            Try(X,Near ? -Up : Up);
            // Освободившийся сектор может быть перекрыт ровно по радиусу.
            // Площадку за препятствием проверять с обеих сторон от него.
            if (I==Avoid)
                for (double Shift:{-40.,40.}) Try(X+(Up^Ray)*Shift,Near ? -Up : Up);
        }
        for (const auto Axis:{FVector::ForwardVector,FVector::RightVector})
        {
            const auto Side=FVector::VectorPlaneProject(Axis,Up).GetSafeNormal();
            if (FMath::Abs(Ray|Side)<.25) continue;
            Try(C+FVector::VectorPlaneProject(Ray,Side)*118.+Up*(Near ? -55. : 74.),Side*FMath::Sign(Ray|Side));
        }
    }
    Options.StableSort([](const auto& A,const auto& B){return A.Cost<B.Cost;});
    const int First=P.Route.Num();
    FaceStride::FPlanner Rig(P);
    for (const auto& Option:Options)
    {
        const int K=Option.K;
        const double Distance=(P.HandAt(Base,K)-Option.Site.Head()).Size();
        const double Time=FMath::Max(1.2,2.4*FMath::Pow(Distance/110.*3500./LegForceRate.GetValueOnGameThread(),1./3.));
        for (double T:{Time,Time*1.8})
        {
            if (T>30.) continue;
            P.Route.SetNum(First,EAllowShrinking::No);
            P.RatesOfBody.SetNum(First,EAllowShrinking::No);
            P.TimedThrough=P.Checked=0;
            const int N=FMath::CeilToInt(T*FMath::Clamp(1./FMath::Max(.001,double(P.Host->GetWorld()->GetDeltaSeconds())),60.,240.));
            bool Safe=true;
            for (int J=1;J<=N && Safe;++J)
            {
                auto& S=Append(P,Base,End,T/N);
                S.OpenBeforeLoad=J==N-1;
                Safe=SpreadFromShell(Rig,Base,S,K,Option.Site,double(J)/N);
            }
            if (!Safe) continue;
            auto Touch=P.Route.Last();
            Touch.LastLanding=K;
            Touch.LastPartner=-1;
            // Прикладываем вес пойманного навершия в гнезде вместо
            // свободного конца. Дать тройке время снять прежний момент.
            const double Settle=FMath::Max(T/N,4.*HeadWeight/LegForceRate.GetValueOnGameThread());
            Append(P,Touch,End,Settle);
            if (!Validate(P)) continue;
            UE_LOG(LogTemp,Display,TEXT("Recovery: fourth grip slot %d normal %s after %.3f s"),
                FSample::Slot(K),*Option.Site.Normal.ToString(),T);
            return true;
        }
    }
    return false;
}

// После перехвата равновесие может держаться на одной диагонали.
// Снять внутренний распор на тех же захватах до передачи навигатору.
// Длительность зависит от векторной разницы реакций после торможения.
static void ShareAfterCatch(FPlan& P)
{
    const int Last=P.Route.Num()-1;
    auto& S=P.Route[Last];
    FForces Neutral;
    if (!P.Coupled(S,S,{FVector::UpVector*Weight},{},Neutral,0,nullptr)) return;
    auto State=P.Dynamics;
    auto Loads=P.Effort;
    for (int J=1;J<Last;++J)
        if (!P.Integrate(J,State,Loads)) return;
    double Shift=0.;
    for (int K=0;K<4;++K)
        Shift=FMath::Max(Shift,(Neutral.Feet[K]-Loads.Feet[K]).Size());
    const double Prior=S.Seconds;
    P.LaunchBalance=Last;
    S.Seconds=FMath::Max(Prior,1.05*Shift/P.ForceRate());
    P.TimedThrough=0;
    if (P.PrepareDynamics(Last,true))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Recovery: sharing load %.3f N over %.6f s"),Shift,S.Seconds);
        return;
    }
    // Недостаточный запас: остаётся проверенное исходное распределение.
    P.LaunchBalance=0;
    S.Seconds=Prior;
    P.TimedThrough=Last;
}

// После гашения раскачки возвращаемся в рабочую стойку на существующих
// захватах. Потолочная и напольная пары здесь равноправны. Незаконченный
// перенос не считается контактом, даже если он прерван у самого гнезда.
static bool Regroup(FPlan& P,int WithdrawSlot)
{
    if (!UpperSeats(P)) return false;
    FSample Base=P.Route[0];
    if (Holds(Base)<3 || !Still(P) || Base.Falling || !P.Effort.Hands.Coupled) return false;
    FState End=P.Dynamics;
    End.Velocity=End.Omega=FVector::ZeroVector;
    // Выравнивание посреди обхода плиты уводит гнёзда от удерживаемых
    // когтей. Сохранить наклон до построения продолжения между гранями.
    const bool Rim=Suspension::AcrossRim(Base);
    if (!Rim) End.Orientation=LevelFace(End.Orientation);
    int Remove=INDEX_NONE;
    double Floor=0.,Count=0.;
    for (int K=0;K<Base.Count();++K)
    {
        if (!Base.Loaded(K)) { Base.Missing|=1<<K; continue; }
        if (FSample::Slot(K)==WithdrawSlot) Remove=K;
        const auto& Foot=Base.Foot(K);
        if (Foot.Normal.Z>.9999 && FMath::Abs(End.Center.Z-Foot.Point.Z-105.)<32.)
        {
            Floor+=Foot.Point.Z;
            ++Count;
        }
    }
    if (Count && !Rim) End.Center.Z=Floor/Count+105.;
    Base.Swing=Base.Partner=-1;
    const auto Rate=LegForceRate.GetValueOnGameThread();
    if (!(Rate>0.)) return false;
    double Unload=0.,Release=0.;
    auto Released=Base;
    if (Remove>=0)
    {
        FForces Remaining;
        if (!P.Coupled(Base,Base,{FVector::UpVector*Weight},{},Remaining,1<<Remove,nullptr)) return false;
        for (int K=0;K<Base.Count();++K)
            Unload=FMath::Max(Unload,(P.Effort.Feet[K]-Remaining.Feet[K]).Size()/Rate);
        // У разгруженной кисти реакция нулевая, но после расцепления
        // вес навершия действует с другим плечом. Перераспределить момент
        // на тройке до начала вылета, пока кисть ещё неподвижна.
        Released.Missing|=1<<Remove;
        Released.Foot(Remove).Tripod=false;
        FSample Rest;
        Release=SettleTime(P,Released,Remaining,Rest);
        if (Release<0. || Release>30. || Unload>30.) return false;
    }
    // При отводе от постоянной преграды глаз тоже должен пройти сбоку.
    // Не меняем захват до разгрузки, начальную и конечную касательные
    // сохраняем, а отдачу от боковой дуги учитываем вместе с остальными.
    FVector Side=FVector::ZeroVector;
    if (Remove>=0)
    {
        const auto& Site=Base.Foot(Remove);
        const auto Ray=Site.Head()-P.Center(Base);
        Side=(Site.Normal^Ray).GetSafeNormal();
    }
    const double Hz=FMath::Clamp(1./FMath::Max(.001,double(P.Host->GetWorld()->GetDeltaSeconds())),60.,240.);
    for (double T:{.8,1.6,3.2})
    for (double Offset:{0.,-16.,16.,-28.,28.})
    {
        if (Offset && Side.IsZero()) continue;
        Begin(P);
        if (Remove>=0)
        {
            const double Transfer=FMath::Max(.02,1.1*Unload);
            const int Steps=FMath::CeilToInt(Hz*Transfer);
            for (int J=1;J<=Steps;++J)
            {
                auto& S=Append(P,Base,P.Dynamics,Transfer/Steps);
                S.Unload=Remove;
                S.RelayLeft=Steps-J;
                S.Transfer=double(J)/Steps;
                S.OpenBeforeLoad=J==Steps;
            }
            Append(P,Released,P.Dynamics,FMath::Max(.02,Release));
        }
        const int N=FMath::CeilToInt(T*Hz);
        const FArc Arc{P.Dynamics,End,T};
        bool Safe=true;
        FSweepBatch Sweep;
        for (int J=1;J<=N && Safe;++J)
        {
            const double U=double(J)/N;
            auto& S=Append(P,Base,Arc.At(U),T/N);
            // Fit переносит только уцелевшие захваты. Движение остальных
            // строится отдельно, включая выравнивание кисти перед посадкой.
            S.InterceptMask=Base.Missing;
            if (Remove>=0) S.InterceptMask|=1<<Remove;
            Safe=Arrest::Fit(P,Base,S,true);
            for (int K=0;K<Base.Count() && Safe;++K)
                if (S.InterceptMask&(1<<K)) Safe=Withdraw(P,Base,S,K,U);
            S.InterceptMask=0;
            if (Safe && Offset && U<.8)
            {
                const auto Frame=P.Roots[WithdrawSlot]*S.Body;
                auto& Points=S.Points[WithdrawSlot];
                const double Bend=Smooth((U-.06)/.31)*Smooth((.8-U)/.32);
                const auto Shift=Frame.InverseTransformVector(Side*(Offset*Bend));
                for (int L=2;L<Points.Num();++L)
                    Points[L]+=Shift*Smooth(double(L-1)/(Points.Num()-3));
                Safe=FitBow(Points,Points,P.Limits[WithdrawSlot]);
                S.Foot(Remove).Point=Frame.TransformPosition(Points.Last());
            }
            // Не подбирать новый захват, пока не проверен весь отвод.
            if (Safe && Remove>=0) Safe=P.Clear(P.Route.Last(1),S,Sweep,true);
        }
        if (!Safe) continue;
        const auto Last=P.Route.Last();
        Append(P,Last,End,T/N);
        if (Holds(Last)==3 && !RestoreGrip(P,End,WithdrawSlot)) continue;
        if (!P.TimedThrough && !Validate(P)) continue;
        if (P.OnFeet() && !Rim && Remove<0 && Count==4 && Holds(Last)==4 && !(Last.Missing&15))
            ShareAfterCatch(P);
        UE_LOG(LogTemp,Display,TEXT("Recovery: regrouped %d grips at %s, withdrew %d"),Holds(Last),
            *End.Center.ToString(),WithdrawSlot);
        return P.PrepareUpperRigs();
    }
    return false;
}
