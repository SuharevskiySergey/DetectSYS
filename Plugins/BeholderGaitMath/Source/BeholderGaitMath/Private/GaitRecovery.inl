// Внутри GaitSurface::Motion. Подключаем свободные гнёзда к расчёту
// из фактического положения глаз, не выдвигая их для разведки.
static bool UpperSeats(FPlan& P)
{
    if (P.Assist) return true;
    auto& Base=P.Route[0];
    FSample Live=Base;
    Live.Upper.SetNum(4);
    for (int K=4;K<8;++K)
    {
        const int I=FSample::Slot(K);
        auto* Last=ActorAt(P.Legs[I].Get(),"Sections",40,39);
        const auto* R=ValueOf<FRotator>(Last,"LastRotation");
        const auto* Angles=ValueOf<FVector>(P.Drivers[I].Get(),"Leg7ZLidCurrent");
        const auto* Points=Chain(P.Legs[I].Get());
        if (!R || !Angles || !Points || Points->Num()!=Base.Points[I].Num() ||
            Flag(P.Drivers[I].Get(),"Leg7ZRunning") || Flag(P.Drivers[I].Get(),"Leg7ZMeleeActive")) return false;
        const auto Frame=P.Roots[I]*Base.Body;
        Live.Points[I]=*Points;
        Live.Last[I]=R->Quaternion();
        Live.Foot(K).Point=Frame.TransformPosition(Points->Last());
        Live.Foot(K).Rotation=Frame.GetRotation()*Live.Last[I];
        Live.Foot(K).Angles=Conditions.FindChecked(P.Host).Lookout[I]>0. ? FVector::ZeroVector : *Angles;
    }
    Base=MoveTemp(Live);
    P.Assist=true;
    return true;
}

// Сначала проверить доступные потолок и боковые стенки. Реальное
// зацепление отделяет баллистический участок от торможения на кистях.
static bool CatchAbove(FPlan& P,FVector Direction)
{
    if (!UpperSeats(P)) return false;
    const auto Base=P.Route[0];
    const auto& Health=Conditions.FindChecked(P.Host).Health;
    FAnchor Hooks[4];
    int Count=0;
    for (int K=4;K<8;++K)
    {
        const int I=FSample::Slot(K);
        if (Health[I]>0. && P.BraceSite(Base,K,{},Direction,Hooks[K-4],true)) ++Count;
    }
    if (Count<3) return false;
    for (double Air:{.145,.105,.075})
    {
        FState Hit=P.Dynamics;
        Hit.Advance({},Air);
        const double Brake=FMath::Max(.18,Hit.Velocity.Size()/940.);
        FState End=Hit;
        End.Center+=Hit.Velocity*(.5*Brake);
        End.Orientation=(FQuat::MakeFromRotationVector(Hit.Omega*(.5*Brake))*Hit.Orientation).GetNormalized();
        End.Velocity=End.Omega=FVector::ZeroVector;
        Begin(P);
        FaceStride::FPlanner Rig(P);
        bool Safe=true;
        constexpr int N=64;
        for (int J=1;J<=N && Safe;++J)
        {
            const double U=double(J)/N;
            FState At=P.Dynamics;
            At.Advance({},Air*U);
            auto& S=Append(P,Base,At,Air/N);
            S.Ballistic=true;
            S.Falling=J<N;
            S.OpenBeforeLoad=J>=N-1;
            S.Missing=255;
            for (int K=0;K<8 && Safe;++K)
            {
                if (K<4 || !Hooks[K-4].Tripod) Safe=Withdraw(P,Base,S,K,U);
                else
                {
                    const auto& Goal=Hooks[K-4];
                    if (Base.Points[FSample::Slot(K)].Last().IsZero())
                        Safe=Arrest::ReachHook(Rig,Base,S,K,Goal,U);
                    else
                    {
                        auto& Wrist=S.Foot(K);
                        if (J==N) Wrist=Goal;
                        else
                        {
                            const double Turn=Smooth(U/.84);
                            Wrist=FAnchor();
                            Wrist.Normal=Goal.Normal;
                            Wrist.Point=FMath::Lerp(Base.Foot(K).Head(),Goal.Head()+Goal.Normal*
                                (12.*(1.-Smooth((U-.84)/.16))),Turn);
                            Wrist.Rotation=FQuat::Slerp(Base.Foot(K).Rotation,Goal.Rotation,Turn);
                            Wrist.Angles=FMath::Lerp(Base.Foot(K).Angles,Goal.Angles,Turn);
                            if (U>=.84 && Goal.Grip>0.) { Wrist.Grip=Goal.Grip; Wrist.Offset=-Goal.Normal*.8; }
                        }
                        Safe=Rig.Shape(S,K,Base,1.);
                    }
                    if (J==N) S.Missing&=~(1<<K);
                }
            }
        }
        if (!Safe) continue;
        const FSample Gripped=P.Route.Last();
        const FArc Stop{Hit,End,Brake};
        for (int J=1;J<=32 && Safe;++J)
        {
            auto& S=Append(P,Gripped,Stop.At(J/32.),Brake/32.);
            Safe=Arrest::Fit(P,Gripped,S);
        }
        if (Safe && Validate(P)) return P.PrepareUpperRigs();
    }
    return false;
}

// Вертикальный спуск по команде с потолка. Для ускорений a и b и
// расстояния H скорость переключения следует из H=v²/(2a)+v²/(2b).
// Последние сантиметры торможения проходят на трёх опорах. Четвёртая
// остаётся свободной до гашения скорости и садится на обратном ходе.
static bool Drop(FPlan& P,const FGoal& Goal)
{
    const auto Base=P.Route[0];
    const auto A=P.Dynamics;
    const auto Delta=A.Center-Goal.Center;
    if (!P.Assist || Delta.Z<65. || Delta.Size2D()>.001 || !A.Velocity.IsNearlyZero() ||
        !A.Omega.IsNearlyZero() || !A.Orientation.Equals(Goal.Orientation.Quaternion(),1.e-6) ||
        !Goal.Velocity.IsZero() || !Goal.AngularVelocity.IsZero() || A.Orientation.GetAxisZ().Z<.999) return false;
    FAnchor Feet[4];
    int Ceiling=0;
    for (int K=0;K<8;++K)
    {
        if (Base.Loaded(K) && Base.Foot(K).Normal.Z<-.99) ++Ceiling;
        if (K>=4) continue;
        const int I=FSample::Slot(K);
        const auto Out=((P.Roots[I]*Base.Body).GetLocation()-A.Center).GetSafeNormal2D();
        if (!Base.Points[I].Last().IsZero() || Conditions.FindChecked(P.Host).Health[I]<=0. ||
            !P.FindFoot(K,Goal.Center+Out*122.,145.,Feet[K],true) ||
            FMath::Abs(Goal.Center.Z-Feet[K].Point.Z-105.)>.01) return false;
    }
    if (Ceiling<3) return false;
    const auto Up=FVector::UpVector;
    constexpr double Down=2156.,Brake=196.,Sink=12.,Impact=112.;
    const double Distance=Delta.Z-14.;
    const double Peak=FMath::Sqrt((2.*Distance+Impact*Impact/Brake)/(1./Down+1./Brake));
    const double Boost=Peak/Down,Coast=(Peak-Impact)/Brake,Compress=2.*(14.+Sink)/Impact;
    const double RecoverTime=FMath::Max(.52,Goal.Seconds-Boost-Coast-Compress);
    if (RecoverTime>120.) return false;
    Begin(P);
    FaceStride::FPlanner Rig(P);
    FState Start=A;
    double Time=0.;
    for (int Phase=0;Phase<2;++Phase)
    {
        const double T=Phase ? Coast : Boost;
        const FWrench Field{Up*(Phase ? FieldLimit : -FieldLimit),FVector::ZeroVector};
        const int N=FMath::Max(48,FMath::CeilToInt(T*120.));
        for (int J=1;J<=N;++J)
        {
            const double U=double(J)/N;
            auto At=Start;
            At.Advance(Field,T*U);
            auto& S=Append(P,Base,At,T/N);
            S.VerticalThrust=Phase ? 1 : -1;
            S.Missing=255;
            S.OpenBeforeLoad=J==N || (Phase && J==N-1);
            for (int K=0;K<8;++K)
            {
                if (K>=3)
                {
                    if (!Withdraw(P,Base,S,K,FMath::Min(1.,(Time+T*U)/(Boost+.12)))) return false;
                }
                else
                {
                    const double Reach=Phase ? FMath::Clamp((U-.24)/.76,0.,1.) : 0.;
                    if (!Arrest::ReachHook(Rig,Base,S,K,Feet[K],Reach)) return false;
                    if (Reach>=1.) S.Missing&=~(1<<K);
                }
            }
        }
        Start.Advance(Field,T);
        Time+=T;
    }
    const auto Hit=P.Route.Last();
    FState Low=Start;
    Low.Center=Goal.Center-Up*Sink;
    Low.Velocity=FVector::ZeroVector;
    FState End=Low;
    End.Center=Goal.Center;
    for (const auto& Arc:{FArc{Start,Low,Compress},FArc{Low,End,RecoverTime}})
    {
        const bool Rising=Arc.A.Velocity.IsNearlyZero();
        const int N=FMath::Max(64,FMath::CeilToInt(Arc.T*90.));
        for (int J=1;J<=N;++J)
        {
            const double U=double(J)/N;
            auto& S=Append(P,Hit,Arc.At(U),Arc.T/N);
            if (!Arrest::Fit(P,Hit,S)) return false;
            if (Rising)
            {
                if (!Arrest::ReachHook(Rig,Hit,S,3,Feet[3],U)) return false;
                if (J==N) S.Missing&=~(1<<3);
                S.OpenBeforeLoad=J==N-1;
            }
        }
    }
    return Validate(P);
}

// На сходе с выступа закрытого когтя шар может встретить дорожку
// раньше, чем кисти успеют принять нагрузку. До касания — свободный
// ход; затем гасим только нормальную скорость в полосе упругого
// контакта. Касательный импульс не может превысить μ Jn.
static bool SettleShell(FPlan& P,const FRollSlice& Roll)
{
    const auto Base=P.Route[0];
    const auto& A=P.Dynamics;
    const auto Up=FVector::UpVector;
    const double Gap=A.Center.Z-Roll.Pivot.Point.Z-P.Radius-GaitClaws::Clearance;
    constexpr double Compression=.08;
    const bool Resting=!Roll.ProtectEye && FMath::Abs(Gap+Compression)<.001 && FMath::Abs(A.Velocity.Z)<.001;
    if (Holds(Base) || (!Resting && (A.Velocity.Z>=0. || Gap<0.)) || (Roll.ProtectEye && Gap>2.) ||
        !P.PatchCurrent(Roll.Pivot) || Roll.Pivot.Normal.Z<.99999) return false;
    for (int K=0;K<Base.Count();++K) if (!Base.Points[FSample::Slot(K)].Last().IsZero()) return false;
    // При позднем возврате поля торможение начинается ещё до удара.
    const bool Thrust=!Conditions.FindChecked(P.Host).Suppressed && !Resting;
    const double Square=A.Velocity.Z*A.Velocity.Z+(Thrust ? -392. : 1960.)*Gap;
    if (!Resting && Square<=0.) return false;
    const double Speed=Resting ? 0. : FMath::Sqrt(Square);
    const double Air=Resting ? 0. : 2.*Gap/(Speed-A.Velocity.Z);
    FState At=A;
    Begin(P);
    P.RollPath.Add(Roll);
    P.Route[0].RollIndex=0;
    const FVector Arm=-Up*Radius;
    auto Advance=[&](const FWrench& Load,double Dt,bool Contact,FVector Resistance=FVector::ZeroVector)
    {
        // Точно те же две половины, что в исполнителе. В частности,
        // момент трения и исходное вращение могут иметь разные оси.
        At.Advance(Load,.5*Dt);
        At.Advance(Load,.5*Dt);
        auto& S=Append(P,Base,At,Dt);
        S.RollIndex=P.RollPath.Num();
        S.Ballistic=!Contact && !Thrust;
        S.VerticalThrust=!Contact && Thrust ? 1 : 0;
        auto& Slice=P.RollPath.AddDefaulted_GetRef();
        Slice.ProtectEye=Roll.ProtectEye;
        Slice.Velocity=At.Velocity;
        Slice.Omega=At.Omega;
        Slice.Friction=Roll.Friction;
        Slice.Pushes=Roll.Pushes;
        if (Contact)
        {
            Slice.Pivot=Roll.Pivot;
            Slice.Pivot.Point=FVector(At.Center.X,At.Center.Y,Roll.Pivot.Point.Z);
            Slice.Ground.Force=Load.Force;
            // Момент касательной реакции Resolve восстановит по плечу.
            Slice.Ground.Torque=Resistance;
        }
        for (int K=0;K<S.Count();++K)
        {
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*S.Body;
            S.Foot(K).Point=Frame.GetLocation();
            S.Foot(K).Rotation=Frame.GetRotation()*S.Last[I];
        }
    };
    if (Air>1.e-10)
    {
        P.RollPath[0].Pivot={};
        Advance({Thrust ? Up*FieldLimit : FVector::ZeroVector,FVector::ZeroVector},Air,false);
        // Первая встреча с материалом — граница, до неё нет реакции.
        auto& Pivot=P.RollPath.Last().Pivot;
        Pivot=Roll.Pivot;
        Pivot.Point=FVector(At.Center.X,At.Center.Y,Roll.Pivot.Point.Z);
    }
    auto Press=[&](double T,double N,bool Coast)
    {
        const auto Drift=FVector::VectorPlaneProject(.01*At.Velocity+(At.Omega^Arm),Up);
        const double Grip=Roll.Friction*N;
        FVector Shear=(-Drift/(T*(1./Mass+Radius*Radius/Inertia))).GetClampedToMaxSize(Grip);
        FVector Drag=FVector::ZeroVector;
        if (Coast)
        {
            // На плоскости I + mR² — инерция относительно точки качения.
            // Сопротивление замедляет вращение, трение — центр. Не тратить
            // один и тот же предел трения на устранение скольжения дважды.
            const auto Spin=At.Omega+(Arm^Shear)*(T/Inertia);
            constexpr double AboutContact=Inertia+Mass*Radius*Radius;
            const double MaxDrag=FMath::Min(GaitRoll::FSurface::Resistance*Radius*N,
                FMath::Max(0.,Grip-Shear.Size())*AboutContact/(Mass*Radius));
            Drag=(-FVector::VectorPlaneProject(Spin,Up)*(AboutContact/T)).GetClampedToMaxSize(MaxDrag);
            Shear+=(Arm^Drag)*(Mass/AboutContact);
            const double Twist=.025*N*Inertia/(Mass*Radius);
            Drag.Z=FMath::Clamp(-Spin.Z*Inertia/T,-Twist,Twist);
        }
        FWrench Load;
        Load.Add(Arm,Shear+Up*N);
        Load.Torque+=Drag;
        Advance(Load,T,true,Drag);
    };
    if (!Resting)
    {
        const double T=2.*Compression/Speed;
        Press(T,Weight+.01*Mass*Speed/T,false);
    }
    if (!Roll.ProtectEye)
    {
        // Удар не обнуляет боковой ход и вращение. Проверять короткими
        // окнами: под следующим участком шара может уже не быть пола.
        for (int J=0;J<30 && (!At.Velocity.IsNearlyZero() || !At.Omega.IsNearlyZero());++J)
            Press(1./120.,Weight,true);
        if (At.Velocity.IsNearlyZero() && At.Omega.IsNearlyZero())
            Advance({Up*Weight,FVector::ZeroVector},1./120.,true);
    }
    return Validate(P);
}

// После потери поля или цели начинаем с последнего измеренного импульса.
enum class EAirPath { Land, Fold, Carry };
static bool Falling(FPlan& P,bool Field,bool& More,EAirPath Path,uint8 Allowed=255,double Window=.05,
    bool* TriedLanding=nullptr)
{
    const bool SeekFloor=Path==EAirPath::Land;
    const FState A=P.Dynamics;
    const auto& Health=Conditions.FindChecked(P.Host).Health;
    if (SeekFloor && (Allowed!=255 || !Health[0] || !Health[2] || !Health[4] || !Health[6] ||
        A.Orientation.GetAxisZ().Z<.8) && !UpperSeats(P)) return false;
    const FSample Base=P.Route[0];
    const FVector Up=FVector::UpVector;
    const FWrench Applied{Field ? Up*FieldLimit : FVector::ZeroVector,FVector::ZeroVector};
    const double Accel=Field ? 196. : -980.;
    const double Stop=Field ? FMath::Max(0.,-A.Velocity.Z/Accel) : 0.;
    if (Field && Stop<1.e-6) return false;
    // Выбираем первую достижимую высоту зацепления, оставляя ход для
    // амортизации. Сравниваем её с тормозным путём до взмаха кистями.
    FPatch Deck;
    const bool Below=P.Probe(A.Center,A.Center-Up*600.,Deck) && Deck.Normal.Z>.999;
    const double Height=Below ? A.Center.Z-Deck.Point.Z : BIG_NUMBER;
    double Air=SeekFloor ? (Field ? Stop : .25) : Field ? FMath::Min(Stop,Window) : Window;
    bool Land=false;
    const double Reserve=Height-P.Radius;
    const bool Close=Reserve<22.;
    // При срыве качения пара у нижней дуги не может раскрыться между
    // шаром и полом. До контакта боковых кистей не рассчитываем даже
    // на нормальную реакцию дорожки: пробуем короткий свободный вылет.
    const bool Rolling=Close && !Field && A.Omega.Size2D()>.1;
    if (SeekFloor && Below && Reserve>.10)
    {
        // Чем больше скорость, тем раньше нужно зацепиться: запас
        // хода до поверхности расходуется на тормозной путь v²/(2a).
        const double Cushion=P.Radius+14.;
        const double Reach=FMath::Clamp((2720.*Cushion+A.Velocity.Z*A.Velocity.Z-2.*Accel*Height)/
            (2720.-2.*Accel)+12.,142.,180.);
        // У самого пола, например при потере поля в низком парении,
        // даже два сантиметра свободного падения могут исчерпать весь
        // запас на сжатие лап. Торможение начинается только после касания.
        const double Fall=Close ? FMath::Min(.5,.04*FMath::Square(Reserve-.10)) :
            FMath::Max(2.,Height-Reach);
        const double Square=A.Velocity.Z*A.Velocity.Z-2.*Accel*Fall;
        if (Square>0.)
        {
            double Touch=(-A.Velocity.Z-FMath::Sqrt(Square))/Accel;
            // На восходящей части дуги следующий закрытый коготь уже
            // идёт вниз относительно центра. Раньше подхватить боками.
            if (Rolling) Touch=FMath::Min(Touch,A.Velocity.Z>0. ? .003 : .012);
            if (Touch>0. && Touch<=.58 && (!Field || Touch<Stop))
            {
                Air=Touch;
                Land=true;
            }
        }
    }
    if (SeekFloor && Field && Stop>.58 && !Land) Air=.25;
    More=!Land && (!Field || Air<Stop);
    FState Contact=A;
    Contact.Advance(Applied,Air);
    FAnchor Sites[8];
    if (Land)
    {
        if (TriedLanding) *TriedLanding=true;
        // По одной ближайшей исправной кисти на сектор. Сравниваем
        // высоты реальных гнёзд с учётом вращения до момента касания.
        FSample Landing=Base;
        P.Orient(Landing,Contact.Orientation,Contact.Center);
        TArray<int,TInlineAllocator<8>> Candidates;
        for (int K=0;K<Base.Count();++K)
            if ((Allowed&(1<<K)) && Health[FSample::Slot(K)]>0.) Candidates.Add(K);
        auto Socket=[&](int K){return (P.Roots[FSample::Slot(K)]*Landing.Body).GetLocation();};
        auto Cost=[&](int K)
        {
            const double Z=Socket(K).Z-Contact.Center.Z;
            return Rolling ? FMath::Abs(Z) : Z;
        };
        Candidates.StableSort([&](int K,int L){return Cost(K)<Cost(L);});
        int Found=0;
        for (int K:Candidates)
        {
            auto Radial=(Socket(K)-Contact.Center).GetSafeNormal2D();
            if (Radial.IsZero()) continue;
            const auto Ray=Contact.Center+Radial*(Rolling ? 125. : Socket(K).Z>Contact.Center.Z ? 106. : 137.);
            FAnchor Site;
            if (K<4 ? !P.FindFoot(K,Ray,240.,Site,true) :
                (!P.Probe(Ray,Ray-Up*240.,Site) || Site.Normal.Z<.99 || !P.Plant(Base.Foot(K),Site))) continue;
            if (FMath::Abs(Site.Point.Z-Deck.Point.Z)>4. ||
                Algo::AnyOf(Sites,[&](const FAnchor& Old){return Old.Tripod && (Old.Point-Site.Point).Size()<48.;})) continue;
            Sites[K]=Site;
            if (++Found==4) break;
        }
        if (Found<4) return false;
    }
    Begin(P);
    FaceStride::FPlanner Rig(P);
    bool Fold=false;
    for (int K=0;K<Base.Count();++K)
        if (Path!=EAirPath::Carry && !Sites[K].Tripod && !Base.Points[FSample::Slot(K)].Last().IsZero()) Fold=true;
    const int N=FMath::Max(Land || Fold ? 56 : 1,FMath::CeilToInt(Air*120.));
    for (int J=1;J<=N;++J)
    {
        const double U=double(J)/N;
        FState State=A;
        State.Advance(Applied,U*Air);
        auto& S=Append(P,Base,State,Air/N);
        S.Missing=(1<<S.Count())-1;
        S.Ballistic=!Field;
        S.VerticalThrust=Field ? 1 : 0;
        S.Falling=!Field && !(Land && J==N);
        S.OpenBeforeLoad=Land && (J==N-1 || J==N);
        for (int K=0;K<S.Count();++K)
        {
            const int I=FSample::Slot(K);
            if (!Sites[K].Tripod)
            {
                if (Fold && !Base.Points[I].Last().IsZero())
                {
                    if (!Withdraw(P,Base,S,K,U)) return false;
                    continue;
                }
                const auto Root=P.Roots[I]*S.Body;
                auto& Hand=S.Foot(K);
                Hand.Rotation=Root.GetRotation()*S.Last[I];
                Hand.Point=Root.TransformPosition(S.Points[I].Last())+Hand.Offset+Hand.Normal*(Hand.Grip>0. ? .8 : 0.);
                continue;
            }
            const auto& Goal=Sites[K];
            if (Rolling && Base.Points[I].Last().IsZero())
            {
                // Сначала выдвинуть прямые секции вдоль оси гнезда.
                // Изгибать короткую толстую часть у корня ещё нельзя.
                const auto Frame=P.Roots[I]*S.Body;
                const auto Rest=Frame.GetRotation()*Base.Last[I];
                auto& Hand=S.Foot(K);
                if (J==N)
                {
                    Hand=Goal;
                    S.Missing&=~(1<<K);
                }
                else
                {
                    const double Bend=Smooth((U-.24)/.58);
                    const auto Start=Frame.GetLocation()+Rest.GetAxisZ()*(44.*Smooth(U/.35));
                    const auto End=Goal.Head()+Up*(16.*(1.-Smooth((U-.82)/.18)));
                    Hand=FAnchor();
                    Hand.Normal=Goal.Normal;
                    Hand.Point=FMath::Lerp(Start,End,Bend);
                    Hand.Rotation=FQuat::Slerp(Rest,Goal.Rotation,Bend);
                    Hand.Angles=FreeAngles(FMath::Lerp(Base.Foot(K).Angles,Goal.Angles,Bend));
                }
                if (!Rig.Shape(S,K,Base,1.)) return false;
                continue;
            }
            auto& Foot=S.Foot(K);
            if (J==N)
            {
                Foot=Goal;
                S.Missing&=~(1<<K);
            }
            else
            {
                const auto Frame=P.Roots[I]*S.Body;
                const bool Around=Frame.GetLocation().Z>State.Center.Z &&
                    Base.Points[I].Last().IsZero();
                const double Extend=Smooth((U-(Around ? .26 : 0.))/(Around ? .60 : .86));
                const double Turn=Smooth((U-(Around ? .23 : .12))/(Around ? .52 : .64));
                const FVector From=Frame.TransformPosition(Base.Points[I].Last());
                // Верхняя лапа сначала выходит наружу, затем поворачивает
                // кисть вниз. Сразу тянуть её к полу сквозь шар нельзя.
                const FVector Clear=Around ? From+(From-State.Center).GetSafeNormal()*(65.*Smooth(U/.30)) : From;
                Foot=FAnchor();
                Foot.Normal=Goal.Normal;
                Foot.Point=FMath::Lerp(Clear,Goal.Head()+Up*(13.*(1.-Smooth((U-.82)/.18))),Extend);
                Foot.Rotation=FQuat::Slerp(Frame.GetRotation()*Base.Last[I],Goal.Rotation,Turn);
                Foot.Angles=FreeAngles(FMath::Lerp(Base.Foot(K).Angles,Goal.Angles,Turn));
            }
            if (!Rig.Shape(S,K,Base,1.))
            {
                UE_LOG(LogTemp,Display,TEXT("Посадка: вылет %d/%d лапа %d"),J,N,I);
                return false;
            }
        }
    }
    if (Land)
    {
        const FSample Stance=P.Route.Last();
        // У нижней дуги высоту нельзя набрать за то же короткое время,
        // что и при посадке после вертикального падения: это потребовало
        // бы от боковых лап одновременно поднять шар и остановить крен.
        const double Brake=FMath::Max3(Rolling ? .34 : .11,Contact.Velocity.Size()/1360.,Contact.Omega.Size()/10.);
        FState Low=Contact;
        Low.Center+=Contact.Velocity*(.5*Brake);
        // Гасим вращение и одновременно выжимаем корпус из нижней дуги,
        // чтобы следующий закрытый глаз не упёрся в дорожку.
        if (Rolling) Low.Center.Z=FMath::Max(Low.Center.Z,Deck.Point.Z+P.Radius+10.+
            .24*FMath::Max(0.,Contact.Velocity.Z));
        Low.Orientation=(FQuat::MakeFromRotationVector(Contact.Omega*(.5*Brake))*Contact.Orientation).GetNormalized();
        Low.Velocity=Low.Omega=FVector::ZeroVector;
        if (Low.Center.Z<Deck.Point.Z+P.Radius+(Close ? .10 : 8.)) return false;
        FState Stand=Low;
        Stand.Center.Z=Deck.Point.Z+105.;
        // После качения ближайшая грань может оказаться боковой.
        // Не переворачивать закреплённые кисти ради исходного верха.
        auto Axis=Low.Orientation.GetAxisZ();
        if (Rolling)
            for (const auto Candidate:{Low.Orientation.GetAxisX(),Low.Orientation.GetAxisY()})
                if (FMath::Abs(Candidate.Z)>FMath::Abs(Axis.Z)) Axis=Candidate;
        Stand.Orientation=(FQuat::FindBetweenNormals(Axis,Axis.Z<0. ? -Up : Up)*Low.Orientation).GetNormalized();
        for (const FArc& Arc:{FArc{Contact,Low,Brake},FArc{Low,Stand,.68}})
        {
            const int Steps=FMath::CeilToInt(Arc.T*120.);
            for (int J=1;J<=Steps;++J)
            {
                auto& S=Append(P,Stance,Arc.At(double(J)/Steps),Arc.T/Steps);
                bool Fits=true;
                if (Rolling)
                {
                    // У длинного рычага не растягивать окологнездовые
                    // секции по старой дуге при смене верхней грани.
                    for (int K=0;K<S.Count() && Fits;++K)
                    {
                        const int I=FSample::Slot(K);
                        if (S.Loaded(K)) Fits=Rig.Shape(S,K,Stance,1.);
                        else
                        {
                            const auto Frame=P.Roots[I]*S.Body;
                            auto& Hand=S.Foot(K);
                            Hand.Rotation=Frame.GetRotation()*S.Last[I];
                            Hand.Point=Frame.TransformPosition(S.Points[I].Last())+Hand.Offset+Hand.Normal*(Hand.Grip>0. ? .8 : 0.);
                        }
                    }
                }
                else Fits=Arrest::Fit(P,Stance,S);
                if (!Fits)
                {
                    UE_LOG(LogTemp,Display,TEXT("Посадка: амортизация %d/%d"),J,Steps);
                    return false;
                }
            }
        }
    }
    return Validate(P) && (!P.Assist || P.PrepareUpperRigs());
}

// Отказ будущего захвата не означает мгновенную остановку. Оставляем
// уцелевшие кисти неподвижными, пока они вместе с полем гасят инерцию.
// Если потеряна одна опора, пробуем вернуть её у места срыва.
static bool StopOnHolds(FPlan& P,int Lost=INDEX_NONE)
{
    const auto Initial=P.Route[0];
    const auto& A=P.Dynamics;
    FAnchor Site;
    if (Lost>=0)
    {
        const auto& Foot=Initial.Foot(Lost);
        if (!P.Probe(Foot.Point+Foot.Normal*3.,Foot.Point-Foot.Normal*24.,Site,Foot.Grip>0.) ||
            (Site.Normal|Foot.Normal)<.99 || !P.Plant(Foot,Site,12.)) return false;
    }
    const double T0=FMath::Max3(Lost>=0 ? .32 : .12,A.Velocity.Size()/540.,A.Omega.Size()/12.);
    for (double Scale:{1.,1.6,2.5})
    {
        const double T=T0*Scale;
        FState End=A;
        End.Center+=A.Velocity*(.5*T);
        End.Orientation=(FQuat::MakeFromRotationVector(A.Omega*(.5*T))*A.Orientation).GetNormalized();
        End.Velocity=End.Omega=FVector::ZeroVector;
        const FArc Brake{A,End,T};
        const int N=FMath::Max(32,FMath::CeilToInt(120.*T));
        Begin(P);
        bool Safe=true;
        for (int J=1;J<=N;++J)
        {
            const double U=double(J)/N;
            auto& S=Append(P,Initial,Brake.At(U),T/N);
            for (int K=0;K<S.Count();++K) if (!Initial.Loaded(K)) S.Missing|=1<<K;
            if (Lost>=0)
            {
                auto& Hand=S.Foot(Lost);
                if (J==N)
                {
                    Hand=Site;
                    S.Missing&=~(1<<Lost);
                }
                else
                {
                    const double W=Smooth(U);
                    Hand.Tripod=false;
                    Hand.Point=FMath::Lerp(Hand.Point,Site.Point,W)+Hand.Normal*(48.*U*(1.-U));
                    Hand.Offset=FMath::Lerp(Hand.Offset,Site.Offset,W);
                    Hand.Rotation=FQuat::Slerp(Hand.Rotation,Site.Rotation,W);
                    Hand.Angles=FMath::Lerp(Hand.Angles,Site.Angles,W);
                    S.OpenBeforeLoad=J==N-1;
                }
            }
            if (!Arrest::Fit(P,Initial,S)) { Safe=false; break; }
        }
        if (Safe && Validate(P)) return true;
    }
    return false;
}

#include "GaitSuspension.inl"
#include "GaitGetUp.inl"
#include "GaitCatchStride.inl"

// При отсутствии следующего желания постепенно гасим обе скорости.
// Конечная точка свободна и определяется доступным тормозным путём.
static bool PlanRecovery(AActor* Body,FPlan& Source)
{
    if (!IsValid(Body) || !Body->GetWorld() || Body->GetWorld()->bIsTearingDown ||
        !Source.Route.IsValidIndex(Source.Cursor) ||
        !Body->GetActorTransform().Equals(Source.Route[Source.Cursor].Body,1.e-6) ||
        IndexOf(Body,"GaitCommandSerial")!=Source.Serial) return false;
    auto P=From(Source);
    if (!P) return false;
    const auto& Status=Conditions.FindChecked(Body);
    const auto A=P->Dynamics;
    const int Obstacle=P->AvoidSlot;
    if (Obstacle>=0)
    {
        const int K=Obstacle/2+4*(Obstacle%2);
        if (K>=P->Route[0].Count() && !UpperSeats(*P)) return false;
        // Преграда встретилась на следующем участке. Она не разрушила
        // текущий захват: снять его можно только после разгрузки.
    }
    auto Order=MakeShared<FMotionOrder>();
    Order->Started=P->Simulated;
    Order->Recovering=true;
    const FSample Initial=P->Route[0];
    const int Count=Holds(Initial);
    const bool Return=Status.Order && Status.Order->Recovering &&
        (Status.Order->Navigator.IsValid() || Status.Order->Interrupted);
    if (Count>=3 && !Status.Neutralized() && Still(Source) &&
        (Obstacle>=0 || (Return && (Source.Coasting || !Source.Suspension.IsEmpty()))))
    {
        if (Regroup(*P,Obstacle))
        {
            Order->Method="Regroup";
            Order->Scheduled=Duration(*P);
            Install(Body,P,Order);
            return true;
        }
        P=From(Source);
        if (!P) return false;
    }
    if (!Count && (Source.Effort.Contact.Force.Z>0. || !Status.Suppressed) && Still(Source) && !Status.Neutralized())
    {
        bool Gathering=false;
        if (GetUp(*P,Gathering))
        {
            Order->Method=Gathering ? "Gather" : "GetUp";
            Order->Continue=Gathering;
            Order->Scheduled=Duration(*P);
            Install(Body,P,Order);
            return true;
        }
        P=From(Source);
        if (!P) return false;
    }
    bool Prepared=false;
    Order->Method="Brake";
    // Поле могло исчезнуть уже в стойке. Пока лапы набирают нагрузку,
    // рассчитывать отдачу напрямую: Track с неподвижными концами дуги
    // преждевременно потребовал бы равновесия с первого полушага.
    const bool Imbalance=Source.Effort.Hands.Coupled && Still(Source) && !Balanced(Source);
    if (Count && !Source.OnTrack() && (Imbalance || !Source.Suspension.IsEmpty() || (Obstacle>=0 && !Still(Source)) ||
        (Status.Suppressed && (Count<=2 || (Source.EdgePass && Suspension::AcrossRim(Initial))))))
    {
        using Suspension::ECatch;
        if ((Count<=4 && !(Imbalance && Count>=3) &&
            (Suspension::Swing(*P,ECatch::Both) || Suspension::Swing(*P,ECatch::Outer) ||
            Suspension::Swing(*P,ECatch::Inner) || Suspension::Swing(*P,ECatch::Lateral))) ||
            Suspension::Swing(*P,ECatch::None))
        {
            Order->Method=Status.Suppressed ? "Swing" : "Damp";
            // Завершать восстановление только после затухания обоих
            // импульсов и выхода на статические усилия во всех гнёздах.
            const auto& Speed=P->RatesOfBody.Last();
            const auto& Load=P->Suspension.Last().Total;
            Order->Continue=!Speed.Linear.IsNearlyZero(1.e-7) || !Speed.Angular.IsNearlyZero(1.e-9) ||
                !Load.Force.Equals(FVector::UpVector*Weight,1.e-5) || !Load.Torque.IsNearlyZero(1.e-6) ||
                Algo::AnyOf(P->Suspension.Last().Hands.Velocity,[](const FVector& V){return !V.IsNearlyZero(1.e-7);}) ||
                ((Return || Obstacle>=0) && Count>=3 && !Still(Source));
            Order->Scheduled=Duration(*P);
            if (Count<=2 && Source.Suspension.IsEmpty())
                UE_LOG(LogTemp,Display,TEXT("Гашение раскачки на подвесе: захватов %d, центр %s"),
                    Count,*P->Dynamics.Center.ToString());
            Install(Body,P,Order);
            return true;
        }
        P=From(Source);
        if (!P) return false;
    }
    if (Source.RollPath.IsValidIndex(Source.Cursor))
    {
        auto Runout=From(Source);
        const auto& Slice=Source.RollPath[Source.Cursor];
        if (Runout && ((Status.Suppressed && Slice.ProtectEye) || (Source.Prescribed && !Slice.ProtectEye)) &&
            SettleShell(*Runout,Slice))
        {
            const auto& Speed=Runout->RatesOfBody.Last();
            Order->Continue=Slice.ProtectEye || !Speed.Linear.IsNearlyZero() || !Speed.Angular.IsNearlyZero() ||
                (!Status.Neutralized() && !Still(Source));
            if (!Slice.ProtectEye) Order->Method="Impact";
            Order->Scheduled=Duration(*Runout);
            Install(Body,Runout,Order);
            return true;
        }
    }
    if (!Status.Suppressed && Source.OnTrack())
    {
        // Торможение после обнаружения преграды. На свободном ходу
        // отделяемся от дорожки, сохраняя обе скорости в момент отрыва.
        const auto& Ground=Source.RollPath[Source.Cursor].Pivot;
        FGoal Goal;
        for (double Time:{.8,1.,1.2})
        {
            Goal.Seconds=Time;
            Goal.Center=A.Center+A.Velocity*(Time*.5);
            Goal.Center.Z=Ground.Point.Z+Source.Radius+12.;
            Goal.Orientation=(FQuat::MakeFromRotationVector(A.Omega*(Time*.5))*A.Orientation).Rotator();
            if (Track(*P,Goal,true)) { Prepared=true; break; }
        }
    }
    if (!Prepared && Count==3 && Obstacle<0)
        for (int K=0;K<Source.Route[Source.Cursor].Count();++K)
            if (!Initial.Loaded(K) && Source.Route[Source.Cursor].Loaded(K) && Status.Health[FSample::Slot(K)]>0.)
            {
                Prepared=StopOnHolds(*P,K);
                if (Prepared) Order->Method="Replant";
                break;
            }
    // Поле может пропасть ещё при затягивании опор у кромки. Если
    // четыре кисти всё ещё держат исходную грань, затормозить и отойти
    // от края на этих кистях. Проверить целиком и выбег, и возврат:
    // без места для нового замаха остаётся обычное торможение.
    if (!Prepared && Source.EdgePass && Obstacle<0 && Count==4 && Status.Suppressed &&
        Status.Order && Status.Order->Navigator.IsValid() && (Initial.Up()|Status.Order->Normal)<-.999 &&
        Initial.Body.GetRotation().Equals(Source.Route[0].Body.GetRotation(),.001))
    {
        const FVector Back=Source.Center(Source.Route[0])-A.Center;
        if (Back.Size()>30. && Back.Size()<100. && (Back|A.Velocity)<0.)
        {
            FGoal Retreat;
            Retreat.Center=A.Center+Back.GetClampedToMaxSize(55.);
            Retreat.Orientation=A.Orientation.Rotator();
            Retreat.Seconds=1.1;
            Prepared=Track(*P,Retreat,false);
            if (Prepared) Order->Method="Retreat";
        }
    }
    if (!Prepared && Obstacle<0 && Count>=2 && Source.EdgePass)
        Prepared=StopOnHolds(*P);
    if (!Prepared && (Count || (!Status.Suppressed && A.Velocity.Z>=-.01)))
    {
        FGoal Goal;
        const double T=FMath::Max3(.42,A.Velocity.Size()/150.,A.Omega.Size()/3.);
        Goal.Center=A.Center+A.Velocity*(.5*T);
        Goal.Orientation=(FQuat::MakeFromRotationVector(A.Omega*(.5*T))*A.Orientation).Rotator();
        Goal.Seconds=T;
        Prepared=Track(*P,Goal,false) || (!Status.Suppressed && Track(*P,Goal,true));
        if (Prepared && Obstacle>=0)
        {
            Order->Method="Brake";
            Order->Continue=!Still(Source);
        }
    }
    if (!Prepared)
    {
        if (Status.Suppressed)
        {
            for (const auto Dir:{FVector::ForwardVector,FVector::RightVector})
            {
                auto Catch=From(Source);
                if (!Catch || !CatchAbove(*Catch,Dir)) continue;
                Order->Method="Catch";
                Order->Scheduled=Duration(*Catch);
                Install(Body,Catch,Order);
                return true;
            }
        }
        P=From(Source);
        if (!P) return false;
        bool TriedLanding=false;
        if (!Falling(*P,!Status.Suppressed,Order->Continue,EAirPath::Land,255,.05,&TriedLanding))
        {
            bool Landed=false;
            // Проверяем и замены двух и более кистей. Не более C(8,4)
            // вариантов; внутри каждой группы сначала ближайшие гнёзда.
            int Healthy=0;
            for (int K=0;K<8;++K) if (Status.Health[FSample::Slot(K)]>0.) Healthy|=1<<K;
            // При торможении в воздухе до высоты захвата все группы
            // дали бы одну и ту же траекторию без контактов.
            for (int Mask=15;TriedLanding && Mask<256;++Mask)
            {
                if ((Mask&Healthy)!=Mask || FMath::CountBits(Mask)!=4) continue;
                P=From(Source);
                if (!P) return false;
                if (Falling(*P,!Status.Suppressed,Order->Continue,EAirPath::Land,Mask)) { Landed=true; break; }
            }
            if (!Landed)
            {
                // Нет полного окна для посадки. Сохраняем свободный ход,
                // а на следующем коротком окне ищем зацеп заново.
                P=From(Source);
                if (!P) return false;
                if (!Falling(*P,!Status.Suppressed,Order->Continue,EAirPath::Fold))
                {
                    P=From(Source);
                    FRollSlice Impact;
                    Impact.Friction=FMath::Max(0.,double(RollGrip.GetValueOnGameThread()));
                    if (!P) return false;
                    if (P->Probe(P->Dynamics.Center,P->Dynamics.Center-FVector::UpVector*600.,Impact.Pivot) &&
                        SettleShell(*P,Impact))
                    {
                        const auto& Speed=P->RatesOfBody.Last();
                        Order->Continue=!Status.Neutralized() || !Speed.Linear.IsNearlyZero() || !Speed.Angular.IsNearlyZero();
                        Order->Method="Impact";
                        Order->Scheduled=Duration(*P);
                        Install(Body,P,Order);
                        return true;
                    }
                    // Если отвод не проходит, движение корпуса всё равно
                    // продолжается. Сначала проверяем свободный полёт с
                    // текущей формой лап. Не увозим закреплённую кисть.
                    // Между толчками нет захватов, но шар опирается на
                    // дорожку. Не заменять качение ожиданием в воздухе:
                    // на следующем участке дуги отрыв может стать доступен.
                    const bool Free=!Count && !Source.OnTrack() && Obstacle<0;
                    bool Clear=false;
                    for (double Window:{.05,.025,.0125,.00625,.003125})
                    {
                        for (const auto Path:{EAirPath::Fold,EAirPath::Carry})
                        {
                            if (Path==EAirPath::Carry ? !Free : Window==.05) continue;
                            P=From(Source);
                            if (!P) return false;
                            if (Falling(*P,!Status.Suppressed,Order->Continue,Path,255,Window))
                            {
                                Clear=true;
                                break;
                            }
                        }
                        if (Clear) break;
                    }
                    if (!Clear)
                    {
                        if (Source.Effort.Hands.Coupled) return false; // прямой расчёт вместо ожидания
                        // Даже самый короткий отрезок может временно
                        // пересекаться с динамической преградой. Сохраняем
                        // импульс и владение, но не обещаем будущий захват
                        // и не копим время для рывка после освобождения.
                        if (!Free || !Source.Running || !Source.Live(Body,false)) return false;
                        const double Retry=Body->GetWorld()->GetTimeSeconds()+.05;
                        if (Source.AirBlocked)
                        {
                            Source.RetryTime=Retry;
                            return true;
                        }
                        P=From(Source);
                        if (!P) return false;
                        P->AirBlocked=true;
                        P->Route[0].Falling=true;
                        P->RetryTime=Retry;
                        P->Credit=0.;
                        Order->Method="Blocked";
                        Order->Reconsider=true;
                        Install(Body,P,Order);
                        return P->Stance(Body);
                    }
                }
            }
        }
        Order->Method=Status.Suppressed ? "Fall" : "Brake";
    }
    Order->Scheduled=Duration(*P);
    Install(Body,P,Order);
    return true;
}
