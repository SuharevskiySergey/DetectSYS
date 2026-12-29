// Прямая с независимой высотой опор. Единицы расстояния — см, времени — с.
// Меняем точки захвата, не масштабируем относительно корпуса уже стоящие лапы.
namespace Reach
{
using namespace GaitDynamics;
// Геометрия в сантиметрах. Темп не меняет ни опор, ни вылета: при
// перестановке одной кисти корпус проходит Flight, между кистями — Relay.
struct FLayout
{
    const double Scale;
    double Flight() const { return 11.25*Scale; }
    double Exchange() const { return 75.*Scale; }
    double Ramp() const { return 36.*Scale; }
    // До отрыва задней кисти центр проходит больше 3,5% ширины
    // опорного квадрата: третья опора нужна уже в начале взмаха.
    static constexpr double Relay=22.5,First=4.,Set=4.5,Short=1.5;
    double HalfPair() const { return Flight()+.5*Relay; }
    double Pitch() const { return Exchange()+2.*HalfPair(); }
    double Lead() const { return First+2.*Set+Short+Ramp()+HalfPair(); }
    double Span(bool Moving) const { return Lead()+2.*Pitch()+(Moving ? Exchange()+HalfPair() : Lead()); }
};

struct FWindow
{
    FPlan& P;
    const FVector Axis,Side,Origin;
    const FLayout Layout;
    const FSample Base;
    bool Uneven=false,ProbeHands=false;
    int Front[2]{},Rear[2]{};
    FSweepBatch Sweeps;
    double Travel=0.;

    FWindow(FPlan& Plan,FVector Direction,FLayout Shape)
        : P(Plan),Axis(Direction),Side(FVector::UpVector^Axis),Origin(P.Dynamics.Center),
          Layout(Shape),Base(P.Route[0]) {}

    bool Ground(const FAnchor& A) const
    {
        if (!A.Tripod || A.Contoured || A.Normal.Z<.999999 || FMath::Abs(A.Point.Z-Origin.Z+105.)>6.01)
            return false;
        for (const auto& Tip:A.Claws)
        {
            const auto* C=Tip.Component.Get();
            if (!C || !C->GetOwner() || C->IsSimulatingPhysics() ||
                C->GetOwner()->Implements<UBeholderContactReceiver>() || C->ComponentHasTag("BeholderCarrier") ||
                Tip.Normal.Z<.999999 || FMath::Abs(Tip.Point.Z-A.Point.Z)>.01 ||
                !AcrossDeck(P,Tip,Origin,Side)) return false;
        }
        return true;
    }

    // Каждую дугу строим от одной исходной цепи. При опоре меняется
    // только положение гнезда; положение и ориентация кисти заданы в мире.
    bool Append(FSample& S,double Distance)
    {
        Travel+=Distance;
        if (ProbeHands)
        {
            // После отказа кисти сначала проверить её путь на новой
            // раскладке. Для этой пробы достаточно последней позы.
            auto& A=P.Route.Last();
            const int K=S.Swing>=0 ? S.Swing : A.Swing;
            if (K>=0 && !P.ClawsClear(A.Feet[K],S.Feet[K]))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach sweep %.3f slot %d: нет зазора для века или когтя"),
                    Travel,FSample::Slot(K));
                return false;
            }
            A=MoveTemp(S);
            return true;
        }
        const FVector Center=Origin+Axis*Travel;
        P.Orient(S,Base.Body.GetRotation(),Center);
        S.Acceleration=FVector::ZeroVector;
        S.Unload=INDEX_NONE;
        S.Transfer=0.;
        if (!Balance(S,Center,S.Swing))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Reach balance %.2f swing %d"),Travel,S.Swing);
            for (int K=0;K<4;++K)
                UE_LOG(LogTemp,Verbose,TEXT("Reach foot %d %s"),K,*(S.Feet[K].Point-Center).ToString());
            return false;
        }
        for (int K=0;K<4;++K)
        {
            const int I=2*K;
            const auto Frame=P.Roots[I]*S.Body;
            const auto& Seed=Base.Points[I];
            const auto& Hand=S.Feet[K];
            S.Last[I]=(Frame.GetRotation().Inverse()*Hand.Rotation).GetNormalized();
            const FVector Terminal=S.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
            const auto Delta=Seed.Last()-Frame.InverseTransformPosition(Hand.Head());
            const auto Up=Frame.InverseTransformVectorNoScale(FVector::UpVector);
            if (!Arch(Seed,Delta,Terminal,Up,P.Limits[I],Smooth(Travel/8.),0.,S.Points[I],true)) return false;
        }
        if (!P.Clear(P.Route.Last(),S,Sweeps,true))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Reach sweep %.3f slot %d: %s"),Travel,Sweeps.Slot,
                Sweeps.Obstruction ? Sweeps.Obstruction : TEXT("geometry"));
            return false;
        }
        P.Route.Add(MoveTemp(S));
        return true;
    }

    bool Shift(double Distance,double Fraction,int Lift=INDEX_NONE)
    {
        FForces To;
        // Дальняя кисть ещё не выдержит полной нагрузки в начале передачи.
        // Строим ориентир по гнёздам, а предел — по фактической дуге в Resolve.
        if (Lift<0)
        {
            for (int K=0;K<4;++K) To.Feet[K]=FVector::UpVector*(.25*Weight);
        }
        else
        {
            const int Bank=(Lift==Front[0] || Lift==Rear[0]) ? 1 : 0;
            const int Third=Lift==Front[1-Bank] ? Rear[1-Bank] : Front[1-Bank];
            const int Near=Lift==Front[1-Bank] ? Rear[Bank] : Front[Bank];
            const auto Line=P.Roots[2*Third].GetLocation()-P.Roots[2*Near].GetLocation();
            const auto Push=Base.Body.TransformVectorNoScale(Line.GetSafeNormal())*(.01*Weight);
            To.Feet[Front[Bank]]=To.Feet[Rear[Bank]]=FVector::UpVector*(.5*Weight);
            To.Feet[Third]=Push;
            To.Feet[Near]-=Push;
        }
        const int Count=4*FMath::Max(2,FMath::CeilToInt(Distance/16.));
        for (int J=1;J<=Count;++J)
        {
            auto S=P.Route.Last();
            S.OpenBeforeLoad=S.MidSwing=S.InCurl=false;
            if (!Append(S,Distance/Count)) return false;
        }
        P.ReachBeats.Add({P.Route.Num()-1,Fraction,Lift,To});
        return true;
    }

    bool Landing(int K,double X,double Y,FAnchor& Site,bool Neutral) const
    {
        const auto Old=P.Route.Last().Feet[K];
        const auto Up=FVector::UpVector;
        const FVector At=Origin+Axis*X+Side*Y-Up*105.;
        // Не ставить три когтя поперёк ребра. У промежуточной опоры
        // допускается сдвиг вдоль пути; выходной квадрат оставляем точным.
        for (double Shift:{0.,-4.,4.,-8.,8.,-12.,12.,-16.,16.,-20.,20.})
        {
            if (Shift && Neutral) break;
            const FVector Ray=At+Axis*Shift;
            FAnchor Test;
            if (!P.Probe(Ray+Up*8.,Ray-Up*8.,Test) || !P.Plant(Old,Test) || !Ground(Test) ||
                FMath::Abs(Test.Point.Z-Old.Point.Z)>6.01 || !Old.Angles.Equals(Test.Angles,.001) ||
                (Old.Grip>0.)!=(Test.Grip>0.)) continue;
            Site=Test;
            return true;
        }
        return false;
    }

    bool Move(int K,double X,double Y,double Distance,bool Neutral=false)
    {
        const auto Old=P.Route.Last().Feet[K];
        const auto Up=FVector::UpVector;
        FAnchor Site;
        if (!Landing(K,X,Y,Site,Neutral)) return false;
        const bool Riser=Old.Component!=Site.Component || FMath::Abs(Site.Point.Z-Old.Point.Z)>.01 ||
            P.Host->GetWorld()->SweepTestByChannel(Old.Point+Up*2.,Site.Point+Up*2.,FQuat::Identity,
                ECC_Visibility,FCollisionShape::MakeSphere(1.95f),P.ContactQuery);
        Uneven|=Riser;
        Site.LandingIndex=P.Landings.Add(Site);
        P.Goals[K]=Site;
        // Увеличиваем плотность по пути кисти, а не по пути корпуса.
        const int Count=2*FMath::Max(12,FMath::CeilToInt((Site.Head()-Old.Head()).Size()/(Riser ? 6. : 12.)));
        for (int J=1;J<=Count;++J)
        {
            auto S=P.Route.Last();
            S.OpenBeforeLoad=J==FMath::CeilToInt(.76*Count);
            S.MidSwing=J*2==Count;
            S.InCurl=J*4>=Count && J*2<=Count;
            // При отрыве и захвате меняется плечо реакции навершия.
            // Резервируем время для перераспределения момента на концах,
            // сохраняя мелкие отсчёты над препятствием в середине дуги.
            const auto Phase=[Count](int Index)
            {
                return Index==0 ? 0. : Index==Count ? 1. : .315+.64*(Index-1)/(Count-2);
            };
            // Два длинных краевых интервала нужны для смены плеча силы.
            // Если двигать кисть там на целый обычный отсчёт, следующий
            // короткий интервал потребует почти мгновенного разгона.
            const double U=J==Count ? 1. : (J-1.)/(Count-2);
            auto& Hand=S.Feet[K];
            if (J==Count)
            {
                Hand=Site;
                S.LastLanding=K;
                S.LastPartner=S.Swing=INDEX_NONE;
            }
            else
            {
                S.Swing=K;
                const double T=Riser ? Smooth((U-.18)/.64) : Smooth(U);
                // Открываем зазор до пересечения ребра даже когда старая
                // и новая опоры находятся по разные стороны целой ступени.
                const double Lift=Riser ? 12.*Smooth(FMath::Min(U,1.-U)/.26) :
                    640.*FMath::Pow(U*(1.-U),3.);
                Hand.Tripod=false;
                Hand.Rotation=FQuat::Slerp(Old.Rotation,Site.Rotation,T);
                Hand.Offset=FMath::Lerp(Old.Offset,Site.Offset,T);
                Hand.Point=FMath::Lerp(Old.Point,Site.Point,T)+Up*Lift;
                Hand.Angles=FMath::Lerp(Old.Angles,Site.Angles,T);
                GaitClaws::Curl(Hand.Angles,U,Lift,P.LidScale,1.);
            }
            if (!Append(S,Distance*(Phase(J)-Phase(J-1)))) return false;
        }
        P.ReachBeats.Add({P.Route.Num()-1,-1.,INDEX_NONE,{}});
        return true;
    }

    bool Build(bool Rolling,double Entry,double Range,bool Stop)
    {
        int Seen=0;
        for (int K=0;K<4;++K)
        {
            const auto& A=Base.Feet[K];
            if (!Ground(A) || !A.Lag.IsZero() || !Base.Loaded(K)) return false;
            const auto R=((P.Roots[2*K]*Base.Body).GetLocation()-Origin).GetSafeNormal2D();
            const int Bank=(R|Side)>0. ? 1 : 0;
            const bool Ahead=(R|Axis)>0.;
            if (FMath::Abs(FMath::Abs(R|Axis)-UE_DOUBLE_SQRT_2*.5)>.001 ||
                (!Rolling && FVector::Dist2D(A.Point,Origin+R*(105.*UE_DOUBLE_SQRT_2))>1.)) return false;
            (Ahead ? Front[Bank] : Rear[1-Bank])=K;
            Seen|=1<<(Bank+2*int(Ahead));
        }
        if (Seen!=15) return false;
        P.FootDrive=P.Flow=true;
        P.ReachAxis=Axis;
        P.ReachScale=Layout.Scale;
        const double Start=Layout.Lead();
        const double Narrow=2.*Start-105.;
        constexpr double Launch=.115;
        int Bank=Base.Repeated(Rear[0]) ? 1 : 0;
        if (Rolling)
        {
            if (Base.LastLanding!=Rear[1-Bank]) return false;
            // При смене масштаба следующая несущая диагональ уже стоит.
            // Направляем центр к её фактической середине.
            const auto Middle=(Base.Feet[Rear[1-Bank]].Point+Base.Feet[Front[1-Bank]].Point)*.5;
            const double Approach=((Middle-Origin)|Axis)-Layout.HalfPair();
            if (Approach<.75*Layout.Exchange() || Approach>1.3*Layout.Exchange() ||
                !Shift(Approach,1.,Front[Bank])) return false;
        }
        else
        {
            const double Sign=Bank ? 1. : -1.;
            if (!Shift(Layout.First+Entry,Launch) || !Shift(Layout.Set,Launch,Rear[Bank])) return false;
            // На проходной точке скорость может быть выше нового темпа.
            // При малом запасе времени сначала погасить разгон, сохраняя
            // прежний распор. Следующая передача разгрузит нужную диагональ.
            if (Entry>0.)
            {
                auto& Goal=P.ReachBeats[0].Goal;
                const double Rate=LegForceRate.GetValueOnGameThread();
                const double Available=Rate*(Layout.First+Entry)/P.Dynamics.Velocity.Size();
                double Need=0.;
                for (int K=0;K<4;++K) Need=FMath::Max(Need,(Goal.Feet[K]-P.Effort.Feet[K]).Size());
                if (Need>Available)
                {
                    double Remaining=0.;
                    for (int K=0;K<4;++K)
                    {
                        Goal.Feet[K]=FMath::Lerp(P.Effort.Feet[K],Goal.Feet[K],.6*Available/Need);
                        Remaining=FMath::Max(Remaining,(P.ReachBeats[1].Goal.Feet[K]-Goal.Feet[K]).Size());
                    }
                    const double Fraction=FMath::Min(Launch,Layout.Set*.5*Weight/(Layout.Exchange()*FMath::Max(1.,Remaining)));
                    P.ReachBeats[0].Fraction=P.ReachBeats[1].Fraction=Fraction;
                }
            }
            if (!Move(Rear[Bank],Narrow+Entry,-Sign*105.,Layout.Short) || !Shift(Layout.Set,Launch) ||
                !Shift(Layout.Ramp(),1.,Front[1-Bank])) return false;
            Bank=1-Bank;
        }
        // Первую пару ставим под будущий пик, вторая и третья вместе
        // с последним перешагиванием возвращают обычный квадрат опор.
        const double Peak=Travel+Layout.HalfPair();
        // Не сдвигать поодиночке последние опоры: найти целый квадрат
        // и изменить расстояние передачи веса перед последней парой.
        const double Nominal=Peak+2.*Layout.Pitch()+Layout.Lead();
        double Finish=0.;
        const double Tail=Range-Nominal;
        for (double Extra:{Tail,0.,4.,-4.,8.,-8.,12.,-12.,16.,-16.,20.,-20.})
        {
            if (FMath::Abs(Extra)>20. || (Tail-Extra<12. && !(Stop && Extra==Tail))) continue;
            bool Fits=true;
            for (int SideIndex=0;SideIndex<2 && Fits;++SideIndex)
            {
                FAnchor Foot;
                const double Y=SideIndex ? 105. : -105.;
                Fits=Landing(Front[SideIndex],Nominal+Extra+105.,Y,Foot,true) &&
                    Landing(Rear[SideIndex],Nominal+Extra-105.,-Y,Foot,true);
            }
            if (Fits) { Finish=Nominal+Extra; break; }
        }
        if (!Finish) return false;
        for (int Pair=0;Pair<3;++Pair)
        {
            const double Sign=Bank ? 1. : -1.;
            const double Target=Peak+Layout.Pitch();
            const double Y=Sign*(Pair ? 105. : 70.);
            const double Forward=Pair==0 ? Target+85. : Pair==1 ? Finish-Narrow : Finish+105.;
            const double Back=Pair==0 ? Target-85. : Finish-105.;
            // У ребра ближайшая свободная точка для передней лапы может
            // оставить заднюю прямо на шве. Искать общий сдвиг обеих опор,
            // пока ни одна ещё не включена в прогноз.
            double Ahead=Forward;
            if (!Pair)
            {
                FAnchor Site;
                for (double DX:{0.,-4.,4.,-8.,8.,-12.,12.,-16.,16.,-20.,20.})
                    if (Landing(Front[Bank],Forward+DX,Y,Site,true) &&
                        Landing(Rear[Bank],Back-DX,-Y,Site,true))
                    {
                        Ahead+=DX;
                        break;
                    }
            }
            if (!Move(Front[Bank],Ahead,Y,Layout.Flight(),Pair==2) || !Shift(Layout.Relay,1.,Rear[Bank]))
                return false;
            // Если пришлось обойти ребро передней кистью, сместить вторую
            // в обратную сторону. Середина несущей диагонали остаётся над
            // запланированным центром передачи на следующем взмахе.
            const double Offset=Pair ? 0. : ((P.Goals[Front[Bank]].Point-Origin)|Axis)-Forward;
            if (!Move(Rear[Bank],Back-Offset,-Y,Layout.Flight(),Pair!=0)) return false;
            if (!Pair) P.ReachJoin=P.Route.Num()-1;
            Bank=1-Bank;
            if (Pair<2 && !Shift(Layout.Exchange()+(Pair ? Finish-Nominal : 0.),1.,Front[Bank])) return false;
        }
        if (!Shift(Layout.Ramp(),Launch) || !Shift(Layout.Set,Launch,Front[Bank]) ||
            !Move(Front[Bank],Finish+105.,Bank ? 105. : -105.,Layout.Short,true) ||
            !Shift(Layout.Set,Launch) || !Shift(.75*Layout.First,.5*Launch)) return false;
        // Подхват коротким шагом с фактической скоростью либо выход до покоя.
        P.ReachExit=P.Route.Num()-1;
        if (!Shift(.25*Layout.First,0.)) return false;
        if (ProbeHands) return true;
        P.Checked=P.Route.Num()-1;
        P.End=P.Route.Last().Body;
        if (FMath::Abs(Travel-Finish)>=.001) return false;
        // Во всех пробах скорости этого окна действуют одни и те же
        // материалы и пределы. Снимок живёт только до выхода из TimeReach.
        // При передаче и исполнении вновь действует проверка живых опор.
        FClockInput Input{P.ForceRate(),P.SpinLimit(),{},P.OnFeet()};
        const auto& Status=Conditions.FindChecked(P.Host);
        for (int I=0;I<8;++I) Input.Health[I]=Status.Health[I];
        int Last[8]{};
        for (int J=0;J<P.Route.Num();++J)
        {
            auto& S=P.Route[J];
            for (int K=0;K<S.Count();++K)
            {
                if (!S.Loaded(K)) continue;
                auto& A=S.Foot(K);
                const auto& Previous=P.Route[Last[K]].Foot(K);
                if (J && P.Route[Last[K]].Loaded(K) && Previous.SameSupport(A))
                    A.ForecastLimit=Previous.ForecastLimit;
                else
                {
                    A.ForecastLimit=MaterialLoad(P,A);
                    Last[K]=J;
                }
            }
        }
        P.Frozen=Input;
        const bool Timed=P.TimeReach();
        P.Frozen.Reset();
        return Timed;
    }
};

// На каждом участке храним только решение по времени. Привязки, траектории
// взмаха и углы когтей принадлежат пространственному окну. При смене скорости
// лишь у разгонных участков могут потребоваться другие промежуточные позы.
struct FClock
{
    FPlan& P;
    const FVector Axis;
    FState State;
    FForces Loads;
    TArray<FForces> Forces;
    TArray<FSpeed> Rates;
    TArray<double> Times;
    TMap<int,FSample> Poses;
    TMap<int,FSample> Delayed;
    int At;
    bool CheckWindow=false;

    explicit FClock(FPlan& Plan)
        : P(Plan),Axis(P.ReachAxis),State(P.Dynamics),Loads(P.Effort),At(P.Cursor)
    {
        Times.SetNumZeroed(P.Route.Num());
        Poses.Reserve(P.Route.Num()-At);
        Rates.SetNum(P.Route.Num());
        Forces.SetNum(P.Route.Num());
    }

    // У всех проб одна сетка. Повторно использовать память, но начинать
    // каждую с действительных скоростей и реакций. Schedule полностью
    // заполняет хвост таблиц до успешного Commit.
    void RestartTrial()
    {
        Poses.Reset();
        Delayed.Reset();
        At=P.Cursor;
        State=P.Dynamics;
        Loads=P.Effort;
        Rates[At]={State.Velocity,State.Omega};
        Forces[At]=Loads;
    }

    const FSample& PoseAt(int J) const
    {
        if (const auto* S=Delayed.Find(J)) return *S;
        return P.Route[J];
    }

    // При смене предела непосредственно перед отрывом можно пройти
    // часть пути следующего взмаха ещё на четырёх опорах. Точки посадки
    // остаются прежними. До следующей кисти возвращаемся на исходную дугу.
    bool DelayLift(const FPlan::FReachBeat& B,double Extra)
    {
        const int Index=&B-P.ReachBeats.GetData();
        if (Extra<=0. || !P.ReachBeats.IsValidIndex(Index+2) ||
            P.ReachBeats[Index+1].Fraction>=0. || P.ReachBeats[Index+2].Fraction!=1.) return false;
        const int Land=P.ReachBeats[Index+1].End;
        const int Last=P.ReachBeats[Index+2].End;
        if (Land==P.ReachJoin) return false;
        const double Span=(P.Center(P.Route[Land])-P.Center(P.Route[B.End]))|Axis;
        // К концу взмаха центр уже рядом с краем треугольника опор.
        // Сначала сократить ход за взмах, потом занимать часть следующей фазы.
        const double Offset=FMath::Max(0.,Extra-.88*Span);
        if (Extra>1.3*Span || Offset>=((P.Center(P.Route[Last])-P.Center(P.Route[Land]))|Axis)) return false;
        FSweepBatch Sweeps;
        Delayed.Reserve(Last-At);
        for (int J=At+1;J<Last;++J)
        {
            const double Delta=J<=B.End ? Extra*(J-At)/(B.End-At) :
                J<=Land ? FMath::Lerp(Extra,Offset,double(J-B.End)/(Land-B.End)) :
                Offset*(Last-J)/(Last-Land);
            if (Delta==0.) break;
            auto& S=Delayed.Add(J,P.Route[J]);
            const auto Center=P.Center(S)+Axis*Delta;
            P.Orient(S,S.Body.GetRotation(),Center);
            S.Acceleration=FVector::ZeroVector;
            if (!Balance(S,Center,S.Swing)) return false;
            for (int I=0;I<8;I+=2)
            {
                const auto Frame=P.Roots[I]*S.Body;
                const auto& Seed=P.Route[J].Points[I];
                const auto Shift=Frame.InverseTransformVector(Axis*Delta);
                if (!Arch(Seed,Shift,Seed[40]-Seed[39],Frame.InverseTransformVectorNoScale(FVector::UpVector),
                    P.Limits[I],1.,0.,S.Points[I],true)) return false;
            }
            if (!P.Clear(PoseAt(J-1),S,Sweeps,true)) return false;
        }
        const int Join=At+Delayed.Num()+1;
        return P.Clear(PoseAt(Join-1),P.Route[Join],Sweeps,true);
    }

    // Обе границы дуги — покой кисти в мире. Вместо независимой оценки
    // касательной по двум соседям согласовать скорости по всей дуге.
    // Крайние интервалы оставлены для передачи момента при смене опоры.
    bool WristCurve(int Last,int K,double Speed,TArray<FVector>& Velocity) const
    {
        if (!(Speed>0.) || K<0 || K>=4 || Last<=At+2) return false;
        const int N=Last-At;
        TArray<double> Upper;
        Upper.SetNumZeroed(N+1);
        Velocity.Init(FVector::ZeroVector,N+1);
        const int Start=PoseAt(At).Swing<0 ? 1 : 0;
        if (!Start) Velocity[0]=Loads.Hands.Velocity[K];
        for (int I=Start+1;I<N-1;++I)
        {
            const auto& A=PoseAt(At+I-1);
            const auto& B=PoseAt(At+I);
            const auto& C=PoseAt(At+I+1);
            const double T=((P.Center(B)-P.Center(A))|Axis)/Speed;
            const double U=((P.Center(C)-P.Center(B))|Axis)/Speed;
            if (!(T>0.) || !(U>0.) || B.Swing!=K) return false;
            const double Pivot=2.*(T+U)-U*Upper[I-1];
            Upper[I]=T/Pivot;
            const auto Point=P.HandAt(B,K);
            Velocity[I]=(3.*((Point-P.HandAt(A,K))*(U/T)+(P.HandAt(C,K)-Point)*(T/U))-
                U*Velocity[I-1])/Pivot;
        }
        for (int I=N-2;I>Start;--I) Velocity[I]-=Upper[I]*Velocity[I+1];
        return true;
    }

    bool Beat(const FPlan::FReachBeat& B,double Out,double BrakePart=1.,double Rebound=0.,double Boost=0.)
    {
        const int N=B.End-At;
        const auto& Start=PoseAt(At);
        const auto& End=PoseAt(B.End);
        const auto Origin=State.Center;
        const double D=(P.Center(End)-Origin)|Axis;
        const double In=State.Velocity|Axis;
        const auto From=Loads;
        const bool Flight=B.Fraction<0.;
        if (Flight) Out=In;
        // Треугольная добавка ускорения плюс плавное снятие остаточной тяги.
        // D=(v0+v1)T/2+a0*T²/12. Выбираем первый положительный корень.
        const double A0=(Loads.Total.Force|Axis)*100./Mass;
        const double Mean=.5*(In+Out+Boost);
        // При внезапном снижении предела тормозим в начале передачи:
        // остаток пути на малой скорости даёт время сменить диагональ.
        const double Disc=Mean*Mean+A0*D*BrakePart/3.;
        if (!(D>0.) || Disc<0. || Mean<=0.)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Reach initial D %.3f A %.3f in %.3f out %.3f"),D,A0,In,Out);
            return false;
        }
        const double ChangeTime=2.*D*BrakePart/(Mean+FMath::Sqrt(Disc));
        double T=ChangeTime+(BrakePart<1. ? (1.-BrakePart)*D/Out : 0.);
        const double Peak=2.*(Out-In)/ChangeTime-A0;
        const bool Ramp=Boost>0. || FMath::Abs(Out-In)>.000001 || FMath::Abs(A0)>.000001;
        if (Ramp && (Flight || N<2)) return false;
        int M=BrakePart<1. ? FMath::Clamp(FMath::RoundToInt(N*BrakePart),2,N-1) : N;
        double TransferStart=0.,TransferTime=T,Restart=0.;
        if (!Flight)
        {
            const double Rate=LegForceRate.GetValueOnGameThread();
            double Minimum=0.;
            for (int K=0;K<4;++K)
                Minimum=FMath::Max(Minimum,(B.Goal.Feet[K]-From.Feet[K]).Size()/Rate);
            if (Minimum>T+1.e-10) return false;
            // При сильном снижении предела отвести весь ресурс по очереди
            // на торможение, смену диагонали и разгон ещё до первого взмаха.
            if (Rebound>0.)
            {
                TransferStart=ChangeTime;
                TransferTime=Minimum/.98;
                Restart=2.*((1.-BrakePart)*D-Out*TransferTime)/(Out+Rebound);
                if (Restart<=0. || TransferTime<=0.) return false;
                T=ChangeTime+TransferTime+Restart;
                M=N-6;
            }
            // При равномерном ходе оставить резерв до отрыва, чтобы
            // при снижении предела было время закончить передачу.
            if (!Ramp && Minimum>.5*T) TransferTime=FMath::Min(T,FMath::Max(.9*T,Minimum/.99));
        }
        FSweepBatch Sweeps;
        const FSample* Prev=&Start;
        // В первом подборе времени геометрия не меняется из-за отказа
        // sweep. Проверяем новую дугу целиком только после проверки тяги.
        // При смене темпа на ходу Fit зависит от результата каждого sweep.
        const bool DeferSweep=!P.TimedForceRate && Ramp && !Flight;
        TArray<FVector> Wrist;
        const int Hand=Flight ? PoseAt(At+1).Swing : INDEX_NONE;
        const bool Curve=Flight && WristCurve(B.End,Hand,In,Wrist);
        double Time=0.;
        for (int I=1;I<=N;++I)
        {
            const int J=At+I;
            const auto& Original=PoseAt(J);
            // Сохраняем узел вершины ускорения и при нечётном остатке.
            const double U=!Ramp ? ((P.Center(Original)-Origin)|Axis)/D :
                I<=M/2 ? .5*I/(M/2) : I<M ? 1.-.5*(M-I)/(M-M/2) : 1.;
            double Until=I<=M ? U*ChangeTime : ChangeTime+(T-ChangeTime)*(I-M)/(N-M);
            double Accel=A0*(1.-U)+Peak*(1.-FMath::Abs(2.*U-1.));
            // Две противоположные треугольные добавки ускорения дают
            // лишний путь Boost*T/2 и нулевое изменение скорости на выходе.
            if (Boost>0.)
                Accel+=(4.*Boost/ChangeTime)*(U<=.5 ? 1.-FMath::Abs(4.*U-1.) : FMath::Abs(4.*U-3.)-1.);
            if (Restart>0. && I>M)
            {
                const double V=FMath::Max(0.,(I-M-2)*.25);
                Until=ChangeTime+TransferTime*FMath::Min(1.,(I-M)*.5)+Restart*V;
                Accel=2.*(Rebound-Out)/Restart*(1.-FMath::Abs(2.*V-1.));
            }
            const double Dt=Until-Time;
            if (!(Dt>0.) || !FMath::IsFinite(Dt)) return false;
            Time=Until;
            const FWrench Need{FVector::UpVector*Weight+Axis*(Accel*.01*Mass)};
            // Крен уже погашен на выходе из первого узла. На взмахе
            // SwingLoads уравновешивает момент на обоих полушагах. Если
            // продолжить здесь линейный спад последнего тормозного момента,
            // прогноз накопит поворот, которого нет при исполнении.
            if (Flight) State.Advance({FVector::UpVector*Weight},Dt);
            else State.AdvanceRamp(Loads.Total,Need,Dt);
            const FSample* Pose=&Original;
            if (!State.Center.Equals(P.Center(Original),1.e-7))
            {
                if (!Ramp || I==N) return false;
                const double X=((State.Center-Origin)|Axis)/D;
                if (!(X>0. && X<1.)) return false;
                auto& S=Poses.Add(J,Original);
                P.Orient(S,State.Orientation,State.Center);
                for (int K=0;K<8;K+=2)
                    for (int L=1;L<=40;++L)
                        S.Points[K][L]=FMath::Lerp(Start.Points[K][L],End.Points[K][L],X);
                Pose=&S;
            }
            if (!Flight && !BalanceAt(*Pose,State.Center,-1,Axis*Accel,nullptr))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach pressure at %d accel %.2f"),J,Accel);
                return false;
            }
            if (!DeferSweep && (Pose!=&Original || Prev!=&PoseAt(J-1)) && !P.Clear(*Prev,*Pose,Sweeps,true))
            {
                // При повторной смене темпа исходный узел уже может
                // находиться на другой дуге. Сохранить его локальный
                // изгиб и неподвижные захваты вместо смешения двух дуг.
                if (Pose==&Original || !P.TimedForceRate ||
                    !Arrest::Fit(P,Original,Poses.FindChecked(J),true) ||
                    !P.Clear(*Prev,*Pose,Sweeps,true)) return false;
            }
            const int Release=(I==N && B.Lift>=0) ? 1<<B.Lift : 0;
            FForces Guide,Next;
            for (int K=0;K<4;++K)
                Guide.Feet[K]=Flight ? From.Feet[K] :
                    FMath::Lerp(From.Feet[K],B.Goal.Feet[K],FMath::Clamp((Time-TransferStart)/TransferTime,0.,1.));
            if (Flight)
            {
                Next=Loads;
                const auto* Future=I<N ? &PoseAt(J+1) : nullptr;
                const double After=Future ? ((P.Center(*Future)-State.Center)|Axis)/In : 0.;
                auto ExitHands=P.HandExit(*Prev,*Pose,Future,Dt,After,{State.Velocity,FVector::ZeroVector});
                if (Curve) ExitHands.Velocity[Hand]=Wrist[I];
                FForces Mid;
                if (!P.SwingLoads(*Prev,*Pose,ExitHands,Dt,Next,&Mid,Release))
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Reach wrist %d at %d/%d dt %.6f"),Hand,I,N,Dt);
                    return false;
                }
                // При дроблении первого интервала нужно время не только
                // на смену плеча, но и на гашение начавшегося крена.
                if (I==1 && Prev->Swing<0)
                    for (int K=0;K<4;++K)
                        if ((Mid.Drive(K)-Loads.Drive(K)).Size()>.24*Dt*LegForceRate.GetValueOnGameThread())
                            return false;
            }
            else if (!P.Coupled(*Prev,*Pose,Need,TranslatingHands(*Pose,State.Velocity,Axis*Accel),Next,Release,&Guide) ||
                !P.LimitEffort(*Pose,Loads,Next,Dt) ||
                !Next.Total.Torque.IsNearlyZero(1.e-7) || (State.Velocity|Axis)<-1.e-6)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach force at %d accel %.2f dt %.6f"),J,Accel,Dt);
                return false;
            }
            Forces[J]=Loads=Next;
            Rates[J]={State.Velocity,FVector::ZeroVector};
            Times[J]=Dt;
            Prev=Pose;
        }
        const double Exit=Restart>0. ? Rebound : Out;
        if (!State.Center.Equals(P.Center(End),1.e-6) || !State.Velocity.Equals(Axis*Exit,1.e-6)) return false;
        if (DeferSweep && !CheckWindow)
        {
            Prev=&Start;
            for (int J=At+1;J<=B.End;++J)
            {
                const auto* Pose=Poses.Find(J);
                if (!Pose) Pose=&PoseAt(J);
                if ((Pose!=&PoseAt(J) || Prev!=&PoseAt(J-1)) && !P.Clear(*Prev,*Pose,Sweeps,true)) return false;
                Prev=Pose;
            }
        }
        At=B.End;
        return true;
    }

    bool Adapt(const FPlan::FReachBeat& B,double Target)
    {
        const auto Initial=State;
        const auto Incoming=Loads;
        const double In=State.Velocity|Axis;
        auto Try=[&](double Out,double Part=1.,double Rebound=0.,double Boost=0.)
        {
            if (Beat(B,Out,Part,Rebound,Boost)) return true;
            State=Initial;
            Loads=Incoming;
            for (int J=At+1;J<B.End;++J) Poses.Remove(J);
            return false;
        };
        // Ограничение по отдаче на взмахе не должно тормозить весь
        // участок на четырёх опорах. Все варианты проходят те же проверки.
        if (B.Fraction>=0. && (B.End-At)%4==0 && (B.End-At)>=4)
        {
            const double D=(P.Center(PoseAt(B.End))-Initial.Center)|Axis;
            const double Margin=100.*WalkSpeed.GetValueOnGameThread()-FMath::Max(In,Target);
            for (double Scale:{1.6,1.3,1.,.85,.7,.6,.5,.42,.35,.28,.2,.15})
            {
                const double Boost=FMath::Min(Margin,Scale*FMath::Sqrt(90.*FMath::Max(0.,D)));
                if (Boost>1. && Try(Target,1.,0.,Boost)) return true;
            }
        }
        if (Try(Target)) return true;
        if (!P.TimedForceRate && !P.Dynamics.Velocity.SizeSquared()) return false;
        // Сохраняем допустимый остаток уже начатого разгона, в том числе
        // единственный интервал, разрезанный границей кадра.
        if (At==P.Cursor && P.ReachLoads.IsValidIndex(B.End))
        {
            for (int J=At+1;J<=B.End;++J)
            {
                if (!P.Integrate(J,State,Loads)) break;
                Rates[J]=P.RatesOfBody[J];
                Forces[J]=Loads;
                Times[J]=P.Route[J].Seconds;
                if (J==B.End) { At=J; return true; }
            }
            State=Initial;
            Loads=Incoming;
        }
        if (B.Fraction!=1.) return false;
        // Короткая передача между двумя кистями может вместить лишь
        // часть разгона. Добирать скорость будем на следующих опорах.
        for (double Share:{.75,.5,.25,.125,.05,.025,0.})
            if (Try(FMath::Lerp(In,Target,Share))) return true;
        if (In>Target && B.End-At>=10 && FMath::Abs(Loads.Total.Force|Axis)<1.e-6)
            for (double Part:{.5,.65,.75,.8,.84,.88,.92})
                for (double Share:{.25,.1,.05,.02})
                    if (Try(Target*Share,Part,Target)) return true;
        if (In>Target && B.End-At>=3)
            for (double Share:{.7,.45,.25,.12,.05,.02})
                for (double Part:{1.,.9,.8,.65,.5})
                    if (Try(Target*Share,Part)) return true;
        if (B.Lift>=0 && Delayed.IsEmpty() && At==P.Cursor)
        {
            double T=0.;
            for (int K=0;K<4;++K)
                T=FMath::Max(T,(B.Goal.Feet[K]-Loads.Feet[K]).Size());
            T/=LegForceRate.GetValueOnGameThread()*.99;
            // Линейно снять остаток ускорения. Так каждое гнездо
            // переходит от фактического вектора к целевому по прямой.
            const double A0=(Loads.Total.Force|Axis)*100./Mass;
            const double Extra=In*T+A0*T*T/3.-((P.Center(P.Route[B.End])-State.Center)|Axis);
            if (DelayLift(B,Extra) && Try(In+.5*T*A0)) return true;
            Delayed.Reset();
        }
        return false;
    }

    bool Schedule(double Speed)
    {
        // На разрезе с отдачей до первого целого узла ещё есть крен.
        // Не заменять этот участок прямолинейным разгоном. Проверить
        // остаток при новом пределе и продолжить из достигнутого узла.
        if (!State.Omega.IsNearlyZero(1.e-7) || P.SpanInProgress)
        {
            const int J=At+1;
            if (J>P.Checked || !P.ReachLoads.IsValidIndex(J) ||
                !P.Integrate(J,State,Loads) || !State.Omega.IsNearlyZero(1.e-7)) return false;
            Rates[J]=P.RatesOfBody[J];
            Forces[J]=Loads;
            Times[J]=P.Route[J].Seconds;
            At=J;
        }
        for (const auto& B:P.ReachBeats)
        {
            if (B.End<=At) continue;
            if (!Adapt(B,B.Fraction*Speed))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach rejected %.2f at %d..%d from %d v %.5f a %.8f travel %.6f"),
                    Speed,At,B.End,P.Cursor,State.Velocity|Axis,(Loads.Total.Force|Axis)*100./Mass,
                    (P.Center(PoseAt(B.End))-State.Center)|Axis);
                return false;
            }
        }
        return At==P.Checked;
    }

    // На новом окне несколько десятков скоростей могут пройти одни и те
    // же разгоны, но не выдержать отрыв на следующей диагонали. Сначала
    // подобрать длительности целиком. Исходную сетку уже проверил Append.
    bool ClearChanges() const
    {
        FSweepBatch Sweeps;
        const FSample* Prev=&P.Route[P.Cursor];
        for (int J=P.Cursor+1;J<=At;++J)
        {
            const auto* Pose=Poses.Find(J);
            if (!Pose) Pose=&PoseAt(J);
            if ((Pose!=&P.Route[J] || Prev!=&P.Route[J-1]) && !P.Clear(*Prev,*Pose,Sweeps,true)) return false;
            Prev=Pose;
        }
        return true;
    }

    void Commit()
    {
        for (auto& Pair:Delayed) P.Route[Pair.Key]=MoveTemp(Pair.Value);
        for (auto& Pair:Poses) P.Route[Pair.Key]=MoveTemp(Pair.Value);
        for (int J=P.Cursor+1;J<=At;++J)
        {
            auto& S=P.Route[J];
            S.Seconds=Times[J];
            S.ExitVelocity=Rates[J].Linear;
            S.Acceleration=(Forces[J].Total.Force-FVector::UpVector*Weight)*(100./Mass);
        }
        P.RatesOfBody=MoveTemp(Rates);
        P.ReachLoads=MoveTemp(Forces);
        P.StrideTimes=MoveTemp(Times);
        P.TimedThrough=At;
    }
};
}

bool FPlan::TimeReach()
{
    using namespace GaitDynamics;
    const double Rate=LegForceRate.GetValueOnGameThread(),Request=WalkSpeed.GetValueOnGameThread();
    if (!(Rate>0.) || !FMath::IsFinite(Rate) || !(Request>0.) || !FMath::IsFinite(Request) ||
        !OnFeet() || Effort.Field.Spent ||
        !(Dynamics.Velocity^ReachAxis).IsNearlyZero(1.e-6)) return false;
    // При смене диагонали меняются и вертикальная реакция, и распор.
    // Оставляем 2% резерва. Реальная проверка — для каждого вектора в Beat.
    const double Change=Weight*FMath::Sqrt(.25+.01*.01);
    const double Limit=FMath::Min(100.*Request,.98*Rate*Reach::FLayout{ReachScale}.Exchange()/Change);
    // Если подогнанная дуга задела мир, вернуть пофазный перебор с
    // исходной скорости: допустим другой разгон в том же такте. На ходу
    // Fit и проверка соседних интервалов всегда выполняются вместе.
    Reach::FClock Clock(*this);
    for (int Pass=(!TimedForceRate && !Cursor && ReachLoads.IsEmpty()) ? 0 : 1;Pass<2;++Pass)
    for (double Factor:{1.,.9,.75,.55,.35,.2,.16,.135,.115,.1,.09,.08,.075,.07,.065,.06,.055,.05,.045,.04,.035,.03,.025,.02,.015})
    {
        Clock.RestartTrial();
        Clock.CheckWindow=Pass==0;
        if (!Clock.Schedule(Limit*Factor)) continue;
        if (Clock.CheckWindow && !Clock.ClearChanges()) break;
        Clock.Commit();
        TimedForceRate=Rate;
        ReachRequest=Request;
        if (Ahead && ReachJoin>Cursor)
        {
            // Продолжение подхватывает новые скорость и нагрузку на стыке.
            // Сохранить уже найденные опоры длинного шага, если они годятся.
            Ahead->Dynamics.Velocity=RatesOfBody[ReachJoin].Linear;
            Ahead->Effort=ReachLoads[ReachJoin];
            if (Ahead->ReachBeats.IsEmpty() || !Ahead->TimeReach())
            {
                Ahead.Reset();
                Previewed=false;
            }
        }
        UE_LOG(LogTemp,Verbose,TEXT("Reach timing %.2f cm/s, %.1f N/s at %d"),Limit*Factor,Rate,Cursor);
        return true;
    }
    return false;
}

bool FPlan::LongStride(FVector Axis,double Range,int Mode,double Carry)
{
    if (Route.Num()!=1 || Directed || Assist || MovingDeck || LowPass() || !Waypoints.IsEmpty() ||
        (Mode!=0 && Mode!=3 && Mode!=4) || !Traffic || !Traffic->Moving.IsEmpty() ||
        FacingRequests.Contains(Host) || !Dynamics.Omega.IsNearlyZero(1.e-8) ||
        !Dynamics.Velocity.Equals(Axis*(Carry ? Carry : Dynamics.Velocity.Size()),1.e-6) || Effort.Field.Spent>.0 ||
        !((Effort.Total.Force-FVector::UpVector*GaitDynamics::Weight)^Axis).IsNearlyZero(.00001) ||
        Route[0].Up().Z<.99999999 || FMath::Abs(Axis.Z)>1.e-8 || !Axis.IsUnit()) return false;
    // При нулевой продольной скорости и ещё действующем торможении
    // непрерывный разгон AdvanceRamp начнётся с обратного хода при
    // любом масштабе раскладки. Оставить передачу обычному шагу.
    if (!Carry)
    {
        const double Accel=(Effort.Total.Force|Axis)*100./GaitDynamics::Mass;
        const double Slew=4.*ForceRate()*100./GaitDynamics::Mass;
        if (Accel<0. && Slew>0. && (Dynamics.Velocity|Axis)<FMath::Square(Accel)/(2.*Slew)-1.e-6) return false;
    }
    const double Entry=Carry ? 0. : Dynamics.Velocity.Size()*.4;
    const auto* Goal=SurfaceTarget(*this);
    // Для обычного навигатора Range уже учитывает дистанцию остановки.
    // Перед проходной целью со скоростью оставлять место для выхода.
    const bool Stop=Carry && (Goal ? Goal->Velocity.IsNearlyZero() && Goal->AngularVelocity.IsNearlyZero() &&
        Goal->Center.Equals(Dynamics.Center+Axis*Range,.1) :
        Target.IsValid() && !Flag(Owner.Get(),"Pursuing") &&
        FVector::Dist2D(Intent.GetLocation(),Dynamics.Center+Axis*Range)<.1);
    bool Surveyed=false,CheckHands=false;
    for (double Scale:{1.,.975,.95,.925,.9,.875,.85,.825,.8,.775,.75,.725,.7,2./3.})
    {
        if (Carry && Scale<ReachScale-.25) continue;
        const Reach::FLayout Layout{Scale};
        // Первый пролёт определяется шириной УЖЕ поставленной диагонали,
        // поэтому при уменьшении шага он длиннее номинального. Перед
        // остановкой искать квадрат точно у цели, а не в полушаге от неё.
        const Reach::FLayout Previous{ReachScale};
        const double Adjust=Carry ? Previous.Exchange()+Previous.HalfPair()-Layout.Exchange()-Layout.HalfPair() : 0.;
        const double Tail=Range-Layout.Span(Carry>0.)-Entry-Adjust;
        // Перед самой целью прежнее сужение на ступени уже не обязательно.
        // Вход к стоящей диагонали всё равно проверяет Build.
        if (Carry && Scale>ReachScale && !(Stop && FMath::Abs(Tail)<=20.)) continue;
        if (Tail<(Stop ? -20. : 60.) || (Stop && Tail>20. && Tail<60.)) continue;
        if (!Surveyed)
        {
            // Длинное окно оставляет широкий квадрат. Нельзя докатиться
            // до перекрытия и только там пытаться собрать лапы: при
            // приседании прежняя диагональ может уже не держать вес.
            // Зарезервировать отступ для подбора квадрата (20 см), двух
            // обычных циклов и начала снижения в Headroom.
            const double Look=Range-Tail+20.+2.*CruiseLengths[4]+125.;
            bool Low=false;
            auto SurveyPlan=Continuation(Route[0]);
            SurveyPlan->Headroom(Axis*FMath::Min(Range,Look),&Low);
            if (Low)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach reserve before low passage at %s"),*Dynamics.Center.ToString());
                return false;
            }
            Surveyed=true;
        }
        if (CheckHands)
        {
            auto Test=Continuation(Route[0]);
            for (auto& Chain:Test->Route[0].Points) Chain.Reset();
            Reach::FWindow Probe(*Test,Axis,Layout);
            Probe.ProbeHands=true;
            if (!Probe.Build(Carry>0.,Entry,Range,Stop))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Reach geometry %.2f at %.2f count 0"),Scale,Probe.Travel);
                continue;
            }
        }
        auto Trial=Continuation(Route[0]);
        Trial->RequestedPace=Mode;
        Trial->Pace=Mode ? Mode : 3;
        Reach::FWindow Window(*Trial,Axis,Layout);
        if (Window.Build(Carry>0.,Entry,Range,Stop))
        {
            if (Window.Uneven) UE_LOG(LogTemp,Verbose,TEXT("Reach relief %.2f at %s length %.2f"),
                Scale,*Dynamics.Center.ToString(),Window.Travel);
            Trial->Serial=Serial;
            Trial->LastTime=LastTime;
            Trial->Credit=Credit;
            *this=MoveTemp(*Trial);
            return true;
        }
        CheckHands|=Window.Sweeps.Slot>=0;
        UE_LOG(LogTemp,Verbose,TEXT("Reach geometry %.2f at %.2f count %d"),Scale,Window.Travel,Trial->Route.Num());
    }
    return false;
}

void FPlan::ForecastReach()
{
    if (Cursor>=ReachJoin || !Traffic->Moving.IsEmpty() || !Target->GetActorTransform().Equals(Intent,.001) ||
        RequestedPace!=IndexOf(Owner.Get(),"Pace") || Tempo!=GaitDrive::MovementRate(Host.Get(),Owner.Get()))
    {
        Ahead.Reset();
        return;
    }
    if (Ahead && !Ahead->SupportsCurrent(&Ahead->Route[0])) Ahead.Reset();
    if (Previewed) return;
    Previewed=true;
    const auto& At=Route[ReachJoin];
    auto Next=Continuation(At);
    Next->Dynamics.Velocity=RatesOfBody[ReachJoin].Linear;
    Next->Effort=ReachLoads[ReachJoin];
    const auto Delta=(Intent.GetLocation()-At.Body.GetLocation())*FVector(1.,1.,0.);
    const double Left=Delta.Size()-Scalar(Owner.Get(),"AttackRange");
    const FVector Axis=Delta.GetSafeNormal();
    if (ReachJoin!=ReachExit)
    {
        Next->ReachScale=ReachScale;
        if (Next->LongStride(Axis,Left,RequestedPace,Next->Dynamics.Velocity|Axis)) Ahead=Next;
        return;
    }
    // Перед проходной точкой требуется место и для разгона до её скорости.
    // Если остаток слишком короток, распределяем его между первым и последним
    // обычными циклами, не занимая весь доступный вылет первым же шагом.
    double Limit=Scalar(Owner.Get(),"TravelLimit");
    if (const auto* Goal=SurfaceTarget(*this); Goal && !Goal->Velocity.IsNearlyZero())
    {
        const double Step=FMath::Min(Limit,CruiseLengths[RequestedPace ? RequestedPace : 3]);
        const double Tail=FMath::Fmod(Left,Step);
        if (Tail>.1 && Tail<.5*Step) Limit=.5*(Step+Tail);
    }
    if (Left<52. || !Next->Cruise(Axis,Left,Limit,RequestedPace) ||
        Next->Baking.IsValid() || !Next->Flow || Next->Vault) return;
    FSweepBatch Sweeps;
    while (Next->Checked+1<Next->Route.Num())
        if (!Next->PreflightNext(Sweeps)) return;
    if (Next->StrideSpeed>0. && Next->PrepareDynamics(Next->Checked,true)) Ahead=Next;
}
