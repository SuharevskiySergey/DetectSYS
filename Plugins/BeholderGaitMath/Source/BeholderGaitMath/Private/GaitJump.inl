// Внутри Motion. Время отрыва определяет не длительность анимации, а
// скорость разгрузки четырёх приводов. В воздухе предписаны только пути
// кистей. Положение и вращение шара получаем из их отдачи.
namespace Leap
{
struct FStroke
{
    double Half=0.,Air=0.;
    TArray<double> Acceleration;

    // Три участка линейного изменения реакции: приседание, толчок и
    // разгрузка. Строим в тех же полушагах, которыми пойдёт интегратор.
    // Последняя реакция нулевая; обратный порядок даёт амортизацию.
    bool Build(double Moving,double Depth,double Flight,double Rate,TOptional<double> BrakeSpeed={})
    {
        const double G=Weight*100./Moving,Jerk=Rate*400./Moving*.971;
        if (!(Jerk>100.) || Depth<=0.) return false;
        Air=Flight;
        const double Speed=.5*Air*G;
        // За D/J и следующие 2D/J скорость падает до минимума и
        // возвращается к нулю. Глубина приседа = 2 D³/J².
        const double Down=FMath::Pow(Depth*Jerk*Jerk/2.,1./3.);
        const double Top=FMath::Sqrt(Down*Down+.5*G*G+Jerk*Speed);
        Half=1./240.;
        const int L=FMath::CeilToInt(Down/(Jerk*Half));
        const int M=FMath::CeilToInt((Down+Top)/(Jerk*Half));
        const int N=FMath::CeilToInt((Top+G)/(Jerk*Half))+((L+M+FMath::CeilToInt((Top+G)/(Jerk*Half)))%2);
        const double Peak=(2.*BrakeSpeed.Get(Speed)/Half+Down*(L+M)+G*(N+1))/(M+N);
        Acceleration.Reset();
        auto Ramp=[&](double From,double To,int Count)
        {
            if (FMath::Abs(To-From)>Count*Half*Rate*400./Moving*.99) return false;
            for (int I=1;I<=Count;++I) Acceleration.Add(FMath::Lerp(From,To,double(I)/Count));
            return true;
        };
        return Ramp(0.,-Down,L) && Ramp(-Down,Peak,M) && Ramp(Peak,-G,N);
    }
};

static bool FlightStep(FPlan& P,const FSample& A,FSample& B,FState& State,const FHands& In,FHands& Out)
{
    const double Dt=B.Seconds;
    auto Estimate=State;
    Estimate.Advance({},Dt);
    for (int Pass=0;Pass<24;++Pass)
    {
        P.Orient(B,Estimate.Orientation,Estimate.Center);
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*B.Body;
            if (K<B.Count() && !B.Points[I].Last().IsZero())
                B.Points[I].Last()=Frame.InverseTransformPosition(B.Foot(K).Head());
            else Out.Velocity[K]=Estimate.Velocity+(Estimate.Omega^(Frame.GetLocation()-Estimate.Center));
        }
        auto Predicted=State;
        for (int Half=0;Half<2;++Half)
        {
            FForces Free;
            Free.Hands=HandHalf(P,A,B,In,Out,Dt,Half);
            FWrench W;
            W.Force.Z=B.VerticalThrust*FieldLimit;
            for (int K=0;K<8;++K) W.Add((P.HandAt(B,K)-Estimate.Center)*.01,Free.Drive(K));
            W.Force*=Mass/BodyMass;
            Predicted.Advance(W,.5*Dt);
        }
        if (Estimate.Velocity.Equals(Predicted.Velocity,1.e-9) && Estimate.Omega.Equals(Predicted.Omega,1.e-10) &&
            Estimate.Center.Equals(Predicted.Center,1.e-10) && Estimate.Orientation.Equals(Predicted.Orientation,1.e-11))
        {
            State=Predicted;
            P.Orient(B,State.Orientation,State.Center);
            return true;
        }
        Estimate=Predicted;
    }
    return false;
}

struct FJump
{
    FPlan& P;
    const FGoal& Goal;
    const FSample Start;
    const FVector Up=FVector::UpVector;
    FaceStride::FPlanner Rig;
    FStroke Stroke;
    FState State;
    FHands Hands;
    FAnchor Sites[4];
    FAnchor Hooks[4];
    FVector Ready[4];
    const bool Intercept;
    FVector Forward;
    FQuat BrakeOrientation;
    double Range,Travel=0.;

    FJump(FPlan& Plan,const FGoal& Target,bool UseHooks):P(Plan),Goal(Target),Start(P.Route[0]),Rig(P),
        State(P.Dynamics),Hands(P.Effort.Hands),Intercept(UseHooks),
        Forward(State.Orientation.GetAxisX()),BrakeOrientation(Target.Orientation.Quaternion()),
        Range((Target.Center-State.Center)|Forward) {}

    bool Shape(FSample& S,double Blend)
    {
        for (int K=0;K<S.Count();++K)
        {
            const int I=FSample::Slot(K);
            if (K>=4 && !Intercept && S.Points[I].Last().IsZero())
            {
                const auto T=P.Roots[I]*S.Body;
                S.Foot(K).Point=T.GetLocation();
                S.Foot(K).Rotation=T.GetRotation()*S.Last[I];
            }
            else if (!Rig.Shape(S,K,Start,K>=4 ? 1. : Blend))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Jump span %d slot %d center %s"),P.Route.Num(),I,*P.Center(S).ToString());
                return false;
            }
        }
        return true;
    }

    bool Add(FSample& S,FHands Out)
    {
        Out.Coupled=true;
        P.Route.Last().TailHands=MakeShared<FHands>(Out);
        S.TailHands.Reset();
        S.ExitVelocity=State.Velocity;
        P.RatesOfBody.Add({State.Velocity,State.Omega});
        P.Route.Add(MoveTemp(S));
        Hands=Out;
        return true;
    }

    double Along(int I) const
    {
        const int N=Stroke.Acceleration.Num();
        const double Speed=Travel/(N*Stroke.Half+Stroke.Air);
        return Speed*Vines::Speed(double(I)/(N-1))/((N-1)*Stroke.Half);
    }

    // За время короткого полёта привод не успеет вынести глаз из гнезда.
    // Раскрыть верх до приседа; между кончиками и поверхностью оставить
    // зазор. Перед отрывом момент веса четырёх свободных кистей равен нулю.
    bool PrepareHooks()
    {
        const int Count=Stroke.Acceleration.Num();
        double X=0.,V=0.;
        for (int I=0;I<Count;++I)
        {
            const double DV=Along(I)*Stroke.Half;
            X+=(V+.5*DV)*Stroke.Half;
            V+=DV;
        }
        const auto Center=State.Center+Forward*X;
        const auto Right=State.Orientation.GetAxisY();
        const bool Wall=Range>.01;
        FVector Mean=FVector::ZeroVector;
        for (int K=4;K<8;++K)
        {
            const auto Out=(P.HandAt(Start,K)-State.Center).GetSafeNormal2D();
            if (Wall && (Out|Forward)<0.) continue;
            auto& Hit=Hooks[K-4];
            const auto From=Wall ? Center+Right*(FMath::Sign(Out|Right)*86.)+Up*95. : Center+Out*93.;
            const auto Axis=Wall ? Forward : Up;
            Hit={};
            if (!P.Probe(From,From+Axis*215.,Hit,true) || (Hit.Normal|Axis)>-.9999 ||
                !P.Plant(Start.Foot(K),Hit) || Hit.SplitGrip() || Hit.Grip<=0. ||
                MaterialLoad(P,Hit)<=HeadWeight || Conditions.FindChecked(P.Host).Health[FSample::Slot(K)]<=0.) return false;
            Ready[K-4]=Hit.Head()+Hit.Normal*.88;
            Mean+=Ready[K-4]*.25;
            if (!Wall) continue;
            // На стене работают только два обращённых к ней гнезда. Вторая
            // пара уравновешивает вынос; ни проб, ни реакций у неё нет.
            int Rear=INDEX_NONE;
            for (int L=4;L<8;++L)
                if (((P.HandAt(Start,L)-State.Center).GetSafeNormal2D()|Out)<-.99) Rear=L;
            if (Rear<0) return false;
            auto& Free=Hooks[Rear-4];
            Free={};
            Free.Rotation=(FQuat(Up,UE_DOUBLE_PI)*Hit.Rotation).GetNormalized();
            Free.Point=Ready[Rear-4]=Ready[K-4]-2.*FVector::VectorPlaneProject(Ready[K-4]-Center,Up);
            Mean+=Free.Point*.25;
        }
        const auto Bias=FVector::VectorPlaneProject(Mean-Center,Up);
        if (Bias.Size()>.001) return false;
        for (auto& At:Ready) At-=Bias;
        constexpr double T=1.6;
        constexpr int N=192;
        for (int J=1;J<=N;++J)
        {
            FSample B=Start;
            B.Seconds=T/N;
            FHands Out;
            const double U=double(J)/N;
            for (int K=4;K<8;++K)
            {
                const auto& Hook=Hooks[K-4];
                auto& Hand=B.Foot(K);
                const auto Ray=Ready[K-4]-P.HandAt(Start,K);
                Hand.Point=P.HandAt(Start,K)+Ray*Smooth(U);
                Hand.Rotation=FQuat::Slerp(Start.Foot(K).Rotation,Hook.Rotation,Smooth(U*1.5));
                Hand.Normal=Hook.Normal;
                Hand.Angles=GaitClaws::FreeAngles(FMath::Lerp(Start.Foot(K).Angles,Hook.Angles,Smooth(U*1.5)));
                Out.Velocity[K]=Ray*(Vines::Speed(U)/T);
                if (!Rig.Shape(B,K,Start,1.)) return false;
            }
            Add(B,Out);
        }
        return true;
    }

    bool Supported(bool Brake,double Carry=0.)
    {
        const double H=Stroke.Half;
        const int Count=Stroke.Acceleration.Num();
        const FSample Base=P.Route.Last();
        const auto Initial=State;
        // Небольшой поступательный разгон до отрыва и симметричное
        // торможение после посадки. На самой границе тяги вдоль пути нет.
        const auto Tilt=Turn(BrakeOrientation,Initial.Orientation);
        FVector Alpha=FVector::ZeroVector;
        if (Brake && Intercept)
        {
            // У неподвижной свободной кисти вес приложен у глаза,
            // у захватившей — в гнезде. Нового распора ещё нет.
            for (int K=0;K<8;++K)
            {
                const auto At=Base.Loaded(K) ? (P.Roots[FSample::Slot(K)]*Base.Body).GetLocation() : P.HandAt(Base,K);
                Alpha+=((At-Initial.Center)*.01)^(-Up*(HeadWeight/Inertia));
            }
        }
        for (int J=0;J<Count;J+=2)
        {
            for (int L=0;L<2;++L)
            {
                const int I=Brake ? Count-1-J-L : J+L;
                const double Ax=(Brake ? -1. : 1.)*Along(I);
                const FVector Accel=Up*Stroke.Acceleration[I]+Forward*Ax;
                State.Center+=(State.Velocity+Accel*(.5*H))*H;
                State.Velocity+=Accel*H;
            }
            const double U=double(J+2)/Count;
            if (Brake)
            {
                const double T=Count*H;
                const auto V=Initial.Omega;
                // Дополнительный член третьего порядка оставляет на входе
                // то же ускорение, но снижает начальный рывок поворота.
                // В конце исчезают сам член и обе его производные.
                const double TurnIn=.5*T*T*U*U*FMath::Cube(1.-U);
                const double TurnRate=T*U*FMath::Square(1.-U)*(1.-2.5*U);
                State.Orientation=FQuat::MakeFromRotationVector(Tilt*Smooth(U)+Alpha*(TurnIn*(1.+Carry*U))+
                    V*(T*U*(1.-U*U*(6.+U*(-8.+3.*U)))))*Initial.Orientation;
                State.Omega=Tilt*(Vines::Speed(U)/T)+V*(1.+U*U*(-18.+U*(32.-15.*U)))+
                    Alpha*(TurnRate*(1.+Carry*U)+TurnIn*Carry/T);
            }
            FSample B=Base;
            B.Ballistic=B.Falling=false;
            B.VerticalThrust=0;
            B.OpenBeforeLoad=!Brake && J+2==Count;
            B.Seconds=2.*H;
            P.Orient(B,State.Orientation,State.Center);
            if (!Shape(B,Brake ? 1. : Smooth(U*4.))) return false;
            FHands Out;
            for (int K=4;!Intercept && K<8;++K)
                Out.Velocity[K]=State.Velocity+(State.Omega^(P.HandAt(B,K)-State.Center));
            Add(B,Out);
        }
        return true;
    }

    bool Fly()
    {
        const int Count=4*FMath::CeilToInt(Stroke.Air*40.);
        const FSample Launch=P.Route.Last();
        for (int J=1;J<=Count;++J)
        {
            const double U=double(J)/Count;
            FSample B=Launch;
            B.Falling=J<Count;
            B.Ballistic=true;
            B.Seconds=Stroke.Air/Count;
            B.OpenBeforeLoad=J==Count;
            FHands Out;
            for (int K=0;K<4;++K)
            {
                auto& Foot=B.Foot(K);
                const auto& A=Start.Foot(K);
                const auto& Site=Sites[K];
                Foot=Site;
                if (J==Count) continue;
                Foot.Tripod=false;
                const auto Delta=Site.Head()-A.Head();
                const double Lift=FMath::Min(.4,47.*FMath::Cube(Stroke.Air));
                Foot.Point+=Delta*(Smooth(U)-1.)+Up*(Lift*Vines::Dip(U));
                Out.Velocity[K]=(Delta*Vines::Speed(U)+Up*(Lift*Vines::Slope(U)))/Stroke.Air;
            }
            if (Intercept)
            {
                // Последний ход по нормали. Кусочно-постоянный рывок
                // со сменой знака в четвертях даёт нулевые v и a на концах.
                const double A=FMath::Max(0.,U-.25),C=FMath::Max(0.,U-.75);
                const double Depth=(FMath::Cube(U)-2.*FMath::Cube(A)+2.*FMath::Cube(C))*(32./6.);
                const double Speed=(U*U-2.*A*A+2.*C*C)*16./Stroke.Air;
                for (int K=4;K<8;++K)
                {
                    const auto& Hook=Hooks[K-4];
                    if (!Hook.Tripod) continue;
                    auto& Hand=B.Foot(K);
                    Hand=Hook;
                    if (J==Count) continue;
                    Hand.Tripod=false;
                    const auto Delta=Hook.Head()-Ready[K-4];
                    Hand.Point-=Delta*(1.-Depth);
                    Out.Velocity[K]=Delta*Speed;
                }
            }
            if (!FlightStep(P,P.Route.Last(),B,State,Hands,Out) || !Shape(B,1.)) return false;
            Add(B,Out);
        }
        return true;
    }

    bool Stand()
    {
        P.JumpWindow->Braked=P.Route.Num()-1;
        // В конце обратного профиля остаётся последний квант снятия
        // вертикальной нагрузки. Завершить его до поперечной доводки.
        FSample End=P.Route.Last();
        End.Seconds=2.*Stroke.Half;
        State.Center+=State.Velocity*End.Seconds;
        P.Orient(End,State.Orientation,State.Center);
        if (!Shape(End,1.)) return false;
        Add(End,Intercept ? FHands{} : TranslatingHands(End,State.Velocity,{}));
        // Не заменять оставшийся импульс после перехвата кадром покоя.
        // Пятая степень сохраняет входные скорости, на выходе ускорение 0.
        const auto From=State;
        const auto Delta=Goal.Center-From.Center;
        // При смене цели после касания ориентация в конце обязательного
        // торможения может отличаться от запрошенной. Доворачиваем только
        // после него, вместе с втянутыми кистями, на тех же четырёх опорах.
        const auto Rotation=Turn(Goal.Orientation.Quaternion(),From.Orientation);
        const bool Rotate=!Rotation.IsNearlyZero(1.e-9);
        if (Rotate && (Intercept || !From.Omega.IsNearlyZero(1.e-7))) return false;
        const double T=FMath::Max3(.65,Goal.Seconds-Duration(P),FMath::Pow(Delta.Size()*.06,1./3.));
        const int Count=FMath::CeilToInt(T*120.);
        for (int J=1;J<=Count;++J)
        {
            const double U=double(J)/Count;
            State.Center=From.Center+Delta*Smooth(U)+From.Velocity*(T*U*(1.-U*U*(6.+U*(-8.+3.*U))));
            State.Velocity=Delta*(Vines::Speed(U)/T)+From.Velocity*(1.+U*U*(-18.+U*(32.-15.*U)));
            if (Rotate)
            {
                State.Orientation=(FQuat::MakeFromRotationVector(Rotation*Smooth(U))*From.Orientation).GetNormalized();
                State.Omega=Rotation*(Vines::Speed(U)/T);
            }
            FSample B=P.Route.Last();
            B.Seconds=T/Count;
            P.Orient(B,State.Orientation,State.Center);
            if (!Shape(B,1.)) return false;
            Add(B,Rotate ? P.HandExit(P.Route.Last(),B,nullptr,B.Seconds,0.,{State.Velocity,State.Omega}) :
                Intercept ? FHands{} : TranslatingHands(B,State.Velocity,{}));
        }
        FSample Rest=P.Route.Last();
        Rest.Seconds=1./60.;
        return Add(Rest,{});
    }

    bool Try(double Depth,double Air,double Advance)
    {
        Begin(P);
        State=P.Dynamics;
        Hands=P.Effort.Hands;
        Travel=FMath::Min(Range,Advance);
        if (!Stroke.Build(BodyMass+(Intercept ? 0. : 4.*HeadMass),Depth,Air,LegForceRate.GetValueOnGameThread())) return false;
        const double Shift=FMath::Min(Range,250.*FMath::Cube(Air));
        for (int K=0;K<4;++K)
        {
            const auto& A=Start.Feet[K];
            const auto At=A.Point+Forward*Shift;
            auto& Site=Sites[K];
            Site={};
            if (!P.Probe(At+Up*4.,At-Up*4.,Site) || Site.Normal.Z<.9999 || !P.Plant(A,Site)) return false;
        }
        if (Intercept && !PrepareHooks()) return false;
        const int Launch=P.Route.Num()-1+Stroke.Acceleration.Num()/2;
        if (!Supported(false) || !Fly()) return false;
        P.JumpWindow=FPlan::FJumpWindow{P.Route.Num()-1,Depth,Air,Travel,Forward};
        return Finish(Launch);
    }

    bool Finish(int Launch)
    {
        const int Count=P.Route.Num();
        const auto Catch=State;
        const bool Wall=Intercept && Holds(P.Route.Last())==6;
        // На стене вес двух свободных кистей даёт момент. Распределяем
        // выравнивание по тормозному пути, не отнимая у него высоту.
        for (double Carry:{1.,.9,1.1,0.})
        {
            if (!Wall && Carry>0.) continue;
            P.Route.SetNum(Count,EAllowShrinking::No);
            P.RatesOfBody.SetNum(Count,EAllowShrinking::No);
            P.TimedThrough=P.Checked=0;
            State=Catch;
            if (!Supported(true,Carry) || !Stand()) continue;
            UE_LOG(LogTemp,Verbose,TEXT("Jump trial air %.4f advance %.3f carry %.3f height %.3f"),
                Stroke.Air,Travel,Carry,P.Center(P.Route[Launch]).Z-Start.Feet[0].Point.Z);
            if (Validate(P)) return true;
        }
        return false;
    }
};

// После отрыва нельзя «вернуться» в исходный присед. Перестраиваем
// только остаток полёта и выход. Исчезнувший верхний захват не отнимает
// у кисти ни массу, ни скорость. Нагрузку примут реальные опоры внизу.
static bool RebuildLanding(const FPlan& P,FPlan& Path,const FGoal& Goal,bool Toggle,uint8 Lost)
{
    const auto Window=P.JumpWindow.GetValue();
    const auto& Catch=P.Route[Window.Landing];
    Begin(Path);
    // From снимает признак баллистики для обычного нового желания. Здесь
    // отрыв уже состоялся: очередное переключение до следующего тика
    // должно видеть тот же вход в полёт.
    Path.Route[0].Ballistic=true;
    Path.FootDrive=true;
    FJump Jump(Path,Goal,Catch.Count()>4 && !Catch.Points[1].Last().IsZero());
    // Поворот в амортизации не меняет ось уже совершённого толчка,
    // в том числе при повторном изменении желания в воздухе.
    Jump.Forward=Window.Forward;
    Jump.Travel=Window.Travel;
    // Не добавлять момент нового желания к ударной нагрузке. Сохранить
    // ориентацию выхода из амортизации, но заново рассчитать весь путь до
    // неё по текущим скоростям. На четырёх опорах довернёт Stand.
    if (!Jump.Intercept)
    {
        if (Window.Braked<=Window.Landing || !P.Route.IsValidIndex(Window.Braked)) return false;
        Jump.BrakeOrientation=P.Route[Window.Braked].Body.GetRotation();
    }
    const bool Field=!IsTelekinesisSuppressed(P.Host.Get());
    // При возврате поля погасить только нисходящий импульс всех девяти тел.
    // Если нуль достигается раньше посадки, оставшееся время держать вес.
    double Momentum=P.Dynamics.Velocity.Z*BodyMass;
    for (const auto& V:P.Effort.Hands.Velocity) Momentum+=V.Z*HeadMass;
    const bool Brake=Field && (Toggle ? Momentum<0. : P.Route[P.Cursor+1].VerticalThrust>0.);
    for (int J=P.Cursor+1;J<=Window.Landing;++J)
    {
        auto B=P.Route[J];
        if (!P.Route[J-1].TailHands) return false;
        auto Out=*P.Route[J-1].TailHands;
        B.VerticalThrust=Brake ? FMath::Clamp((Weight-.01*Momentum/B.Seconds)/FieldLimit,0.,1.) : 0.;
        Momentum+=(B.VerticalThrust*FieldLimit-Weight)*100.*B.Seconds;
        for (int K=4;K<B.Count();++K)
        {
            if (!(Lost&(1<<K))) continue;
            auto& Hand=B.Foot(K);
            Hand.Point=Hand.Head();
            Hand.Offset=FVector::ZeroVector;
            Hand.Grip=0.;
            Hand.Tripod=false;
            Hand.Component.Reset();
        }
        if (!FlightStep(Path,Path.Route.Last(),B,Jump.State,Jump.Hands,Out) || !Jump.Shape(B,1.)) return false;
        Jump.Add(B,Out);
    }
    Path.JumpWindow=Window;
    Path.JumpWindow->Landing=Path.Route.Num()-1;
    const double Moving=BodyMass+(Jump.Intercept ? 0. : 4.*HeadMass);
    return Jump.Stroke.Build(Moving,Window.Depth,Window.Air,LegForceRate.GetValueOnGameThread(),-Jump.State.Velocity.Z) &&
        Jump.Finish(0);
}

static bool Landing(FPlan& P,FMotionOrder& Order,bool Toggle)
{
    const auto Window=P.JumpWindow.GetValue();
    if (P.Cursor>=Window.Landing || !P.Route.IsValidIndex(Window.Landing) ||
        !P.Route[P.Cursor].Ballistic || !P.Route[P.Cursor].Falling) return false;
    const auto& Catch=P.Route[Window.Landing];
    uint8 Lost=0;
    for (int K=0;K<Catch.Count();++K)
    {
        if (!Catch.Loaded(K) || P.Current(Catch.Foot(K))) continue;
        if (K<4) return false;
        Lost|=1<<K;
    }
    if (!Lost && !Toggle) return true;
    auto Trial=From(P);
    auto Goal=Order.Target;
    Goal.Seconds=FMath::Max(.05,Goal.Seconds-(P.Simulated-Order.Started));
    if (!Trial || !RebuildLanding(P,*Trial,Goal,Toggle,Lost)) return false;
    auto& Path=*Trial;
    P.Route=MoveTemp(Path.Route);
    P.RatesOfBody=MoveTemp(Path.RatesOfBody);
    P.JumpWindow=Path.JumpWindow;
    P.Checked=P.TimedThrough=Path.Checked;
    P.TimedForceRate=Path.TimedForceRate;
    P.Cursor=0;
    P.End=Path.End;
    Order.Scheduled=P.Simulated-Order.Started+Duration(P);
    UE_LOG(LogTemp,Display,TEXT("Jump landing revised at %.6f lost 0x%02x brake %d"),
        P.Simulated,Lost,P.Route[1].VerticalThrust>0.);
    return true;
}

// После толчка новое желание меняет выход из амортизации. Оно не может
// перенести уже летящие кисти к произвольным опорам или выдать второй
// толчок в воздухе. Остаток полёта пересчитывается из всех девяти скоростей.
static bool RedirectJump(const FPlan& P,FPlan& Path,const FGoal& Goal)
{
    if (!P.Running || !P.JumpWindow || !P.Route.IsValidIndex(P.JumpWindow->Landing) ||
        P.Cursor>=P.JumpWindow->Braked || P.JumpWindow->Braked>P.TimedThrough ||
        Goal.Seconds>120. || !Goal.Velocity.IsZero() || !Goal.AngularVelocity.IsZero() ||
        P.Route.Last().Body.GetRotation().AngularDistance(Goal.Orientation.Quaternion())>.35) return false;
    const auto& Catch=P.Route[P.JumpWindow->Landing];
    UE_LOG(LogTemp,Verbose,TEXT("Redirect phase %d contact %d brake %d through %d support %d/%d span %d split %d turn %.8g"),
        P.Cursor,P.JumpWindow->Landing,P.JumpWindow->Braked,P.TimedThrough,Catch.Count(),Holds(Path.Route[0]),
        !!P.SpanInProgress,P.BetweenSamples,P.Route.Last().Body.GetRotation().AngularDistance(Goal.Orientation.Quaternion()));
    // В момент касания шар ещё высоко над стойкой. Ограничение доводки
    // относится к изменению цели после амортизации, а не к высоте падения.
    if ((Goal.Center-P.Center(P.Route.Last())).Size()>65.) return false;
    for (int K=0;K<Catch.Count();++K)
        if (Catch.Loaded(K) && !P.Current(Catch.Foot(K)))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Redirect lost support %d"),K);
            return false;
        }
    if (!P.Route[P.Cursor].Falling)
    {
        // Во время приседа, отталкивания и амортизации у лап уже есть
        // нагрузка. Повторно интегрируем обязательную часть из живой позы.
        // Меняется только доводка; нельзя начать ещё один прыжок с касания.
        if (P.SpanInProgress || P.BetweenSamples || Catch.Count()!=4 || Holds(Path.Route[0])!=4) return false;
        Begin(Path);
        Path.FootDrive=true;
        Path.JumpWindow=P.JumpWindow;
        Path.JumpWindow->Landing=FMath::Max(0,P.JumpWindow->Landing-P.Cursor);
        Path.Route[0].TailHands=P.Route[P.Cursor].TailHands;
        FJump Jump(Path,Goal,false);
        auto Loads=Path.Effort;
        const int Count=P.JumpWindow->Braked-P.Cursor;
        Path.Route.Append(P.Route.GetData()+P.Cursor+1,Count);
        Path.RatesOfBody.Append(P.RatesOfBody.GetData()+P.Cursor+1,Count);
        // Нужен и следующий узел: именно его маска задаёт разгрузку.
        for (int J=1;J<=Count;++J)
            if (!Path.Integrate(J,Jump.State,Loads))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Redirect impulse refused %d/%d at %s"),J,Count,*Jump.State.Center.ToString());
                return false;
            }
        Jump.Stroke.Half=.5*Path.Route.Last().Seconds;
        if (!Jump.Stand() || !Path.Center(Path.Route.Last()).Equals(Goal.Center,.001) ||
            !Path.Route.Last().Body.GetRotation().Equals(Goal.Orientation.Quaternion(),1.e-8) ||
            !Validate(Path)) return false;
        UE_LOG(LogTemp,Verbose,TEXT("Redirect jump on supports at %s landing %d brake %d"),
            *P.Dynamics.Center.ToString(),Path.JumpWindow->Landing,Path.JumpWindow->Braked);
        return true;
    }
    if (!P.Route[P.Cursor].Ballistic || P.Cursor>=P.JumpWindow->Landing) return false;
    if (!RebuildLanding(P,Path,Goal,false,0) || !Path.Center(Path.Route.Last()).Equals(Goal.Center,.001)) return false;
    UE_LOG(LogTemp,Verbose,TEXT("Redirect flight at %s landing %d to %s"),
        *P.Dynamics.Center.ToString(),Path.JumpWindow->Landing,*Goal.Center.ToString());
    return true;
}
}

static bool Jump(FPlan& P,const FGoal& Goal)
{
    const auto& S=P.Route[0];
    const auto Delta=Goal.Center-P.Dynamics.Center;
    if (!Still(P) || !Balanced(P) || S.Missing || Holds(S)!=4 || S.Up().Z<.9999 || S.Swing>=0 ||
        Goal.Seconds>120. || !Goal.Velocity.IsNearlyZero() || !Goal.AngularVelocity.IsNearlyZero() ||
        !P.Dynamics.Orientation.Equals(Goal.Orientation.Quaternion(),1.e-5) ||
        FMath::Abs(Delta|P.Dynamics.Orientation.GetAxisY())>.01 || (Delta|P.Dynamics.Orientation.GetAxisX())<-.001 ||
        Delta.Size2D()>220. || Delta.Z< -50. || Delta.Z>100.) return false;
    for (int K=0;K<4;++K)
        if (!S.Loaded(K) || S.Feet[K].Normal.Z<.9999 || !S.Points[2*K+1].Last().IsZero()) return false;
    const double Height=P.Dynamics.Center.Z-S.Feet[0].Point.Z;
    if (Delta.Z>50. && !UpperSeats(P)) return false;
    P.FootDrive=true;
    Leap::FJump Plan(P,Goal,Delta.Z>50.);
    if (Plan.Intercept)
    {
        for (double Air:{.105,.10,.096})
            for (double Depth:{Height-56.,Height-53.})
                if (Plan.Try(Depth,Air,3.)) return P.PrepareUpperRigs();
        return false;
    }
    // После незавершённого цикла опоры несимметричны. Меньшая глубина
    // приседа снижает пик тяги у наиболее вытянутой лапы. Подбирать её
    // вместе с обратным ходом: только по толчку судить о запасе нельзя.
    FVector Mean=FVector::ZeroVector;
    for (const auto& Foot:S.Feet) Mean+=Foot.Point*.25;
    if ((Mean-P.Dynamics.Center).Size2D()>1.)
    {
        for (double Depth:{17.,9.})
        for (double Air:{.085,.065})
            if (Plan.Try(FMath::Min(Height-68.,Depth),Air,2.)) return true;
    }
    // При далёком выносе амортизация на прежних гнёздах может исчерпать
    // поперечную тягу. Сократить разгон и проверить весь выход ещё раз.
    double LastAdvance=BIG_NUMBER;
    for (double Advance:{12.,5.,2.})
    {
        if (LastAdvance<=Advance) continue;
        LastAdvance=FMath::Min(Plan.Range,Advance);
        for (double Air:{.125,.105,.085,.065})
            if (Plan.Try(Height-68.,Air,Advance)) return true;
    }
    return false;
}
