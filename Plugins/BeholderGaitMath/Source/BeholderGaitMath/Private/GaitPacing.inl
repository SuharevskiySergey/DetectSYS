// На раздельных продольных полосах одна сторона может просесть независимо
// от другой. Оставляем там обычный шаг с резервом для местной перестановки.
// Поперечные ступени проходим на ходу, если под зеркальной точкой каждого
// когтя есть продолжение той же плиты.
static bool AcrossDeck(const FPlan& P,const FPatch& Tip,FVector Origin,FVector Side)
{
    const auto Point=Tip.Point-Side*(2.*((Tip.Point-Origin)|Side));
    FPatch Opposite;
    return P.Probe(Point+FVector::UpVector,Point-FVector::UpVector,Opposite) &&
        Opposite.Component==Tip.Component && Opposite.Normal.Z>=.999999 &&
        FMath::Abs(Opposite.Point.Z-Tip.Point.Z)<.08;
}

// На ровном участке резервируем путь, а не паузу, для смены несущей
// диагонали. Все кисти по-прежнему проходят исходные точки взмаха.
void FPlan::MovingTransfers()
{
    using namespace GaitDynamics;
    const double Rate=LegForceRate.GetValueOnGameThread();
    const int Last=Route.Num()-1;
    const auto& Start=Route[0];
    const FVector Origin=Center(Start),Delta=Center(Route.Last())-Origin;
    const double Distance=Delta.Size();
    const auto Heading=Route.Last().Body.GetRotation();
    const bool Turning=!Heading.Equals(Start.Body.GetRotation(),1.e-7);
    if (!(Rate>0.) || !FMath::IsFinite(Rate) || Last<4 || Last%4 || Distance<12. ||
        FMath::Abs(Delta.Z)>.0001 || Start.Up().Z<.999999 ||
        Heading.GetAxisZ().Z<.999999 ||
        !Dynamics.Omega.IsNearlyZero()) return;
    // Статические плиты с небольшой разницей высот. На стыке каждую
    // точку опоры проверяем отдельно. Проверить изменённую
    // траекторию и весь тормозной путь до отказа от исходного цикла.
    const auto Deck=Start.Feet[0].Component;
    const auto Side=(FVector::UpVector^Delta).GetSafeNormal();
    bool Mixed=Algo::AnyOf(StepClearance,[](double H){return H>0.;});
    for (int Index:{0,Last})
        for (const auto& Foot:Route[Index].Feet)
        {
            if (!Foot.Tripod || Foot.Contoured) return;
            Mixed|=Foot.Component!=Deck || Foot.SplitGrip();
        }
    if (Turning && Mixed) return;
    if (Mixed)
        for (int Index:{0,Last})
            for (const auto& Foot:Route[Index].Feet)
            for (const auto& Tip:Foot.Claws)
            {
                const auto* C=Tip.Component.Get();
                if (!C || !C->GetOwner() || C->IsSimulatingPhysics() || C->ComponentHasTag("BeholderCarrier") ||
                    C->GetOwner()->Implements<UBeholderContactReceiver>() || Tip.Normal.Z<.999999 ||
                    FMath::Abs(Tip.Point.Z-Origin.Z+105.)>6.01 || !AcrossDeck(*this,Tip,Origin,Side)) return;
            }
    // У проходной точки разделить разгон и разгрузку. Иначе длинная
    // передача веса сразу после точки вынуждает корпус вернуться назад.
    const auto* Goal=SurfaceTarget(*this);
    const bool Arrive=Goal && Center(Route.Last()).Equals(Goal->Center,.1);
    const FVector Incoming=Goal && Origin.Equals(Goal->Center,.1) ? Goal->Velocity : Dynamics.Velocity;
    const FVector Outgoing=Arrive ? Goal->Velocity : FVector::ZeroVector;
    const FVector Axis=Delta/Distance;
    if ((Arrive && !Goal->AngularVelocity.IsNearlyZero()) ||
        (!Outgoing.IsNearlyZero() && !Outgoing.GetSafeNormal().Equals(Axis,1.e-6)) ||
        (!Incoming.IsNearlyZero() && !Incoming.GetSafeNormal().Equals(Axis,1.e-6))) return;
    // Оценка времени смены тяги из m·Δv и допустимого dF/dt.
    // Фактическое распределение усилий проверяется в TimeStride.
    auto Runway=[Rate](double V) { return V*FMath::Sqrt(.01*Mass*V/Rate); };
    const double Entry=Incoming.Size()>10. ? Runway(Incoming.Size()) : 0.;
    const double Exit=Runway(Outgoing.Size());
    if (Entry+Exit>.45*Distance) return;
    const int Count=Last/4;
    const double SwingSeconds=Pace==1 ? .9 : Pace==2 ? .65 : Pace==4 ? .36 : .45;
    const bool Compact=!Turning && !Mixed && OnFeet() && (LowPass() || Narrow || !Waypoints.IsEmpty());
    TArray<FSample> Path;
    Path.Reserve(Last+6+4*int(Compact));
    Path.Add(Start);
    if (Entry>0.)
    {
        auto& Ramp=Path.Add_GetRef(Start);
        Ramp.OpenBeforeLoad=Ramp.MidSwing=false;
        Ramp.Unload=-1;
        Ramp.Transfer=0.;
        Ramp.Seconds=2.*Entry/Incoming.Size();
    }
    double Total=0.;
    for (int J=1;J<=Last;J+=Count)
    {
        const int K=Route[J].Swing;
        if (K<0 || K>=4 || !Route[J-1].Loaded(K) || Route[J+Count-1].Swing>=0) return;
        const int Previous=Route[J-1].LastLanding;
        // Два противоположных гнезда можно снять по очереди на одной
        // несущей диагонали. Для смены диагонали переносим до половины веса.
        const bool Same=Previous>=0 && Previous<4 &&
            (((Roots[2*K]*Start.Body).GetLocation()-Origin).GetSafeNormal2D()|
             ((Roots[2*Previous]*Start.Body).GetLocation()-Origin).GetSafeNormal2D())<-.99;
        double Load=Same ? .025*Weight : Previous<0 ? .15*Weight : .5*Weight;
        auto& Shift=Path.Add_GetRef(Route[J-1]);
        Shift.OpenBeforeLoad=Shift.MidSwing=false;
        Shift.Unload=K;
        Shift.Transfer=1.;
        // При выходе с длинного шага все четыре лапы могут уже делить
        // вес поровну. Последнее касание тогда не указывает, на какой
        // диагонали стоит корпус. Зарезервировать ход по реальным силам.
        if ((Mixed || Compact) && J==1 && OnFeet())
        {
            FForces Next;
            if (Resolve(Shift,nullptr,{FVector::UpVector*Weight},Next,1<<K))
                for (int L=0;L<4;++L)
                    Load=FMath::Max(Load,(Next.Feet[L]-Effort.Feet[L]).Size());
        }
        Shift.Seconds=FMath::Max(.25,1.05*Load/Rate);
        Total+=Shift.Seconds;
        double TravelTime=SwingSeconds;
        if (Compact)
        {
            // Сначала передать момент свободной кисти на оставшиеся
            // опоры. На этом интервале кисть уже разгружена, но всё ещё
            // в исходной точке. Корпус продолжает идти вдоль ребра пути.
            auto& Free=Path.Add_GetRef(Route[J-1]);
            Free.Swing=K;
            Free.Feet[K].Tripod=false;
            Free.OpenBeforeLoad=Free.MidSwing=Free.InCurl=false;
            Free.Unload=INDEX_NONE;
            Free.Transfer=0.;
            const double Arm=(HandAt(Free,K)-(Roots[2*K]*Free.Body).GetLocation()).Size2D();
            Free.Seconds=FMath::Max(.12,.025*HeadWeight*Arm/(GaitDynamics::Radius*Rate));
            // В тесном повороте расстояние по горизонтали не определяет
            // смену реакций: важна и сторона, с которой уходит кисть.
            FForces Ready,Released;
            const FWrench WeightOnly{FVector::UpVector*Weight};
            if (Coupled(Shift,Shift,WeightOnly,{},Ready,1<<K,nullptr) &&
                Coupled(Shift,Free,WeightOnly,{},Released,0,&Ready))
            {
                double Change=0.;
                for (int I=0;I<4;++I)
                    Change=FMath::Max(Change,(Ready.Feet[I]-Released.Feet[I]).Size());
                Free.Seconds=FMath::Max(.10,2.15*Change/Rate);
            }
            Total+=Free.Seconds;
            // Части одной дуги параметризованы по равным долям времени.
            // Прижим к углу меняет длину хода каждой кисти независимо.
            const double Reach=FVector::Dist(HandAt(Free,K),HandAt(Route[J+Count-1],K));
            TravelTime=FMath::Max(TravelTime,FMath::Pow(.95*HeadMass*(Reach+10.)/Rate,1./3.));
            for (int L=J;L<J+Count;++L) TravelTime=FMath::Max(TravelTime,StrideTimes[L]*Count);
        }
        for (int L=J;L<J+Count;++L)
        {
            auto& Pose=Path.Add_GetRef(Route[L]);
            Pose.Seconds=FMath::Max(StrideTimes[L],TravelTime/Count);
            Total+=Pose.Seconds;
        }
    }
    // Последний участок на четырёх опорах: место для торможения, если
    // продолжение не прошло проверку до последнего касания.
    auto& Brake=Path.Add_GetRef(Route.Last());
    Brake.Seconds=FMath::Max(.4,SwingSeconds);
    Total+=Brake.Seconds;
    const double Speed=(Distance-Entry-Exit)/Total;
    if (!(Speed>0.) || !FMath::IsFinite(Speed)) return;
    double Time=0.;
    for (int J=1;J+1<Path.Num();++J)
    {
        auto& S=Path[J];
        if (J>1 || Entry==0.) Time+=S.Seconds;
        const auto Base=S;
        const auto Q=Turning ? FQuat::Slerp(Start.Body.GetRotation(),Heading,Smooth(Time/Total)) :
            Start.Body.GetRotation();
        Orient(S,Q,Origin+Axis*(Entry+Speed*Time));
        S.Acceleration=FVector::ZeroVector;
        for (int K=0;K<4;++K)
        {
            const int I=2*K;
            auto& Chain=S.Points[I];
            const auto Frame=Roots[I]*S.Body;
            const auto& Seed=Base.Points[I];
            S.Last[I]=(Frame.GetRotation().Inverse()*S.Feet[K].Rotation).GetNormalized();
            Chain[40]=Frame.InverseTransformPosition(S.Feet[K].Head());
            Chain[39]=Chain[40]-S.Last[I].GetAxisZ()*(Seed[40]-Seed[39]).Size();
            const FVector Span=Chain[39]-Chain[1],Old=Seed[39]-Seed[1];
            const double Limit=Limits[I]-.000001;
            if (Span.Size()>38.*Limit) return;
            // Равномерная доля смещения гнезда. При полном выдвижении
            // уменьшать изгиб всей цепи, сохраняя обе крайние секции.
            double Bow=1.;
            for (int L=2;L<=39;++L)
            {
                const FVector A=Span/38.,B=Seed[L]-Seed[L-1]-Old/38.;
                if ((A+Bow*B).SizeSquared()<=Limit*Limit) continue;
                const double Dot=A|B;
                Bow=(-Dot+FMath::Sqrt(Dot*Dot+B.SizeSquared()*(Limit*Limit-A.SizeSquared())))/B.SizeSquared();
            }
            for (int L=2;L<39;++L)
            {
                const double U=double(L-1)/38.;
                Chain[L]=Chain[1]+Span*U+(Seed[L]-Seed[1]-Old*U)*Bow;
            }
        }
    }
    // Если подбор вылета укоротил последний цикл на несколько сантиметров,
    // попробовать дотормозить над уже поставленными кистями. Это не должно
    // сместить опоры перед сменой поверхности или проходной точкой.
    const FVector Extra=(Intent.GetLocation()-Brake.Body.GetLocation())*FVector(1.,1.,0.);
    if (!Directed && Extra.SizeSquared()>FMath::Square(Scalar(Owner.Get(),"Acceptance")) &&
        Extra.SizeSquared()<144. && Extra.GetSafeNormal().Equals(Delta.GetSafeNormal(),1.e-7) &&
        !SurfaceTarget(*this,true) && !Flag(Owner.Get(),"Pursuing") && !Scalar(Owner.Get(),"AttackRange"))
    {
        auto Stop=Brake;
        Stop.Body.AddToTranslation(Extra);
        Stop.ExitVelocity=FVector::ZeroVector;
        FSweepBatch Batch;
        if ((!Goal || (Goal->Velocity.IsNearlyZero() && Goal->AngularVelocity.IsNearlyZero() &&
             Goal->Center.Equals(Center(Stop),.1))) &&
            Arrest::Fit(*this,Brake,Stop) && Balance(Stop,Center(Stop),-1) &&
            Clear(Path.Last(1),Stop,Batch,true))
        {
            Brake=MoveTemp(Stop);
            End=Brake.Body;
        }
    }
    if (Mixed || LowPass() || Narrow || !Waypoints.IsEmpty())
    {
        auto Trial=Continuation(Start);
        Trial->Route=Path;
        Trial->FootDrive=true;
        if (Arrive) Trial->FinalSpeed=GaitDynamics::FSpeed{Outgoing,FVector::ZeroVector};
        FSweepBatch Sweeps;
        for (int J=1;J<Path.Num();++J)
            if (!Trial->Clear(Path[J-1],Path[J],Sweeps,true))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Transfer sweep %d slot %d"),J,Sweeps.Slot);
                return;
            }
        if (!Trial->TimeStride(Speed))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Transfer timing rejected %.2f at %s entry %s"),Speed,*Origin.ToString(),*Trial->Dynamics.Velocity.ToString());
            return;
        }
        if (LowPass() || Narrow || !Waypoints.IsEmpty())
            UE_LOG(LogTemp,Verbose,TEXT("Compact transfer at %s distance %.2f speed %.2f"),
                *Origin.ToString(),Distance,Trial->RatesOfBody[1].Linear.Size());
    }
    StrideSpeed=Speed;
    Route=MoveTemp(Path);
    StrideTimes.SetNum(Route.Num());
    for (int J=1;J<Route.Num();++J) StrideTimes[J]=Route[J].Seconds;
}

// Внутри цикла движение по инерции. На входе и выходе — участки
// постоянного ускорения: dx = (v0+v1) dt/2. Никакой записи в Dynamics.
bool FPlan::TimeStride(double Limit)
{
    using namespace GaitDynamics;
    const int EndIndex=Route.Num()-1;
    const FVector Axis=(Center(Route.Last())-Dynamics.Center).GetSafeNormal();
    const bool Turning=!Route.Last().Body.GetRotation().Equals(Dynamics.Orientation,1.e-7);
    const bool Crosswise=!(Axis^Dynamics.Velocity).IsNearlyZero();
    if (Axis.IsZero() || !Dynamics.Omega.IsNearlyZero() || (Axis|Dynamics.Velocity)<-1.e-6 ||
        !OnFeet() || ((Turning || Crosswise) && (Cursor || BetweenSamples || Route[1].Swing>=0 ||
            Route[0].Count()!=4 || Route[0].Missing || Route[0].Up().Z<.999999 ||
            Route.Last().Up().Z<.999999 || (Crosswise && (Axis|Dynamics.Velocity.GetSafeNormal())<.5))) ||
        (FinalSpeed && (!FinalSpeed->Angular.IsNearlyZero() ||
         (!FinalSpeed->Linear.IsNearlyZero() && !FinalSpeed->Linear.GetSafeNormal().Equals(Axis,1.e-6))))) return false;
    const double Exit=FinalSpeed ? FinalSpeed->Linear.Size() : 0.;
    const double Rate=ForceRate();
    TArray<double,TInlineAllocator<64>> Original;
    for (int J=Cursor+1;J<=EndIndex;++J) Original.Add(Route[J].Seconds);
    RatesOfBody.SetNum(Route.Num());
    // На повороте наружная кисть проходит заметно больше центра.
    // При той же тяге скорость прямого хода не даёт нижней границы.
    const double Floor=Limit*(Turning || Crosswise ? .10 : .25);
    for (double Speed=Limit;Speed>=Floor;Speed*=.85)
    {
        auto State=Dynamics;
        auto F=Effort;
        int J=Cursor+1;
        for (;J<=EndIndex;++J)
        {
            const double V=J!=EndIndex ? Speed : FinalSpeed ? Exit : FMath::Clamp(CruiseExit|Axis,0.,Speed);
            const double Sum=(State.Velocity|Axis)+V;
            if (!(Sum>0.)) break;
            Route[J].Seconds=2.*((Center(Route[J])-State.Center)|Axis)/Sum;
            if (Route[J].Seconds<.0002) break;
            RatesOfBody[J]={Axis*V,FVector::ZeroVector};
            State.Velocity=Axis*V;
            State.Center=Center(Route[J]);
        }
        if (J<=EndIndex) continue;
        // На стыке сохраняем и поперечную составляющую входа. Две
        // половины первой передачи веса гасят её до начала переноса.
        // Для поворота подбираем угловую скорость на той же сетке времени.
        if (Turning)
        {
            for (J=Cursor+1;J<EndIndex;++J)
            {
                const auto Q=Route[J].Body.GetRotation();
                const auto In=Turn(Q,Route[J-1].Body.GetRotation())/Route[J].Seconds;
                const auto Out=Turn(Route[J+1].Body.GetRotation(),Q)/Route[J+1].Seconds;
                if ((In|Out)>0.)
                    RatesOfBody[J].Angular=((In+Out)*.5).GetClampedToMaxSize(1.5*FMath::Min(In.Size(),Out.Size()));
            }
        }
        // У компактной дуги отдельный интервал отрыва. Сама геометрия
        // различает эти пути и в пробном плане, где ещё нет Waypoints.
        if (!Turning && !Cursor && !BetweenSamples)
            JoinSwings(*this,EndIndex,true);
        State=Dynamics;
        for (J=Cursor+1;J<=EndIndex;++J) if (!Integrate(J,State,F)) break;
        if (J<=EndIndex) continue;
        TimedThrough=EndIndex;
        TimedForceRate=Rate;
        return true;
    }
    for (int J=Cursor+1;J<=EndIndex;++J) Route[J].Seconds=Original[J-Cursor-1];
    return false;
}

void FPlan::JoinMovingStride()
{
    if (TriedJoin || !Ahead || Ahead->Baking.IsValid() || Ahead->Checked+1!=Ahead->Route.Num() ||
        Ahead->StrideSpeed<=0. || FinalSpeed || !OnFeet() || Cursor+2>=Route.Num() ||
        !Traffic->Moving.IsEmpty() || !Ahead->SupportsCurrent(&Ahead->Route[0])) return;
    TriedJoin=true;
    const int Last=Route.Num()-1;
    const auto Axis=(Center(Route.Last())-Dynamics.Center).GetSafeNormal();
    const auto NextAxis=(Center(Ahead->Route.Last())-Center(Route.Last())).GetSafeNormal();
    const bool Bend=!Axis.Equals(NextAxis,1.e-7);
    const bool Yaw=!Ahead->Route.Last().Body.GetRotation().Equals(Route.Last().Body.GetRotation(),1.e-7) ||
        !Route.Last().Body.GetRotation().Equals(Route[0].Body.GetRotation(),1.e-7);
    if (Axis.IsZero() || NextAxis.IsZero()) return;
    auto State=Dynamics;
    auto F=Effort;
    for (int J=Cursor+1;J<Last;++J) if (!Integrate(J,State,F)) return;
    // После смены курса с фиксированной ориентацией направление уже
    // прямое, но у наружной лапы по-прежнему большой боковой вылет.
    const bool Oblique=FMath::Abs(NextAxis|Route.Last().Body.GetRotation().GetAxisY())>.1 &&
        !Assist && !Vault && !Ahead->Assist && !Ahead->Vault && Waypoints.IsEmpty();
    if (Bend || Yaw || Oblique)
    {
        // Одна касательная в общей точке. Боковой импульс появляется
        // ещё на четырёх старых опорах; после стыка разгружается первая
        // лапа следующего цикла. Обе половины должны вести вперёд.
        using namespace GaitDynamics;
        const auto Tangent=(Axis+NextAxis).GetSafeNormal();
        const auto& A=Route[Last-1];
        const double Distance=(Center(Route.Last())-State.Center).Size();
        const double In=State.Velocity|Axis;
        int Stage=0;
        if (In>.001 && (Tangent|Axis)>.5 && A.Swing<0 && !A.Missing && A.Count()==4)
        for (double Scale:{1.,.65,.4,.2})
        {
            const double Speed=FMath::Min(In,Ahead->StrideSpeed)*Scale;
            const FSpeed Exit{Tangent*Speed,FVector::ZeroVector};
            auto Coast=Route.Last();
            Coast.Seconds=2.*Distance/(In+(Exit.Linear|Axis));
            if (Coast.Seconds<.0004) continue;
            auto Next=Ahead->Continuation(Ahead->Route[0]);
            Next->Dynamics=State;
            Next->Effort=F;
            FForces Mid;
            Stage=FMath::Max(Stage,1);
            if (!IntegrateSpan(A,Coast,Exit,Next->Dynamics,Next->Effort,&Mid,Last)) continue;
            Stage=FMath::Max(Stage,2);
            auto Half=State;
            Half.Advance(Mid.Total,.5*Coast.Seconds);
            FSample Pose=A;
            Orient(Pose,Half.Orientation,Half.Center);
            FSweepBatch Checks;
            if ((Half.Velocity|Axis)<=.001 || !Arrest::Fit(*this,A,Pose,true) ||
                !Clear(A,Pose,Checks,true) || !Clear(Pose,Coast,Checks,true)) continue;
            Next->Route=Ahead->Route;
            Next->FootDrive=Next->Flow=true;
            Next->StrideSpeed=Ahead->StrideSpeed;
            Next->StrideTimes=Ahead->StrideTimes;
            Next->FinalSpeed=Ahead->FinalSpeed;
            Next->CruiseExit=Ahead->CruiseExit;
            Stage=FMath::Max(Stage,3);
            FLoadShortage Shortage;
            if (!Next->PrepareDynamics(Ahead->Checked,true,&Shortage))
            {
                // Внешняя лапа может исчерпать допустимое усилие даже
                // при медленном повороте. До начала торможения есть время
                // проверить другую расстановку. Геометрию и такт нового
                // окна заново проверят Forecast и JoinMovingStride.
                const double Step=(Center(Ahead->Route.Last())-Center(Route.Last())).Size2D();
                if (Shortage.Slot!=INDEX_NONE)
                    UE_LOG(LogTemp,Verbose,TEXT("Turn load refused at %s step %.3f speed %.4f interval %d slot %d reaction %.6f limit %.6f"),
                        *Center(Coast).ToString(),Step,Speed,Shortage.Interval,Shortage.Slot,Shortage.Needed,Shortage.Limit);
                // Если до цели один длинный шаг, его тоже можно разделить.
                if (Scale==1. && Step>32.01 && Ahead->Remaining>=Step-.01 && !Ahead->FinalSpeed &&
                    Ahead->Waypoints.IsEmpty() && !Ahead->Assist && !Ahead->Vault && !Ahead->Narrow &&
                    !Ahead->MovingDeck && Cursor+4<Last && !Ahead->LowPass())
                {
                    auto Short=Continuation(Route.Last());
                    const auto Dir=(Intent.GetLocation()-End.GetLocation()).GetSafeNormal2D();
                    if (Dir.IsUnit() && (Dir|NextAxis)>.99 &&
                        Short->Cruise(Dir,Ahead->Remaining,32.,Ahead->RequestedPace,false) &&
                        Short->Flow && !Short->Pivoting && !Short->StrideTimes.IsEmpty() &&
                        (Center(Short->Route.Last())-Center(Route.Last())).Size2D()<Step-.01)
                    {
                        UE_LOG(LogTemp,Verbose,TEXT("Turn retry at %s step %.3f to %.3f"),*Center(Coast).ToString(),
                            Step,(Center(Short->Route.Last())-Center(Route.Last())).Size2D());
                        Ahead=MoveTemp(Short);
                        TriedJoin=false;
                        return;
                    }
                }
                continue;
            }
            Stage=4;
            const auto& B=Next->Route[1];
            const auto V=Midpoint(Next->Dynamics,Center(B),B.Body.GetRotation(),Next->RatesOfBody[1],B.Seconds);
            if ((V.Linear|NextAxis)<=.001 || (Next->RatesOfBody[1].Linear|NextAxis)<=.001) continue;
            Route.Last().Seconds=Coast.Seconds;
            RatesOfBody[Last]=Exit;
            JoinedStride=true;
            UE_LOG(LogTemp,Verbose,TEXT("Turn link at %s velocity %s yaw %d next %d"),
                *Center(Coast).ToString(),*Exit.Linear.ToString(),Yaw,Ahead->Checked);
            return;
        }
        UE_LOG(LogTemp,Verbose,TEXT("Turn brake at %s stage %d speed %.4f distance %.4f next %.4f dot %.4f"),
            *Center(Route.Last()).ToString(),Stage,In,Distance,Ahead->StrideSpeed,Axis|NextAxis);
        return;
    }
    // Меняется только ещё не начатый тормозной участок. Попробовать
    // меньшую скорость на стыке, если следующая разгрузка требует времени.
    for (double Scale:{1.,.75,.5,.25})
    {
        const double Speed=FMath::Min(State.Velocity.Size(),Ahead->StrideSpeed)*Scale;
        if (Speed<.001) return;
        auto Next=Ahead->Continuation(Ahead->Route[0]);
        Next->Route=Ahead->Route;
        Next->FootDrive=true;
        Next->Dynamics=State;
        Next->Effort=F;
        Next->FinalSpeed=Ahead->FinalSpeed;
        auto Coast=Route.Last();
        Coast.Seconds=2.*(Center(Coast)-State.Center).Size()/(State.Velocity.Size()+Speed);
        const GaitDynamics::FSpeed Exit{Axis*Speed,FVector::ZeroVector};
        if (!IntegrateSpan(Route[Last-1],Coast,Exit,Next->Dynamics,Next->Effort,nullptr,Last) ||
            !Next->TimeStride(Ahead->StrideSpeed)) continue;
        Route.Last().Seconds=Coast.Seconds;
        RatesOfBody[Last]=Exit;
        JoinedStride=true;
        return;
    }
}

// Сквозной темп разрешён только с полностью проверенным продолжением.
// Считаем оба цикла из текущего состояния, включая торможение в конце
// второго. На стыке у них одна касательная, без стоячего хвоста первого.
void FPlan::JoinStride()
{
    if (StrideSpeed>0.) { JoinMovingStride(); return; }
    if (TriedJoin || !Ahead || Handoff<=Cursor+1 || FinalSpeed || !StrideTimes.IsValidIndex(Handoff) ||
        Ahead->Baking.IsValid() || Ahead->Checked+1!=Ahead->Route.Num() ||
        !Ahead->ArrivalEnd || !Ahead->StrideTimes.IsValidIndex(Ahead->TravelEnd()) ||
        !Traffic->Moving.IsEmpty() || Prescribed || Ahead->Prescribed) return;
    TriedJoin=true;
    const FVector A=Center(Route[Handoff])-Dynamics.Center;
    const FVector B=Center(Ahead->Route[Ahead->TravelEnd()])-Center(Route[Handoff]);
    if (!Ahead->SupportsCurrent(&Ahead->Route[0])) return;
    if ((A.GetSafeNormal()|B.GetSafeNormal())<=-.5)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Stride brake at %s: opposite directions"),*Center(Route[Handoff]).ToString());
        return;
    }

    // Остаток уже начатого интервала может быть короче минимального
    // нового шага. Довести его до узла с прежней скоростью выхода:
    // растягивание этого остатка потребовало бы резкого торможения.
    const int Start=BetweenSamples ? Cursor+1 : Cursor;
    auto Trial=Continuation(Route[Start]);
    Trial->FootDrive=FootDrive;
    Trial->Dynamics=Dynamics;
    if (BetweenSamples)
    {
        if (!Integrate(Start,Trial->Dynamics,Trial->Effort)) return;
    }
    const int Joint=Handoff-Start;
    Trial->Route.Reserve(Joint+1+Ahead->Checked);
    for (int J=Start+1;J<=Handoff;++J)
    {
        auto& S=Trial->Route.Add_GetRef(Route[J]);
        S.Seconds=StrideTimes[J];
    }
    for (int J=1;J<=Ahead->Checked;++J)
    {
        auto& S=Trial->Route.Add_GetRef(Ahead->Route[J]);
        if (J<=Ahead->TravelEnd()) S.Seconds=Ahead->StrideTimes[J];
    }
    Trial->FinalSpeed=Ahead->FinalSpeed;
    if (!Trial->PrepareDynamics(Trial->Route.Num()-1,true)) return;
    if ((A.GetSafeNormal()|B.GetSafeNormal())<.995)
    {
        const auto V=Trial->RatesOfBody[Joint].Linear;
        if ((V|A)<=0. || (V|B)<=0.) return;
    }
    for (int J=1;J<=Joint;++J)
    {
        Route[Start+J].Seconds=Trial->Route[J].Seconds;
        RatesOfBody[Start+J]=Trial->RatesOfBody[J];
        if (Trial->ReleaseTimes.IsValidIndex(J)) ReleaseTimes[Start+J]=Trial->ReleaseTimes[J];
    }
    for (int J=1;J<=Ahead->Checked;++J)
        Ahead->Route[J].Seconds=Trial->Route[Joint+J].Seconds;
    JoinedStride=true;
}

// Промежуточное состояние — часть физического шага. Запрашиваем его у
// того же интегратора, затем проверяем оба новых интервала. При отказе
// сохраняются исходная пара поз и неиспользованное время.
bool FPlan::FrameSample(int J,double Seconds,FSample& Pose,GaitDynamics::FState& State,
    GaitDynamics::FForces& First,GaitDynamics::FForces& Last,const FForceSpan* Span) const
{
    using namespace GaitDynamics;
    // В интервале передачи вычислять форму от начала того же полушага,
    // не накапливать поправку изгиба при разном числе кадров до команды.
    const auto& A=Span && Span->InitialShape ? *Span->InitialShape : Route[J-1];
    const auto& B=Route[J];
    // В прыжке можно публиковать часть уже проверенных полушагов,
    // но нельзя заново решать их с опорой на будущую посадку.
    const bool Bound=Span && !BoundWindows.IsEmpty();
    if (Seconds<.0002 || B.Seconds-Seconds<.0002 || A.Count()!=B.Count() ||
        (!Bound && (A.Falling || B.Falling)) || A.Arrest || B.Arrest ||
        // Изменение маски на посадке/втягивании относится только к
        // конечному узлу. До него обе переносимые кисти ещё свободны.
        ((A.Missing^B.Missing)&~((A.Swing>=0 ? 1<<A.Swing : 0)|(A.Partner>=0 ? 1<<A.Partner : 0))) ||
        (!Span && (A.PushFeet!=B.PushFeet || A.RimPivot!=B.RimPivot)) ||
        (A.Swing>=0 && B.Swing>=0 && (A.Swing!=B.Swing || A.Partner!=B.Partner))) return false;

    FState Cut=State;
    const auto Prior=Last;
    if (Span)
    {
        First=Span->Mid;
        Last=Span->End;
    }
    else if (!Integrate(J,Cut,Last,&First))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Frame dynamics refused at %d unload %d"),J,B.Unload);
        return false;
    }
    Cut=State;
    const double Half=(Span ? Span->Duration : B.Seconds)*.5;
    const bool AtGate=Span && J==PounceAt && PounceTail>0. && FMath::Abs(B.Seconds-Seconds-PounceTail)<1.e-10;
    const double Time=AtGate ? Span->Duration-PounceTail : Span ? (Span->Duration-B.Seconds)+Seconds : Seconds;
    const double U=Span && Span->InitialShape ? Time/Span->Duration : Seconds/B.Seconds;
    const bool Swing=A.Swing>=0 || B.Swing>=0;
    FHands Moving;
    FVector HandPoint[8];
    if (Last.Hands.Coupled && (Swing || ReachLoads.IsEmpty()))
    {
        Moving.Coupled=true;
        for (int K=0;K<8;++K)
        {
            FVector V=Span ? Span->Entry.Hands.Velocity[K] : Prior.Hands.Velocity[K];
            FVector X=Span ? Span->Wrist[K] : HandAt(A,K);
            auto AdvanceHand=[&](FVector F,double T)
            {
                const auto DV=F*(100.*T/HeadMass);
                X+=(V+.5*DV)*T;
                V+=DV;
            };
            AdvanceHand(First.Hands.Inertial[K],FMath::Min(Time,Half));
            if (Time>Half) AdvanceHand(Last.Hands.Inertial[K],Time-Half);
            HandPoint[K]=X;
            Moving.Velocity[K]=V;
            if (MovingDeck && K<4 && A.Loaded(K) && B.Loaded(K))
                Moving.Velocity[K]=DeckMotion.Velocity[K];
        }
    }
    if (Span) Cut=Span->At(Time);
    else if (!ReachLoads.IsEmpty() && !Swing)
        Cut.AdvanceRamp(First.Total,{FMath::Lerp(First.Total.Force,Last.Total.Force,U)},Seconds);
    else
    {
        Cut.Advance(First.Total,FMath::Min(Seconds,Half));
        if (Seconds>Half) Cut.Advance(Last.Total,Seconds-Half);
    }
    Pose=A;
    // Разрез обычного торможения после переворота уже относится к
    // полушагам B. Не интегрировать повторно последний интервал Sling.
    Pose.Sling.Reset();
    Pose.SlingTime=0.;
    Pose.Seconds=Seconds;
    if (Bound) Pose.Falling=Pose.Ballistic=B.Ballistic;
    Pose.MidSwing=Pose.OpenBeforeLoad=false;
    Pose.Drop=FMath::Lerp(A.Drop,B.Drop,U);
    Pose.Transfer=FMath::Lerp(A.Transfer,B.Transfer,U);
    Pose.ExitVelocity=Cut.Velocity;
    if (A.Swing<0) { Pose.Swing=B.Swing; Pose.Partner=B.Partner; }
    // На неподвижной передаче веса не пересобирать цепи заново: у
    // предельно выпрямленной секции округление может превысить её длину.
    bool Stationary=A.Swing<0 && B.Swing<0 && A.Body.Equals(B.Body,0.) &&
        Center(A).Equals(Cut.Center,1.e-8) && A.Body.GetRotation().Equals(Cut.Orientation,1.e-10);
    for (int K=0;Stationary && K<A.Count();++K)
        Stationary=A.Points[FSample::Slot(K)]==B.Points[FSample::Slot(K)] &&
            A.Foot(K).Angles==B.Foot(K).Angles && A.Foot(K).Rotation==B.Foot(K).Rotation &&
            A.Foot(K).Head()==B.Foot(K).Head() && A.Loaded(K)==B.Loaded(K);
    if (!Stationary) Orient(Pose,Cut.Orientation,Cut.Center);
    if (Moving.Coupled)
        for (int K=0;K<8;++K)
            if (Pose.FreeSeat(FSample::Slot(K)) && B.FreeSeat(FSample::Slot(K)))
                Moving.Velocity[K]=Cut.Velocity+(Cut.Omega^(HandAt(Pose,K)-Cut.Center));
    for (int K=0;!Stationary && K<A.Count();++K)
    {
        const int I=FSample::Slot(K);
        const auto Frame=Roots[I]*Pose.Body;
        const auto& From=A.Foot(K);
        const auto& To=B.Foot(K);
        auto& Foot=Pose.Foot(K);
        const auto& P=A.Points[I];
        const auto& Q=B.Points[I];
        auto& Points=Pose.Points[I];
        if (P.Num()!=41 || Q.Num()!=41) return false;
        const bool InTransit=K==Pose.Swing || K==Pose.Partner ||
            (Bound && (!A.Loaded(K) || !B.Loaded(K)) && !(A.FreeSeat(I) && B.FreeSeat(I)));
        if (InTransit)
        {
            Foot.Tripod=false;
            Foot.Rotation=FQuat::Slerp(From.Rotation,To.Rotation,U);
            Foot.Angles=GaitClaws::FreeAngles(FMath::Lerp(From.Angles,To.Angles,U));
            Foot.Point+=(Moving.Coupled ? HandPoint[K] : FMath::Lerp(From.Head(),To.Head(),U))-From.Head();
            if (Moving.Coupled && Q.Last().IsZero() && !P.Last().IsZero() &&
                From.Angles.IsZero() && To.Angles.IsZero() && A.Last[I].Equals(B.Last[I],1.e-7))
            {
                // При втягивании равномерная интерполяция длин не совпадает
                // с остатком хода до гнезда. Последняя секция могла стать
                // длиннее всей лапы. При выдвижении этого ограничения нет:
                // гнездо может уже сместиться поперёк вылета кисти.
                const auto Tip=Frame.InverseTransformPosition(Foot.Head());
                const auto Axis=Tip.GetSafeNormal(1.e-20);
                if (Axis.IsZero() || Tip.Size()>Limits[I]*40. || (Axis|A.Last[I].GetAxisZ())<.99)
                {
                    if (Span && EdgePass) UE_LOG(LogTemp,Verbose,TEXT("Span seat %d slot %d length %.8f alignment %.8f"),J,I,Tip.Size(),Axis|A.Last[I].GetAxisZ());
                    return false;
                }
                // В нуле секция наследует последний реально опубликованный
                // поворот. Компенсировать уход от оси внутри цепи, оставив
                // и ось гнезда, и вычисленное положение кисти точными.
                Pose.Last[I]=B.Last[I];
                Foot.Rotation=Frame.GetRotation()*Pose.Last[I];
                const auto Along=Pose.Last[I].GetAxisZ()*Tip.Size();
                for (int L=1;L<=40;++L)
                    Points[L]=Along*(L/40.)+(Tip-Along)*Smooth((L-1)/38.);
                if ((Points[40]-Points[39]).IsZero()) return false;
                for (int L=1;L<=40;++L) if ((Points[L]-Points[L-1]).Size()>Limits[I]) return false;
                continue;
            }
        }
        else if (A.FreeSeat(I) && B.FreeSeat(I))
        {
            Foot.Point+=Frame.GetLocation()-From.Head();
            Foot.Rotation=Frame.GetRotation()*Pose.Last[I];
            continue;
        }
        else if (!A.Loaded(K) || !B.Loaded(K) || !From.SameSupport(To))
        {
            if (Span) UE_LOG(LogTemp,Verbose,TEXT("Span support %d %d %d"),I,A.Loaded(K),B.Loaded(K));
            return false;
        }

        // Компенсация поворота гнезда: опорная кисть остаётся в мире,
        // переносимая движется в той же фазе, что и корпус. У последней
        // секции должны совпадать и ось, и положение конца.
        Pose.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
        Points[40]=Frame.InverseTransformPosition(Foot.Head());
        // При разгоне из гнезда кисть проходит меньшую долю вылета, чем
        // доля времени. Если растянуть секции по времени, поправка к концу
        // цепи развернёт средние звенья назад. Масштабировать исходную
        // кривую по фактическому вылету, в том числе при повторном разрезе.
        const bool Launch=Moving.Coupled && InTransit &&
            !Q[40].IsZero() && (Span ? (Span->FromSeat&(1<<K))!=0 : A.FreeSeat(I));
        const double Scale=Launch ? Points[40].Size()/Q[40].Size() : 0.;
        auto At=[&](int L){ return Launch ? Q[L]*Scale : FMath::Lerp(P[L],Q[L],U); };
        const double Length=Launch ? (Q[40]-Q[39]).Size()*Scale :
            FMath::Lerp((P[40]-P[39]).Size(),(Q[40]-Q[39]).Size(),U);
        // При старте из гнезда на коротком кадре ненулевая секция может
        // быть короче порога GetSafeNormal. В Apply ось считается по длине.
        if (!(Length>0.) || (Length<.0001 && !(Span && (EdgePass || Bound) && InTransit)))
        {
            if (Span && EdgePass) UE_LOG(LogTemp,Verbose,TEXT("Span link %d slot %d length %.10g"),J,I,Length);
            return false;
        }
        Points[39]=Points[40]-Pose.Last[I].GetAxisZ()*Length;
        const FVector Fix=Points[39]-At(39);
        bool Tight=false;
        for (int L=1;L<=40;++L)
        {
            if (L<39) Points[L]=At(L)+Fix*Smooth(double(L-1)/38.);
            Tight|=(Points[L]-Points[L-1]).Size()>Limits[I];
        }
        if (Tight && (!Span || !FitBow(Points,Points,Limits[I]))) return false;
    }
    FSweepBatch Batch;
    if (!Clear(Route[J-1],Pose,Batch,true) || !Clear(Pose,B,Batch,true))
    {
        if (Span) UE_LOG(LogTemp,Verbose,TEXT("Span geometry %d %s"),Batch.Slot,Batch.Obstruction ? Batch.Obstruction : TEXT("?"));
        return false;
    }
    if (Span)
    {
        // Плотный вывод двух уже принятых полушагов. На разрезе
        // ограничиваем именно мировой вектор привода, включая отдачу.
        const auto& L=Span->Ramp || Time<Half ? Span->Entry : Span->Mid;
        const auto& R=Span->Ramp || Time>=Half ? Span->End : Span->Mid;
        const double T=Span->Ramp ? Time/Span->Duration : Time<Half ? Time/Half : (Time-Half)/Half;
        auto Blend=[&](FVector X,FVector Y){return FMath::Lerp(X,Y,T);};
        FForces Out;
        Out.Hands=Span->Ramp ? TranslatingHands(Pose,Cut.Velocity,FVector::ZeroVector) : Moving;
        Out.Total.Force=Blend(L.Total.Force,R.Total.Force);
        Out.Total.Torque=Blend(L.Total.Torque,R.Total.Torque);
        Out.Field.Supply(Blend(L.Field.Applied.Force,R.Field.Applied.Force),
            Blend(L.Field.Applied.Torque,R.Field.Applied.Torque),FieldLimit);
        for (int K=0;K<8;++K)
        {
            Out.Feet[K]=Blend(L.Feet[K],R.Feet[K]);
            Out.Hands.Inertial[K]=Blend(L.Hands.Inertial[K],R.Hands.Inertial[K]);
            Out.Hands.Seat[K]=Blend(L.Hands.Seat[K],R.Hands.Seat[K]);
            if (K<Pose.Count() && Pose.Loaded(K))
            {
                if (Out.Feet[K].Size()>MaterialLoad(*this,Pose.Foot(K))) return false;
            }
            else if (!Out.Feet[K].IsNearlyZero(1.e-8)) return false;
            Out.Hands.Passive[K]=Blend(L.Hands.Passive[K],R.Hands.Passive[K]);
            Out.Hands.Contact[K]=Blend(L.Hands.Contact[K],R.Hands.Contact[K]);
            if (!Out.Drive(K).Equals(Blend(L.Drive(K),R.Drive(K)),1.e-6)) return false;
        }
        if (!LimitEffort(Pose,Prior,Out,Seconds,nullptr,INDEX_NONE,0.,Span->ExactDrive))
        {
            // На промежуточной позе из-за изгиба предел может быть ниже,
            // чем в обоих узлах. Менять только внутренний распор захватов:
            // сохранить их суммарные силу и момент и проверить выход.
            if (!OnFeet() || Pose.PushFeet || Pose.RimPivot) return false;
            FWrench Request;
            for (int K=0;K<Pose.Count();++K)
                if (Pose.Loaded(K))
                    Request.Add(((Roots[FSample::Slot(K)]*Pose.Body).GetLocation()-Cut.Center)*.01,Out.Feet[K]);
            FForces Fit;
            if (!Resolve(Pose,&Route[J-1],Request,Fit,0,&Out,&Out.Hands)) return false;
            for (int K=0;K<8;++K) Out.Feet[K]=Fit.Feet[K];
            if (!LimitEffort(Pose,Prior,Out,Seconds)) return false;
        }
        auto Future=R;
        if (!LimitEffort(B,Out,Future,(Span->Ramp || Time>=Half ? Span->Duration : Half)-Time,
            nullptr,INDEX_NONE,0.,Span->ExactDrive)) return false;
        State=Cut;
        Last=Out;
        return true;
    }
    auto AtCut=State;
    FForces Aim;
    Aim.Hands=Moving;
    Aim.Total.Force=FMath::Lerp(Prior.Total.Force,Last.Total.Force,U);
    const auto Goal=Last;
    if (Goal.Hands.Coupled) Pose.TailHands=MakeShared<FHands>(Goal.Hands);
    auto Split=[&](double Fraction)
    {
        for (int K=0;K<8;++K)
            Aim.Feet[K]=FMath::Lerp(Prior.Feet[K],Goal.Feet[K],Fraction);
        AtCut=State;
        Last=Prior;
        return IntegrateSpan(A,Pose,{Cut.Velocity,Cut.Omega},AtCut,Last,&First,J,nullptr,&Aim);
    };
    if (!Split(U))
    {
        // В начале нового цикла сначала погасить остаток ускорения
        // предыдущего. На смену диагонали в этом кадре остаётся меньшая
        // доля dF/dt. Остаток передачи до отрыва проверяем ниже целиком.
        if (!OnFeet() || A.Swing>=0 || B.Swing>=0 ||
            (!Split(.85*U) && !Split(.5*U) && !Split(0.))) return false;
    }
    auto EndState=AtCut;
    FForces Tail=Last;
    FSample EndPose=B;
    EndPose.Seconds-=Seconds;
    if (!IntegrateSpan(Pose,EndPose,RatesOfBody[J],EndState,Tail,nullptr,J))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Frame tail refused at %d unload %d"),J,B.Unload);
        return false;
    }
    // Конечная скорость та же, но после дробления распределение сил
    // может измениться. Проверить вход в следующий такт из нового состояния.
    bool Released=false;
    for (int L=J+1;L<=TimedThrough;++L)
    {
        if (!Integrate(L,EndState,Tail))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Frame exit refused at %d following %d"),L,J);
            return false;
        }
        // Выдвижение свободной кисти не разгружает опору: внутренние
        // усилия продолжают влиять на движение до снятия нагруженной лапы.
        if (!OnFeet()) break;
        if (L+1<Route.Num() && Route[L].Swing<0 && Route[L+1].Swing>=0 &&
            Route[L].Loaded(Route[L+1].Swing))
        {
            // После первого отрыва изменившийся распор может проявиться
            // при следующей передаче веса на другую диагональ.
            if (Released) break;
            Released=true;
        }
    }
    State=AtCut;
    return true;
}
