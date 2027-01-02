// Кисть, потерявшая нагруженную плиту, уже разгоняется к нижнему полу.
// Короткое падение считаем напрямую, пока не восстановлены четыре тройки.
// После касания переходим к обратной динамике из достигнутых скоростей.
bool FPlan::CatchBank(FVector Push,AActor* Resume)
{
    using namespace GaitDynamics;
    const auto& A=Route[Cursor];
    if (CatPath || Resume)
        UE_LOG(LogTemp,Verbose,TEXT("Bank entry at %s up %.8f count %d coupled %d falling %d arrest %d missing %d partner %d v %s w %s stored %.6f"),
            *Dynamics.Center.ToString(),A.Up().Z,A.Count(),Effort.Hands.Coupled,A.Falling,A.Arrest,
            A.Missing,A.Partner,*Dynamics.Velocity.ToString(),*Dynamics.Omega.ToString(),CatWork.Stored);
    if (!Effort.Hands.Coupled || A.Count()!=4 || A.Falling || A.Arrest || A.Up().Z<.98 ||
        A.Missing || A.Partner>=0) return false;
    auto Trial=Continuation(A);
    auto& P=*Trial;
    if (Resume) P.Owner=Resume;
    auto& Base=P.Route[0];
    for (int K=0;K<4;++K)
    {
        const auto& Foot=A.Foot(K);
        if (Foot.Grip>0. || Foot.Rotation.GetAxisZ().Z>-.9999 || Foot.Contoured)
        {
            UE_LOG(LogTemp,Verbose,TEXT("Bank wrist %d axis %.6f contour %d"),K,Foot.Rotation.GetAxisZ().Z,Foot.Contoured);
            return false;
        }
        if (A.Loaded(K) && Current(Foot)) continue;
        FAnchor Hit;
        const auto Up=FVector::UpVector;
        if (!P.Probe(Foot.Point+Up*3.,Foot.Point-Up*80.,Hit) || Hit.Normal.Z<.99999 ||
            Hit.Grip>0. || !P.Plant(Foot,Hit,0.))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Bank floor %d at %s"),K,*Foot.Point.ToString());
            return false;
        }
        Base.Missing|=1<<K;
        Base.Foot(K).Tripod=false;
        if (A.Loaded(K))
            P.Effort.LoseGrip(K,((Roots[2*K]*A.Body).GetLocation()-Dynamics.Center)*.01,
                (HandAt(A,K)-Dynamics.Center)*.01);
    }
    // После прямого расчёта удар уже произошёл. Выход через тот же
    // регулятор допускается только с четырьмя реальными захватами.
    if (Resume)
    {
        if (!Emergency || Base.Missing || !Push.IsZero()) return false;
    }
    else if (!Base.Missing) return false;
    Base.Falling=Base.Missing==15;
    Base.Arrest=true;
    Base.TailHands.Reset();
    if (A.Swing>=0) Base.LastLanding=A.Swing;
    Base.Swing=Base.Partner=INDEX_NONE;
    Base.Unload=Base.SettlingFoot=Base.RelayLeft=INDEX_NONE;
    Base.Transfer=0.;
    Base.MidSwing=Base.InCurl=Base.OpenBeforeLoad=false;
    P.Serial=Serial;
    P.Spatial=P.Running=P.Replanted=P.BankCatch=true;
    P.FootDrive=OnFeet();
    P.Prescribed=true;
    P.LastTime=LastTime;
    P.Credit=Credit;
    P.Pace=Pace;
    P.Dynamics.Velocity+=Push;
    P.Impulse+=Push*(.01*BodyMass);
    P.Suspension.Add(P.Effort);
    P.RatesOfBody.Add({P.Dynamics.Velocity,P.Dynamics.Omega});
    P.Route.Reserve(850);
    auto State=P.Dynamics;
    auto Loads=P.Effort;
    FSweepBatch Sweeps;
    constexpr double Dt=1./240.;
    const auto Up=FVector::UpVector;
    for (int J=1;J<=720;++J)
    {
        const auto& Prior=P.Route.Last();
        const bool Held=!Prior.Missing;
        FForces Command;
        for (int K=0;K<4;++K)
            if (Prior.Loaded(K)) Command.Feet[K]=Loads.Drive(K)+Up*HeadWeight;
        // При срыве нагруженной кисти момент меняется ещё до удара.
        // Гасим крен доступными гнёздами, не требуя немедленно вернуть
        // весь вес на четыре опоры. Учитываем время снятия момента.
        if (!Prior.Falling && P.OnFeet())
        {
            const auto Spin=Turn(A.Body.GetRotation(),State.Orientation);
            const double Rate=LegForceRate.GetValueOnGameThread();
            const auto Torque=Loads.Total.Torque;
            const auto Force=Loads.Total.Force-Up*Weight;
            const auto W=State.Omega+Torque*(Torque.Size()/(2.*Inertia*Rate*1.1));
            const auto V=State.Velocity*.01+Force*(Force.Size()/(2.*Mass*Rate*2.8));
            const auto Counter=(Spin*64.-W*18.)*Inertia-Torque;
            const auto Brake=-V*(Mass*6.)-Force;
            for (int K=0;K<4;++K)
            {
                if (!Prior.Loaded(K)) continue;
                const auto Arm=((P.Roots[2*K]*Prior.Body).GetLocation()-State.Center)*.01;
                Command.Feet[K]+=(Brake+12.*(Counter^Arm))*.10;
            }
        }
        FSample Next;
        int BlockedTether=INDEX_NONE;
        const bool Advanced=InertiaSlice(P,Prior,Next,Dt,State,Loads,&Command,BlockedTether);
        if (Advanced && (J%24==1 || Prior.Missing!=Next.Missing))
            UE_LOG(LogTemp,Verbose,TEXT("Bank %d miss %d v %s w %s lift %.1f %.1f %.1f %.1f"),J,Next.Missing,
                *State.Velocity.ToString(),*State.Omega.ToString(),Loads.Drive(0).Z,Loads.Drive(1).Z,Loads.Drive(2).Z,Loads.Drive(3).Z);
        if (!Advanced || (!P.Clear(Prior,Next,Sweeps,true) &&
            (!Arrest::Fit(P,P.Route[0],Next) || !P.Clear(Prior,Next,Sweeps,true))))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Lower bank rejected step %d missing %d slot %d v %s spin %s %s"),J,Prior.Missing,Sweeps.Slot,*State.Velocity.ToString(),*State.Omega.ToString(),
                Sweeps.Obstruction ? Sweeps.Obstruction : Advanced ? TEXT("geometry") : TEXT("dynamics"));
            return false;
        }
        // Даже при редком кадре показать освобождённую кисть до нового
        // захвата. Два контакта на разных высотах не являются скольжением.
        if (J>1 && (Prior.Missing & ~Next.Missing)) P.Route.Last().OpenBeforeLoad=true;
        Next.Arrest=true;
        P.RatesOfBody.Add({State.Velocity,State.Omega});
        P.Suspension.Add(MoveTemp(Command));
        P.Route.Add(MoveTemp(Next));
        if (Held && State.Velocity.Size()<.35 && State.Omega.Size()<.005 &&
            State.Orientation.AngularDistance(A.Body.GetRotation())<.015) break;
    }
    const auto Hit=P.Route.Last();
    if (Hit.Missing)
    {
        UE_LOG(LogTemp,Verbose,TEXT("Bank missing %d after %.2f s"),Hit.Missing,P.Route.Num()*Dt);
        return false;
    }
    const auto Level=(FQuat::FindBetweenNormals(A.Up(),Up)*A.Body.GetRotation()).GetNormalized();
    auto Stop=State.Center+State.Velocity*.15;
    double Floor=-BIG_NUMBER;
    for (int K=0;K<4;++K)
    {
        P.Goals[K]=Hit.Foot(K);
        Floor=FMath::Max(Floor,Hit.Foot(K).Point.Z);
    }
    Stop.Z=Floor+105.;
    // Если оборвался наземный шаг, две передние кисти могут быть уже
    // у финиша. Пока гасим крен, сократим наибольший продольный вылет
    // на фактических четырёх опорах. Старая траектория даёт только курс:
    // каждую позу торможения и все реакции рассчитываем заново.
    const bool Forward=CatPath && CatPath->Surface && !CatPath->Steps.IsEmpty();
    auto Balance=Stop;
    TOptional<FVector> Departure;
    auto Facing=Level;
    if (Forward)
    {
        const auto Goal=CatPath->State(CatPath->Steps.Last().At(1.));
        const auto Axis=CatPath->Frame.GetAxisX();
        double Rear=BIG_NUMBER,Front=-BIG_NUMBER;
        for (int K=0;K<4;++K)
        {
            const double X=(Hit.Foot(K).Head()-Stop)|Axis;
            Rear=FMath::Min(Rear,X);
            Front=FMath::Max(Front,X);
        }
        const double Left=(Goal.Center-Stop)|Axis;
        const double Lead=FMath::Clamp((Rear+Front)*.5,0.,FMath::Max(0.,Left));
        Balance+=Axis*Lead;
        const auto Side=CatPath->Frame.GetAxisY();
        Balance+=Side*FMath::Clamp((Goal.Center-Stop)|Side,-Lead,Lead);
        Facing=Goal.Orientation;
        // При перекрещённой стойке минимум вылета ещё не гарантирует
        // места для взмаха. Пока все кисти закреплены, ищем ближайший
        // конец торможения, из которого можно начать короткий шаг.
        const double LeftToGo=Left-Lead;
        if (LeftToGo>1. && LeftToGo<=165.)
        {
            auto ClearForStep=[&](FVector At)
            {
                for (int K=0;K<2;++K)
                {
                    const auto Socket=Facing.RotateVector(GaitPounce::Arm(K));
                    const auto Rear=(Socket+(At-Hit.Foot(K).Head())*.01).GetSafeNormal();
                    const auto Mount=Facing.RotateVector(GaitPounce::Arm(K+2))-Socket;
                    const auto Hand=(Hit.Foot(K+2).Head()-Hit.Foot(K).Head())*.01;
                    const auto N=GaitPounce::PairNormal(Rear,Mount,Hand);
                    if ((N|Mount)<GaitPounce::MountGap || (N|Hand)<GaitPounce::HandGap ||
                        Hand.Size()<GaitPounce::HeadGap) return false;
                }
                return true;
            };
            if (!ClearForStep(Balance))
                for (double Extra=1.;Extra+1.<=LeftToGo;Extra+=1.)
                {
                    const auto At=Balance+Axis*Extra;
                    if (!ClearForStep(At)) continue;
                    Departure=At;
                    break;
                }
        }
    }
    for (int Choice=Departure.IsSet() ? -1 : Forward ? 0 : 1;Choice<2;++Choice)
    for (const double T:{.8,1.4,2.2,3.5})
    {
        const auto& EndCenter=Choice<0 ? Departure.GetValue() : Choice ? Stop : Balance;
        const auto& EndAngle=Choice>0 ? Level : Facing;
        auto TrialState=State;
        auto TrialLoads=Loads;
        P.Route.SetNum(P.Suspension.Num(),EAllowShrinking::No);
        P.RatesOfBody.SetNum(P.Route.Num(),EAllowShrinking::No);
        const int N=FMath::CeilToInt(T*32.);
        for (int J=1;J<=N;++J)
        {
            const double U=double(J)/N;
            const double W=Smooth(U),D=30.*U*U*(1.-U)*(1.-U)/T;
            const double Lead=T*U*(1.-W),Rate=1.-W-U*T*D;
            const auto Angle=Turn(EndAngle,State.Orientation);
            FSample Pose=Hit;
            Pose.Seconds=T/N;
            Pose.Arrest=J<N;
            const auto Q=FQuat::MakeFromRotationVector(Angle*W+State.Omega*Lead)*State.Orientation;
            P.Orient(Pose,Q,FMath::Lerp(State.Center,EndCenter,W)+State.Velocity*Lead);
            if ((!Arrest::Fit(P,Hit,Pose,true) || !P.Clear(P.Route.Last(),Pose,Sweeps,true)) &&
                (!Arrest::Fit(P,P.Route[0],Pose,true) || !P.Clear(P.Route.Last(),Pose,Sweeps,true)))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Bank brake fit %d/%d %d %s"),J,N,Sweeps.Slot,
                    Sweeps.Obstruction ? Sweeps.Obstruction : TEXT("length"));
                break;
            }
            P.Route.Add(MoveTemp(Pose));
            P.RatesOfBody.Add({(EndCenter-State.Center)*D+State.Velocity*Rate,Angle*D+State.Omega*Rate});
            if (!P.Integrate(P.Route.Num()-1,TrialState,TrialLoads))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Bank brake dynamics %d/%d"),J,N);
                break;
            }
            if (J<N) continue;
            // Сразу после торможения навигатор может ждать расчёта дороги.
            // Проверить и исполнить переход к статике прежде, чем отдать
            // ему опоры: нулевая конечная скорость ещё не даёт равновесия.
            const auto Rest=P.Route.Last();
            if (!P.Clear(Rest,Rest,Sweeps,true)) break;
            P.Route.Add(Rest);
            P.RatesOfBody.Add({FVector::ZeroVector,FVector::ZeroVector});
            if (!P.Integrate(P.Route.Num()-1,TrialState,TrialLoads)) break;
            P.End=P.Route.Last().Body;
            P.TimedThrough=P.Checked=P.Route.Num()-1;
            P.TimedForceRate=LegForceRate.GetValueOnGameThread();
            if (!P.Live(Host.Get()) || !P.Stance(Host.Get()))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Bank live refused"));
                return false;
            }
            if (Choice<0)
                UE_LOG(LogTemp,Display,TEXT("Bank departure from %s to %s on four grips"),
                    *Balance.ToString(),*EndCenter.ToString());
            UE_LOG(LogTemp,Display,TEXT("Lower bank regained: %d substeps, %.2f s brake"),P.Suspension.Num()-1,T);
            *this=MoveTemp(P);
            return true;
        }
    }
    UE_LOG(LogTemp,Verbose,TEXT("Lower bank brake refused at speed %s spin %s"),*State.Velocity.ToString(),*State.Omega.ToString());
    return false;
}
