// Новое желание из подвеса: найти принимающие лапы по гнёздам и поверхности,
// а не по номеру стенда или будущей посадке прерванного плана. Оставшиеся
// захваты держат до конца, свободные кисти начинают в фактических гнёздах.
static bool CatchStride(FPlan& P,const FGoal& Goal,FWindowScore& Score)
{
    const auto A=P.Route[0];
    const int Held=Holds(A);
    if (Held<1 || Held>2 || !P.Effort.Hands.Coupled || A.Falling || A.Guided ||
        A.Swing>=0 || A.Partner>=0 || !Goal.Velocity.IsZero() || !Goal.AngularVelocity.IsZero() ||
        !P.Effort.Impacts.IsEmpty() || P.MovingDeck || Goal.Seconds>15.) return false;
    const FState End{Goal.Center,Goal.Velocity,Goal.AngularVelocity,Goal.Orientation.Quaternion()};
    const double Range=(End.Center-P.Dynamics.Center).Size(),Limit=100.*MaxLevitationSpeed.GetValueOnGameThread();
    if (!(Limit>0.) || Range>2.*P.Radius+65.) return false;
    const auto& Status=Conditions.FindChecked(P.Host);
    FVector Normal=FVector::ZeroVector;
    for (int K=0;K<A.Count();++K)
    {
        if (!A.Loaded(K))
        {
            if (!A.FreeSeat(FSample::Slot(K))) return false;
            continue;
        }
        const auto& Grip=A.Foot(K);
        if (!Grip.Tripod || Grip.SplitGrip() || !P.Current(Grip) ||
            (!Normal.IsZero() && (Normal|Grip.Normal)<.999)) return false;
        Normal=Grip.Normal;
    }
    struct FSite { int K; FAnchor Hit; double Cost; };
    TArray<FSite> Sites;
    const FVector Aim=FMath::Lerp(P.Dynamics.Center,End.Center,.8);
    for (int K=0;K<A.Count();++K)
    {
        const int I=FSample::Slot(K);
        // Смотрящий глаз в свободном гнезде отдаётся движению в Commit
        // перед первым вылетом. Не закрывать его во время поиска.
        if (A.Loaded(K) || Status.Health[I]<=0. || I==P.AvoidSlot) continue;
        const auto Arm=End.Orientation.RotateVector(
            (P.Roots[I].GetLocation()-P.Shell.GetLocation())*A.Body.GetScale3D());
        if ((Arm|Normal)>=0.) continue;
        const auto Axis=FVector::VectorPlaneProject(Arm,Normal).GetSafeNormal();
        if (Axis.IsZero()) continue;
        for (double Span:{92.,72.,115.})
        {
            const auto Ray=Aim+Axis*Span;
            FAnchor Hit;
            if (!P.Probe(Ray,Ray-Normal*205.,Hit,Normal.Z<.85) || (Hit.Normal|Normal)<=.999 ||
                !P.Plant(A.Foot(K),Hit,12.) || Hit.SplitGrip() || !P.Current(Hit) || P.Revisit(Hit)) continue;
            double Clearance=BIG_NUMBER;
            for (int L=0;L<A.Count();++L)
                if (A.Loaded(L)) Clearance=FMath::Min(Clearance,(Hit.Head()-A.Foot(L).Head()).Size());
            if (Clearance<37.) continue;
            Sites.Add({K,Hit,(P.HandAt(A,K)-Hit.Head()).Size()-.5*Clearance});
            break;
        }
    }
    const int Need=3-Held;
    if (Sites.Num()<Need) return false;
    Sites.StableSort([](const FSite& X,const FSite& Y){return X.Cost<Y.Cost;});
    FaceStride::FPlanner Rig(P);
    // Предписанная дуга не дробится исполнителем. До вылета согласовать
    // сетку с текущим шагом мира, оставив точный узел первого касания.
    const double Hz=FMath::Clamp(1./FMath::Max(.001,double(P.Host->GetWorld()->GetDeltaSeconds())),60.,240.);
    const double First=FMath::Max3(Goal.Seconds,2.8,1.6*Range/Limit);
    if (First>15.) return false;
    // Траектория шара идёт через касание без остановки. До касания
    // Resolve видит только старые захваты; далее добавляется разгрузка
    // инерции кистей, набор реакции с нуля и торможение на новом наборе.
    for (int N=Need;N<=FMath::Min(2,Sites.Num());++N)
    for (int X=0;X<=Sites.Num()-N;++X)
    for (int Y=X+1;Y<(N==1 ? X+2 : Sites.Num());++Y)
    {
        if (N==2 && (Sites[X].Hit.Head()-Sites[Y].Hit.Head()).Size()<37.) continue;
        const int K=Sites[X].K,L=N==2 ? Sites[Y].K : INDEX_NONE;
        for (double T=First;T<=FMath::Max(8.,First);T*=1.35)
        {
            Begin(P);
            P.Levitating=!P.OnFeet();
            P.Landings.Reset();
            Sites[X].Hit.LandingIndex=0;
            P.Landings.Add(Sites[X].Hit);
            if (N==2)
            {
                Sites[Y].Hit.LandingIndex=1;
                P.Landings.Add(Sites[Y].Hit);
            }
            const FArc Arc{P.Dynamics,End,T};
            const int Count=4*FMath::CeilToInt(T*Hz*.25),Contact=Count*3/4;
            P.Route.Reserve(Count+2);
            P.RatesOfBody.Reserve(Count+2);
            const double Dt=T/Count;
            bool Safe=true;
            for (int J=1;J<=Count;++J)
            {
                const auto State=Arc.At(double(J)/Count);
                if (State.Velocity.Size()>FMath::Max(Limit,P.Dynamics.Velocity.Size())+.0001 ||
                    State.Omega.Size()>P.SpinLimit()) { Safe=false; break; }
                auto& B=Append(P,A,State,Dt);
                const double U=FMath::Min(1.,double(J)/Contact);
                if (!Arrest::Fit(P,A,B,true) || !SpreadFromShell(Rig,A,B,K,Sites[X].Hit,U) ||
                    (N==2 && !SpreadFromShell(Rig,A,B,L,Sites[Y].Hit,U)))
                {
                    Safe=false;
                    break;
                }
                if (J<Contact) { B.Swing=K; B.Partner=L; }
                else { B.LastLanding=K; B.LastPartner=L; }
                B.OpenBeforeLoad=J==Contact-1;
                B.MidSwing=J==Contact/2;
            }
            if (!Safe) break;
            const auto Rest=P.Route.Last();
            Append(P,Rest,End,Dt);
            if (!P.PrepareDynamics(P.Route.Num()-1,true)) continue;
            if (!Validate(P)) break;
            FWindowScore Check;
            FState Stop;
            FForces Loads;
            if (!Check.Evaluate(P,1.,&Stop,&Loads) || !Stop.Center.Equals(Goal.Center,.001) ||
                !Stop.Orientation.Equals(End.Orientation,1.e-6) ||
                !Stop.Velocity.IsNearlyZero(1.e-7) || !Stop.Omega.IsNearlyZero(1.e-9) ||
                !Loads.Total.Force.Equals(FVector::UpVector*Weight,1.e-5) ||
                !Loads.Total.Torque.IsNearlyZero(1.e-6) || !CanSettle(Rest,Loads)) continue;
            Score=Check;
            UE_LOG(LogTemp,Display,TEXT("Catch stride %d to %d holds, %d and %d, %.3f s"),
                Held,Holds(Rest),FSample::Slot(K),L>=0 ? FSample::Slot(L) : -1,Check.Time);
            return true;
        }
    }
    return false;
}
