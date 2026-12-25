// Исполнение в GaitSurface. Route содержит только пожелания планировщика.
// Проверка и реальный шаг используют один и тот же интегратор.
static double SurfaceStrength(const FPlan& P,const FPatch& Tip)
{
    auto* C=Tip.Component.Get();
    if (!C) return 0.;
    if (!Math::KnowsSupport(P.Host.Get(),C->GetOwner())) return BIG_NUMBER;
    double Limit=Tip.Grip>0. ? Capacity(C)*GaitDynamics::Weight : BIG_NUMBER;
    for (FName Tag:C->ComponentTags)
    {
        FString Text=Tag.ToString();
        if (!Text.RemoveFromStart(TEXT("BeholderStrengthN="))) continue;
        double Strength=0.;
        if (!LexTryParseString(Strength,*Text) || !FMath::IsFinite(Strength) || Strength<=0.) return 0.;
        Limit=FMath::Min(Limit,Strength);
    }
    return Limit;
}

static double MaterialLoad(const FPlan& P,const FAnchor& A)
{
    double Limit=GaitDynamics::LegLimit;
    for (const FPatch& Tip:A.Claws)
    {
        auto* C=Tip.Component.Get();
        const int Digits=Algo::CountIf(A.Claws,[C](const FPatch& Patch){return Patch.Component.Get()==C;});
        Limit=FMath::Min(Limit,SurfaceStrength(P,Tip)*(3./Digits));
    }
    return Limit;
}

bool FPlan::Resolve(const FSample& S,const FSample* Before,const GaitDynamics::FWrench& Request,
    GaitDynamics::FForces& Forces) const
{
    using namespace GaitDynamics;
    const auto* Condition=Conditions.Find(Host);
    const double Budget=Condition && Condition->Suppressed ? 0. : FieldLimit;
    const auto* Roll=RollPath.IsValidIndex(S.RollIndex) ? &RollPath[S.RollIndex] : nullptr;
    const FVector C=Center(S);
    FSupport LegsHere[8];
    FWrench Residual=Request;
    FForces Direct;
    for (int K=0;K<S.Count();++K)
    {
        if (!S.Loaded(K) || (Before && (K>=Before->Count() || !Before->Loaded(K)))) continue;
        const int I=FSample::Slot(K);
        auto& Leg=LegsHere[K];
        Leg.Health=Condition ? Condition->Health[I] : 1.;
        if (!Leg.Health) return false;
        const auto Frame=Roots[I]*S.Body;
        Leg.Arm=(Frame.GetLocation()-C)*.01;
        Leg.Socket=Frame.GetRotation();
        Leg.Points=S.Points[I];
        Leg.Length=(Leg.Points.Num()-1)*Limits[I];
        Leg.Material=MaterialLoad(*this,S.Foot(K));
        if (!(Leg.Material>0.) || !(Leg.Length>0.)) return false;
        Leg.Share=Leg.Health;
        if (S.Unload>=0)
        {
            if (K==S.Unload) Leg.Share*=1.-.96*S.Transfer;
            if (K==S.LastLanding) Leg.Share*=.04+.96*S.Transfer;
        }
        FVector Drive=FVector::ZeroVector;
        if (Roll && Roll->ProtectEye && Roll->Pivot.Component.IsValid())
            Drive=Roll->Reaction[K]*Weight;
        else if (S.PushFeet&(1<<K))
        {
            const FVector Line=(S.PushAxis*.01-Leg.Arm).GetSafeNormal();
            const FVector Lever=Leg.Arm^Line;
            const double Thrust=(Request.Torque|Lever)/FMath::Max(.001,Lever.SizeSquared());
            Drive=Line*(.04*Weight+.5*FMath::Max(0.,Thrust));
        }
        else continue;
        Leg.Share=0.;
        Direct.Limits[K]=Leg.Limit(Drive);
        Direct.Feet[K]=Drive.GetClampedToMaxSize(Direct.Limits[K]);
        Direct.Total.Add(Leg.Arm,Direct.Feet[K]);
    }
    if (Roll && Roll->Pivot.Component.IsValid() && (Roll->ProtectEye || Prescribed))
    {
        // Нормаль односторонняя. Трение ограничено фактическим прижимом,
        // независимо от закреплённых кистей и сопротивления качению.
        auto& Floor=Direct.Contact;
        const double Strength=SurfaceStrength(*this,Roll->Pivot);
        const double N=FMath::Clamp(Request.Force.Z-Direct.Total.Force.Z,0.,Strength);
        const auto Tangent=FVector::VectorPlaneProject(Roll->Ground.Force,FVector::UpVector);
        const FVector Shear=Tangent.GetClampedToMaxSize(Roll->Friction*N);
        // Дорожка принимает нагрузку в той же точке, в которой отдаёт
        // импульс. Нулевой прижим не даёт ни силы, ни момента.
        const FVector Arm=Prescribed ? -FVector::UpVector*GaitDynamics::Radius : (Roll->Pivot.Point-C)*.01;
        const FVector Drag=Roll->Ground.Torque/Weight;
        auto Contact=[&](FVector F)
        {
            Floor={};
            Floor.Add(Arm,F.GetClampedToMaxSize(Strength));
            Floor.Torque+=Drag*Floor.Force.Z;
        };
        Contact(Shear+FVector::UpVector*N);
        if (!Prescribed && N>0. && Budget>0.)
        {
            // Скорость качения и подъём на выступе требуют разных усилий.
            // При нехватке момента разгрузить дорожку полем, на контакте
            // без скольжения можно также перераспределять касательную силу.
            const FVector F=Request.Force-Direct.Total.Force;
            const FVector M=Request.Torque-Direct.Total.Torque;
            constexpr double R2=GaitDynamics::Radius*GaitDynamics::Radius;
            const double Step=.95/(1.+FMath::Square(Arm.Size()+Drag.Size())/R2);
            for (int Pass=0;Pass<12;++Pass)
            {
                const auto DF=F-Floor.Force,DM=M-Floor.Torque;
                if (DF.SizeSquared()+DM.SizeSquared()/R2<=Budget*Budget) break;
                auto Next=Floor.Force+Step*(DF+((DM^Arm)+FVector::UpVector*(DM|Drag))/R2);
                const double Press=FMath::Clamp(Next.Z,0.,N);
                Next.Z=0.;
                if (Roll->Slip>.001) Next=Shear*(Press/N);
                Contact(Next.GetClampedToMaxSize(Roll->Friction*Press)+FVector::UpVector*Press);
            }
        }
        Direct.Total.Force+=Floor.Force;
        Direct.Total.Torque+=Floor.Torque;
    }
    Residual.Force-=Direct.Total.Force;
    Residual.Torque-=Direct.Total.Torque;
    if (!Allocate(LegsHere,Residual,Budget,Forces))
    {
        if (Roll && Budget>0.)
            UE_LOG(LogTemp,Display,TEXT("Roll load %d arm %s reaction %s field %s torque %s"),S.RollIndex,
                *((Roll->Pivot.Point-C)*.01).ToString(),*Direct.Contact.Force.ToString(),
                *Residual.Force.ToString(),*Residual.Torque.ToString());
        return false;
    }
    Forces.Contact=Direct.Contact;
    Forces.Total.Force+=Direct.Total.Force;
    Forces.Total.Torque+=Direct.Total.Torque;
    for (int K=0;K<8;++K)
    {
        Forces.Feet[K]+=Direct.Feet[K];
        Forces.Limits[K]+=Direct.Limits[K];
    }
    return true;
}

bool FPlan::Integrate(int J,GaitDynamics::FState& State,GaitDynamics::FForces& Forces,
    GaitDynamics::FForces* First) const
{
    return IntegrateSpan(Route[J-1],Route[J],RatesOfBody[J],State,Forces,First);
}

bool FPlan::IntegrateSpan(const FSample& A,const FSample& B,const GaitDynamics::FSpeed& Exit,
    GaitDynamics::FState& State,GaitDynamics::FForces& Forces,GaitDynamics::FForces* First) const
{
    using namespace GaitDynamics;
    const double H=B.Seconds*.5;
    const FVector TargetCenter=Center(B);
    const FQuat Q=B.Body.GetRotation();
    const auto Mid=Midpoint(State,TargetCenter,Q,Exit,B.Seconds);
    // При переходе с более быстрого хода можно лишь гасить избыток.
    const double SpeedCap=Levitating ? FMath::Max(State.Velocity.Size(),
        100.*MaxLevitationSpeed.GetValueOnGameThread()) : 0.;
    for (int Half=0;Half<2;++Half)
    {
        if (B.Ballistic || (A.Falling && !Directed))
        {
            // Свободное падение до касания. Посадочная поза не даёт права
            // использовать принимающую поверхность в предыдущем интервале.
            Forces=FForces{};
        }
        else if (B.VerticalThrust)
        {
            // Управление уже задано силой. Не восстанавливать предельное
            // ускорение вторым вычитанием близких мировых координат.
            if (Conditions.FindChecked(Host).Suppressed) return false;
            Forces=FForces{};
            Forces.Field.Supply(FVector::UpVector*(B.VerticalThrust*FieldLimit),FVector::ZeroVector,FieldLimit);
            Forces.Total=Forces.Field.Applied;
        }
        else if (Prescribed && RollPath.IsValidIndex(B.RollIndex))
        {
            // SettleShell уже вычислил импульс контакта. Не восстанавливать
            // силу удара из разности поз за доли миллисекунды: при вращении
            // вокруг разных осей так появляется посторонний момент.
            const auto& Hit=RollPath[B.RollIndex];
            if (!Hit.Pivot.Component.IsValid() || Hit.Ground.Force.Z<=0. ||
                Hit.Ground.Force.Size()>SurfaceStrength(*this,Hit.Pivot) ||
                Hit.Ground.Force.Size2D()>Hit.Friction*Hit.Ground.Force.Z+1.e-6) return false;
            Forces={};
            Forces.Contact.Add(-FVector::UpVector*GaitDynamics::Radius,Hit.Ground.Force);
            Forces.Contact.Torque+=Hit.Ground.Torque;
            Forces.Total=Forces.Contact;
        }
        else if (!Resolve(B,&A,Demand(State,Half ? Exit : Mid,H),Forces))
        {
            if (!RollPath.IsEmpty() || A.Arrest)
            {
                const auto Need=Demand(State,Half ? Exit : Mid,H);
                UE_LOG(LogTemp,Warning,TEXT("Dynamics force half %d need %s torque %s entry %s desired %s"),
                    Half,*Need.Force.ToString(),*Need.Torque.ToString(),*State.Velocity.ToString(),
                    *(Half ? Exit : Mid).Linear.ToString());
            }
            return false;
        }
        if (!Half && First) *First=Forces;
        State.Advance(Forces.Total,H);
        if (State.Omega.Size()>MaxAngularSpeed.GetValueOnGameThread()+1.e-5) return false;
        if (Levitating && State.Velocity.Size()>SpeedCap+.0001) return false;
    }
    return State.Center.Equals(TargetCenter,1.e-6) && State.Orientation.Equals(Q,1.e-8);
}

// Одна ветвь поиска может растянуть даже общий с соседями префикс.
// При пробе не сохраняем ни интервалы, ни производные пробного движения.
bool FPlan::TrialDynamics()
{
    if (Cursor || TimedThrough || Prescribed || Route.Num()<2) return false;
    auto PriorRates=MoveTemp(RatesOfBody);
    TArray<double> Seconds;
    Seconds.Reserve(Route.Num());
    for (const auto& S:Route) Seconds.Add(S.Seconds);
    const bool Fits=PrepareDynamics(Route.Num()-1,true);
    TimedThrough=0;
    RatesOfBody=MoveTemp(PriorRates);
    for (int J=1;J<Route.Num();++J) Route[J].Seconds=Seconds[J];
    return Fits;
}

bool FPlan::PrepareDynamics(int Through,bool TrialPlan)
{
    using namespace GaitDynamics;
    if (Cursor<EntryBrake) Through=FMath::Min(Through,EntryBrake);
    if (Through<=Cursor || (TimedThrough>=Through && RatesOfBody.Num()==Route.Num())) return true;
    if (JoinedStride) TriedJoin=JoinedStride=false;
    RatesOfBody.SetNum(Route.Num());
    const bool Fixed=Prescribed || !RollPath.IsEmpty() || Route[Cursor].Falling || Route[Cursor].Arrest;
    const double MaxSpin=MaxAngularSpeed.GetValueOnGameThread();
    if (!(MaxSpin>0.)) return false;
    // Время нужно увеличить до списания кредита кадра. Ограничиваем
    // скорость движения вдоль дуги в пространстве (центр, угол поворота).
    TArray<double> Length;
    Length.SetNumZeroed(Through+1);
    for (int J=Cursor+1;J<=Through;++J)
    {
        auto& S=Route[J];
        const auto& A=Route[J-1];
        if (!(S.Seconds>0.) || !FMath::IsFinite(S.Seconds)) return false;
        const double Angle=Turn(S.Body.GetRotation(),A.Body.GetRotation()).Size();
        Length[J]=FMath::Sqrt((Center(S)-Center(A)).SizeSquared()+FMath::Square(30.*Angle));
        if (!Fixed) S.Seconds=FMath::Max3(S.Seconds,1.02*Angle/MaxSpin,.0005);
    }
    if (!Fixed)
    {
        for (int Dir:{1,-1})
        {
            double V=Dir>0 ? FMath::Sqrt(Dynamics.Velocity.SizeSquared()+900.*Dynamics.Omega.SizeSquared()) : 0.;
            if (Dir<0 && FinalSpeed && Through+1==Route.Num() && StrideTimes.IsValidIndex(Through))
            {
                const FVector Along=(Center(Route[Through])-Center(Route[Through-1])).GetSafeNormal();
                V=FMath::Max(0.,FinalSpeed->Linear|Along);
            }
            double Dt=0.;
            for (int L=0;L<Through-Cursor;++L)
            {
                const int J=Dir>0 ? Cursor+1+L : Through-L;
                auto& Time=Route[J].Seconds;
                Time=FMath::Max(Time,MinimumInterval(Length[J],V,Dt,360.));
                V=Length[J]/Time;
                Dt=Time;
            }
        }
    }
    int Failed=0;
    for (int Pass=0;Pass<12;++Pass)
    {
        for (int J=Cursor+1;J<=Through;++J)
        {
            if (Prescribed) break;
            const auto& A=Route[J-1];
            const auto& B=Route[J];
            auto& Out=RatesOfBody[J];
            Out=FSpeed{};
            if (J<Through)
            {
                const auto& C=Route[J+1];
                const double T=B.Seconds,U=C.Seconds;
                auto Tangent=[&](FVector In,FVector Next)
                {
                    return (In*(U/T)+Next*(T/U))/(T+U);
                };
                Out.Linear=Tangent(Center(B)-Center(A),Center(C)-Center(B));
                Out.Angular=Tangent(Turn(B.Body.GetRotation(),A.Body.GetRotation()),
                    Turn(C.Body.GetRotation(),B.Body.GetRotation()));
            }
            // Первая защищённая поза — покой до подтверждения закрытия
            // главного глаза. Не заимствовать вращение из будущего толчка.
            if (RollPath.IsValidIndex(J) && RollPath[J].ProtectEye)
            {
                Out.Linear.X=RollPath[J].Velocity.X;
                Out.Linear.Y=RollPath[J].Velocity.Y;
                Out.Angular=RollPath[J].Omega;
            }
            if (B.Arrest && !A.Falling && B.OpenBeforeLoad && !B.ExitVelocity.IsZero())
                Out.Linear=B.ExitVelocity;
            if (J==Route.Num()-1 && FinalSpeed) Out=FinalSpeed.GetValue();
        }
        FState Trial=Dynamics;
        FForces F;
        Failed=0;
        TArray<double> Scale;
        Scale.Init(1.,Through+1);
        for (int J=Cursor+1;J<=Through;++J)
        {
            if (Integrate(J,Trial,F)) continue;
            Failed=J;
            if (Fixed) break;
            // Локальное замедление с плавным входом и выходом, иначе новая
            // граница интервала сама становится источником перегрузки.
            double Span=0.;
            for (int D:{-1,1})
            {
                Span=0.;
                for (int K=J;K>Cursor && K<=Through && Span<.28;K+=D)
                {
                    Scale[K]=FMath::Max(Scale[K],1.+.55*Smooth(1.-Span/.28));
                    Span+=Route[K].Seconds;
                }
            }
            Trial={Center(Route[J]),RatesOfBody[J].Linear,RatesOfBody[J].Angular,Route[J].Body.GetRotation()};
        }
        if (!Failed)
        {
            TimedThrough=Through;
            return true;
        }
        if (Fixed || Pass==11) break;
        for (int J=Cursor+1;J<=Through;++J) Route[J].Seconds*=Scale[J];
    }
    if (!TrialPlan)
        UE_LOG(LogTemp,Display,TEXT("Dynamics refusal %d/%d dt %.7f at %s entry %s spin %s"),
            Failed,Through,Route[Failed].Seconds,*Center(Route[Failed]).ToString(),*Dynamics.Velocity.ToString(),*Dynamics.Omega.ToString());
    return false;
}

void FPlan::React(int J,const GaitDynamics::FForces& First,const GaitDynamics::FForces& Last)
{
    const auto& S=Route[J];
    const double Seconds=S.Seconds;
    Simulated+=Seconds;
    Conditions.FindOrAdd(Host).FieldImpulse+=(First.Field.Applied.Force+Last.Field.Applied.Force)*(.5*Seconds);
    Impulse+=((First.Total.Force+Last.Total.Force)*.5-FVector::UpVector*GaitDynamics::Weight)*Seconds;
    AngularImpulse+=(First.Total.Torque+Last.Total.Torque)*(.5*Seconds);
    auto Push=[&](const FPatch& Tip,FVector F)
    {
        auto* C=Tip.Component.Get();
        if (!C || !C->GetOwner()) return;
        auto* Actor=C->GetOwner();
        auto& Status=Conditions.FindOrAdd(Host);
        if (!Status.Known.Contains(Actor))
        {
            Status.Known.Add(Actor);
            // Изучение материала меняет допустимые нагрузки, а не рельеф.
            // Сохранить геометрию Ahead: перед передачей Live заново проверит
            // опоры, а PrepareDynamics рассчитает усилия из фактической позы.
            TimedThrough=0;
        }
        if (F.IsZero()) return;
        if (Actor->Implements<UBeholderContactReceiver>())
            IBeholderContactReceiver::Execute_ReceiveBeholderLoad(Actor,C,Tip.Point,-F,-F*Seconds);
        else if (C->IsSimulatingPhysics() && C->ComponentHasTag("BeholderPushable"))
            C->AddImpulseAtLocation(-F*(100.*Seconds),Tip.Point);
    };
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K))
            for (const auto& Tip:S.Foot(K).Claws) Push(Tip,(First.Feet[K]+Last.Feet[K])/6.);
    if (RollPath.IsValidIndex(J) && RollPath[J].Pivot.Component.IsValid())
        Push(RollPath[J].Pivot,(First.Contact.Force+Last.Contact.Force)*.5);
}
