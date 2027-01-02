// Исполнение в GaitSurface. Route содержит только пожелания планировщика.
// Проверка и реальный шаг используют один и тот же интегратор.
static bool HasLoadLimit(const UPrimitiveComponent* C)
{
    return C->ComponentTags.ContainsByPredicate([](FName Tag)
    {
        const auto Text=Tag.ToString();
        return Text.StartsWith(TEXT("BeholderStrengthN=")) || Text.StartsWith(TEXT("BeholderPierce="));
    });
}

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
    if (P.Frozen) return A.ForecastLimit;
    double Limit=BIG_NUMBER;
    for (const FPatch& Tip:A.Claws)
    {
        auto* C=Tip.Component.Get();
        const int Digits=Algo::CountIf(A.Claws,[C](const FPatch& Patch){return Patch.Component.Get()==C;});
        Limit=FMath::Min(Limit,SurfaceStrength(P,Tip)*(3./Digits));
    }
    return Limit;
}

// На спуске по стене задние лапы сначала держат вес. Дать им
// сменить знак тяги до разгрузки. Ориентир на одну лапу, в ньютонах.
static double EdgeThrust(const FSample& S)
{
    const double Down=FMath::Max(0.,-S.PushAxis.Z);
    const double Push=Smooth(S.Transfer/(.35-.23*Down))*
        (1.-Smooth((S.Transfer-.35-.27*Down)/(.55-.22*Down)));
    return (.045+.15*Down)*GaitDynamics::Weight*Push;
}

bool FPlan::Resolve(const FSample& S,const FSample* Before,const GaitDynamics::FWrench& Request,
    GaitDynamics::FForces& Forces,int Release,const GaitDynamics::FForces* Aim,
    const GaitDynamics::FHands* Hands,bool GuardLift) const
{
    using namespace GaitDynamics;
    const auto* Condition=Frozen ? nullptr : Conditions.Find(Host);
    const double Budget=OnFeet() ? 0. : FieldLimit;
    const auto* Roll=RollPath.IsValidIndex(S.RollIndex) ? &RollPath[S.RollIndex] : nullptr;
    const FVector C=Center(S);
    FSupport LegsHere[8];
    TArray<FVector> Envelope[4];
    FWrench Residual=Request;
    FForces Direct;
    for (int K=0;K<S.Count();++K)
    {
        if ((Release&(1<<K)) || !S.Loaded(K) || (Before && (K>=Before->Count() || !Before->Loaded(K)))) continue;
        const int I=FSample::Slot(K);
        auto& Leg=LegsHere[K];
        Leg.Health=Frozen ? Frozen->Health[I] : Condition ? Condition->Health[I] : 1.;
        if (!Leg.Health) return false;
        const auto Frame=Roots[I]*S.Body;
        Leg.Arm=(Frame.GetLocation()-C)*.01;
        Leg.Socket=Frame.GetRotation();
        Leg.Points=S.Points[I];
        Leg.Length=(Leg.Points.Num()-1)*Limits[I];
        // При отрыве опорная лапа может распрямляться. Тягу первой
        // половины нужно успеть набрать ещё до выхода на короткое плечо.
        // Проверяем обе формы в общей системе осей, не удваивая длину.
        if (GuardLift && Before && K<4)
        {
            const auto Rotation=Leg.Socket.Inverse()*(Roots[I]*Before->Body).GetRotation();
            auto& Hull=Envelope[K];
            Hull.Reserve(S.Points[I].Num()+Before->Points[I].Num());
            Hull.Append(S.Points[I]);
            for (const auto& Point:Before->Points[I]) Hull.Add(Rotation.RotateVector(Point));
            Leg.Points=Hull;
        }
        Leg.Material=MaterialLoad(*this,S.Foot(K));
        if (Hands) Leg.OwnLoad=FVector::UpVector*HeadWeight+Hands->Inertial[K];
        if (!(Leg.Material>0.) || !(Leg.Length>0.)) return false;
        Leg.Share=Leg.Health;
        if (S.Unload>=0)
        {
            const bool DrivePair=EdgePass && S.RelayPair && !S.PushAxis.IsZero();
            if (K==S.Unload || (DrivePair && (S.RelayPair&(1<<K)))) Leg.Share*=1.-.96*S.Transfer;
            if (K==S.LastLanding || (DrivePair && K==S.LastPartner)) Leg.Share*=.04+.96*S.Transfer;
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
        else if (Budget>0. && EdgePass && (S.RelayPair&(1<<K)) && !S.PushAxis.IsZero())
        {
            // С полем Allocate распределяет остаток без ориентира Aim.
            // Сначала учесть реальную реакцию толкающей пары, затем
            // передать остальным опорам и полю только недостающий момент
            // и силу. Не удерживать вес против движения вниз по стене.
            const double Carry=.25*Weight*(1.-Smooth(S.Transfer))*(1.+FMath::Min(0.,S.PushAxis.Z));
            Drive=FVector::UpVector*Carry+S.PushAxis*EdgeThrust(S);
        }
        else continue;
        Leg.Share=0.;
        Direct.Feet[K]=Leg.Constrain(Drive,Direct.Limits[K]);
        Direct.Total.Add(Leg.Arm,Direct.Feet[K]);
    }
    if (Roll && Roll->ShellShare>=0.)
    {
        // До касания лап пол держит шар и принимает отдачу выдвижения.
        // Затем разгружаем точку под шаром, отдавая остаток решателю лап.
        const double Share=Roll->ShellShare;
        if (Share>0.)
        {
            if (!Prescribed || !Before || !Roll->Pivot.Component.IsValid() || Share>1. || Roll->Pivot.Normal.Z<.99999 ||
                !C.Equals(Center(*Before),1.e-6) || FMath::Abs(C.Z-Roll->Pivot.Point.Z-Radius)>.21) return false;
            const FVector Arm=-FVector::UpVector*GaitDynamics::Radius;
            const auto F=Request.Force*Share;
            const auto Couple=(Request.Torque-(Arm^Request.Force))*Share;
            if (F.Z<0. || F.Size()>SurfaceStrength(*this,Roll->Pivot) ||
                F.Size2D()>Roll->Friction*F.Z+1.e-6 ||
                Couple.Size2D()>GaitRoll::FSurface::Resistance*GaitDynamics::Radius*F.Z+1.e-6 ||
                FMath::Abs(Couple.Z)>.025*F.Z*Inertia/(Mass*GaitDynamics::Radius)+1.e-6) return false;
            Direct.Contact={F,Request.Torque*Share};
            Direct.Total=Direct.Contact;
        }
    }
    else if (Roll && Roll->Pivot.Component.IsValid() && (Roll->ProtectEye || Prescribed))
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
    // Первичная стойка должна выдержать отключение поля клавишей K.
    // Пока лапы набирают вес, недостающую часть берёт поле.
    const bool Starting=Deploying && RollPath.IsEmpty() && Before && Before->Feet[0].Tripod;
    if (!VineAxis.IsZero() && (Release || S.Swing>=0 || (Before && Before->Swing>=0)))
    {
        // Два гнезда передают только фактический момент своих сил.
        // Вращение свободно: его исход прогнозирует Vines::SwingTurn.
        Forces={};
        int Held=0;
        for (int K=0;K<8;++K) if (LegsHere[K].Share)
        {
            ++Held;
            const auto& Leg=LegsHere[K];
            Forces.Feet[K]=Residual.Force*.5;
            Forces.Limits[K]=Leg.Limit(Forces.Feet[K]);
            if (Forces.Feet[K].Size()>Forces.Limits[K]+1.e-8) return false;
            Forces.Total.Add(Leg.Arm,Forces.Feet[K]);
        }
        if (Held!=2) return false;
    }
    else if (!VineAxis.IsZero())
    {
        // К выходу на двухопорную дугу лапы принимают полный вес даже
        // при доступном поле. На четырёх захватах доступна разгрузка.
        if (Budget>0.)
        {
            Direct.Field.Supply(FVector::UpVector*(Weight*S.Transfer),FVector::ZeroVector,Budget);
            Residual.Force-=Direct.Field.Applied.Force;
        }
        if (!Allocate(LegsHere,Residual,0.,Forces,Aim)) return false;
        Forces.Field=Direct.Field;
        Forces.Total.Force+=Forces.Field.Applied.Force;
    }
    else if (!(Starting && Allocate(LegsHere,Residual,0.,Forces)) && !Allocate(LegsHere,Residual,Budget,Forces,Aim))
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

#include "GaitHandDynamics.inl"
#include "GaitCoast.inl"
#if WITH_DEV_AUTOMATION_TESTS
#include "GaitTetherCheck.inl"
#endif

// Previous — фактическая реакция в мире. Ограничиваем длину приращения,
// а не три компоненты или разность модулей. Поле может принять остаток
// только вместе с его моментом и в пределах собственного бюджета.
bool FPlan::LimitEffort(const FSample& S,const GaitDynamics::FForces& Previous,
    GaitDynamics::FForces& Forces,double Dt,double* Stretch,int J,double LeftInSample,bool ExactSpan) const
{
    using namespace GaitDynamics;
    const double Rate=ForceRate();
    if (!(Rate>0.) || !FMath::IsFinite(Rate)) return false;
    // При переходе между гранями изгиб меняет допустимое направление
    // распора и между узлами. Оставить приводу резерв на коррекцию
    // в кадре. При исполнении проверяется полный физический предел.
    const double Step=Rate*Dt*(Stretch && EdgePass && OnFeet() && S.Count()>4 ? .8 : 1.);
    const auto* Status=Frozen ? nullptr : Conditions.Find(Host);
    const bool Field=!OnFeet();
    FForces Limited=Forces;
    FWrench Rest=Forces.Field.Applied;
    double Required=0.;
    bool Changed=false;
    for (int K=0;K<8;++K)
    {
        if (Forces.Hands.Coupled)
        {
            const int I=FSample::Slot(K);
            const auto F=Forces.Drive(K);
            const auto& ChainPoints=S.Points[I];
            const auto Frame=Roots[I]*S.Body;
            const double Cap=GaitDynamics::Capacity(ChainPoints,(ChainPoints.Num()-1)*Limits[I],
                Frame.GetRotation().UnrotateVector(F))*(Frozen ? Frozen->Health[I] : Status ? Status->Health[I] : 1.);
            if (F.Size()>Cap+1.e-6)
            {
                UE_LOG(LogTemp,VeryVerbose,TEXT("Inertia cap %d hand %d %.1f/%.1f"),J,I,F.Size(),Cap);
                return false;
            }
            const double Change=(F-Previous.Drive(K)).Size();
            if (Change>Step+1.e-7 && (ExactSpan || !Field || K>=S.Count() || !S.Loaded(K) ||
                !Forces.Hands.Inertial[K].IsNearlyZero() || !Previous.Hands.Velocity[K].IsNearlyZero()))
            {
                if (!Stretch || Step<=0.)
                {
                    if (StrideSpeed && TimedForceRate>0. && TimedForceRate!=Rate)
                        UE_LOG(LogTemp,Verbose,TEXT("Stride force change %d slot %d %.4f/%.4f drive %.3f cap %.3f"),
                            J,I,Change,Step,F.Size(),Cap);
                    UE_LOG(LogTemp,VeryVerbose,TEXT("Inertia rate %d hand %d %.2f/%.2f"),J,I,Change,Step);
                    return false;
                }
                *Stretch=FMath::Max(*Stretch,Change/Step);
            }
            // Внутри принятого полушага проверяем полученную тягу как
            // есть. Повторная коррекция реакции полем сдвигает насыщенный
            // привод относительно прямой между узлами и портит остаток.
            // Реакция дополнительно содержит меняющуюся инерцию кисти.
            if (ExactSpan && (Field || CatPath))
            {
                if (K<S.Count() && S.Loaded(K))
                {
                    if (Forces.Feet[K].Size()>MaterialLoad(*this,S.Foot(K))) return false;
                }
                else if (!Forces.Feet[K].IsNearlyZero(1.e-8)) return false;
                continue;
            }
        }
        // У только что приземлившейся кисти ненулевая инерционная
        // составляющая. Ограничиваем тягу привода, а не скачок реакции.
        const auto From=Forces.Hands.Coupled && Field && K<S.Count() && S.Loaded(K) &&
            Forces.Hands.Inertial[K].IsNearlyZero() && Previous.Hands.Velocity[K].IsNearlyZero() ?
            Forces.Feet[K]+Previous.Drive(K)-Forces.Drive(K) : Previous.Feet[K];
        auto To=Forces.Feet[K];
        // С полем можно начать разгрузку заранее. Не набирать усилие,
        // которое не успеем погасить до ухода кисти с поверхности.
        double Ceiling=BIG_NUMBER;
        if (Field && ReleaseTimes.IsValidIndex(J))
        {
            // При дроблении окна сумма времен и обратное восстановление
            // реакции из тяги округляются независимо. Начать разгрузку с
            // малым запасом, чтобы не терять остаток на последнем полушаге.
            Ceiling=FMath::Max(0.,Rate*(LeftInSample+ReleaseTimes[J].Left[K])-UE_KINDA_SMALL_NUMBER);
            if (To.SizeSquared()>Ceiling*Ceiling) To=To.GetClampedToMaxSize(Ceiling);
        }
        const auto Delta=To-From;
        const double Change=Delta.Size();
        if (Change<=Step+1.e-8 && To==Forces.Feet[K]) continue;
        Changed=true;
        Required=FMath::Max(Required,(Forces.Feet[K]-From).Size());
        if (!Field) continue;
        if (K>=S.Count() || !S.Loaded(K))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Effort in air %d slot %d reaction %.9f step %.9f"),J,FSample::Slot(K),Change,Step);
            return false;
        }
        const int I=FSample::Slot(K);
        const auto Frame=Roots[I]*S.Body;
        auto F=Change<=Step ? To : From+Delta*(Step/Change);
        if (F.Size()>Ceiling)
            F=From.GetClampedToMaxSize(FMath::Max(Ceiling,From.Size()-Step));
        const auto& ChainPoints=S.Points[I];
        Limited.Feet[K]=F;
        const auto Drive=Limited.Hands.Coupled ? Limited.Drive(K) : F;
        const double Strength=GaitDynamics::Capacity(ChainPoints,(ChainPoints.Num()-1)*Limits[I],
            Frame.GetRotation().UnrotateVector(Drive))*(Frozen ? Frozen->Health[I] : Status ? Status->Health[I] : 1.);
        Limited.Limits[K]=Strength;
        if (Drive.Size()>Strength+1.e-7 || F.Size()>MaterialLoad(*this,S.Foot(K)) ||
            (Limited.Hands.Coupled && (Drive-Previous.Drive(K)).Size()>Step+1.e-7))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Effort limit %d slot %d load %.9f cap %.9f delta %.9f step %.9f before %.9f ceiling %.9f"),
                J,I,Drive.Size(),Strength,(Drive-Previous.Drive(K)).Size(),Step,From.Size(),Ceiling);
            return false;
        }
        Rest.Add((Frame.GetLocation()-Center(S))*.01,Forces.Feet[K]-F);
    }
    if (!Changed) return true;
    if (Field)
    {
        Limited.Field.Supply(Rest.Force,Rest.Torque,FieldLimit);
        if (Limited.Field.Applied.Force.Equals(Rest.Force,1.e-7) &&
            Limited.Field.Applied.Torque.Equals(Rest.Torque,1.e-8))
        {
            Forces=Limited;
            return true;
        }
        if (!Stretch) UE_LOG(LogTemp,Verbose,TEXT("Effort field %d need %.8f torque %.8f applied %.8f"),
            J,Rest.Force.Size(),Rest.Torque.Size(),Limited.Field.Spent);
    }
    // При подборе времени продолжаем расчёт с пробным решением, чтобы
    // за проход увидеть все перегруженные участки. Публикация запрещена.
    if (Stretch && UE_LOG_ACTIVE(LogTemp,VeryVerbose))
        UE_LOG(LogTemp,VeryVerbose,TEXT("Gait interval %d: change %.3f N allowance %.3f N dt %.7f s"),
            J,Required,Step,Dt);
    if (!Stretch || Required<=Step)
    {
        if (!Stretch && EdgePass && !LeftInSample && Required>Step)
            UE_LOG(LogTemp,Verbose,TEXT("Effort step %d needed %.7f available %.7f"),J,Required,Step);
        return false;
    }
    *Stretch=FMath::Max(*Stretch,Required/Step);
    return true;
}

#include "GaitCatStep.inl"
#include "GaitSlingDrive.inl"

bool FPlan::Integrate(int J,GaitDynamics::FState& State,GaitDynamics::FForces& Forces,
    GaitDynamics::FForces* First,double* Stretch) const
{
    if (CatPath) return CatAdvance(J,Route[J].Seconds,State,Forces,First);
    if (Route[J].Sling) return AdvanceSling(J,Route[J].Seconds,State,Forces,First);
    if (SpanInProgress && J==SpanInProgress->Index)
    {
        const auto& Span=*SpanInProgress;
        const auto& B=Route[J];
        const auto Start=Span.At(Span.Duration-B.Seconds);
        const auto Final=Span.At(Span.Duration);
        if (B.Seconds>Span.Duration || !State.Center.Equals(Start.Center,1.e-6) ||
            !State.Velocity.Equals(Start.Velocity,1.e-6) || !State.Omega.Equals(Start.Omega,1.e-7) ||
            !State.Orientation.Equals(Start.Orientation,1.e-8) || !Center(B).Equals(Final.Center,1.e-6) ||
            !B.Body.GetRotation().Equals(Final.Orientation,1.e-8) ||
            !RatesOfBody[J].Linear.Equals(Final.Velocity,1.e-6) || !RatesOfBody[J].Angular.Equals(Final.Omega,1.e-7) ||
            (OnFeet() && (Span.Mid.Field.Spent || Span.End.Field.Spent))) return false;
        const double UntilMid=Span.Ramp ? 0. : B.Seconds-.5*Span.Duration;
        for (int K=0;K<B.Count();++K)
            if (B.Loaded(K) && FMath::Max(Span.Mid.Feet[K].Size(),Span.End.Feet[K].Size())>MaterialLoad(*this,B.Foot(K)))
                return false;
        auto Mid=Span.Mid,Last=Span.End;
        if (UntilMid>0. && !LimitEffort(B,Forces,Mid,UntilMid,nullptr,INDEX_NONE,0.,Span.ExactDrive)) return false;
        if (!LimitEffort(B,UntilMid>0. ? Mid : Forces,Last,B.Seconds-FMath::Max(0.,UntilMid),
            nullptr,INDEX_NONE,0.,Span.ExactDrive)) return false;
        State=Final;
        Forces=Last;
        if (First) *First=Mid;
        return true;
    }
    return IntegrateSpan(Route[J-1],Route[J],RatesOfBody[J],State,Forces,First,J,Stretch);
}

static bool ReachRecoil(const GaitDynamics::FState& State,const FSample& B,const GaitDynamics::FSpeed& Exit)
{
    return !State.Omega.IsNearlyZero(1.e-7) || !Exit.Angular.IsNearlyZero(1.e-7) ||
        !State.Orientation.Equals(B.Body.GetRotation(),1.e-9);
}

bool FPlan::IntegrateSpan(const FSample& A,const FSample& B,const GaitDynamics::FSpeed& Exit,
    GaitDynamics::FState& State,GaitDynamics::FForces& Forces,GaitDynamics::FForces* First,
    int J,double* Stretch,const GaitDynamics::FForces* Aim) const
{
    using namespace GaitDynamics;
    const double H=B.Seconds*.5;
    const FVector TargetCenter=Center(B);
    const FQuat Q=B.Body.GetRotation();
    if (Coasting || Suspension.IsValidIndex(J))
    {
        const auto* Command=Suspension.IsValidIndex(J) ? &Suspension[J] : nullptr;
        if (!Coasting && !Command) return false;
        FSample Predicted;
        if (!InertiaStep(*this,A,Predicted,B.Seconds,State,Forces,Command,B.InterceptMask) ||
            !State.Center.Equals(TargetCenter,1.e-6) || !State.Orientation.Equals(Q,1.e-8) ||
            !State.Velocity.Equals(Exit.Linear,1.e-6) || !State.Omega.Equals(Exit.Angular,1.e-7)) return false;
        for (int K=0;K<8;++K)
        {
            const auto Where=(B.InterceptMask&(1<<K)) ? Predicted.Foot(K).Head() : HandAt(Predicted,K);
            if (!Where.Equals(HandAt(B,K),1.e-6)) return false;
            const int I=FSample::Slot(K);
            const auto Frame=Roots[I]*B.Body;
            const auto Drive=Forces.Drive(K);
            if (Drive.Size()>Conditions.FindChecked(Host).Health[I]*
                GaitDynamics::Capacity(B.Points[I],(B.Points[I].Num()-1)*Limits[I],
                    Frame.GetRotation().UnrotateVector(Drive))+1.e-6) return false;
        }
        if (First) *First=Forces;
        return true;
    }
    const auto Mid=Midpoint(State,TargetCenter,Q,Exit,B.Seconds);
    int Release=0;
    if (!Aim && Route.IsValidIndex(J+1))
        for (int K=0;K<B.Count();++K)
            if (B.Loaded(K) && (K>=Route[J+1].Count() || !Route[J+1].Loaded(K))) Release|=1<<K;
    // При переходе с более быстрого хода можно лишь гасить избыток.
    const double SpeedCap=Levitating ? FMath::Max(State.Velocity.Size(),
        100.*MaxLevitationSpeed.GetValueOnGameThread()) : 0.;
    FForces Landing;
    const bool Bare=OnFeet();
    for (int K=0;K<A.Count();++K)
        if (A.Loaded(K) && (K>=B.Count() || !B.Loaded(K)) && !Forces.Feet[K].IsNearlyZero(1.e-7))
        {
            // Нельзя тратить время полёта на разгрузку перед отрывом.
            UE_LOG(LogTemp,Verbose,TEXT("Lift refused %d slot %d load %.8f"),J,FSample::Slot(K),Forces.Feet[K].Size());
            return false;
        }
    // На дуге отдачи гнёзда поворачиваются. Вместо прямолинейного
    // решения провести полный расчёт до возвращения к заданной ориентации.
    const bool Recoil=!ReachLoads.IsEmpty() && (A.Swing>=0 || B.Swing>=0) && ReachRecoil(State,B,Exit);
    if (!ReachLoads.IsEmpty() && !Recoil)
    {
        if (!ReachLoads.IsValidIndex(J) || !Bare || H<=0. || Forces.Field.Spent ||
            !State.Omega.IsNearlyZero(1.e-7)) return false;
        const auto& TargetLoad=Aim ? *Aim : ReachLoads[J];
        FForces Next;
        if (A.Swing>=0 || B.Swing>=0)
        {
            if (!SwingLoads(A,B,TargetLoad.Hands,B.Seconds,Forces,First,Release)) return false;
            State.Advance(Forces.Total,B.Seconds);
            return State.Center.Equals(TargetCenter,1.e-6) && State.Velocity.Equals(Exit.Linear,1.e-6) &&
                State.Orientation.Equals(Q,1.e-8) && State.Omega.IsNearlyZero(1.e-7);
        }
        if (!Forces.Total.Torque.IsNearlyZero(1.e-7)) return false;
        const auto Hands=TranslatingHands(B,Exit.Linear,(TargetLoad.Total.Force-FVector::UpVector*Weight)*(100./Mass));
        if (!Coupled(A,B,TargetLoad.Total,Hands,Next,Release,&TargetLoad) ||
            !LimitEffort(B,Forces,Next,B.Seconds) || !Next.Total.Torque.IsNearlyZero(1.e-7)) return false;
        if (First) *First=Forces;
        State.AdvanceRamp(Forces.Total,Next.Total,B.Seconds);
        Forces=Next;
        const bool Match=State.Center.Equals(TargetCenter,1.e-6) && State.Velocity.Equals(Exit.Linear,1.e-6) &&
            State.Orientation.Equals(Q,1.e-8) && State.Omega.IsNearlyZero(1.e-7);
        if (!Match && !Aim) UE_LOG(LogTemp,Verbose,TEXT("Reach ramp mismatch %d x %.12g v %.12g q %.12g w %.12g dt %.9f"),
            J,(State.Center-TargetCenter).Size(),(State.Velocity-Exit.Linear).Size(),Turn(Q,State.Orientation).Size(),State.Omega.Size(),B.Seconds);
        return Match;
    }
    // После шага вес ещё несёт диагональ. Перед приседом убрать
    // внутренний распор за отведённое время, с той же проверкой dF/dt,
    // иначе при разгрузке две лапы продолжают тянуть друг против друга.
    const bool Transfer=(Release || (J>0 && J==LaunchBalance)) && Bare && !A.Falling && !B.Ballistic &&
        Coupled(A,B,{FVector::UpVector*Weight},{},Landing,Release,nullptr);
    if (!Aim && Bare && !Release && B.RelayLeft>0 && B.Unload>=0 &&
        Route.IsValidIndex(J+B.RelayLeft+1))
    {
        const auto& EndPose=Route[J+B.RelayLeft];
        const auto& Lift=Route[J+B.RelayLeft+1];
        const bool Withdrawal=Directed && Prescribed && !Lift.Loaded(B.Unload);
        const bool Pair=EdgePass && Lift.Swing==B.Unload && Lift.Partner>=0;
        const int Leaving=(1<<B.Unload) | (Pair ? 1<<Lift.Partner : 0);
        // На внешнем ребре учитывать вес всех кистей и собственную
        // нагрузку каждой опоры и при одиночном переносе, как при отрыве.
        if (Withdrawal || Pair || (EdgePass && ChangingFeet && Lift.Swing==B.Unload) ?
            Coupled(EndPose,EndPose,{FVector::UpVector*Weight},{},Landing,Leaving,nullptr) :
            Lift.Swing==B.Unload && Resolve(EndPose,nullptr,{FVector::UpVector*Weight},Landing,1<<B.Unload))
        {
            // Из текущих усилий к реакциям оставшихся опор после отрыва.
            // В каждом полушаге Resolve спроецирует ориентир на реальные
            // плечи, ускорения и пределы, а LimitEffort проверит вектор.
            const double Fraction=1./(B.RelayLeft+1.);
            for (int K=0;K<EndPose.Count();++K)
                Landing.Feet[K]=FMath::Lerp(Forces.Feet[K],Landing.Feet[K],Fraction);
            Aim=&Landing;
        }
    }
    const auto StartHands=Forces.Hands;
    const auto* Future=Route.IsValidIndex(J+1) ? &Route[J+1] : nullptr;
    const auto ExitHands=Aim && Aim->Hands.Coupled ? Aim->Hands : A.TailHands ? *A.TailHands : Recoil ? ReachLoads[J].Hands :
        HandExit(A,B,Future,B.Seconds,Future ? Future->Seconds : 0.,Exit);
    for (int Half=0;Half<2;++Half)
    {
        auto Previous=Forces;
        for (int K=0;K<8;++K)
            if ((K>=A.Count() || !A.Loaded(K)) && !Previous.Feet[K].IsZero())
                Previous.LoseGrip(K,((Roots[FSample::Slot(K)]*A.Body).GetLocation()-Center(A))*.01,
                    (HandAt(A,K)-Center(A))*.01);
        FForces Intermediate;
        const auto* Guide=Transfer ? &Landing : Aim;
        if (Bare && Guide)
            for (int K=0;K<8;++K)
                Intermediate.Feet[K]=Half ? Guide->Feet[K] : (Previous.Feet[K]+Guide->Feet[K])*.5;
        // При неизменном наборе опор сохранять внутренние усилия, а не
        // переставлять распор на другую диагональ при каждом пересчёте.
        // Не накапливать внутренний распор при повороте вплоть до
        // последнего подбора лап: к смене опор он должен исчезнуть.
        const bool Even=!BoundWindows.IsEmpty() && J>LaunchBalance && J<=BoundWindows.Last().End;
        const auto* Bias=!Bare ? nullptr : Guide ? &Intermediate : Even ? nullptr : &Previous;
        if (Bare && !BoundPressure.IsEmpty())
            if (const auto* Pressure=BoundPressure.Find(J))
            {
                for (int K=0;K<8;++K) Intermediate.Feet[K]=Pressure->Aim[Half][K];
                Bias=&Intermediate;
            }
        if (!B.VerticalThrust && (B.Ballistic || (A.Falling && !Directed)))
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
        else if (Prescribed && RollPath.IsValidIndex(B.RollIndex) && RollPath[B.RollIndex].ShellShare<0.)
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
            // При прямом ударе втянутые кисти тормозят вместе с шаром.
            // Импульс сверх доступной тяги проходит через защёлки ниже.
            if (Previous.Hands.Coupled && State.Omega.IsNearlyZero(1.e-8) && Forces.Total.Torque.IsNearlyZero(1.e-8))
            {
                const auto Accel=(Forces.Total.Force-FVector::UpVector*Weight)*(100./Mass);
                Forces.Hands=TranslatingHands(B,State.Velocity+Accel*H,Accel);
            }
        }
        else
        {
            const auto Hands=HandHalf(*this,A,B,StartHands,ExitHands,B.Seconds,Half);
            if (EdgePass && Bare && B.RelayPair && !B.PushAxis.IsZero() && B.RelayLeft>0)
            {
                // Ориентир для распределения, не дополнительная сила.
                // Направить реакцию задней пары вдоль подхода, пока
                // приёмная пара ещё набирает вес. На выходе — разгрузка.
                const double Push=EdgeThrust(B);
                if (Push>0.)
                {
                    if (!Guide) Intermediate=Previous;
                    const double Thrust=Push+B.PushAxis.Z*HeadWeight;
                    for (int K=0;K<8;++K)
                        if (B.RelayPair&(1<<K))
                            Intermediate.Feet[K]+=B.PushAxis*(Thrust-(Intermediate.Feet[K]|B.PushAxis))*.35;
                    Bias=&Intermediate;
                }
            }
            if (Bare && B.CatchPair && !Guide && !Release && !State.Omega.IsNearlyZero())
            {
                // При выходе из-под блока подъём продолжается и во время
                // гашения вращения. Перенести часть нагрузки вдоль линии
                // между парами: её результирующая и момент равны нулю.
                const auto Axis=State.Omega.GetSafeNormal();
                FVector Hooks=FVector::ZeroVector,Pivots=FVector::ZeroVector;
                double Torque=0.;
                for (int K=0;K<B.Count();++K)
                {
                    if (!B.Loaded(K)) continue;
                    const auto Arm=((Roots[FSample::Slot(K)]*B.Body).GetLocation()-TargetCenter)*.01;
                    if (B.CatchPair&(1<<K))
                    {
                        Hooks+=.5*Arm;
                        Torque+=(Arm^Previous.Drive(K))|Axis;
                    }
                    else Pivots+=.5*Arm;
                }
                const auto Line=(Hooks-Pivots).GetSafeNormal();
                const double Lever=(Hooks^Line)|Axis;
                if (FMath::Abs(Lever)>.001)
                {
                    const double Deficit=FMath::Max(0.,Torque+Inertia*State.Omega.Size()/.35);
                    const double Step=H*ForceRate()*.3;
                    const auto Shift=Line*FMath::Clamp(.5*Deficit/Lever,-Step,Step);
                    Intermediate=Previous;
                    for (int K=0;K<B.Count();++K)
                        if (B.Loaded(K)) Intermediate.Feet[K]+=(B.CatchPair&(1<<K)) ? -Shift : Shift;
                    Bias=&Intermediate;
                }
            }
            if (!VineAxis.IsZero() && B.RelayLeft>=0)
            {
                // Разгрузка предыдущей диагонали идёт на ходу. Проекция
                // ориентира на фактическое ускорение остаётся за Allocate.
                const double U=1./(2.*(B.RelayLeft+1)-Half);
                for (int K=4;K<8;++K)
                {
                    const double Share=!B.RelayPair ? .25 : B.RelayPair&(1<<K) ? 0. : .5;
                    Intermediate.Feet[K]=FMath::Lerp(Previous.Feet[K],FVector::UpVector*(Weight*Share),U);
                }
                Bias=&Intermediate;
            }
            const bool GuardLift=!Half && Bare && !Prescribed && !Directed && !Vault && !MovingDeck &&
                A.Count()==4 && B.Count()==4 && A.Swing<0 && B.Swing>=0 && B.Partner<0 &&
                !B.PushFeet && !B.RimPivot && (B.GuardDeparture || !StrideTimes.IsEmpty());
            if (!Coupled(A,B,Demand(State,Half ? Exit : Mid,H),Hands,Forces,Half ? Release : 0,Bias,GuardLift))
            {
                if (EdgePass && H>1.)
                    UE_LOG(LogTemp,Verbose,TEXT("Edge load %d half %d dt %.3f swing %d release %d at %s"),J,Half,H,B.Swing,Release,*Center(B).ToString());
                return false;
            }
            if (B.Prime>0 && A.Prime>0 && (Half || (J>1 && Route[J-2].Prime>0)))
            {
                // Первый полушаг равномерного хода оставляем Coupled:
                // на входе реакции ещё содержат разгон шара и кистей.
                // Только после его снятия можно смешивать два равновесия.
                const auto& Next=Route[J+B.Prime].Sling;
                if (!Next) return false;
                const double U=1./(2*B.Prime-Half);
                for (int K=0;K<8;++K)
                {
                    const auto Reaction=Edge::EntryReaction(*Next,K);
                    Forces.Feet[K]=FMath::Lerp(Previous.Feet[K],Reaction,U);
                    if (B.Loaded(K) && Forces.Feet[K].Size()>MaterialLoad(*this,B.Foot(K))) return false;
                }
                Forces.Field.Supply(Previous.Field.Applied.Force*(1.-U),
                    Previous.Field.Applied.Torque*(1.-U),FieldLimit);
            }
        }
        if (B.Ballistic || B.VerticalThrust || (A.Falling && !Directed))
        {
            // В полёте с восемью посаженными кистями вес и ускорение
            // распределены симметрично. При скачке тяги поля механическая
            // посадка воспринимает остаток до подстройки активного усилия.
            bool Seated=State.Omega.IsNearlyZero(1.e-8);
            for (int I=0;I<8 && Seated;++I)
                Seated=A.Points[I].Last().IsZero() && B.Points[I].Last().IsZero();
            if (Seated)
            {
                const auto Accel=(Forces.Total.Force-FVector::UpVector*Weight)*(100./Mass);
                Forces.Hands=TranslatingHands(B,State.Velocity+Accel*H,Accel);
                for (int K=0;K<8;++K)
                {
                    const auto Change=Forces.Drive(K)-Previous.Drive(K);
                    Forces.Hands.Seat[K]=Change-Change.GetClampedToMaxSize(H*LegForceRate.GetValueOnGameThread());
                }
            }
            else
            {
                // Полёт без контактов: принять заданную геометрию только
                // если ускорения кистей совместимы с внешней силой и моментом.
                const auto Hands=HandHalf(*this,A,B,StartHands,ExitHands,B.Seconds,Half);
                FWrench Check=Forces.Field.Applied;
                Forces.Hands=Hands;
                for (int K=0;K<8;++K)
                    Check.Add((HandAt(B,K)-Center(B))*.01,Forces.Drive(K));
                // Баллистика относится к центру масс. Если свободная
                // кисть меняет скорость, шар получает отдачу. Сверяем
                // обе скорости и позу с прогнозом после двух полушагов.
                Forces.Total={Check.Force*(Mass/BodyMass),Check.Torque};
            }
        }
        // Втянутая кисть движется вместе с гнездом. В том числе при
        // вращении резкое ускорение принимает посадка, а не привод.
        if (Forces.Hands.Coupled)
            for (int K=0;K<8;++K)
            {
                const int I=FSample::Slot(K);
                if (!A.Points[I].Last().IsZero() || !B.Points[I].Last().IsZero()) continue;
                if ((Frozen ? Frozen->Health[I] : Conditions.FindChecked(Host).Health[I])==0.)
                {
                    Forces.Hands.Seat[K]+=Forces.Drive(K);
                    continue;
                }
                const auto Delta=Forces.Drive(K)-Previous.Drive(K);
                Forces.Hands.Seat[K]+=Delta-Delta.GetClampedToMaxSize(H*ForceRate());
            }
        if (Half && Release && Stretch)
        {
            // В пробном плане уже считать лапу разгруженной, иначе ошибка
            // перейдёт на весь следующий перенос и растянет его целиком.
            for (int K=0;K<B.Count();++K) if (Release&(1<<K))
            {
                const double Step=H*ForceRate();
                if (Previous.Feet[K].Size()>Step+1.e-8)
                    *Stretch=FMath::Max(*Stretch,Previous.Feet[K].Size()/Step);
            }
        }
        if (!(Half && Release && Stretch && *Stretch>1.) &&
            !LimitEffort(B,Previous,Forces,H,Stretch,J,(Half ? 0. : H)+(Aim ? Route[J].Seconds-B.Seconds : 0.)))
        {
            if (EdgePass && H>1.)
                UE_LOG(LogTemp,Verbose,TEXT("Edge limit %d half %d dt %.3f swing %d release %d at %s"),
                    J,Half,H,B.Swing,Release,*TargetCenter.ToString());
            return false;
        }
        if (!Half && First) *First=Forces;
        State.Advance(Forces.Total,H);
        if (State.Omega.Size()>SpinLimit()+1.e-5) return false;
        if (Levitating && State.Velocity.Size()>SpeedCap+.0001) return false;
    }
    return State.Center.Equals(TargetCenter,1.e-6) && State.Orientation.Equals(Q,1.e-8) &&
        ((!B.Ballistic && VineAxis.IsZero()) ||
            (State.Omega.Equals(Exit.Angular,1.e-6) && State.Velocity.Equals(Exit.Linear,1.e-6)));
}

// Одна ветвь поиска может растянуть даже общий с соседями префикс.
// При пробе не сохраняем ни интервалы, ни производные пробного движения.
bool FPlan::TrialDynamics()
{
    if (Cursor || TimedThrough || Prescribed || Route.Num()<2) return false;
    auto Trial=Continuation(Route[0]);
    Trial->Route=Route;
    Trial->FinalSpeed=FinalSpeed;
    Trial->AllowTransfers();
    return Trial->PrepareDynamics(Trial->Route.Num()-1,true);
}

// Согласовать ускорения двух соседних полушагов на рельефе. Для
// Midpoint ускорение на входе равно (4·dx/dt−3·v0−v1)/dt, на выходе
// (3·v1+v0−4·dx/dt)/dt. Равенство на стыке даёт трёхдиагональную
// систему для скоростей всех внутренних узлов. Граничные скорости
// заданы, финальные моменты по-прежнему проверяет Integrate.
static void JoinAccelerations(FPlan& P,int Last,TConstArrayView<double> Length)
{
    using namespace GaitDynamics;
    auto& V=P.RatesOfBody;
    const int First=P.Cursor;
    TArray<double> Upper;
    Upper.SetNumZeroed(Last+1);
    V[First]={P.Dynamics.Velocity,P.Dynamics.Omega};
    for (int J=First+1;J<Last;++J)
    {
        if (Length[J]<1.e-8 || Length[J+1]<1.e-8) { V[J]={}; continue; }
        const auto& A=P.Route[J-1];
        const auto& B=P.Route[J];
        const auto& C=P.Route[J+1];
        const double T=B.Seconds,U=C.Seconds;
        const double Pivot=3.*(T+U)-U*Upper[J-1];
        Upper[J]=T/Pivot;
        auto Solve=[&](FVector In,FVector Out,FVector Prior)
        {
            return (4.*(In*(U/T)+Out*(T/U))-Prior*U)/Pivot;
        };
        V[J].Linear=Solve(P.Center(B)-P.Center(A),P.Center(C)-P.Center(B),V[J-1].Linear);
        V[J].Angular=Solve(Turn(B.Body.GetRotation(),A.Body.GetRotation()),
            Turn(C.Body.GetRotation(),B.Body.GetRotation()),V[J-1].Angular);
    }
    for (int J=Last-1;J>First;--J)
    {
        V[J].Linear-=V[J+1].Linear*Upper[J];
        V[J].Angular-=V[J+1].Angular*Upper[J];
    }
}

// На мелкой сетке изменение времени одного кадра создаёт два скачка
// ускорения. Распределяем его по времени исходной дуги, в обе стороны
// через границу касания. Точки приземления и ориентации не меняются.
static void SmoothTerrainClock(FPlan& P,int Last,TArray<double>& Scale)
{
    const int First=P.Cursor+1;
    TArray<double> Weight;
    Weight.SetNumZeroed(Last+1);
    for (int J=First;J<=Last;++J)
    {
        const auto& S=P.Route[J];
        // Смена плеча силы при отрыве требует запаса на краю дуги,
        // но не на всём переносе. При растяжении ограничиваем радиус
        // сглаживания по уже рассчитанным физическим секундам.
        Weight[J]=FMath::Exp(-FMath::Max(S.TerrainDt,.45*S.Seconds)/.065);
        Scale[J]=FMath::Loge(Scale[J]*S.Seconds/S.TerrainDt);
    }
    for (int J=First+1;J<=Last;++J)
        Scale[J]=FMath::Max(Scale[J],Scale[J-1]*Weight[J]);
    for (int J=Last-1;J>=First;--J)
        Scale[J]=FMath::Max(Scale[J],Scale[J+1]*Weight[J]);
    for (int Pass=0;Pass<2;++Pass)
    {
        for (int J=First+1;J<=Last;++J)
            Scale[J]=FMath::Lerp(Scale[J],Scale[J-1],Weight[J]);
        for (int J=Last-1;J>=First;--J)
            Scale[J]=FMath::Lerp(Scale[J],Scale[J+1],Weight[J]);
    }
    for (int J=First;J<=Last;++J)
        Scale[J]=P.Route[J].TerrainDt*FMath::Exp(Scale[J])/P.Route[J].Seconds;
}

#include "GaitRefine.inl"

// При изменении dF/dt посреди взмаха короткий остаток до узла нельзя
// растягивать вместе со всей дугой. Скорость кисти уже набрана. Сначала
// сохранить полушаги на входе и замедлить ещё не начатую часть цикла.
static bool RetimeSwing(FPlan& P,int Last,double Rate)
{
    const int Start=P.Cursor;
    auto& Base=P.Route[Start];
    if (!P.Flow || !P.OnFeet() || !P.StrideSpeed || P.Prescribed || P.Assist || P.Vault ||
        P.Directed || P.MovingDeck || P.FinalSpeed || Base.Swing<0 ||
        Base.Count()!=4 || Base.Partner>=0 || P.TimedThrough!=Last || Last+1!=P.Route.Num() ||
        P.RatesOfBody.Num()!=P.Route.Num() || !(P.TimedForceRate>0.) || P.TimedForceRate==Rate ||
        (!P.JoinedStride && !P.RatesOfBody.Last().Linear.IsNearlyZero()) ||
        !P.RatesOfBody.Last().Angular.IsNearlyZero()) return false;
    const auto Speeds=P.RatesOfBody;
    TArray<double> Times;
    for (int J=Start+1;J<=Last;++J) Times.Add(P.Route[J].Seconds);
    // Сквозную скорость и время последнего интервала проверяли со
    // старым dF/dt. В пробе вернуть ещё не начатое торможение на четырёх
    // опорах. Новый стык разрешён только после повторного прогноза.
    double Brake=0.;
    if (P.JoinedStride)
    {
        const auto Delta=P.Center(P.Route.Last())-P.Center(P.Route.Last(1));
        const double V=Speeds.Last(1).Linear|Delta.GetSafeNormal();
        if (Start+1>=Last || V<=.001 || P.Route.Last(1).Swing>=0) return false;
        Brake=2.*Delta.Size()/V;
    }
    const auto Span=P.SpanInProgress;
    const auto Tail=Base.TailHands;
    int Best=Start;
    const double Ratio=FMath::Max(1.,P.TimedForceRate/Rate);
    // Если прежняя производная сама превышает новый предел, сохранить
    // прошлое до разреза и перестроить остаток от фактической скорости,
    // тяги и положения всех кистей. Проверить до полной остановки.
    for (double Entry:{1.,1.01,1.03,.99,.97,1.06,1.1,1.2,1.4,1.6,1.8,1.9,2.,2.1,2.2})
    for (double Stretch:{1.,1.02*Ratio,1.2*Ratio,1.5*Ratio})
    for (int Blend:{4,8,1})
    {
        if (Stretch==1. && Blend!=4) continue;
        if (Entry!=1. || Best==Start+1)
        {
            P.SpanInProgress.Reset();
            Base.TailHands.Reset();
        }
        auto State=P.Dynamics;
        auto Loads=P.Effort;
        for (int J=Start+1;J<=Last;++J)
        {
            const double Scale=Entry+(Stretch-Entry)*Smooth(FMath::Min(1.,double(J-Start-1)/Blend));
            if (Brake>0. && J==Last)
            {
                P.Route[J].Seconds=Brake*Scale;
                P.RatesOfBody[J]={};
            }
            else
            {
                P.Route[J].Seconds=Times[J-Start-1]*Scale;
                P.RatesOfBody[J]={Speeds[J].Linear/Scale,Speeds[J].Angular/Scale,
                    Speeds[J].Wrist/Scale,Speeds[J].Swing};
            }
        }
        // Большое растяжение при заданном входном импульсе может
        // привести к движению назад в середине первого интервала.
        const auto& Node=P.Route[Start+1];
        const auto End=P.Center(Node);
        const auto Mid=GaitDynamics::Midpoint(State,End,Node.Body.GetRotation(),P.RatesOfBody[Start+1],Node.Seconds);
        if ((Mid.Linear|(End-State.Center))<0.) continue;
        int J=Start+1;
        for (;J<=Last;++J) if (!P.Integrate(J,State,Loads)) break;
        if (J>Last)
        {
            P.TimedForceRate=Rate;
            P.JoinedStride=P.TriedJoin=P.Previewed=false;
            P.Ahead.Reset();
            UE_LOG(LogTemp,Verbose,TEXT("Swing retimed %d/%d rate %.1f entry %.3f stretch %.3f blend %d"),Start,Last,Rate,Entry,Stretch,Blend);
            return true;
        }
        Best=FMath::Max(Best,J);
    }
    P.SpanInProgress=Span;
    Base.TailHands=Tail;
    for (int J=Start+1;J<=Last;++J) P.Route[J].Seconds=Times[J-Start-1];
    P.RatesOfBody=Speeds;
    UE_LOG(LogTemp,Verbose,TEXT("Swing retime failed %d to %d/%d tail %d span %d dt %.6f"),Start,Best,Last,
        !!Base.TailHands,!!P.SpanInProgress,Times[0]);
    return false;
}

bool FPlan::PrepareDynamics(int Through,bool TrialPlan,FLoadShortage* Shortage)
{
    using namespace GaitDynamics;
    if (Cursor<EntryBrake) Through=FMath::Min(Through,EntryBrake);
    const double Rate=ForceRate();
    if (!(Rate>0.) || !FMath::IsFinite(Rate)) return false;
    if (!ReachBeats.IsEmpty() && Through>Cursor &&
        (TimedForceRate!=Rate || ReachRequest!=WalkSpeed.GetValueOnGameThread()))
        return TimeReach();
    if (Through<=Cursor || (TimedThrough>=Through && RatesOfBody.Num()==Route.Num() && TimedForceRate==Rate)) return true;
    if (CatPath)
    {
        if (Rate!=3500. || !OnFeet() || RatesOfBody.Num()!=Route.Num() ||
            CatPath->Slices.Num()!=Route.Num()) return false;
        auto State=Dynamics;
        auto Loads=Effort;
        for (int J=Cursor+1;J<=Through;++J)
            if (!Integrate(J,State,Loads))
            {
                UE_LOG(LogTemp,Display,TEXT("Bound dynamics refused at %d/%d"),J,Through);
                return false;
            }
        TimedThrough=Through;
        TimedForceRate=Rate;
        return true;
    }
    if (!ReachLoads.IsEmpty() || !Suspension.IsEmpty() || !VineAxis.IsZero())
    {
        if ((!BankCatch && VineAxis.IsZero() && (Suspension.IsEmpty() ? ReachLoads.Num() : Suspension.Num())!=Route.Num()) ||
            RatesOfBody.Num()!=Route.Num()) return false;
        auto State=Dynamics;
        auto Loads=Effort;
        for (int J=Cursor+1;J<=Through;++J)
            if (!Integrate(J,State,Loads))
            {
                if (!VineAxis.IsZero()) UE_LOG(LogTemp,Verbose,TEXT("Vine integration %d at %s"),J,*State.Center.ToString());
                return false;
            }
        TimedThrough=Through;
        TimedForceRate=Rate;
        return true;
    }
    if (RetimeSwing(*this,Through,Rate)) return true;
    // Касательная на выходе из разрезанного интервала рассчитана для
    // прежнего времени посадки. При растяжении после потери поля старая
    // скорость может заставить кисть сначала уйти под плоскость опоры.
    // Входная скорость остаётся в Effort; пересчитываем только будущую.
    if (!Prescribed) Route[Cursor].TailHands.Reset();
    if (JoinedStride) TriedJoin=JoinedStride=false;
    if (StrideSpeed>0. && Through+1==Route.Num() && !Prescribed)
    {
        if (Effort.Field.Spent<.001) FootDrive=true;
        if (TimeStride(StrideSpeed)) return true;
    }
    RatesOfBody.SetNum(Route.Num());
    const bool Fixed=Prescribed || !RollPath.IsEmpty() || Route[Cursor].Falling || Route[Cursor].Arrest;
    const double MaxSpin=SpinLimit();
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
        if (!Fixed && !S.Sling && !S.Prime) S.Seconds=FMath::Max3(S.Seconds,1.02*Angle/MaxSpin,.0005);
    }
    if (!Fixed)
    {
        for (int Dir:{1,-1})
        {
            double V=Dir>0 ? FMath::Sqrt(Dynamics.Velocity.SizeSquared()+900.*Dynamics.Omega.SizeSquared()) : 0.;
            if (Dir<0 && FinalSpeed && Through+1==Route.Num() &&
                (StrideTimes.IsValidIndex(Through) || (EdgePass && ChangingFeet)))
            {
                const FVector Along=(Center(Route[Through])-Center(Route[Through-1])).GetSafeNormal();
                V=FMath::Max(0.,FinalSpeed->Linear|Along);
            }
            double Dt=0.;
            for (int L=0;L<Through-Cursor;++L)
            {
                const int J=Dir>0 ? Cursor+1+L : Through-L;
                auto& Time=Route[J].Seconds;
                if (!Route[J].Sling && !Route[J].Prime)
                    Time=FMath::Max(Time,MinimumInterval(Length[J],V,Dt,360.));
                V=Length[J]/Time;
                Dt=Time;
            }
        }
    }
    int Failed=0;
    if (!Cursor && !BetweenSamples && !StrideTimes.IsEmpty() && !Fixed && !Directed &&
        !OnFeet() && Effort.Field.Spent<.001 && Dynamics.Velocity.IsNearlyZero() &&
        Dynamics.Omega.IsNearlyZero() && Effort.Total.Force.Equals(FVector::UpVector*Weight,.001) &&
        Effort.Total.Torque.IsNearlyZero(.001))
        FootDrive=true;
    const bool Bare=OnFeet();
    const bool Terrain=Bare && !Fixed && Vault && !Assist && !Directed && Through>EntryBrake &&
        !Algo::AnyOf(MakeConstArrayView(Route.GetData()+Cursor+1,Through-Cursor),
            [](const FSample& S){return !(S.TerrainDt>0.);});
    const bool SmoothClock=Terrain && Cursor==EntryBrake && !BetweenSamples &&
        Dynamics.Velocity.IsNearlyZero() && Dynamics.Omega.IsNearlyZero() && !FinalSpeed &&
        Route[Cursor+1].TerrainDt>0.;
    // TerrainDt — удобная сетка для первого решения, а не нижняя граница
    // времени. У рельефа уже есть более быстрый вариант, проверенный по
    // ускорению, угловой скорости и равновесию. Начинать подбор от него.
    // Заданная скорость на выходе фиксирует производную, а не длительность
    // всей дуги. UpdateRates сохраняет её и при повторном подборе времени.
    const bool HasSling=EdgePass && Algo::AnyOf(Route,[](const FSample& S){return S.Sling.IsValid();});
    const bool Optimize=!HasSling && !Fixed && !Cursor && !BetweenSamples && !MovingDeck && !Deploying &&
        !Opening && !Levitating && !EntryBrake && Through+1==Route.Num() &&
        Effort.Hands.Coupled && (!Traffic || Traffic->Moving.IsEmpty());
    TArray<double> Minimum;
    if (Optimize)
    {
        Minimum.SetNumZeroed(Through+1);
        for (int J=1;J<=Through;++J) Minimum[J]=Route[J].Seconds;
    }
    if (SmoothClock)
    {
        TArray<double> Scale;
        Scale.Init(1.,Through+1);
        for (int J=Cursor+1;J<=Through;++J)
            Route[J].Seconds=FMath::Max(Route[J].Seconds,Route[J].TerrainDt);
        SmoothTerrainClock(*this,Through,Scale);
        for (int J=Cursor+1;J<=Through;++J) Route[J].Seconds*=Scale[J];
    }
    // Два соседних переноса могут разделяться долгой передачей веса.
    // Подходить к ней с плавным торможением, а не пытаться погасить
    // всю скорость на последнем отрезке длиной в несколько миллиметров.
    if (Bare && !Fixed && !Cursor && !BetweenSamples && !StrideTimes.IsEmpty())
    {
        for (int J=1;J<Through;++J)
        {
            if (Route[J].Swing<0 || Route[J-1].Swing>=0 || Length[J-1]>0.) continue;
            const int Start=J;
            double Arc=Length[J];
            while (J<Through && Route[J].Swing>=0) Arc+=Length[++J];
            if (Arc<.01 || Route[J].Swing>=0 || (J<Through && Length[J+1]>0.) ||
                (J==Through && FinalSpeed && !FinalSpeed->Linear.IsNearlyZero())) continue;
            // Пятая степень: нулевые скорость и ускорение на обоих концах.
            // Оценка длительности по рывку. Реальные силы проверяются ниже.
            const double Duration=FMath::Pow(60.*Arc*.01*Mass/(2.*Rate),1./3.);
            double Distance=0.,Time=0.;
            for (int I=Start;I<=J;++I)
            {
                Distance+=Length[I];
                double Lo=0.,Hi=1.;
                for (int Pass=0;Pass<28 && I<J;++Pass)
                {
                    const double T=.5*(Lo+Hi);
                    if (Arc*T*T*T*(10.+T*(-15.+6.*T))<Distance) Lo=T;
                    else Hi=T;
                }
                const double Next=Duration*Hi;
                Route[I].Seconds=FMath::Max(Route[I].Seconds,Next-Time);
                Time=Next;
            }
        }
    }
    if (!Bare) ReleaseTimes.SetNumUninitialized(Route.Num());
    // На длинной дуге без поля предел по изгибу перемещается вдоль
    // цепи. Дать соседним интервалам время согласовать замедление.
    const bool EdgeArc=Bare && EdgePass && !Fixed && ChangingFeet;
    // У проходного ребра одна из двух скоростей на границе фиксирована.
    // Не растягивать этот интервал вслед за соседями до смены знака
    // скорости в середине. При Vфикс <= 2*d/dt и Vсос <= 1.5*d/dt
    // формула Midpoint оставляет не менее четверти скорости хорды.
    const bool Driven=EdgePass && ChangingFeet && !Fixed && !Cursor && Through+1==Route.Num() &&
        (HasSling || Algo::AnyOf(Route,[](const FSample& S){return S.RelayPair && !S.PushAxis.IsZero();}));
    const FVector EntryAxis=Driven && !Dynamics.Velocity.IsNearlyZero() ?
        Dynamics.Velocity.GetSafeNormal() : FVector::ZeroVector;
    const FVector ExitAxis=Driven && FinalSpeed && !FinalSpeed->Linear.IsNearlyZero() ?
        FinalSpeed->Linear.GetSafeNormal() : FVector::ZeroVector;
    int EntryEnd=0,ExitBegin=Through;
    if (!EntryAxis.IsZero())
        while (EntryEnd<Through && Route[EntryEnd+1].Swing<0) ++EntryEnd;
    if (!ExitAxis.IsZero())
        while (ExitBegin>0 && Route[ExitBegin-1].Swing<0) --ExitBegin;
    // При заходе вдоль ребра первая кисть летит, пока шар уже движется
    // поперёк входа. Продлить нулевую продольную скорость до конца этой
    // хорды: касательная от возврата веса не должна протащить шар за неё.
    int ReturnEnd=EntryEnd;
    if (!EntryAxis.IsZero() && EntryEnd<ExitBegin)
    {
        const auto Brace=Center(Route[EntryEnd]);
        while (EntryEnd+1<ExitBegin && FMath::Abs((Center(Route[EntryEnd+1])-Brace)|EntryAxis)<1.e-8)
            ++EntryEnd;
        if (EntryEnd>ReturnEnd)
        {
            ReturnEnd=EntryEnd;
            while (ReturnEnd+1<ExitBegin && Route[ReturnEnd+1].Swing<0 &&
                ((Center(Route[ReturnEnd+1])-Center(Route[ReturnEnd]))|EntryAxis)<0.) ++ReturnEnd;
        }
    }
    auto Window=[&](int J,FVector Axis,double Speed)
    {
        return Axis.IsZero() ? double(BIG_NUMBER) : 2.*((Center(Route[J])-Center(Route[J-1]))|Axis)/Speed;
    };
    const double EntryWindow=Window(Cursor+1,EntryAxis,Dynamics.Velocity.Size());
    const double ExitWindow=Window(Through,ExitAxis,FinalSpeed ? FinalSpeed->Linear.Size() : 0.);
    if (EntryWindow<=0. || ExitWindow<=0.) return false;
    const int Passes=EdgeArc ? 72 : 36;
    auto UpdateRates=[&]()
    {
        if (!EntryAxis.IsZero()) Route[1].Seconds=FMath::Min(Route[1].Seconds,EntryWindow);
        if (!ExitAxis.IsZero()) Route[Through].Seconds=FMath::Min(Route[Through].Seconds,ExitWindow);
        // Один обратный проход вместо поиска следующего отрыва в каждом
        // полушаге. Пересчитываем и после изменения длительностей.
        if (!Bare)
        {
            for (int J=Route.Num()-1;J>Cursor;--J)
                for (int K=0;K<8;++K)
                    ReleaseTimes[J].Left[K]=J+1==Route.Num() ? LegLimit/Rate :
                        K>=Route[J+1].Count() || !Route[J+1].Loaded(K) ? 0. :
                        ReleaseTimes[J+1].Left[K]+Route[J+1].Seconds;
        }
        for (int J=Cursor+1;J<=Through;++J)
        {
            if (Prescribed) break;
            const auto& A=Route[J-1];
            const auto& B=Route[J];
            auto& Out=RatesOfBody[J];
            Out=FSpeed{};
            if (B.Sling)
            {
                const auto Exit=B.Sling->Body(B.SlingTime);
                Out={Exit.Velocity,Exit.Omega};
                continue;
            }
            if (B.Prime>0) { Out.Linear=B.ExitVelocity; continue; }
            if (J<Through && (B.Prime<0 || Route[J+1].Prime>0))
            {
                // Общая касательная на стыке с разгоном или торможением.
                // После пересчёта времени соседнего хода сохранить только
                // скорость, для которой хватает обеих хорд без отката.
                const auto& Next=Route[J+1];
                const auto Axis=B.ExitVelocity.GetSafeNormal();
                const double In=((Center(B)-Center(A))|Axis)/B.Seconds;
                const double Outward=((Center(Next)-Center(B))|Axis)/Next.Seconds;
                Out.Linear=Axis*FMath::Clamp(1.5*FMath::Min(In,Outward),0.,B.ExitVelocity.Size());
                continue;
            }
            if (J<Through)
            {
                const auto& C=Route[J+1];
                const double T=B.Seconds,U=C.Seconds;
                auto Tangent=[&](FVector In,FVector Next)
                {
                    // При долгой передаче веса соседняя короткая фаза
                    // не должна протащить корпус за конец медленной дуги.
                    const auto V=(In*(U/T)+Next*(T/U))/(T+U);
                    return V.GetClampedToMaxSize(1.5*FMath::Min(In.Size()/T,Next.Size()/U));
                };
                Out.Linear=Tangent(Center(B)-Center(A),Center(C)-Center(B));
                // На дуге поворота касательная может почти целиком
                // смотреть поперёк хода. Ограничить её проекцию на каждой
                // хорде входа, возврата веса и выхода с грани.
                if (J<=ReturnEnd || J>=ExitBegin)
                {
                    const auto Axis=J<=EntryEnd ? EntryAxis : J<=ReturnEnd ? -EntryAxis : ExitAxis;
                    const double Limit=1.5*FMath::Max(0.,FMath::Min(((Center(B)-Center(A))|Axis)/T,
                        ((Center(C)-Center(B))|Axis)/U));
                    const double Along=Out.Linear|Axis;
                    Out.Linear+=Axis*(FMath::Clamp(Along,0.,Limit)-Along);
                }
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
            else if (J==Route.Num()-1 && !CruiseExit.IsNearlyZero())
            {
                // После растяжения последнего шага его старая скорость
                // может увести корпус назад по дуге перед самым касанием.
                // Ограничиваем только свободную касательную проходного окна.
                const auto Along=CruiseExit.GetSafeNormal();
                const double Speed=((Center(B)-Center(A))|Along)/B.Seconds;
                Out.Linear=Along*FMath::Clamp(Speed,0.,CruiseExit.Size());
            }
        }
        if (Terrain)
            JoinAccelerations(*this,Through,Length);
        if (Optimize && Bare && (Terrain || (Flow && !Assist && !Directed && !Vault && !Spatial &&
            !EdgePass && Route[0].Count()==4)))
            JoinSwings(*this,Through);
    };
    for (int Pass=0;Pass<Passes;++Pass)
    {
        UpdateRates();
        FState Trial=Dynamics;
        FForces F=Effort;
        Failed=0;
        if (Shortage) *Shortage={};
        TArray<double> Scale;
        Scale.Init(1.,Through+1);
        for (int J=Cursor+1;J<=Through;++J)
        {
            double Stretch=1.;
            const auto Prior=F;
            if (Integrate(J,Trial,F,nullptr,Fixed ? nullptr : &Stretch))
            {
                if (Stretch<=1.) continue;
                if (Pass>=Passes-3 && !TrialPlan && EdgePass && !Failed)
                {
                    int Worst=0;
                    for (int K=1;K<8;++K)
                        if ((F.Feet[K]-Prior.Feet[K]).Size()>(F.Feet[Worst]-Prior.Feet[Worst]).Size()) Worst=K;
                    UE_LOG(LogTemp,Display,TEXT("Edge effort pass %d step %d dt %.6f scale %.3f swing %d slot %d from %s to %s cap %.2f"),
                        Pass,J,Route[J].Seconds,Stretch,Route[J].Swing,Worst,*Prior.Feet[Worst].ToString(),*F.Feet[Worst].ToString(),F.Limits[Worst]);
                }
                // На общих захватах меняется распределение веса, при
                // движении — ускорение. Первое требует времени линейно.
                const bool Hold=Route[J].RelayLeft<0 && Route[J].Swing<0 && Route[J-1].Swing<0 && J<Through && Route[J+1].Swing>=0;
                const double Factor=Hold ? FMath::Min(1.04*Stretch,10.) : FMath::Min(1.08*FMath::Pow(Stretch,1./3.),3.);
                Scale[J]=FMath::Max(Scale[J],Factor);
                Failed=J;
                continue;
            }
            if (Route[J].Sling)
            {
                UE_LOG(LogTemp,Verbose,TEXT("Edge sling refused %d/%d interval %d at %.8f"),
                    J,Through,Route[J].Sling->Index,Route[J].SlingTime);
                return false;
            }
            // FitInternal оставляет отклонённые реакции и их пределы
            // с учётом собственной нагрузки кисти. Только для диагностики.
            if (Shortage)
                for (int K=0;K<8;++K)
                    if (F.Limits[K]>0. && F.Feet[K].Size()-F.Limits[K]>Shortage->Needed-Shortage->Limit)
                        *Shortage={J,FSample::Slot(K),F.Feet[K].Size(),F.Limits[K]};
            if (Pass>=Passes-3 && !TrialPlan && EdgePass && !Failed)
                UE_LOG(LogTemp,Display,TEXT("Edge integrate pass %d step %d dt %.6f swing %d"),Pass,J,Route[J].Seconds,Route[J].Swing);
            Failed=J;
            if (Fixed)
            {
                if (Directed) UE_LOG(LogTemp,Verbose,TEXT("Directed refused %d/%d z %.4f vz %.4f omega %s ballistic %d"),
                    J,Through,Trial.Center.Z,Trial.Velocity.Z,*Trial.Omega.ToString(),Route[J].Ballistic);
                break;
            }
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
            if (Optimize && (Pass || SmoothClock))
                RefineClock(*this,Through,Minimum,UpdateRates);
            if (Optimize && Bare && !Assist && !Directed && !Spatial && !EdgePass &&
                (Terrain || (Flow && !StrideSpeed && Through>=32)))
                for (int Sweep=0;Sweep<(Terrain ? 4 : 2);++Sweep)
                    if (!RefineClock(*this,Through,Minimum,UpdateRates,true)) break;
            // Период нужен только для запаса времени на обязательные позы.
            // Фоновый расчёт не читает изменяемый прогноз препятствий.
            const double Period=Frozen ? Frozen->FrameSeconds : Traffic ? Traffic->FrameSeconds : 0.;
            if (Optimize && !Bare && Flow && !Assist && !Vault && !Spatial && !StrideSpeed && !Directed && Period>.1)
                PaceLandings(*this,Through,Period,UpdateRates);
            if (Driven)
            {
                // Разрез кадра не обязан попасть на вход в разгон или на
                // выход из торможения. Проверить скорости в самих узлах.
                if (HasSling)
                {
                    for (int J=1;J<Through;++J)
                    {
                        const auto& B=Route[J];
                        const bool StartPrime=B.Prime==0 && Route[J+1].Prime>0;
                        if (!StartPrime && B.Prime>=0) continue;
                        const auto Axis=B.ExitVelocity.GetSafeNormal();
                        const double Speed=RatesOfBody[J].Linear|Axis;
                        const double In=(J==1 ? Dynamics.Velocity : RatesOfBody[J-1].Linear)|Axis;
                        const double Out=RatesOfBody[J+1].Linear|Axis;
                        const double Left=2.*((Center(B)-Center(Route[J-1]))|Axis)/B.Seconds-.5*(In+Speed);
                        const double Right=2.*((Center(Route[J+1])-Center(B))|Axis)/Route[J+1].Seconds-.5*(Speed+Out);
                        UE_LOG(LogTemp,Verbose,TEXT("Edge carry %d speed %.6f mid %.6f/%.6f"),
                            B.Prime<0 ? -1 : 1,Speed,Left,Right);
                        if (Speed<=.00001 || FMath::Min(Left,Right)<-.00001) return false;
                    }
                }
                // Проверять обе половины на всей защищённой части входа
                // и выхода, включая перенос кисти при боковом заходе.
                for (int Dir:{1,-1})
                {
                    const auto Axis=Dir>0 ? EntryAxis : ExitAxis;
                    if (Axis.IsZero()) continue;
                    double Lowest=BIG_NUMBER;
                    int Count=0;
                    for (int J=Dir>0 ? 1 : Through;J>=1 && J<=Through;J+=Dir)
                    {
                        if (Dir>0 ? J>EntryEnd : J<=ExitBegin) break;
                        const double V0=(J>1 ? RatesOfBody[J-1].Linear : Dynamics.Velocity)|Axis;
                        const double V1=RatesOfBody[J].Linear|Axis;
                        const double Mid=2.*((Center(Route[J])-Center(Route[J-1]))|Axis)/Route[J].Seconds-.5*(V0+V1);
                        Lowest=FMath::Min(Lowest,FMath::Min3(V0,V1,Mid));
                        ++Count;
                    }
                    UE_LOG(LogTemp,Verbose,TEXT("Edge through %d intervals %d minimum %.9f"),Dir,Count,Lowest);
                    if (Lowest<-.00001) return false;
                }
            }
            if (Pass && !TrialPlan && UE_LOG_ACTIVE(LogTemp,Verbose))
            {
                double Moving=0.,Still=0.;
                for (int J=Cursor+1;J<=Through;++J)
                    (Length[J]>.00001 ? Moving : Still)+=Route[J].Seconds;
                UE_LOG(LogTemp,Verbose,TEXT("Gait timing at %s: %d intervals, %d corrections, travel %.4f s, hold %.4f s"),
                    *Dynamics.Center.ToString(),Through-Cursor,Pass,Moving,Still);
            }
            if (EdgePass && ChangingFeet && UE_LOG_ACTIVE(LogTemp,Verbose))
                for (int J=Cursor+1;J<Through;++J)
                    if (Route[J].RelayPair && Route[J].RelayLeft==0 && !Route[J].PushAxis.IsZero())
                        UE_LOG(LogTemp,Verbose,TEXT("Edge launch %d dt %.4f/%.4f speed %.3f/%.3f spin %.3f/%.3f"),
                            J,Route[J].Seconds,Route[J+1].Seconds,RatesOfBody[J].Linear.Size(),
                            RatesOfBody[J+1].Linear.Size(),RatesOfBody[J].Angular.Size(),RatesOfBody[J+1].Angular.Size());
            TimedThrough=Through;
            TimedForceRate=Rate;
            return true;
        }
        if (Fixed || Pass+1==Passes) break;
        // Одиночный растянутый отсчёт на гладкой дуге создаёт скачок
        // ускорения у соседа. Распределить замедление по тому же переносу.
        if (SmoothClock && Pass<9)
            SmoothTerrainClock(*this,Through,Scale);
        else for (int Dir:{1,-1})
            for (int L=1;L<Through-Cursor;++L)
            {
                const int J=Dir>0 ? Cursor+1+L : Through-L;
                const int I=J-Dir;
                if (Route[J].Swing==Route[I].Swing && Length[I]>.00001 && Length[J]>.00001 &&
                    (Route[J].Swing>=0 || Route[I].Unload==Route[J].Unload))
                {
                    // На общей опоре обе пары разгружаются постепенно.
                    // Длительность одного тяжёлого полушага не обязана
                    // определять длительность всех соседних передач.
                    const double Spread=EdgeArc && Route[J].RelayLeft>=0 ? .74 :
                        EdgeArc && Route[J].Swing<0 ? .98 : .90;
                    Scale[J]=FMath::Max(Scale[J],1.+Spread*(Scale[I]-1.));
                }
            }
        for (int J=Cursor+1;J<=Through;++J)
        {
            if (Route[J].Sling || Route[J].Prime) continue;
            if (Scale[J]>1. && Route[J].Seconds>4.*LegLimit/Rate+2.)
            {
                if (TrialPlan && EdgePass)
                    UE_LOG(LogTemp,Verbose,TEXT("Edge clock stretch %d/%d pass %d dt %.6f swing %d unload %d scale %.4f at %s"),
                        J,Through,Pass,Route[J].Seconds,Route[J].Swing,Route[J].Unload,Scale[J],*Center(Route[J]).ToString());
                if (!TrialPlan)
                    UE_LOG(LogTemp,Display,TEXT("Dynamics stretch refusal %d/%d dt %.6f swing %d next %d at %s last failure %d"),
                        J,Through,Route[J].Seconds,Route[J].Swing,J<Through ? Route[J+1].Swing : -1,*Center(Route[J]).ToString(),Failed);
                return false;
            }
            Route[J].Seconds*=Scale[J];
        }
    }
    if (TrialPlan && EdgePass)
        UE_LOG(LogTemp,Verbose,TEXT("Edge clock failed %d/%d dt %.7f swing %d unload %d at %s"),
            Failed,Through,Route[Failed].Seconds,Route[Failed].Swing,Route[Failed].Unload,*Center(Route[Failed]).ToString());
    if (!TrialPlan)
        UE_LOG(LogTemp,Display,TEXT("Dynamics refusal %d/%d dt %.7f at %s entry %s spin %s"),
            Failed,Through,Route[Failed].Seconds,*Center(Route[Failed]).ToString(),*Dynamics.Velocity.ToString(),*Dynamics.Omega.ToString());
    return false;
}

void FPlan::React(int J,double Seconds,const GaitDynamics::FForces& First,const GaitDynamics::FForces& Last,
    const FForceSpan* Span,double TailSeconds)
{
    const auto& S=Route[J];
    if (Seconds<=0.) return;
    Simulated+=Seconds;
    // Учитываем только израсходованную часть каждого полушага. Усилие
    // на границе кадра не заменяет квадратуру исходного интегратора.
    const auto& Left=Span ? Span->Mid : First;
    const auto& Right=Span ? Span->End : Last;
    const double T=!Span ? .5*Seconds : Span->Ramp ? Seconds*(TailSeconds+.5*Seconds)/Span->Duration :
        FMath::Clamp(TailSeconds+Seconds-.5*Span->Duration,0.,Seconds);
    auto Sum=[&](FVector A,FVector B){return A*T+B*(Seconds-T);};
    Conditions.FindOrAdd(Host).FieldImpulse+=Sum(Left.Field.Applied.Force,Right.Field.Applied.Force);
    // LinearImpulse относится к шару, а Total — к приведённому уравнению.
    if (S.Sling && &First!=&Last)
    {
        const auto BeginLoad=S.Sling->Net(S.SlingTime-Seconds,1),FinalLoad=S.Sling->Net(S.SlingTime,1);
        Impulse+=FinalLoad.Force-BeginLoad.Force;
        AngularImpulse+=FinalLoad.Torque-BeginLoad.Torque;
    }
    else if (!CatPath)
    {
        Impulse+=(Sum(Left.Total.Force,Right.Total.Force)-FVector::UpVector*(Seconds*GaitDynamics::Weight))*
            (GaitDynamics::BodyMass/GaitDynamics::Mass);
        AngularImpulse+=Sum(Left.Total.Torque,Right.Total.Torque);
    }
    auto Push=[&](const FPatch& Tip,FVector F,int Slot=INDEX_NONE)
    {
        auto* C=Tip.Component.Get();
        if (!C || !C->GetOwner()) return;
        auto* Actor=C->GetOwner();
        auto& Status=Conditions.FindOrAdd(Host);
        if (!Status.Known.Contains(Actor))
        {
            // Только реальное первое касание. Probe не раскрывает прочность
            // и не сообщает о материале отвергнутых будущих посадок.
            const bool Receiver=Actor->Implements<UBeholderContactReceiver>();
            const bool Rated=HasLoadLimit(C);
            if (!Actor->ActorHasTag("BeholderKnown") && (Receiver || Rated))
                Remind(Host.Get(),EMoveLimit::Material,
                    TEXT("Прочность стала известна при контакте. Перепроверяем нагрузки"),Slot);
            Status.Known.Add(Actor);
            // Статус получает весь объект. У обычного рельефа без
            // ограничений на ВСЕХ компонентах предел до и после касания
            // одинаков. Повторный подбор времени на тысячи узлов в таком
            // случае лишь меняет уже проверенные касательные на склоне.
            bool Refit=!Vault || Assist || Receiver || Rated || C->IsSimulatingPhysics() ||
                Tip.Grip>0. || SurfaceStrength(*this,Tip)!=BIG_NUMBER;
            if (!Refit)
            {
                TInlineComponentArray<UPrimitiveComponent*> Parts(Actor);
                Refit=Parts.ContainsByPredicate([](const UPrimitiveComponent* Part)
                    { return !IsValid(Part) || HasLoadLimit(Part); });
            }
            if (Refit) TimedThrough=0;
            else UE_LOG(LogTemp,Verbose,TEXT("Terrain load unchanged at %d/%d"),J,TimedThrough);
        }
        if (F.IsZero()) return;
        if (Actor->Implements<UBeholderContactReceiver>())
            IBeholderContactReceiver::Execute_ReceiveBeholderLoad(Actor,C,Tip.Point,-F,-F*Seconds);
        else if (C->IsSimulatingPhysics() && C->ComponentHasTag("BeholderPushable"))
            C->AddImpulseAtLocation(-F*(100.*Seconds),Tip.Point);
    };
    for (int K=0;K<S.Count();++K)
    {
        if (!S.Loaded(K)) continue;
        if (S.Sling)
        {
            FStrideContact Tips;
            const bool Valid=Edge::Reactions(*this,S,K,Right,Tips,&First==&Last ? nullptr : &Left,Seconds);
            check(Valid);
            for (int I=0;I<3;++I) Push(S.Foot(K).Claws[I],Tips.Forces[I],FSample::Slot(K));
        }
        else if (CatPath && CatPath->Pace.Num())
        {
            const auto Slice=CatPath->Slices[J+(TailSeconds>0.)];
            const auto& Step=CatPath->Steps[FMath::Max(0,Slice.Step)];
            // В конце интервала касания новый захват уже есть, но усилие
            // он начнёт передавать только на следующем интервале.
            FStrideContact Tips;
            if (Step.Held(K))
            {
                // HoldBalance передаёт одну и ту же нагрузку на обеих
                // границах. Время покоя не продолжает кривую торможения.
                const double Width=&First==&Last ? 0. : Seconds/Step.Dt;
                const bool Valid=Tips.Resolve(*CatPath,Step,S.Foot(K),K,Slice.Until-TailSeconds/Step.Dt,Width);
                check(Valid);
            }
            for (int I=0;I<3;++I)
                Push(S.Foot(K).Claws[I],Step.Held(K) ? Tips.Forces[I] : FVector::ZeroVector,FSample::Slot(K));
        }
        else for (const auto& Tip:S.Foot(K).Claws) Push(Tip,CatPath ? Left.Feet[K]/3. :
            Sum(Left.Feet[K],Right.Feet[K])/(3.*Seconds),FSample::Slot(K));
    }
    if (RollPath.IsValidIndex(J) && RollPath[J].Pivot.Component.IsValid())
        Push(RollPath[J].Pivot,Sum(Left.Contact.Force,Right.Contact.Force)/Seconds);
    for (const auto& Impact:Last.Impacts)
    {
        FPatch Tip;
        Tip.Component=Impact.Component;
        Tip.Point=Impact.Point;
        Push(Tip,Impact.Force);
    }
}
