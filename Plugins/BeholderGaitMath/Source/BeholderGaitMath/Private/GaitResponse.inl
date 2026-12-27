// Each socket owns a lane. A partial ceiling and side rails may share
// the load. Stay on the same face for a planted reach; changing faces
// needs a separate withdrawal rather than dragging the tips sideways.
bool FPlan::BraceSite(const FSample& S,int K,FVector Travel,FVector Direction,FAnchor& Site,bool Fit,double Inset) const
{
    const FVector C=Center(S)+Travel;
    const FVector Socket=(Roots[FSample::Slot(K)]*S.Body).GetLocation()+Travel;
    const FVector Up=S.Up();
    const FVector Out=FVector::VectorPlaneProject(Socket-C,Up).GetSafeNormal();
    const FVector Side=(Up^Direction).GetSafeNormal();
    const auto& Seed=S.Upper.IsEmpty() ? S.Feet[0] : S.Foot(K);
    const bool Locked=!S.Upper.IsEmpty() && Seed.Tripod;
    auto Try=[&](FVector From,FVector Axis)
    {
        FAnchor Hit;
        if (!Probe(From,From+Axis*205.,Hit) || Hit.Grip<=0. || (Hit.Normal|Axis)>-.97 ||
            (Locked && (Hit.Normal|Seed.Normal)<.999) ||
            (Hit.Point-Socket).Size()>200. || (Hit.Point-Socket+Travel).Size()>210.) return false;
        if (Fit && !Plant(Seed,Hit,12.)) return false;
        Site=Hit;
        return true;
    };
    const double Span=118.-Inset;
    if ((!Locked || (Seed.Normal|Up)<-.97) && Try(C+Out*Span,Up)) return true;
    const double Sign=Out|Side;
    if (FMath::Abs(Sign)<.25) return false;
    const FVector Across=Sign<0. ? -Side : Side;
    return Try(C+Direction*((Out|Direction)*Span)+Up*74.,Across);
}

bool FPlan::NeedsBraces(FVector Direction,double Range) const
{
    if (!Direction.IsUnit() || FMath::Abs(Direction.Z)>.001 || Range<1. || Route.IsEmpty()) return false;
    const auto& S=Route[0];
    if (S.Body.GetRotation().GetAxisZ().Z<.999) return false;
    const FVector C=Center(S),Z=FVector::UpVector;
    FAnchor Site;
    bool HasGrip=false;
    for (int K=4;K<8 && !HasGrip;++K)
        HasGrip=BraceSite(S,K,FVector::ZeroVector,Direction,Site,false);
    if (!HasGrip) return false;
    const bool Split=Algo::AnyOf(S.Feet,[&](const FAnchor& A){return A.Component!=S.Feet[0].Component;});
    bool Risk=Split && !S.Upper.IsEmpty();
    for (const auto& A:S.Feet)
    {
        if (!A.Tripod || A.Normal.Z<.99) return false;
        // After a handoff the front feet may already be on the far bank.
        // Trace the trailing lanes too when the footprint spans pieces.
        // A seam on its own is not evidence of a void.
        if (!Split && ((A.Point-C)|Direction)<0.) continue;
        int Void=0;
        for (double X=12.;X<=FMath::Min(168.,Range);X+=12.)
        {
            const FVector At=A.Point+Direction*X;
            FPatch Patch;
            if (Probe(At+Z*12.,At-Z*12.,Patch) && Patch.Normal.Z>.99) Void=0;
            else if (++Void>=4) { Risk=true; break; }
        }
    }
    return Risk;
}

FVector FPlan::TerminalFace(FVector Destination) const
{
    double Best=BIG_NUMBER;
    FVector Result=FVector::ZeroVector;
    // Resolve the ambiguity between a nearby wall and the face directly
    // above/below a goal. Require a full footprint at the terminal pose.
    for (int I=-2;I<12;++I)
    {
        const FVector Ray=I<0 ? FVector::UpVector*(I==-2 ? -1. : 1.) :
            FQuat(FVector::UpVector,I*UE_DOUBLE_PI/6.).GetAxisX();
        FPatch Hit;
        if (!Probe(Destination,Destination+Ray*190.,Hit)) continue;
        const FVector N=Hit.Normal;
        if (!Probe(Destination,Destination-N*155.,Hit) || (Hit.Normal|N)<.995) continue;
        const double Depth=(Destination-Hit.Point)|N;
        const double Score=FMath::Abs(105.-Depth);
        if (Depth<65. || Score>=Best || (N.Z>.9999 && Score>12.)) continue;
        FVector U,V;
        N.FindBestAxisVectors(U,V);
        bool Full=true;
        for (auto D:{U+V,U-V,V-U,-U-V})
        {
            const FVector P=Destination+60.*D;
            if (!Probe(P,P-N*155.,Hit) || (Hit.Normal|N)<.995 || (P-Hit.Point|N)<65.)
            { Full=false; break; }
        }
        if (Full) { Best=Score; Result=N; }
    }
    return Result;
}

// A bounded impulse response spliced into the already timed trajectory.
// x(t)=v*t*(1-t/T)^3 rejoins with zero offset, velocity and acceleration.
// The original plan survives intact if any link, world sweep or load fails.
bool FPlan::Deflect(FVector Velocity)
{
    // A stationary strike must retain its exact mirrored withdrawal path.
    if (!Running || StrikeSlot>=0 || Waiting || Baking.IsValid() || MovingDeck || Opening || Deploying ||
        Velocity.ContainsNaN() || Velocity.Size()>90. || Velocity.Size()<1. ||
        !Host.IsValid() || !Live(Host.Get()) || Route[Cursor].Missing) return false;
    const int Last=FMath::Min(Checked,TravelEnd());
    double Duration=0.;
    int Finish=Cursor;
    const double Window=FMath::Max(.86,Velocity.Size()/32.);
    while (Finish<Last && Duration<Window && Finish-Cursor<360) Duration+=Route[++Finish].Seconds;
    if (Duration<.16 || Finish-Cursor<6 || 6.*Velocity.Size()>StrideComfort*Duration) return false;
    TArray<FSample> Revised;
    Revised.Reserve(Finish-Cursor);
    double Time=0.;
    FSweepBatch Batch;
    for (int J=Cursor+1;J<=Finish;++J)
    {
        auto& B=Revised.Add_GetRef(Route[J]);
        Time+=B.Seconds;
        const double T=Time/Duration;
        const FVector Shift=Velocity*(Time*FMath::Cube(1.-T));
        B.Body.AddToTranslation(Shift);
        B.Acceleration+=Velocity*((-6.+18.*T-12.*T*T)/Duration);
        for (int K=0;K<B.Count();++K)
        {
            const int I=FSample::Slot(K);
            if (B.Points[I].Last().IsZero())
            {
                if (K<4 || B.Loaded(K) || !Route[Cursor].Points[I].Last().IsZero()) return false;
                B.Foot(K).Point+=Shift;
                continue;
            }
            const FVector Local=(Roots[I]*B.Body).InverseTransformVector(Shift);
            auto& Points=B.Points[I];
            double Arc[40]={};
            for (int L=2;L<=39;++L) Arc[L]=Arc[L-1]+(Points[L]-Points[L-1]).Size();
            if (Arc[39]<=UE_SMALL_NUMBER) return false;
            for (int L=2;L<=40;++L)
            {
                Points[L]-=Local*Smooth(Arc[FMath::Min(L,39)]/Arc[39]);
                if ((Points[L]-Points[L-1]).Size()>Limits[I]) return false;
            }
        }
        const auto& A=J==Cursor+1 ? Route[Cursor] : Revised.Last(1);
        if (!Balance(B,Center(B),B.Swing) || !Clear(A,B,Batch,true)) return false;
    }
    for (int I=0;I<Revised.Num();++I) Route[Cursor+1+I]=MoveTemp(Revised[I]);
    Dynamics.Velocity+=Velocity;
    Impulse+=Velocity*(GaitDynamics::BodyMass*.01);
    SpanInProgress.Reset();
    Route[Cursor].TailHands.Reset();
    TimedThrough=0;
    UE_LOG(LogTemp,Display,TEXT("Beholder impulse %s over %.3f s"),*Velocity.ToString(),Duration);
    return true;
}

// Complete support loss at rest: the four open tripods fall together
// until they meet a lower terrace. Reject a tilted or uneven catch rather
// than counting a digit before impact. Brake over a finite compression,
// then ease back up with positive ground pressure throughout.
bool FPlan::CatchDrop()
{
    const auto& Held=Route[Cursor];
    if (Held.Falling || Held.Missing || Held.Swing>=0 || !Held.Upper.IsEmpty() ||
        !Dynamics.Velocity.IsNearlyZero() || !Dynamics.Omega.IsNearlyZero() ||
        !DeckVelocity.IsNearlyZero() || !Flow || Held.Body.GetRotation().GetAxisZ().Z<.99999) return false;
    const FVector Up=FVector::UpVector;
    const double Gravity=-Host->GetWorld()->GetGravityZ();
    if (!FMath::IsNearlyEqual(Gravity,980.,.01)) return false;
    FAnchor Bank[4];
    double Depth=0.;
    for (int K=0;K<4;++K)
    {
        const auto& A=Held.Feet[K];
        if (!A.Tripod || A.Normal.Z<.999999 || Current(A)) return false;
        auto& B=Bank[K];
        B=A;
        auto Lower=[&](FPatch& Patch)
        {
            const FVector From=Patch.Point;
            if (!Probe(From+Up,From-Up*26.,Patch) || Patch.Normal.Z<.999999) return false;
            if (!Depth) Depth=From.Z-Patch.Point.Z;
            return Depth>=3. && Depth<=15.01 && (Patch.Point-From+Up*Depth).Size()<.001;
        };
        if (!Lower(B)) return false;
        for (auto& Digit:B.Claws) if (!Lower(Digit) || Digit.Component!=B.Component) return false;
    }
    constexpr double Braking=.60;
    const double Fall=FMath::Sqrt(2.*Depth/Gravity),Brake=Fall/Braking,Stroke=Depth/Braking;
    const double Return=FMath::Max(.45,FMath::Sqrt(6.*Stroke/400.));
    TArray<FSample> Path;
    Path.Reserve(128);
    Path.Add(Held);
    Path[0].Falling=true;
    Path[0].Missing=15;
    Path[0].Acceleration=-Up*Gravity;
    FSweepBatch Sweeps;
    for (int Phase=0;Phase<3;++Phase)
    {
        const double Duration=Phase==0 ? Fall : Phase==1 ? Brake : Return;
        const int Steps=FMath::CeilToInt(Duration*120.);
        for (int J=1;J<=Steps;++J)
        {
            const double T=double(J)/Steps;
            const bool Air=!Phase && J<Steps;
            const double Z=Air ? Depth*T*T : Depth;
            const double Give=!Phase ? 0. : Phase==1 ? Stroke*T*(2.-T) : Stroke*(1.-Smooth(T));
            auto& B=Path.Add_GetRef(Held);
            B.Seconds=Duration/Steps;
            B.Body.AddToTranslation(-Up*(Z+Give));
            B.Falling=Air;
            B.Missing=Air ? 15 : 0;
            B.MidSwing=!Phase && J==Steps/2;
            B.OpenBeforeLoad=(!Phase || Phase==1) && J==Steps;
            B.Acceleration=Up*(Air ? -Gravity : Phase<2 ? Braking*Gravity :
                Stroke*60.*T*(1.-T)*(1.-2.*T)/(Return*Return));
            for (int K=0;K<4;++K)
            {
                if (Air) B.Feet[K].Point-=Up*Z;
                else B.Feet[K]=Bank[K];
                if (Give==0.) continue;
                const int I=2*K;
                const auto Local=(Roots[I]*B.Body).InverseTransformVector(Up*Give);
                auto& P=B.Points[I];
                for (int L=2;L<=40;++L)
                {
                    P[L]+=Local*Smooth(double(L-1)/38.);
                    if ((P[L]-P[L-1]).Size()>Limits[I]) return false;
                }
            }
            if ((!Air && !Balance(B,Center(B),-1)) || !Clear(Path.Last(1),B,Sweeps,true)) return false;
        }
    }
    for (int K=0;K<4;++K) Goals[K]=Bank[K];
    Ahead.Reset();
    Flow=false;
    MovingDeck=false;
    Spatial=true;
    LeanTrial={};
    Handoff=-1;
    Landings.Reset();
    Route=MoveTemp(Path);
    TimedThrough=0;
    End=Route.Last().Body;
    Checked=Route.Num()-1;
    Cursor=0;
    Credit=0.;
    LastTime=Host->GetWorld()->GetTimeSeconds();
    UE_LOG(LogTemp,Display,TEXT("Beholder catch %.2f cm, stroke %.2f cm"),Depth,Stroke);
    return Stance(Host.Get());
}

// Привязка кистей меняется в момент получения новых координат площадок.
// Невесомые секции принимают смещение. Корпус продолжает движение в
// мировой системе за счёт реакций, в том же такте, что и обычный шаг.
bool FPlan::Ride(AActor* Body,double Dt)
{
    const auto& A=Route[Cursor];
    if (!Flow || Vault || Assist || Dt<=0.) return false;
    FTransform Motion[4],Now[4];
    FVector Shift=FVector::ZeroVector;
    const FVector Origin=Center(A);
    bool Changed=false;
    for (int K=0;K<4;++K)
    {
        const FAnchor& Goal=Goals[K];
        auto* C=Goal.Component.Get();
        if (!C || C->IsSimulatingPhysics()) return false;
        const auto& Frame=Goal.Frame;
        Now[K]=C->GetComponentTransform();
        if (!Now[K].IsValid() || Now[K].GetScale3D()!=Frame.GetScale3D()) return false;
        const FQuat Q=(Now[K].GetRotation()*Frame.GetRotation().Inverse()).GetNormalized();
        Motion[K]=FTransform(Q,Now[K].GetLocation()-Q.RotateVector(Frame.GetLocation()));
        if (!Motion[K].Equals(FTransform::Identity,1.e-8))
        {
            if (!C->ComponentHasTag("BeholderCarrier") ||
                Q.AngularDistance(FQuat::Identity)>FMath::DegreesToRadians(30.)*Dt) return false;
            Changed=true;
        }
        for (const auto P:{Origin,A.Feet[K].Head(),Goal.Head()})
            if ((Motion[K].TransformPosition(P)-P).Size()>FMath::Min(6.,Dt*45.)) return false;
        Shift+=(Motion[K].TransformPosition(Origin)-Origin)*.25;
    }
    if (!Changed && DeckVelocity.IsZero() && DeckAcceleration.IsZero()) return true;
    if (!Live(Body,false)) return false;
    const FVector Velocity=Shift/Dt;
    const FVector Acc=(Velocity-DeckVelocity)/Dt;
    if (Acc.Size()>125.) return false;
    auto TransformFoot=[](FAnchor& Foot,const FTransform& Move)
    {
        Foot.Offset=Move.TransformVector(Foot.Offset);
        Foot.Rotation=(Move.GetRotation()*Foot.Rotation).GetNormalized();
        auto Patch=[&](FPatch& P)
        {
            P.Frame=P.Frame*Move;
            P.Point=Move.TransformPosition(P.Point);
            P.Normal=Move.TransformVector(P.Normal);
        };
        Patch(Foot);
        if (Foot.Tripod) for (auto& Digit:Foot.Claws) Patch(Digit);
    };
    auto Carry=[&](FSample& S)
    {
        for (int K=0;K<4;++K)
        {
            auto& Foot=S.Feet[K];
            if (Foot.Tripod && (Foot.Component!=Goals[K].Component ||
                Algo::AnyOf(Foot.Claws,[&](const FPatch& P){return P.Component!=Foot.Component;}))) return false;
            TransformFoot(Foot,Motion[K]);
            const int I=2*K;
            const auto Frame=Roots[I]*S.Body,Old=Frame*Motion[K];
            auto& P=S.Points[I];
            double Length[40]={};
            for (int J=2;J<=39;++J) Length[J]=Length[J-1]+(P[J]-P[J-1]).Size();
            if (Length[39]<=UE_SMALL_NUMBER) return false;
            for (int J=2;J<=40;++J)
            {
                const auto Fixed=Frame.InverseTransformPosition(Old.TransformPosition(P[J]));
                P[J]=FMath::Lerp(P[J],Fixed,Smooth(Length[FMath::Min(J,39)]/Length[39]));
                if ((P[J]-P[J-1]).Size()>Limits[I]) return false;
            }
            S.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
        }
        return true;
    };
    auto Moving=Continuation(A);
    Moving->Running=Running;
    auto Deck=DeckMotion;
    for (int K=0;K<4;++K)
    {
        const auto X=HandAt(A,K);
        const auto V=(Motion[K].TransformPosition(X)-X)/Dt;
        const auto Load=(V-DeckMotion.Velocity[K])*(.01*GaitDynamics::HeadMass/Dt);
        // Измеренное движение закреплённой кисти обеспечивается опорой.
        // Скорости переноса в планировщике остаются относительно площадки.
        if (A.Loaded(K))
        {
            // В момент отрыва реакция уже снята. Измеренную скорость
            // площадки наследует кисть, но снова нагружать когти нельзя.
            const bool Released=Route.IsValidIndex(Cursor+1) && !Route[Cursor+1].Loaded(K) &&
                Moving->Effort.Feet[K].IsZero();
            if (!Released)
            {
                Moving->Effort.Feet[K]+=Load-Moving->Effort.Hands.Inertial[K];
                Moving->Effort.Hands.Inertial[K]=Load;
            }
            Moving->Effort.Hands.Velocity[K]=V;
        }
        Deck.Velocity[K]=V;
        Deck.Inertial[K]=Load;
    }
    auto& B=Moving->Route.Add_GetRef(A);
    B.Seconds=0.;
    if (!Carry(B)) return false;
    // В начале переноса центр может выйти из статического треугольника.
    // Для связанной модели CommitChecked проверит реальные усилия гнёзд
    // и прочность площадки, а не условие покоя без поля.
    if (!Effort.Hands.Coupled && !Balance(B,Center(B),B.Swing)) return false;
    for (auto& Foot:B.Feet) if (Foot.Tripod && !Current(Foot)) return false;
    FAnchor MovedGoals[4];
    for (int K=0;K<4;++K)
    {
        MovedGoals[K]=Goals[K];
        TransformFoot(MovedGoals[K],Motion[K]);
        if (!Current(MovedGoals[K])) return false;
    }
    auto StaticWorld=Continuation(A);
    // A rising deck already occupies yesterday's toe position. Test
    // stationary obstacles in world space and each moving deck in its
    // own current frame, including every other leg and the shell.
    for (int K=0;K<4;++K)
    {
        auto* C=Goals[K].Component.Get();
        if (!C->ComponentHasTag("BeholderCarrier")) continue;
        StaticWorld->ContactQuery.AddIgnoredComponent(C);
        StaticWorld->BoundsQuery.AddIgnoredComponent(C);
        bool First=true;
        for (int J=0;J<K;++J) First&=Goals[J].Component!=C;
        if (!First) continue;
        auto Relative=Continuation(A);
        auto& Prior=Relative->Route[0];
        Prior.Body=Prior.Body*Motion[K];
        for (auto& Foot:Prior.Feet) TransformFoot(Foot,Motion[K]);
        for (const auto& Goal:Goals)
            if (Goal.Component!=C && Goal.Component->ComponentHasTag("BeholderCarrier"))
            {
                Relative->ContactQuery.AddIgnoredComponent(Goal.Component.Get());
                Relative->BoundsQuery.AddIgnoredComponent(Goal.Component.Get());
            }
        FSweepBatch Local;
        if (!Relative->Clear(Prior,B,Local,true,true)) return false;
    }
    Moving->Checked=1;
    for (int J=Cursor+1;J<Route.Num();++J) if (!Carry(Route[J])) return false;
    for (auto& Pose:LeanTrial.Poses) if (!Carry(Pose)) return false;
    if (!Moving->CommitChecked(Body,1,StaticWorld.Get())) return false;
    Effort=Moving->Effort;
    // При поступательном переносе поправка внешней реакции в точности
    // равна поправке m*a кисти. Тягу и длительность уже начатого интервала
    // сохраняем. При повороте меняется и направление переноса.
    if (SpanInProgress)
    {
        auto Span=MakeShared<FForceSpan>(*SpanInProgress);
        SpanInProgress.Reset();
        bool Translation=true;
        for (int K=0;K<4;++K)
        {
            Translation&=Motion[K].GetRotation().Equals(FQuat::Identity,1.e-9);
            Span->Wrist[K]+=Motion[K].GetLocation();
            if (!B.Loaded(K) || !Route[Cursor+1].Loaded(K)) continue;
            for (auto* Sample:{&Span->Entry,&Span->Mid,&Span->End})
            {
                if (Sample==&Span->End && Route.IsValidIndex(Cursor+2) &&
                    !Route[Cursor+2].Loaded(K) && Sample->Feet[K].IsZero()) continue;
                Sample->Feet[K]+=Deck.Inertial[K]-Sample->Hands.Inertial[K];
                Sample->Hands.Inertial[K]=Deck.Inertial[K];
                Sample->Hands.Velocity[K]=Deck.Velocity[K];
            }
        }
        if (Translation) SpanInProgress=Span;
    }
    if (!SpanInProgress) TimedThrough=0;
    for (int K=0;K<4;++K) Goals[K]=MovedGoals[K];
    Route[Cursor]=MoveTemp(B);
    Reactions=MoveTemp(Moving->Reactions);
    DeckVelocity=Velocity;
    DeckAcceleration=Acc;
    DeckMotion=Deck;
    return true;
}
