// Восстановление на оставшихся захватах. Кисти неподвижны, но лапы
// телескопические: связь с кромкой не является жёстким шарниром.
namespace Suspension
{
// Во время передачи между гранями обе пары могут быть закреплены,
// но суммарное усилие ещё не компенсирует вес без помощи поля.
static bool AcrossRim(const FSample& S)
{
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K))
            for (int L=K+1;L<S.Count();++L)
                if (S.Loaded(L) && S.Foot(L).Component==S.Foot(K).Component &&
                    (S.Foot(L).Normal|S.Foot(K).Normal)<-.999) return true;
    return false;
}

static FVector Pivot(const FSample& S,FVector Center)
{
    FVector A=FVector::ZeroVector,B=A;
    int N=0;
    for (int K=0;K<S.Count();++K)
        if (S.Loaded(K)) { B=S.Foot(K).Point; if (!N++) A=B; }
    const FVector Line=(B-A).GetSafeNormal();
    return A+Line*((Center-A)|Line);
}

// Восстанавливаем плоскость огибания из самой опоры. Поворот корпуса
// после срыва уже не связан с углом на запланированной дуге.
static bool Rim(Edge::FPlanner& Rig,const FSample& S,FVector At)
{
    int K=0;
    while (K<S.Count() && !S.Loaded(K)) ++K;
    if (K==S.Count()) return false;
    Rig.N=S.Foot(K).Normal;
    const auto Center=Rig.P.Center(S);
    const auto Offset=FVector::VectorPlaneProject(Center-At,Rig.N);
    const auto Approach=FVector::VectorPlaneProject(Rig.P.Dynamics.Velocity,Rig.N);
    // При первом отрыве задних кистей центр ещё не прошёл ось захватов.
    // Искать торец по ходу движения, а не в глубине плиты.
    Rig.D=(Offset.Size()<32. && Approach.Size()>.1 ? Approach : Offset).GetSafeNormal();
    if (Rig.D.IsZero()) return false;
    FHitResult Face;
    const FVector End=At-Rig.N*1.;
    auto Trace=[&](FVector Axis)
    {
        return Rig.P.Host->GetWorld()->LineTraceSingleByChannel(Face,End+Axis*260.,End,
            ECC_Visibility,Rig.P.ContactQuery) && Face.GetComponent()==S.Foot(K).Component.Get() &&
            (Axis|Face.ImpactNormal)>=.4;
    };
    if (!Trace(Rig.D) && !Trace(-Rig.D)) return false;
    Rig.D=Face.ImpactNormal;
    Rig.Side=(Rig.N^Rig.D).GetSafeNormal();
    Rig.Lip=Face.Location+Rig.N;
    Rig.Lip+=Rig.Side*((Center-Rig.Lip)|Rig.Side);
    FPatch Under;
    if (!Rig.P.Probe(At-Rig.N*74.,End,Under) || Under.Component!=S.Foot(K).Component ||
        (Under.Normal|Rig.N)>-.999) return false;
    Rig.Thickness=(At-Under.Point)|Rig.N;
    Rig.Far=Rig.Lip-Rig.N*Rig.Thickness;
    Rig.M=-Rig.N;
    Rig.FarHands[0]=Rig.FarHands[1]=-1;
    Rig.Vault=Rig.Thin=Rig.Flip=true;
    return true;
}

static FForces Pull(const FPlan& P,const FSample& S,const FState& A,const FForces& Old,
    FVector PivotPoint,double Dt)
{
    const auto& Status=Conditions.FindChecked(P.Host);
    const int Count=Holds(S);
    const FVector Up=FVector::UpVector;
    const double Rate=LegForceRate.GetValueOnGameThread();
    const double Step=Rate*Dt;
    // Учесть оставшийся импульс при снятии избытка силы/момента.
    // До перехвата не препятствовать касательной составляющей движения.
    const FVector R=(PivotPoint-A.Center).GetSafeNormal();
    const FVector V=A.Velocity*.01;
    const auto Excess=Old.Total.Force-Old.Field.Applied.Force-Up*Weight;
    const auto Torque=Old.Total.Torque-Old.Field.Applied.Torque;
    const auto Brake=Excess*(Excess.Size()/(2.*Mass*Rate*Count*.85));
    const auto Spin=Torque*(Torque.Size()/(2.*Inertia*Rate*Count*.28));
    const auto Target=-Excess-((Count<=2 ? R*(V|R) : V)+Brake)*(Mass*8.);
    const auto Counter=-Torque-(A.Omega+Spin)*(Inertia*11.);
    FForces Result;
    for (int K=0;K<S.Count();++K)
    {
        if (!S.Loaded(K)) continue;
        const int I=FSample::Slot(K);
        const auto Socket=P.Roots[I]*S.Body;
        const FVector Arm=(Socket.GetLocation()-A.Center)*.01;
        // Градиент ошибки результирующей по мировому вектору каждой лапы.
        const FVector Change=(Target+(Counter^Arm)*25.)*(.3/Count);
        const auto Limit=[&](FVector F)
        {
            return FMath::Min(MaterialLoad(P,S.Foot(K)),Status.Health[I]*
                GaitDynamics::Capacity(S.Points[I],40.*P.Limits[I],Socket.GetRotation().UnrotateVector(F)));
        };
        const auto Was=Old.Feet[K];
        auto F=Was+Change.GetClampedToMaxSize(Step);
        if (F.Size()>.99*Limit(F)) F=Was.GetClampedToMaxSize(FMath::Max(0.,Was.Size()-Step));
        Result.Feet[K]=F;
        Result.Total.Add(Arm,F);
    }
    if (!Status.Suppressed)
    {
        Result.Field.Supply(Up*Weight-Result.Total.Force-V*(Mass*8.),
            -Result.Total.Torque-A.Omega*(Inertia*8.),FieldLimit);
        Result.Total.Force+=Result.Field.Applied.Force;
        Result.Total.Torque+=Result.Field.Applied.Torque;
    }
    return Result;
}

// Опоры ищем на обеих сторонах края. Кисть сначала проходит снаружи
// торца, разворачивается и только затем опускается по нормали к грани.
struct FHook
{
    FAnchor Site;
    FVector Bend=FVector::ZeroVector;
    bool Outer=false;

    bool Find(Edge::FPlanner& Rig,const FSample& S,int K,bool Inner,bool Outside,bool Lateral)
    {
        const int I=FSample::Slot(K);
        const auto& P=Rig.P;
        if (S.Loaded(K) || Conditions.FindChecked(P.Host).Health[I]<=0. ||
            !S.Points[I].Last().IsZero()) return false;
        const auto Arm=(P.Roots[I]*S.Body).GetLocation()-P.Center(S);
        const double Out=Arm|Rig.D,Height=Arm|Rig.N;
        Outer=Out>FMath::Abs(Height);
        if (Outer ? !Outside : !Inner) return false;
        const bool Above=Height>0. && !Outer;
        const FVector N=Above ? Rig.N : -Rig.N;
        const FVector Face=Above ? Rig.Lip : Rig.Far;
        const FVector Side=Rig.Side*FMath::Sign(Arm|Rig.Side);
        const auto Root=P.Center(S)+Arm-Face;
        if (Lateral && (!Outer || (Root|Rig.D)<55.)) return false;
        const bool Inside=Above && Out<0. && (Root|Rig.D)<47.;
        const bool Wide=Above && Out>=0.;
        const double Lane=Outer ? 90. : Wide ? 129. : Inside ? 55. : Above ? 38. : 49.;
        // Над плитой кисть должна пройти мимо своего гнезда и прежней
        // опоры, не складывая лапу в петлю над местом посадки.
        const double Depth=Inside ? FMath::Max(70.,62.-(Root|Rig.D)) : Outer ? 20. : 33.;
        const FVector At=Face-Rig.D*Depth+Side*Lane;
        if (!Rig.FindSite(K,At,N,true,Site)) return false;
        for (int L=0;L<S.Count();++L)
            if (S.Loaded(L) && FVector::Dist(S.Foot(L).Head(),Site.Head())<37.) return false;
        Bend=Face+Side*Lane+Rig.D*(Outer ? 63. : 33.)+N*(Outer ? 15. : 60.);
        // Гнездо уже за торцом. При прямом возврате к кромке первые
        // звенья налезают на середину лапы. Отвести локоть вбок.
        if (Lateral)
            Bend=Face+Side*(Lane+5.)+Rig.D*(Root|Rig.D)+N*FMath::Max(28.,(Root|N)+18.);
        if (Above)
        {
            Bend=Face+Side*(Lane+10.)+Rig.D*((Root|Rig.D)-(Inside ? 46. : 18.))+N*((Root|N)+(Inside ? 4. : 22.));
            if (Wide)
                Bend=Face+Side*Lane+Rig.D*((Root|Rig.D)+8.)+N*((Root|N)-15.);
        }
        return true;
    }

    bool Reach(Edge::FPlanner& Rig,const FSample& Start,FSample& S,int K,double U) const
    {
        const int I=FSample::Slot(K);
        const auto Frame=Rig.P.Roots[I]*S.Body;
        const FVector Root=Frame.GetLocation();
        const FVector Out=(Root-Rig.P.Center(S)).GetSafeNormal();
        auto& Hand=S.Foot(K);
        Hand=FAnchor{};
        const auto Land=Site.Head()+Site.Normal*(Outer ? 7. : 12.);
        if (U>=1.) { Hand=Site; S.Missing&=~(1<<K); }
        else
        {
            Hand.Normal=Site.Normal;
            Hand.Rotation=Site.Rotation;
            Hand.Angles=Site.Angles*Smooth((U-.47)/.36);
            if (U<.84) Hand.Point=Land;
            else
            {
                Hand.Point=FMath::Lerp(Land,Site.Head(),Smooth((U-.84)/.16));
                Hand.Grip=Site.Grip;
                Hand.Offset=-Site.Normal*.8;
            }
        }
        const auto Tip=Hand.Head();
        const double Span=(Tip-Root).Size();
        const auto Elbow=Root+Out*FMath::Min(Outer ? 12. : 18.,.4*Span);
        const auto Wrist=Tip-Hand.Rotation.GetAxisZ()*FMath::Min(16.,Span*.18);
        const auto Over=Land+Rig.D*(Outer ? 36. : 18.)+Site.Normal*(Outer ? 13. : 28.);
        const FVector Curve[]={Root,Elbow,Bend,Over,Wrist,Tip};
        S.Last[I]=(Frame.GetRotation().Inverse()*Hand.Rotation).GetNormalized();
        if (!Rig.Round(S,K,Start,1.,Curve,UE_ARRAY_COUNT(Curve)))
        {
            double Total=0.,Peak=0.;
            for (int J=1;J<=40;++J)
            {
                const double D=FVector::Dist(S.Points[I][J],S.Points[I][J-1])*Frame.GetScale3D().X;
                Total+=D;
                Peak=FMath::Max(Peak,D);
            }
            UE_LOG(LogTemp,Verbose,TEXT("Hook %d length %.2f max %.3f"),I,Total,Peak);
            return false;
        }
        if (U<.84)
        {
            auto& Chain=S.Points[I];
            const double Extension=Smooth(U/.84);
            for (int L=40;L>0;--L)
            {
                const double T=L*Extension;
                const int J=FMath::Min(L-1,FMath::FloorToInt(T));
                Chain[L]=FMath::Lerp(Chain[J],Chain[J+1],T-J);
            }
            const auto Axis=(Chain[40]-Chain[39]).GetSafeNormal(1.e-20);
            S.Last[I]=(FQuat::FindBetweenNormals(S.Last[I].GetAxisZ(),Axis)*S.Last[I]).GetNormalized();
            Hand.Rotation=Frame.GetRotation()*S.Last[I];
            Hand.Point=Frame.TransformPosition(Chain.Last());
        }
        return true;
    }
};

// Когда корпус уходит под захват, перенос всей кривой с гнездом
// растягивает отдельные звенья раньше, чем заканчивается вылет лапы.
// Переносим начало, сохраняем касательную у кисти, затем распределяем
// длину заново по дуге. Оба конца остаются привязаны к своим системам.
static bool Fit(const FPlan& P,const FSample& A,FSample& B,const Edge::FPlanner* Sheet)
{
    for (int K=0;K<B.Count();++K)
    {
        if (!B.Loaded(K)) continue;
        const int I=FSample::Slot(K);
        const auto Old=P.Roots[I]*A.Body,Now=P.Roots[I]*B.Body;
        const auto& Seed=A.Points[I];
        auto& Chain=B.Points[I];
        const auto Shift=Now.GetLocation()-Old.GetLocation();
        FVector Curve[41];
        for (int J=0;J<=40;++J)
        {
            const double U=double(FMath::Clamp(J-1,0,38))/38.;
            const auto Fixed=Old.TransformPosition(Seed[J]);
            const auto Moved=FMath::Lerp(Now.TransformPosition(Seed[J]),Fixed+Shift,Smooth(U*3.));
            Curve[J]=FMath::Lerp(Moved,Fixed,Smooth(U));
        }
        double Arc[41]={};
        for (int J=2;J<39;++J)
        {
            Curve[J]=FMath::Lerp(Curve[J],.5*(Curve[J-1]+Curve[J+1]),.15);
            if (!Sheet) continue;
            const auto N=B.Foot(K).Normal;
            const auto R=Curve[J]-((N|Sheet->N)>0. ? Sheet->Lip : Sheet->Far);
            const double Across=R|Sheet->D,Height=R|N;
            // Провести дугу снаружи угла до того, как натяжение прижмёт
            // её к торцу. Допуск по-прежнему определяет полный sweep.
            const double Gap=FMath::Max(Across,Height);
            if (Gap<10.) Curve[J]+=(Across>Height ? Sheet->D : N)*FMath::Min(10.-Gap,1.);
        }
        for (int J=2;J<=39;++J) Arc[J]=Arc[J-1]+FVector::Dist(Curve[J-1],Curve[J]);
        const double Length=Arc[39]/38.;
        if (Length>Now.GetScale3D().X*P.Limits[I] || Length<1.e-8) return false;
        int L=2;
        for (int J=2;J<39;++J)
        {
            const double X=(J-1)*Length;
            while (L<39 && Arc[L]<X) ++L;
            const double U=(X-Arc[L-1])/FMath::Max(1.e-10,Arc[L]-Arc[L-1]);
            Chain[J]=Now.InverseTransformPosition(FMath::Lerp(Curve[L-1],Curve[L],U));
        }
        Chain[39]=Now.InverseTransformPosition(Curve[39]);
        Chain[40]=Now.InverseTransformPosition(B.Foot(K).Head());
        B.Last[I]=(Now.GetRotation().Inverse()*B.Foot(K).Rotation).GetNormalized();
    }
    return true;
}

// Уже отпущенная кисть с противоположной грани должна обойти торец
// обратно. Втягивание по хорде прорезало бы плиту. Ведём кисть по
// собственной дуге к гнезду, плавно снимая перенос у дальнего конца.
static bool Retract(const FPlan& P,const FSample& A,FSample& B,int K,double U)
{
    const int I=FSample::Slot(K);
    const auto& Seed=A.Points[I];
    const auto Old=P.Roots[I]*A.Body,Now=P.Roots[I]*B.Body;
    const auto& From=A.Foot(K);
    const double Length=1.-Smooth((U-.2)/.8);
    const FVector Lift=From.Normal*(10.*Smooth(U/.2));
    auto& Chain=B.Points[I];
    for (int L=1;L<=40;++L)
    {
        const double T=L*Length;
        const int J=FMath::Min(39,FMath::FloorToInt(T));
        const auto Q=FMath::Lerp(Seed[J],Seed[J+1],T-J);
        const auto Fixed=Now.InverseTransformPosition(Old.TransformPosition(Q)+Lift*Smooth((T-24.)/15.));
        Chain[L]=FMath::Lerp(Q,Fixed,Smooth((T-1.)/24.));
        if ((Chain[L]-Chain[L-1]).Size()>P.Limits[I]) return false;
    }
    auto& Foot=B.Foot(K);
    Foot=FAnchor{};
    const auto Axis=(Chain.Last()-Chain.Last(1)).GetSafeNormal(1.e-20);
    B.Last[I]=(FQuat::FindBetweenNormals(A.Last[I].GetAxisZ(),Axis)*A.Last[I]).GetNormalized();
    Foot.Rotation=Now.GetRotation()*B.Last[I];
    Foot.Point=Now.TransformPosition(Chain.Last());
    Foot.Normal=From.Normal;
    if (U<.2 && From.Grip>0.) { Foot.Grip=From.Grip; Foot.Offset=-From.Normal*.8; }
    Foot.Angles=FreeAngles(From.Angles*(1.-Smooth((U-.15)/.3)));
    return true;
}

enum class ECatch { Both, Inner, Outer, Lateral, None };

static bool Swing(FPlan& P,ECatch Mode)
{
    auto Base=P.Route[0];
    const int Count=Holds(Base);
    if (!Count || !(LegForceRate.GetValueOnGameThread()>0.)) return false;
    Begin(P);
    P.Suspension.Reset();
    const auto At=Pivot(Base,P.Dynamics.Center);
    Edge::FPlanner Rig(P,true);
    int Anchor=0;
    while (!Base.Loaded(Anchor)) ++Anchor;
    const bool Sheet=Rim(Rig,Base,Count>2 ? Base.Foot(Anchor).Point : At);
    FHook Hooks[8];
    int Catch=0;
    FState State=P.Dynamics;
    FForces Loads=P.Effort;
    for (int K=0;K<Base.Count();++K)
    {
        if (!Base.Loaded(K))
        {
            Base.Missing|=1<<K;
            if (Count<=4 && Sheet && Mode!=ECatch::None &&
                Hooks[K].Find(Rig,Base,K,Mode!=ECatch::Outer,Mode!=ECatch::Inner,Mode==ECatch::Lateral)) Catch|=1<<K;
            Loads.Feet[K]=FVector::ZeroVector;
            Loads.Limits[K]=0.;
        }
    }
    if (!Catch && Mode!=ECatch::None) return false;
    Loads.Total=Loads.Field.Applied;
    for (int K=0;K<Base.Count();++K)
        if (Base.Loaded(K))
            Loads.Total.Add(((P.Roots[FSample::Slot(K)]*Base.Body).GetLocation()-State.Center)*.01,Loads.Feet[K]);
    P.Effort=Loads;
    P.Suspension.Add(Loads);
    FSweepBatch Batch;
    const int Contact=Catch ? 72 : 0;
    const int Horizon=!Catch && Count<=2 && Sheet ? 12 : 48;
    for (int J=1;J<=Contact+Horizon;++J)
    {
        const double Dt=J<=Contact ? .06/Contact : 1./240.;
        auto Next=Pull(P,P.Route.Last(),State,Loads,At,Dt);
        // Даже на неподвижном захвате точка приложения силы движется с
        // корпусом. Согласовать момент в конце шага с поворотом гнёзд.
        FState End;
        for (int Pass=0;Pass<5;++Pass)
        {
            End=State;
            End.AdvanceRamp(Loads.Total,Next.Total,Dt);
            const auto Rotation=End.Orientation*State.Orientation.Inverse();
            auto Moment=Next.Field.Applied.Torque;
            for (int K=0;K<Base.Count();++K)
            {
                const auto Arm=(P.Roots[FSample::Slot(K)]*P.Route.Last().Body).GetLocation()-State.Center;
                Moment+=Rotation.RotateVector(Arm*.01)^Next.Feet[K];
            }
            if (Next.Total.Torque.Equals(Moment,1.e-9)) break;
            Next.Total.Torque=Moment;
        }
        auto& S=Append(P,Base,End,Dt);
        S.Arrest=true;
        bool Fits=true;
        for (int K=0;K<S.Count();++K)
        {
            const int I=FSample::Slot(K);
            if (S.Loaded(K)) continue;
            if (!(Catch&(1<<K)) && !P.Route[0].Points[I].Last().IsZero())
            {
                const double T=J<=Contact ? .06*J/Contact : (Catch ? .06 : 0.)+(J-Contact)/240.;
                const auto& Start=P.Route[0];
                const bool Around=Sheet && ((Start.Foot(K).Head()-Rig.Far)|Rig.N)<-3. &&
                    !Start.Foot(K).Tripod && (Start.Foot(K).Normal|Rig.N)<-.9;
                const bool Safe=Around && T<.12 ? Retract(P,Start,S,K,T/.12) :
                    Withdraw(P,Start,S,K,FMath::Min(1.,T/(Around ? .12 : .15)));
                if (!Safe) { Fits=false; break; }
                continue;
            }
            const auto Frame=P.Roots[I]*S.Body;
            auto& Hand=S.Foot(K);
            Hand.Tripod=false;
            Hand.Rotation=Frame.GetRotation()*S.Last[I];
            Hand.Point+=Frame.TransformPosition(S.Points[I].Last())-Hand.Head();
        }
        const FSample Free=S;
        auto Check=[&]()
        {
            for (int K=0;K<S.Count();++K)
                if ((Catch&(1<<K)) && J<=Contact && !Hooks[K].Reach(Rig,Base,S,K,double(J)/Contact))
                    return Batch.Block(TEXT("вылет перехвата"),FSample::Slot(K));
            return P.Clear(P.Route[J-1],S,Batch,true);
        };
        if (!Fits) return false;
        Fits=Fit(P,P.Route[J-1],S,Sheet ? &Rig : nullptr) && Check();
        if (!Fits)
        {
            S=Free;
            Fits=Arrest::Fit(P,Base,S) && Check();
        }
        if (!Fits && Sheet)
        {
            S=Free;
            Fits=true;
            for (int K=0;K<S.Count();++K)
                if (S.Loaded(K) && !Rig.Shape(S,K,Base,1.)) Fits=false;
            Fits=Fits && Check();
        }
        P.Suspension.Add(Next);
        if (!Fits || !P.Integrate(J,State,Loads))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Swing limit %d sheet %d catch %x fit %d slot %d %s pos %s speed %s spin %s"),
                J,Sheet,Catch,Fits,Batch.Slot,Batch.Obstruction ? Batch.Obstruction : TEXT("force/length"),
                *State.Center.ToString(),*State.Velocity.ToString(),*State.Omega.ToString());
            if (J<=Contact) return false;
            P.Route.Pop();
            P.Suspension.Pop();
            P.RatesOfBody.Pop();
            break;
        }
        if (J==Contact) Base=S;
    }
    if (P.Route.Num()<2) return false;
    P.TimedThrough=P.Checked=P.Route.Num()-1;
    P.TimedForceRate=LegForceRate.GetValueOnGameThread();
    P.End=P.Route.Last().Body;
    return true;
}
}
