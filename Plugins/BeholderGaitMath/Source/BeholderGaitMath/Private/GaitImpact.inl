// Несколько нормалей могут сработать в одном подшаге. Накопленный
// нормальный импульс каждой плоскости односторонний. Касательное трение
// оболочки применяется только на неподвижном горизонтальном полу.
// Удар сам по себе не создаёт захвата.
struct FImpactPlane
{
    int Hand;
    UPrimitiveComponent* Surface;
    FVector Point,Normal;
    double Speed,Lead,Impulse=0.;
    FVector Shear=FVector::ZeroVector,Drag=FVector::ZeroVector;
};
using FImpactPlanes=TArray<FImpactPlane,TInlineAllocator<8>>;

// Сорванную с потолка лапу прежняя тяга может за доли секунды вытянуть
// до упора мимо втянутого глаза. У прямой натянутой цепи точка на доле
// u хорды имеет u скорости кисти в системе шара. Импульс J на эту точку
// эквивалентен u*J на кисть и противоположному импульсу с тем же плечом
// на шар. Нет ни внешней опоры, ни трения, ни коррекции координат.
struct FSeatStop
{
    int Hand;
    FVector Normal,Lever;
    double Inverse,Impulse=0.;
    int Other=INDEX_NONE;
    double U=1.,V=0.;
};

// Встреча двух распрямляющихся свободных лап. Доли U,V относятся к
// ближайшим точкам самих секций, а не к бесконечным прямым через гнёзда.
// В системе шара скорости точек равны U и V от скоростей кистей. Обратная
// передача того же импульса на шар сохраняет оба суммарных импульса.
static void PeerStops(const FPlan& P,const FSample& A,const GaitDynamics::FState& State,
    TArrayView<FBeholderInertialHand> Hands,uint8 Ignore,double& First,
    TArray<FSeatStop,TInlineAllocator<4>>& Stops)
{
    using namespace GaitDynamics;
    for (int K=0;K<A.Count();++K)
    {
        const auto& H=Hands[K];
        if (H.Anchored || (Ignore&(1<<K))) continue;
        const int I=FSample::Slot(K);
        const auto Root=P.Roots[I]*A.Body;
        const double Scale=Root.GetScale3D().X;
        // После встречи ветви могут скользить друг вдоль друга, пока
        // одна кисть уже возвращается к гнезду. Проверять ещё и этот ход.
        const double Slack=H.Reach-FVector::Dist(H.Position,H.Socket);
        for (int L=K+1;L<A.Count();++L)
        {
            const auto& G=Hands[L];
            if (G.Anchored || (Ignore&(1<<L))) continue;
            const int J=FSample::Slot(L);
            const auto Frame=P.Roots[J]*A.Body;
            const double Size=Frame.GetScale3D().X;
            // Навершия массивны и могут столкнуться даже у двух сложенных
            // дугой лап. Встречный импульс через центры обеих сфер не даёт
            // отдачи шару. Не заменять его контактом тонких последних секций.
            const auto Separation=H.Position-G.Position;
            const auto Axis=Separation.GetSafeNormal();
            const double Margin=Separation.Size()-P.Eyes[I]-P.Eyes[J]-.3;
            const double Approach=(G.Velocity-H.Velocity)|Axis;
            if (Margin>.0025)
            {
                if (Approach*First>Margin) First=Margin/Approach;
            }
            else if (!Axis.IsZero())
                Stops.Add({K,Axis,FVector::ZeroVector,2./HeadMass,0.,L,1.,1.});
            const double Reserve=G.Reach-FVector::Dist(G.Position,G.Socket);
            // Вторая лапа может быть согнута далеко от предела:
            // натянутая всё ещё встречает её фактические секции.
            if (Reserve>P.Limits[J]*Size && Slack>P.Limits[I]*Scale) continue;
            const auto& Left=A.Points[I];
            const auto& Right=A.Points[J];
            const auto Relative=Frame.GetRelativeTransform(Root);
            double Gap=BIG_NUMBER,U=0.,V=0.;
            FVector Offset=FVector::ZeroVector;
            double LeftArc=0.;
            for (int M=1;M<Left.Num();++M)
            {
                const auto D=Left[M]-Left[M-1];
                const auto RadiusA=GaitFilm::ShaftRadius(P.Widths[I],LeftArc)*Scale;
                LeftArc+=D.Size();
                if (D.IsNearlyZero()) continue;
                double RightArc=0.;
                auto X=Relative.TransformPosition(Right[0]);
                for (int N=1;N<Right.Num();++N)
                {
                    const auto Y=Relative.TransformPosition(Right[N]);
                    const auto E=Y-X;
                    const auto RadiusB=GaitFilm::ShaftRadius(P.Widths[J],RightArc)*Size;
                    RightArc+=(Right[N]-Right[N-1]).Size();
                    if (!E.IsNearlyZero() && FVector::DistSquared(Left[M-1],X)<
                        FMath::Square(P.Limits[I]+(P.Limits[J]*Size+RadiusA+RadiusB+8.)/Scale))
                    {
                        FVector C,B;
                        FMath::SegmentDistToSegmentSafe(Left[M-1],Left[M],X,Y,C,B);
                        const double Clearance=(C-B).Size()*Scale-RadiusA-RadiusB-.65;
                        if (Clearance<Gap)
                        {
                            Gap=Clearance;
                            Offset=Root.TransformVector(C-B);
                            U=(M-1.+((C-Left[M-1])|D)/D.SizeSquared())/(Left.Num()-1);
                            V=(N-1.+((B-X)|E)/E.SizeSquared())/(Right.Num()-1);
                        }
                    }
                    X=Y;
                }
            }
            const auto Normal=Offset.GetSafeNormal();
            if (Normal.IsZero() || FMath::Max(U,V)<1.e-6) continue;
            const auto Lever=((H.Position-State.Center)*(.01*U)-(G.Position-State.Center)*(.01*V))^Normal;
            const auto Closing=100.*(State.Omega|Lever)+
                ((State.Velocity*(U-V)-H.Velocity*U+G.Velocity*V)|Normal);
            if (Gap>.0025)
            {
                if (Closing*First>Gap) First=Gap/Closing;
                continue;
            }
            const double Inv=(U*U+V*V)/HeadMass+FMath::Square(U-V)/BodyMass+Lever.SizeSquared()/Inertia;
            Stops.Add({K,Normal,Lever,Inv,0.,L,U,V});
        }
    }
}

static bool SeatStops(const FPlan& P,const FSample& A,const GaitDynamics::FState& State,
    TArrayView<FBeholderInertialHand> Hands,uint8 Seated,double Dt,double* FreeTime,
    TArray<FSeatStop,TInlineAllocator<4>>& Stops,uint8 Guided)
{
    using namespace GaitDynamics;
    double First=Dt;
    for (int K=0;K<A.Count();++K)
    {
        const auto& H=Hands[K];
        if (H.Anchored || ((Seated|Guided)&(1<<K))) continue;
        const FVector Ray=H.Position-H.Socket;
        const double Length=Ray.Size();
        const int I=FSample::Slot(K);
        const auto Frame=P.Roots[I]*A.Body;
        const double Scale=Frame.GetScale3D().X;
        const FVector Arm=(H.Position-State.Center)*.01;
        const FVector Speed=(H.Velocity-State.Velocity)*.01-(State.Omega^Arm);
        // Сорванная кисть может вернуться к шару далеко от своего
        // гнезда. За пределами посадочного канала это внутренний удар:
        // равные противоположные импульсы, свободный ход по касательной.
        auto StopAt=[&](FVector Point,double Bound)
        {
            const auto Offset=H.Position-Point;
            const auto N=Offset.GetSafeNormal();
            if (N.IsZero()) return;
            const double Gap=Offset.Size()-Bound;
            const double Approach=-100.*(N|Speed);
            if (Gap>.0025)
            {
                if (Approach*Dt>Gap) First=FMath::Min(First,Gap/Approach);
                return;
            }
            const auto Lever=Arm^N;
            Stops.Add({K,N,Lever,1./HeadMass+1./BodyMass+Lever.SizeSquared()/Inertia});
        };
        if (Length>2.*P.Eyes[I])
        {
            StopAt(State.Center,P.Radius+P.Eyes[I]+.055);
            for (int L=0;L<8;++L)
            {
                const int Slot=FSample::Slot(L);
                if (Seated&(1<<L)) StopAt(Hands[L].Socket,P.Eyes[I]+P.Eyes[Slot]+.3);
                // Первая ветвь до направляющей на теле также движется
                // вместе с шаром. Учитывать её при встречном ходе кисти.
                if (!(Guided&(1<<L))) continue;
                const auto Root=P.Roots[Slot]*A.Body;
                const auto X=FMath::ClosestPointOnSegment(H.Position,Root.GetLocation(),Hands[L].Socket);
                const double Arc=FMath::Max(0.,Root.InverseTransformPosition(X).Size()-P.Limits[Slot]);
                StopAt(X,P.Eyes[I]+GaitFilm::ShaftRadius(P.Widths[Slot],Arc)*Root.GetScale3D().X+.45);
            }
        }
        const bool Slack=Length<H.Reach-1.e-6;
        // В конце распрямления контакт с соседним глазом может наступить
        // раньше предела длины. Для последней секции запаса используем
        // фактическую ломаную, а не прямую сквозь глаз. Продольного
        // импульса здесь нет: его по-прежнему считает только ConstrainHands.
        if (Slack && Length<H.Reach-P.Limits[I]*Scale) continue;
        for (int L=0;L<8;++L)
        {
            // При распрямлении соседней опорной лапы её основание движется
            // с шаром, а конец ветви остаётся на захвате. Используем долю
            // пути до ближайшей точки для скорости и обратного импульса.
            if (Hands[L].Anchored && K!=L && !Slack)
            {
                const int Slot=FSample::Slot(L);
                const auto Root=P.Roots[Slot]*A.Body;
                const auto& Links=A.Points[Slot];
                double Arc=0.,Best=BIG_NUMBER;
                FVector Offset=FVector::ZeroVector;
                double At=0.,Held=0.;
                for (int J=1;J<Links.Num() && Arc<8.*P.Limits[Slot];++J)
                {
                    const auto X=Root.TransformPosition(Links[J-1]),Y=Root.TransformPosition(Links[J]);
                    FVector U,V;
                    FMath::SegmentDistToSegmentSafe(H.Socket,H.Position,X,Y,U,V);
                    const double T=((U-H.Socket)|Ray)/Ray.SizeSquared();
                    const double Bound=GaitFilm::ShaftRadius(P.Widths[Slot],Arc)*Root.GetScale3D().X+
                        GaitFilm::ShaftRadius(P.Widths[I],FMath::Max(0.,T*Length/Scale-P.Limits[I]))*Scale+.6;
                    const double Gap=FVector::Dist(U,V)-Bound;
                    if (T>0. && Gap<Best)
                    {
                        Best=Gap;
                        At=T;
                        Offset=U-V;
                        const double Span=Hands[L].Reach/Root.GetScale3D().X;
                        Held=P.SwingRecovery() && !(A.Guided&(1<<L)) ?
                            FMath::Clamp((Arc+FVector::Dist(X,V)/Root.GetScale3D().X)/Span,0.,1.) : 0.;
                    }
                    Arc+=(Links[J]-Links[J-1]).Size();
                }
                if (At<=0.) continue;
                const auto N=Offset.GetSafeNormal();
                const auto Lever=(Arm*At-(Hands[L].Position-State.Center)*(.01*Held))^N;
                const double Approach=100.*(State.Omega|Lever)+
                    ((State.Velocity*(At-Held)-H.Velocity*At)|N);
                if (Best>.0025)
                {
                    if (Approach*Dt>Best) First=FMath::Min(First,Best/Approach);
                    continue;
                }
                const double Inv=At*At/HeadMass+FMath::Square(At-Held)/BodyMass+Lever.SizeSquared()/Inertia;
                Stops.Add({K,N,Lever,Inv,0.,L,At,Held});
            }
            if (!(Seated&(1<<L))) continue;
            const FVector ToEye=Hands[L].Position-H.Socket;
            double U=(ToEye|Ray)/Ray.SizeSquared();
            if (U<=0. || U>=1.) continue;
            FVector Offset=Ray*U-ToEye;
            double At=FMath::FloorToDouble(U*(A.Points[I].Num()-1))*P.Limits[I];
            if (Slack)
            {
                const auto& Chain=A.Points[I];
                double Arc=0.,Nearest=BIG_NUMBER;
                for (int J=1;J<Chain.Num();++J)
                {
                    const auto Segment=Chain[J]-Chain[J-1];
                    const double Size=Segment.Size();
                    if (Size<1.e-8) continue;
                    const auto From=Frame.TransformVector(Chain[J-1])-ToEye;
                    const auto Link=Frame.TransformVector(Segment);
                    const double T=FMath::Clamp(-(From|Link)/Link.SizeSquared(),0.,1.);
                    const auto Delta=From+T*Link;
                    const double Gap=Delta.Size()-GaitFilm::ShaftRadius(P.Widths[I],Arc)*Scale;
                    if (Gap<Nearest)
                    {
                        Nearest=Gap;
                        Offset=Delta;
                        At=Arc;
                        U=(J-1.+T)/(Chain.Num()-1);
                    }
                    Arc+=Size;
                }
                if (U<=0. || U>=1.) continue;
            }
            const double RadiusHere=GaitFilm::ShaftRadius(P.Widths[I],At)*Scale+P.Eyes[FSample::Slot(L)];
            // Общий запас двух капсул 1 мм и 2 мм для проверки их
            // движения между соседними отсчётами.
            const double Gap=Offset.Size()-RadiusHere-.3;
            const auto N=Offset.GetSafeNormal();
            if (N.IsZero()) return false;
            const double Approach=-100.*U*(N|Speed);
            if (Gap>.0025)
            {
                if (Approach*Dt>Gap) First=FMath::Min(First,Gap/Approach);
                continue;
            }
            const auto Lever=Arm^N;
            Stops.Add({K,N,Lever,1./HeadMass+1./BodyMass+Lever.SizeSquared()/Inertia});
        }
    }
    if (P.SwingRecovery()) PeerStops(P,A,State,Hands,Seated|Guided,First,Stops);
    if (First>=Dt) return true;
    if (FreeTime) *FreeTime=First;
    return false;
}

static void FindImpacts(const FPlan& P,const FSample& A,int K,FVector X,double Dt,
    FVector V,FImpactPlanes& Planes)
{
    auto* World=P.Host->GetWorld();
    const bool Ball=K==INDEX_NONE;
    const auto Delta=V*Dt;
    if (Delta.IsNearlyZero(1.e-9)) return;
    auto Add=[&](const FHitResult& Hit)
    {
        auto* Component=Hit.GetComponent();
        if (!Component || !Hit.bBlockingHit || Hit.Normal.IsNearlyZero()) return;
        const FVector Normal=Hit.Normal;
        const double Speed=Component->GetComponentVelocity()|Normal;
        if (Speed-(V|Normal)<=1.e-8) return;
        // Сначала пройти свободную часть интервала. Иначе при 4 м/с
        // удар в конце кванта останавливает шар за 1,6 см до поверхности.
        const double Lead=Hit.Time*Dt;
        for (auto& Plane:Planes)
            if (Plane.Hand==K && Plane.Surface==Component && Plane.Normal.Equals(Normal,1.e-7))
            {
                if (Plane.Lead>Lead) { Plane.Lead=Lead; Plane.Point=Hit.ImpactPoint; }
                return;
            }
        Planes.Add({K,Component,Hit.ImpactPoint,Normal,Speed,Lead});
    };
    if (Ball || K>=A.Count() || A.Points[FSample::Slot(K)].Last().IsZero())
    {
        const int I=Ball ? 0 : FSample::Slot(K);
        TArray<FHitResult> Hits;
        World->SweepMultiByObjectType(Hits,X,X+Delta,FQuat::Identity,P.Filters[I],
            FCollisionShape::MakeSphere((Ball ? P.Radius : P.Eyes[I])+.055),P.BoundsQuery);
        for (const auto& Hit:Hits) Add(Hit);
        if (Ball || K>=A.Count()) return;
    }
    FHitResult Hit;
    const double Size=P.LidScale*GaitClaws::LidRadius+GaitClaws::Clearance+.005;
    if (World->SweepSingleByChannel(Hit,X,X+Delta,FQuat::Identity,ECC_Visibility,
        FCollisionShape::MakeSphere(Size),P.ContactQuery)) Add(Hit);
    const auto& Foot=A.Foot(K);
    for (int I=0;I<3;++I)
    {
        const auto Tip=X+Foot.Rotation.RotateVector(GaitClaws::Tip(I,Foot.Angles[I],P.LidScale))+
            Foot.Normal*(Foot.Grip>0. ? .81 : .01);
        if (World->LineTraceSingleByChannel(Hit,Tip,Tip+Delta,ECC_Visibility,P.ContactQuery)) Add(Hit);
    }
}

static bool SolveImpacts(const FPlan& P,const FSample& A,double Dt,GaitDynamics::FState& State,
    TArrayView<FBeholderInertialHand> Hands,uint8 Seated,GaitDynamics::FForces& Out,double* FreeTime,
    GaitDynamics::FTetherGuide* Guides,double* Applied,uint8 Guided)
{
    using namespace GaitDynamics;
    FImpactPlanes Planes;
    TArray<FSeatStop,TInlineAllocator<4>> Stops;
    if ((P.Coasting || !P.Suspension.IsEmpty()) &&
        !SeatStops(P,A,State,Hands,Seated,Dt,FreeTime,Stops,Guided)) return false;
    auto Sweep=[&]()
    {
        FindImpacts(P,A,INDEX_NONE,State.Center,Dt,State.Velocity,Planes);
        for (int K=0;K<8;++K)
            if (!Hands[K].Anchored && (P.Emergency || !(Seated&(1<<K))))
                FindImpacts(P,A,K,Hands[K].Position,Dt,Hands[K].Velocity,Planes);
    };
    Sweep();
    if (Planes.IsEmpty() && Stops.IsEmpty()) return true;
    auto Split=[&]()
    {
        double First=BIG_NUMBER;
        for (const auto& Plane:Planes)
        {
            const auto& V=Plane.Hand==INDEX_NONE ? State.Velocity : Hands[Plane.Hand].Velocity;
            // Оставляем 50 мкм между запросом и обязательным зазором Clear.
            // На наклонной грани повторный короткий sweep может дать
            // другую долю прохода. В пределах 25 мкм решаем грани вместе.
            if (Plane.Lead*(Plane.Speed-(V|Plane.Normal))<=.0025) continue;
            First=FMath::Min(First,Plane.Lead);
        }
        if (First>Dt || First<=1.e-8) return false;
        if (FreeTime) *FreeTime=First*.99999;
        return true;
    };
    if (Split()) return false;
    // Контакт оболочки с неподвижным полом: тот же предел трения и
    // сопротивления качению, что на дорожке. После нормального удара
    // импульс защёлок также меняет вращение. В каждой итерации заново
    // ограничиваем СУММУ поправок по фактическому прижиму.
    const double Friction=FMath::Max(0.,double(RollGrip.GetValueOnGameThread()));
    const FVector Arm=-FVector::UpVector*Radius;
    // Гнёзда и натянутые лапы передают удар другим телам. Решать вместе
    // до переноса; после поворота скорости проверить и новое направление.
    for (int Pass=0;;++Pass)
    {
        double Worst=0.;
        for (auto& Stop:Stops)
        {
            auto& V=Hands[Stop.Hand].Velocity;
            const auto Relative=(State.Velocity-V)*Stop.U-(Stop.Other<0 ? FVector::ZeroVector :
                (State.Velocity-Hands[Stop.Other].Velocity)*Stop.V);
            const double Approach=(State.Omega|Stop.Lever)+.01*(Relative|Stop.Normal);
            const double Delta=FMath::Max(-Stop.Impulse,Approach/Stop.Inverse);
            Stop.Impulse+=Delta;
            V+=Stop.Normal*(100.*Delta*Stop.U/HeadMass);
            if (Stop.Other>=0)
            {
                auto& Other=Hands[Stop.Other];
                if (Other.Anchored) Other.SupportImpulse+=Stop.Normal*(Delta*Stop.V);
                else Other.Velocity-=Stop.Normal*(100.*Delta*Stop.V/HeadMass);
            }
            State.Velocity-=Stop.Normal*(100.*Delta*(Stop.U-Stop.V)/BodyMass);
            State.Omega-=Stop.Lever*(Delta/Inertia);
            Worst=FMath::Max(Worst,FMath::Abs(100.*Delta/HeadMass));
        }
        for (auto& Plane:Planes)
        {
            const bool Ball=Plane.Hand==INDEX_NONE;
            auto& V=Ball ? State.Velocity : Hands[Plane.Hand].Velocity;
            const double M=Ball ? BodyMass : HeadMass;
            const double Approach=Plane.Speed-(V|Plane.Normal);
            const double Delta=FMath::Max(-Plane.Impulse,.01*M*Approach);
            Plane.Impulse+=Delta;
            V+=Plane.Normal*(100.*Delta/M);
            Worst=FMath::Max(Worst,FMath::Abs(100.*Delta/M));
            if (Ball && P.Coasting && A.Falling && Plane.Normal.Equals(FVector::UpVector,1.e-7) &&
                Plane.Surface->GetComponentVelocity().IsNearlyZero(1.e-7))
            {
                const auto Slip=FVector::VectorPlaneProject(V*.01+(State.Omega^Arm),Plane.Normal);
                constexpr double Inv=1./BodyMass+Radius*Radius/Inertia;
                const auto Shear=(Plane.Shear-Slip/Inv).GetClampedToMaxSize(Friction*Plane.Impulse);
                const auto Change=Shear-Plane.Shear;
                Plane.Shear=Shear;
                V+=Change*(100./BodyMass);
                State.Omega+=(Arm^Change)/Inertia;
                auto Drag=FVector::VectorPlaneProject(Plane.Drag-State.Omega*Inertia,Plane.Normal)
                    .GetClampedToMaxSize(GaitRoll::FSurface::Resistance*Radius*Plane.Impulse);
                const double Twist=.025*Plane.Impulse*Inertia/(Mass*Radius);
                Drag.Z=FMath::Clamp(Plane.Drag.Z-State.Omega.Z*Inertia,-Twist,Twist);
                const auto Couple=Drag-Plane.Drag;
                Plane.Drag=Drag;
                State.Omega+=Couple/Inertia;
                Worst=FMath::Max3(Worst,Change.Size()*(100./BodyMass),Couple.Size()*(100.*Radius/Inertia));
            }
        }
        // У близких нормалей часть поправки возвращается через соседнюю
        // плоскость. Для одиночной грани число проходов не увеличивается.
        ConstrainHands(Hands,State.Center,State.Velocity,State.Omega,Dt,Seated,Guides,Applied);
        if (Worst<=1.e-8)
        {
            const int Count=Planes.Num();
            Sweep();
            if (Count==Planes.Num()) break;
            if (Split()) return false;
        }
        if (Pass>=(Planes.Num()+Stops.Num()>1 ? 255 : 63))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Contact iteration limit residual %.10f"),Worst);
            return false;
        }
    }
    for (const auto& Stop:Stops)
    {
        Out.Hands.Seat[Stop.Hand]-=Stop.Normal*(Stop.Impulse*Stop.U/Dt);
        if (Stop.Other>=0 && !Hands[Stop.Other].Anchored)
            Out.Hands.Seat[Stop.Other]+=Stop.Normal*(Stop.Impulse*Stop.V/Dt);
    }
    for (const auto& Plane:Planes)
    {
        if (Plane.Impulse<=0.) continue;
        FPatch Patch;
        Patch.Component=Plane.Surface;
        const FVector Force=(Plane.Normal*Plane.Impulse+Plane.Shear)/Dt;
        if (Force.Size()>SurfaceStrength(P,Patch)) return false;
        Out.Impacts.Add({Plane.Surface,Plane.Point,Force});
        if (Plane.Hand==INDEX_NONE)
        {
            Out.Contact.Force+=Force;
            Out.Contact.Torque+=((Arm^Plane.Shear)+Plane.Drag)/Dt;
        }
        else Out.Hands.Contact[Plane.Hand]+=Force;
    }
    return true;
}
