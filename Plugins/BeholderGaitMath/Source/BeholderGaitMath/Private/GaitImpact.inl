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
};

static bool SeatStops(const FPlan& P,const FSample& A,const GaitDynamics::FState& State,
    TArrayView<FBeholderInertialHand> Hands,uint8 Seated,double Dt,double* FreeTime,
    TArray<FSeatStop,TInlineAllocator<4>>& Stops)
{
    using namespace GaitDynamics;
    double First=Dt;
    for (int K=0;K<A.Count();++K)
    {
        const auto& H=Hands[K];
        if (H.Anchored || (Seated&(1<<K))) continue;
        const FVector Ray=H.Position-H.Socket;
        const double Length=Ray.Size();
        if (Length<H.Reach-1.e-6) continue;
        const int I=FSample::Slot(K);
        const double Scale=(P.Roots[I]*A.Body).GetScale3D().X;
        const FVector Arm=(H.Position-State.Center)*.01;
        const FVector Speed=(H.Velocity-State.Velocity)*.01-(State.Omega^Arm);
        for (int L=0;L<8;++L)
        {
            if (!(Seated&(1<<L))) continue;
            const FVector ToEye=Hands[L].Position-H.Socket;
            const double U=(ToEye|Ray)/Ray.SizeSquared();
            if (U<=0. || U>=1.) continue;
            const FVector Offset=Ray*U-ToEye;
            const double At=FMath::FloorToDouble(U*(A.Points[I].Num()-1))*P.Limits[I];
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
    TArrayView<FBeholderInertialHand> Hands,uint8 Seated,GaitDynamics::FForces& Out,double* FreeTime)
{
    using namespace GaitDynamics;
    FImpactPlanes Planes;
    TArray<FSeatStop,TInlineAllocator<4>> Stops;
    if (Seated && P.Coasting && A.Falling && !SeatStops(P,A,State,Hands,Seated,Dt,FreeTime,Stops)) return false;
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
            const double Approach=(State.Omega|Stop.Lever)+.01*((State.Velocity-V)|Stop.Normal);
            const double Delta=FMath::Max(-Stop.Impulse,Approach/Stop.Inverse);
            Stop.Impulse+=Delta;
            V+=Stop.Normal*(100.*Delta/HeadMass);
            State.Velocity-=Stop.Normal*(100.*Delta/BodyMass);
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
        ConstrainHands(Hands,State.Center,State.Velocity,State.Omega,Dt,Seated);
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
        Out.Hands.Seat[Stop.Hand]-=Stop.Normal*(Stop.Impulse/Dt);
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
