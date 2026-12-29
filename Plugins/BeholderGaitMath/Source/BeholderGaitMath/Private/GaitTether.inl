// Расчёт только в игровом потоке. Не считать произвольный AABB мира
// твёрдым параллелепипедом: нужна сама простая форма столкновения.
namespace Tether
{
using namespace GaitDynamics;

// Если распрямляющаяся лапа ложится на втянутый глаз, обе точки до
// изгиба принадлежат одному твёрдому телу. Первая ветвь постоянна; для
// решателя остаётся вторая, с плечом до изгиба. Суммарный внутренний
// импульс и его момент при этом точно взаимно уничтожаются.
struct FSeatGuides
{
    uint8 Mask=0;
    FVector Local[8];

    void Find(const FPlan& P,const FSample& A,TArrayView<FBeholderInertialHand> Hands,uint8 Seated)
    {
        for (int K=0;K<A.Count();++K)
        {
            auto& H=Hands[K];
            if (H.Anchored || (Seated&(1<<K))) continue;
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*A.Body;
            const auto Ray=H.Position-H.Socket;
            const double Scale=Frame.GetScale3D().X,Link=P.Limits[I]*Scale;
            if (Ray.Size()<H.Reach-4.*Link) continue;
            for (int L=0;L<8;++L)
            {
                if (!(Seated&(1<<L))) continue;
                const auto Eye=Hands[L].Position;
                const double U=((Eye-H.Socket)|Ray)/Ray.SizeSquared();
                if (U<=0. || U>=1.) continue;
                const auto Offset=H.Socket+U*Ray-Eye;
                const double Gap=P.Eyes[FSample::Slot(L)]+
                    GaitFilm::ShaftRadius(P.Widths[I],FMath::Max(0.,U*Ray.Size()-2.*Link)/Scale)*Scale;
                if (Offset.Size()>=Gap+.85) continue;
                // Выбирать сторону по фактической цепи, в том числе когда
                // хорда уже пересекла центр. Не переставлять лапу сквозь глаз.
                const auto& Seed=A.Points[I];
                FVector Radial=FVector::ZeroVector;
                double Best=BIG_NUMBER;
                for (int J=1;J<Seed.Num();++J)
                {
                    const auto X=FMath::ClosestPointOnSegment(Eye,Frame.TransformPosition(Seed[J-1]),
                        Frame.TransformPosition(Seed[J]));
                    if ((X-Eye).SizeSquared()>=Best) continue;
                    Radial=X-Eye;
                    Best=Radial.SizeSquared();
                }
                const auto N=FVector::VectorPlaneProject(Radial,Ray.GetSafeNormal()).GetSafeNormal();
                if (N.IsZero()) continue;
                const auto Pivot=Eye+N*(Gap+.85);
                const double R=(Pivot-H.Socket).Size();
                if (R+(H.Position-Pivot).Size()>H.Reach+1.e-7) continue;
                Local[K]=Frame.InverseTransformPosition(Pivot);
                H.Socket=Pivot;
                H.Reach-=R;
                Mask|=1<<K;
                break;
            }
        }
    }
};

static bool Shape(const FPlan& P,FSample& B,int K,const FBeholderInertialHand& H,FVector Point,
    const FVector* Last=nullptr)
{
    const int I=FSample::Slot(K);
    const auto Frame=P.Roots[I]*B.Body;
    const auto Start=Frame.GetLocation();
    const FVector End=H.Anchored && !P.SwingRecovery() ? H.Position-B.Foot(K).Rotation.GetAxisZ()*
        (P.Limits[I]*Frame.GetScale3D().X-1.e-9) : H.Position;
    const auto Outer=Last ? *Last : Point;
    const double First=(Point-Start).Size(),Side=(Outer-Point).Size(),Distance=First+Side+(End-Outer).Size();
    const auto In=(Point-Start).GetSafeNormal(),Exit=(End-Outer).GetSafeNormal();
    auto& Chain=B.Points[I];
    const int Count=Chain.Num()-1-int(H.Anchored);
    // Если есть запас длины, поместить шарнир точно на ребро, иначе
    // хорда между двумя соседними узлами срежет угол широкой коробки.
    const double Link=P.Limits[I]*Frame.GetScale3D().X;
    const double Scale=Count/FMath::Max(1.e-8,Distance);
    const int Split=FMath::Clamp(FMath::RoundToInt(Scale*First),1,Count-1-int(Side>0.));
    const int Far=Side>0. ? FMath::Clamp(FMath::RoundToInt(Scale*(First+Side)),Split+1,Count-1) : Split;
    const bool Corner=First<Split*Link && (!Side || Side<(Far-Split)*Link) && Distance-First-Side<(Count-Far)*Link;
    for (int J=1;J<=Count;++J)
    {
        const double X=!Corner ? Distance*J/Count : J<=Split ? First*J/Split :
            J<=Far ? First+Side*(J-Split)/(Far-Split) : First+Side+(Distance-First-Side)*(J-Far)/(Count-Far);
        const auto At=J==Count ? End : X<First ? Start+In*X : X<First+Side ?
            FMath::Lerp(Point,Outer,(X-First)/Side) : Outer+Exit*(X-First-Side);
        Chain[J]=Frame.InverseTransformPosition(At);
        if ((Chain[J]-Chain[J-1]).Size()>P.Limits[I]) return false;
    }
    if (H.Anchored)
    {
        Chain.Last()=Frame.InverseTransformPosition(B.Foot(K).Head());
        if ((Chain.Last()-Chain[Count]).Size()>P.Limits[I]) return false;
    }
    B.Guided|=1<<K;
    if (!H.Anchored)
    {
        auto& Rotation=B.Foot(K).Rotation;
        Rotation=(FQuat::FindBetweenNormals(Rotation.GetAxisZ(),Exit)*Rotation).GetNormalized();
    }
    B.Last[I]=(Frame.GetRotation().Inverse()*B.Foot(K).Rotation).GetNormalized();
    return true;
}

static bool Box(UPrimitiveComponent* C,FTransform& Frame,FVector& Half)
{
    if (!IsValid(C) || C->IsSimulatingPhysics() || !C->GetComponentVelocity().IsNearlyZero(1.e-6) ||
        C->ComponentHasTag("BeholderCarrier") || C->ComponentHasTag("BeholderPushable")) return false;
    Frame=C->GetComponentTransform();
    if (const auto* Component=Cast<UBoxComponent>(C)) Half=Component->GetScaledBoxExtent();
    else
    {
        if (!C->IsA<UStaticMeshComponent>()) return false;
        const auto* Body=C->GetBodySetup();
        if (!Body || Body->GetCollisionTraceFlag()==CTF_UseComplexAsSimple ||
            Body->AggGeom.BoxElems.Num()!=1 || Body->AggGeom.GetElementCount()!=1) return false;
        const auto& Shape=Body->AggGeom.BoxElems[0];
        if (!Shape.Rotation.IsNearlyZero()) return false;
        Frame.SetLocation(Frame.TransformPosition(Shape.Center));
        Half=Frame.GetScale3D().GetAbs()*FVector(Shape.X,Shape.Y,Shape.Z)*.5;
    }
    Frame.SetScale3D(FVector::OneVector);
    return Half.GetMin()>0.;
}

struct FGuides
{
    FTetherGuide Path[8];
    UPrimitiveComponent* Surface[8]{};
    double Applied[8]{};
    uint8 Mask=0;

    // Проверить обе соседние грани. Смещение виртуального ребра — радиус
    // секции с запасом для охватывающей капсулы. Точку в продольном
    // направлении пересчитывает решатель после каждой поправки скорости.
    void Find(const FPlan& P,const FSample& S,int K,const FBeholderInertialHand& H,FVector End)
    {
        const int I=FSample::Slot(K);
        const auto Socket=P.Roots[I]*S.Body;
        const double Scale=Socket.GetScale3D().X;
        const double Link=P.Limits[I]*Scale;
        const bool Previous=(S.Guided&(1<<K))!=0;
        // Если даже длина уже проложенной цепи с учётом перемещения
        // гнезда меньше предела, продольного импульса быть не может.
        // При падении край опорной плиты может встретить середину
        // цепи раньше натяжения. Её форму проверяем и при запасе длины.
        if (!Previous && !P.Emergency && !P.Coasting && P.Suspension.IsEmpty())
        {
            double Length=(H.Socket-End).Size()+Link;
            const auto& Points=S.Points[I];
            for (int J=1;J<Points.Num();++J) Length+=(Points[J]-Points[J-1]).Size()*Scale;
            if (Length<H.Reach) return;
        }
        FHitResult Hit;
        auto* World=P.Host->GetWorld();
        const auto Probe=FCollisionShape::MakeSphere(P.Tubes[I]+.35);
        // В прямом расчёте InertiaStep уже передал основание кисти
        // и доступный вылет остальных секций, в том числе при огибании.
        const auto Wrist=P.SwingRecovery() ? FVector::ZeroVector : S.Foot(K).Rotation.GetAxisZ()*(Link-1.e-9);
        const auto Tip=H.Position-Wrist;
        if (!World->SweepSingleByChannel(Hit,H.Socket,Tip,FQuat::Identity,ECC_Visibility,Probe,P.ContactQuery) &&
            !World->SweepSingleByChannel(Hit,End,Tip,FQuat::Identity,ECC_Visibility,Probe,P.ContactQuery)) return;
        FTransform Frame;
        FVector Half;
        auto* C=Hit.GetComponent();
        if (!Box(C,Frame,Half)) return;
        const FVector A=Frame.InverseTransformPosition(H.Socket),B=Frame.InverseTransformPosition(Tip);
        double Best=BIG_NUMBER;
        for (int X=0;X<3;++X)
        for (int Y=0;Y<3;++Y)
        {
            if (X==Y || FMath::Abs(B[Y])<=Half[Y]) continue;
            if (FMath::Abs(A[X])<=Half[X] && A[Y]*FMath::Sign(B[Y])>=-Half[Y]) continue;
            const int Z=3-X-Y;
            FVector U=FVector::ZeroVector,V=FVector::ZeroVector;
            U[X]=FMath::Sign(A[X]);
            V[Y]=FMath::Sign(B[Y]);
            FTetherGuide G;
            G.Wrist=Wrist;
            G.Near=Frame.TransformVector(U);
            G.Far=Frame.TransformVector(V);
            G.Axis=G.Near^G.Far;
            const FVector Edge=Frame.TransformPosition((U+V)*Half);
            const double Arc=FVector::VectorPlaneProject(H.Socket-Edge,G.Axis).Size();
            const double Tube=Scale*GaitFilm::ShaftRadius(P.Widths[I],FMath::Max(0.,Arc-2.*Link)/Scale);
            // При полном натяжении шарнир может оказаться посередине
            // секции. У прямого угла хорда срезает до четверти длины
            // по каждой нормали, капсула должна пройти и на этом участке.
            const auto Bend=Edge+(G.Near+G.Far)*(Tube+.35);
            const double Cosine=(Bend-H.Socket).GetSafeNormal()|(Tip-Bend).GetSafeNormal();
            const double Pad=Cosine>.85 ? Tube+.35 :
                FMath::Max(Tube+.35,(Tube+.15)*UE_DOUBLE_INV_SQRT_2+.25*Link);
            G.Edge=Edge+(G.Near+G.Far)*Pad;
            G.Depth=2.*(Half[Y]+Pad);
            G.HalfSpan=Half[Z]-Pad;
            if (G.HalfSpan<=0.) continue;
            FVector Point,Outer;
            double Length=G.Path(H.Socket,H.Position,Point,&Outer);
            if (!Length) Length=G.Path(End,H.Position,Point,&Outer);
            if (!Length || Length>=Best || Length>H.Reach+(H.Socket-End).Size()+1.e-6) continue;
            // У торца плиты может быть и третья ветвь между кромками.
            if (World->LineTraceTestByChannel(H.Socket,Point,ECC_Visibility,P.ContactQuery) ||
                (Outer!=Point && World->LineTraceTestByChannel(Point,Outer,ECC_Visibility,P.ContactQuery)) ||
                World->LineTraceTestByChannel(Outer,Tip,ECC_Visibility,P.ContactQuery)) continue;
            Best=Length;
            Path[K]=G;
            Surface[K]=C;
            Mask|=1<<K;
        }
    }

    bool Fit(const FPlan& P,FSample& B,int K,const FBeholderInertialHand& H,double Dt,FForces& Out) const
    {
        const auto& G=Path[K];
        FVector Point,Outer;
        const double Distance=G.Path(H.Socket,H.Position,Point,&Outer);
        if (Distance<=0. || Distance>H.Reach+1.e-6) return false;
        if (!Shape(P,B,K,H,Point,&Outer)) return false;
        auto React=[&](FVector At,FVector Impulse,FVector Normal)
        {
            if (Impulse.IsNearlyZero(1.e-10)) return true;
            FPatch Patch;
            Patch.Component=Surface[K];
            const auto Force=Impulse/Dt;
            if (Force.Size()>SurfaceStrength(P,Patch) || (Force|G.Near)<-.00001 ||
                (Force|Normal)<-.00001 || FMath::Abs(Force|G.Axis)>.00001) return false;
            // На захвате действует выходная ветвь, на гнезде — входная.
            // Разность — внешняя реакция ребра, не добавка к приводу.
            Out.Hands.Contact[K]+=Force;
            Out.Impacts.Add({Surface[K],At,Force});
            return true;
        };
        return React(Point,G.LowerImpulse,-G.Far) && React(Outer,G.EdgeImpulse,G.Far);
    }
};
}
