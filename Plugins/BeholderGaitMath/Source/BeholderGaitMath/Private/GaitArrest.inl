static bool FitBow(TArray<FVector>& Chain,const TArray<FVector>& Seed,double Limit,bool FreeEnds=false);

// Short, unsupported transients on open ground. Do not ask the static
// three-point solver to hold a body that is rotating about its last edge.
namespace Arrest
{
// Warp from the measured pose, never from yesterday's planned touchdown.
// The first link stays in socket space and the last in the eye's frame.
static bool Fit(const FPlan& P,const FSample& A,FSample& B,bool Redistribute=false)
{
    for (int K=0;K<(P.Directed ? B.Count() : 4);++K)
    {
        if ((B.InterceptMask|B.Guided)&(1<<K)) continue; // перехват или путь за ребром
        const int I=FSample::Slot(K);
        const auto Old=P.Roots[I]*A.Body,Frame=P.Roots[I]*B.Body;
        const auto& Seed=A.Points[I];
        auto& Chain=B.Points[I];
        if (P.Directed && Seed.Last().IsZero() && !B.Loaded(K))
        {
            B.Foot(K).Point=Frame.GetLocation();
            B.Foot(K).Rotation=Frame.GetRotation()*B.Last[I];
            continue;
        }
        const FQuat Turn=B.Foot(K).Rotation*A.Foot(K).Rotation.Inverse();
        const FVector Start=A.Foot(K).Head(),End=B.Foot(K).Head();
        double Arc[40]={};
        for (int J=2;J<40;++J) Arc[J]=Arc[J-1]+(Seed[J]-Seed[J-1]).Size();
        if (Arc[39]<.01) return false;
        bool Tight=false;
        for (int J=2;J<=40;++J)
        {
            const FVector Point=End+Turn.RotateVector(Old.TransformPosition(Seed[J])-Start);
            const double U=Arc[FMath::Min(J,39)]/Arc[39];
            Chain[J]=FMath::Lerp(Seed[J],Frame.InverseTransformPosition(Point),U*U*(3.-2.*U));
            Tight|=(Chain[J]-Chain[J-1]).Size()>P.Limits[I];
        }
        if (Tight && (!Redistribute || !FitBow(Chain,Seed,P.Limits[I]))) return false;
        B.Last[I]=(Frame.GetRotation().Inverse()*B.Foot(K).Rotation).GetNormalized();
    }
    return true;
}

// Extend from the actual seated wrist. Keep the end of the approach
// normal to the material, opening the claws clear of the ceiling/wall.
static bool ReachHook(FaceStride::FPlanner& Rig,const FSample& Base,FSample& S,
    int K,const FAnchor& Goal,double U)
{
    const int I=FSample::Slot(K);
    const auto Frame=Rig.P.Roots[I]*S.Body;
    auto& Hand=S.Foot(K);
    Hand.Point=Frame.GetLocation();
    Hand.Rotation=Frame.GetRotation()*Base.Last[I];
    if (!Goal.Tripod || !U) return true;
    if (U>=1.) Hand=Goal;
    else
    {
        const double Turn=Smooth((U-.12)/.68);
        const FVector Land=Goal.Head()+Goal.Normal*5.;
        if (U<.88) Hand.Point=Land;
        else Hand.Point=FMath::Lerp(Land,Goal.Head(),Smooth((U-.88)/.12));
        Hand.Rotation=FQuat::Slerp(Hand.Rotation,Goal.Rotation,FMath::Min(1.,U/.88));
        Hand.Angles=Turn<.001 ? FVector::ZeroVector : Goal.Angles*Turn;
        Hand.Normal=Goal.Normal;
        if (U>=.88 && Goal.Grip>0.)
        {
            Hand.Grip=Goal.Grip;
            Hand.Offset=-Hand.Normal*.8;
        }
    }
    if (!Rig.Shape(S,K,Base,1.)) return false;
    if (U<.88)
    {
        // Extend a common curve, rather than repeatedly changing the
        // control polygon as a short shaft crosses the wrist-length cap.
        const double Extension=Smooth(U/.88);
        for (auto& Point:S.Points[I]) Point*=Extension;
        Hand.Point=Frame.TransformPosition(S.Points[I].Last());
    }
    return true;
}
}

bool FPlan::CatchMotion(FVector Push)
{
    if (!Running || StrikeSlot>=0 || Waiting || Baking.IsValid() || Deploying || Opening ||
        MovingDeck || Vault || Assist || !RollPath.IsEmpty() || !Host.IsValid() ||
        !Live(Host.Get(),false)) return false;
    const auto& A=Route[Cursor];
    if (A.Falling || (!A.Arrest && (A.Missing || A.Partner>=0)) || !A.Upper.IsEmpty() ||
        !A.SupportNormal.IsZero() || A.Drop || A.Up().Z<.98) return false;
    const bool Impact=!Push.IsZero();
    const double G=-Host->GetWorld()->GetGravityZ();
    if (!FMath::IsNearlyEqual(G,980.,.01)) return false;
    const FVector Up=FVector::UpVector,C=Center(A);
    const FVector V=Dynamics.Velocity+Push;
    if (V.ContainsNaN() || V.Size()>250.) return false;
    int Lost=0,Free=0,First=-1,Second=-1;
    TArray<FVector> Fixed;
    for (int K=0;K<4;++K)
    {
        const auto& Foot=A.Feet[K];
        if (Foot.Normal.Z<.9999 || Foot.Grip>0. || Foot.Contoured) return false;
        if (A.Loaded(K) && Current(Foot)) { Fixed.Add(Foot.Point); continue; }
        if (A.Loaded(K)) ++Lost;
        Free|=1<<K;
        if (First<0) First=K;
        else if (Second<0) Second=K;
    }
    if (Impact ? (Lost || A.Swing<0) : !Lost) return false;
    if (CatchBank(Push)) return true;
    const bool Flight=Fixed.IsEmpty();
    // The rest of the floor can disappear during a two-foot catch.
    // Continue from the measured state, never the old landing prediction.
    if (A.Arrest && (!Flight || Impact)) return false;
    auto Plan=Continuation(A);
    auto& P=*Plan;
    P.Dynamics.Velocity=V;
    P.Impulse+=Push*(GaitDynamics::BodyMass*.01);
    P.Serial=Serial;
    P.Running=P.Spatial=true;
    P.Pace=Pace;
    P.LastTime=LastTime;
    P.Credit=Credit;
    P.Replanted=!Flight;
    // Position of the pressure resultant on the surviving edge. Reserve
    // compression at both ends; no reaction on a moving or lost tripod.
    FVector Pivot=C;
    if (Fixed.Num()==1) Pivot=Fixed[0];
    if (Fixed.Num()==2)
    {
        const FVector Span=Fixed[1]-Fixed[0];
        Pivot=Fixed[0]+Span*FMath::Clamp(((C-Fixed[0])|Span)/FMath::Max(1.,Span.SizeSquared()),.12,.88);
    }
    if (Fixed.Num()==3)
    {
        const FVector Near=FMath::ClosestPointOnTriangleToPoint(C,Fixed[0],Fixed[1],Fixed[2]);
        Pivot=FMath::Lerp(Near,(Fixed[0]+Fixed[1]+Fixed[2])/3.,.24);
    }
    const auto Forward=(Intent.GetLocation()-C).GetSafeNormal2D();
    // Fit each tripod on live material. The displaced foot probes below
    // itself; the already swinging foot can shorten its interrupted step.
    double Depth=0.;
    int Unreachable=0;
    TArray<FAnchor,TInlineAllocator<9>> Alternatives;
    for (int K=0;K<4;++K)
    {
        const auto& Foot=A.Feet[K];
        if (!(Free&(1<<K))) { P.Goals[K]=Foot; continue; }
        bool Found=false;
        for (double Offset:{0.,8.,-8.,16.,-16.,24.,-24.,36.,-36.})
        {
            const FVector Ray=Foot.Point+Forward*Offset;
            FAnchor Site;
            if (!Probe(Ray+Up*6.,Ray-Up*(Flight ? 100. : 40.),Site) ||
                Site.Normal.Z<.99999 || Site.Grip>0. || !Plant(Foot,Site)) continue;
            if (Flight)
            {
                const double Height=C.Z-105.-Site.Point.Z;
                if (Height<3. || Height>80. || (Depth && FMath::Abs(Height-Depth)>.01)) continue;
                Depth=Height;
            }
            else if (FMath::Abs(C.Z-105.-Site.Point.Z)>24.1) continue;
            if (!Found) P.Goals[K]=Site;
            Found=true;
            // Даже при трёх надёжных опорах нижний отпечаток может
            // подходить для когтей, но не для прохода века мимо кромки.
            if (Fixed.Num()!=3 || Impact || Forward.IsNearlyZero()) break;
            Alternatives.Add(Site);
        }
        if (!Found)
        {
            if (Flight || Impact || Fixed.Num()<2) return false;
            Unreachable|=1<<K;
        }
    }
    FSample Base=A;
    // Сорвавшиеся кисти не образуют новый плановый такт. Если
    // прерванный перенос уже начался, именно его доводим до посадки.
    if (!A.Arrest && A.Swing>=0)
    {
        Base.LastLanding=A.Swing;
        Base.LastPartner=A.Partner;
    }
    FAnchor Hooks[4];
    if (Unreachable)
    {
        Base.Upper.SetNum(4);
        for (int K=4;K<8;++K)
        {
            const int I=FSample::Slot(K);
            auto* Last=ActorAt(Legs[I].Get(),"Sections",40,39);
            const auto* R=ValueOf<FRotator>(Last,"LastRotation");
            if (!R || !Base.Points[I].Last().IsZero()) return false;
            Base.Last[I]=R->Quaternion();
            const auto Frame=Roots[I]*Base.Body;
            Base.Foot(K).Point=Frame.GetLocation();
            Base.Foot(K).Rotation=Frame.GetRotation()*Base.Last[I];
        }
        for (int K=0;K<4;++K)
        {
            if (!(Unreachable&(1<<K))) continue;
            bool Found=false;
            for (int J=0;J<4;++J)
            {
                const int H=(K+J)%4;
                FAnchor Site;
                if (Hooks[H].Tripod || !BraceSite(Base,H+4,{},Forward,Site,true) || Site.Grip<=0.) continue;
                Hooks[H]=Site;
                Found=true;
                break;
            }
            if (!Found) return false;
        }
        P.Assist=true;
    }
    FaceStride::FPlanner Rig(P);
    // Ballistic centre until the feet meet the lower terrace. Reach down
    // before impact, leaving enough stroke to stop below normal ride height.
    const double Reach=FMath::Min(8.,Depth*.25);
    const double AirTime=(V.Z+FMath::Sqrt(V.Z*V.Z+2.*G*(Depth-Reach)))/G;
    const FQuat Level=FQuat::FindBetweenNormals(A.Up(),Up)*A.Body.GetRotation();
    const FQuat Initial=A.Body.GetRotation();
    const double Inertia=1.e4*GaitDynamics::Inertia/GaitDynamics::Mass;
    const FVector InitialSpin=Dynamics.Omega;
    const double Weight=Flight ? 0. : P.Assist ? .3 : Fixed.Num()==1 ? .4 : Fixed.Num()==2 ? .66 : .86;
    const FVector Accel=Up*(G*(Weight-1.));
    // Намечаем наклон по плечу уцелевших гнёзд. Реальный момент ограничен
    // силами лап; не увеличиваем инерцию за счёт невесомых секций.
    const FVector Alpha=(((Pivot-C)^Up)*(Weight*G/Inertia)).GetClampedToMaxSize(6.);
    const FVector Jerk=(Up^V)*(Weight*G/Inertia);
    // В полёте нет момента. Вращение происходит вокруг мировой оси,
    // а не вокруг суммы векторов начального наклона и нового поворота.
    auto Attitude=[&](double T)
    {
        const FVector Delta=InitialSpin*T+(Alpha*.5+Jerk*(T/6.))*(T*T);
        return (FQuat::MakeFromRotationVector(Delta)*Initial).GetNormalized();
    };
    auto Attempt=[&](double Touch,double Brake)
    {
        if (Touch<=0. || Brake<=0.) return false;
        const FVector Contact=C+(V+Accel*(.5*Touch))*Touch,Speed=V+Accel*Touch;
        const FQuat Tilt=Attitude(Touch);
        const FVector Spin=InitialSpin+(Alpha+Jerk*(.5*Touch))*Touch;
        const FVector Low=Contact+Speed*(.5*Brake);
        const FVector Lean=GaitDynamics::Turn(FQuat::MakeFromRotationVector(Spin*(.5*Brake))*Tilt,Level);
        const double Stroke=C.Z-Depth-Low.Z;
        if (Stroke>39. || Lean.Size()>.34) return false;
        const double Rise=FMath::Max(.5,FMath::Sqrt(6.*FMath::Abs(Stroke)/350.));
        P.Route.Reset();
        P.Route.Reserve(256);
        P.Landings.Reset();
        if (P.Assist)
        {
            for (int K=0;K<4;++K)
            {
                if ((Free&~Unreachable)&(1<<K)) P.Landings.Add(P.Goals[K]);
                if (Hooks[K].Tripod) P.Landings.Add(Hooks[K]);
            }
        }
        FSweepBatch Sweeps;
        for (int Phase=0;Phase<3;++Phase)
        {
            const double Duration=Phase==0 ? Touch : Phase==1 ? Brake : Rise;
            // Coalesce the sub-micron ends of the smooth rise: UE may
            // discard a root translation smaller than its move threshold.
            const int Count=FMath::Max(8,FMath::CeilToInt(Duration*(Phase==2 ? 60. : 160.)));
            for (int J=Phase ? 1 : 0;J<=Count;++J)
            {
                const double U=double(J)/Count,T=U*Duration;
                auto& B=P.Route.Add_GetRef(Base);
                const bool Loose=!Phase && J<Count;
                B.Arrest=Phase!=2 || J!=Count;
                B.Falling=Flight && Loose;
                B.Missing=Loose ? Free : Unreachable;
                if (Loose && P.Assist)
                    for (int H=0;H<4;++H) if (Hooks[H].Tripod) B.Missing|=1<<(H+4);
                B.Swing=Loose ? First : -1;
                B.Partner=Loose ? Second : -1;
                B.Unload=B.SettlingFoot=-1;
                B.Transfer=B.SettlingDegrees=B.RecoveryWeight=0.;
                B.Seconds=Duration/Count;
                B.MidSwing=!Phase && J==Count/2;
                B.InCurl=false;
                B.OpenBeforeLoad=(Phase<2 && J==Count) || (!Phase && P.Assist && J==Count-1);
                B.ExitVelocity=!Phase ? V+Accel*T : FVector::ZeroVector;
                if (Phase==1) B.ExitVelocity=Speed*(1.-U);
                FVector Position;
                FQuat Rotation;
                if (Loose)
                {
                    Position=C+(V+Accel*(.5*T))*T;
                    Rotation=Attitude(T);
                    B.Acceleration=Accel;
                    B.Moment=(Alpha+Jerk*T)*(Inertia/G);
                }
                else if (Phase<2)
                {
                    const double Time=Phase ? T*(1.-.5*U) : 0.;
                    Position=Contact+Speed*Time;
                    Rotation=FQuat::MakeFromRotationVector(Spin*Time)*Tilt;
                    B.Acceleration=-Speed/Brake;
                    B.Moment=-Spin*(Inertia/(G*Brake));
                }
                else
                {
                    const double W=Smooth(U),DD=60.*U*(1.-U)*(1.-2.*U)/(Rise*Rise);
                    Position=Low+Up*(Stroke*W);
                    Rotation=FQuat::MakeFromRotationVector(Lean*(1.-W))*Level;
                    B.Acceleration=Up*(Stroke*DD);
                    B.Moment=-Lean*(Inertia*DD/G);
                }
                if (J) Orient(B,Rotation,Position);
                for (int K=0;K<4;++K)
                {
                    if (!(Free&(1<<K))) continue;
                    auto& Foot=B.Feet[K];
                    const auto& Site=P.Goals[K];
                    if (Unreachable&(1<<K))
                    {
                        // Missing excludes the dangling foot from the load
                        // solve. Keep the open wrist for the withdrawal.
                        Foot.Point.Z+=12.*(Loose ? Smooth(U) : 1.);
                    }
                    else if (!Loose) Foot=Site;
                    else if (J)
                    {
                        const auto& Start=A.Feet[K];
                        const double W=Smooth(U);
                        Foot.Tripod=false;
                        Foot.Angles=FMath::Lerp(Start.Angles,Site.Angles,W);
                        Foot.Rotation=FQuat::Slerp(Start.Rotation,Site.Rotation,W);
                        Foot.Offset=FMath::Lerp(Start.Offset,Site.Offset,W);
                        Foot.Point=FMath::Lerp(Start.Point,Site.Point,W);
                        if (Flight)
                            Foot.Point.Z=FMath::Lerp(Start.Point.Z-C.Z,Site.Point.Z-Contact.Z,W)+Position.Z;
                        else if (K==A.Swing || (Start.Point-Site.Point).Size2D()>1.)
                            Foot.Point.Z+=3.*16.*U*U*(1.-U)*(1.-U);
                    }
                }
                if (P.Assist)
                    for (int K=4;K<8;++K)
                        if (!Arrest::ReachHook(Rig,Base,B,K,Hooks[K-4],Loose ? U : 1.))
                        {
                            UE_LOG(LogTemp,Verbose,TEXT("Arrest reach %d at %.3f"),K,U);
                            return false;
                        }
                if (!B.Falling && !B.Arrest && !Balance(B,Position,B.Swing))
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Arrest load phase %d at %.3f"),Phase,U);
                    return false;
                }
                if (J && (!Arrest::Fit(P,A,B) || !P.Clear(P.Route.Last(1),B,Sweeps,true)))
                {
                    UE_LOG(LogTemp,Verbose,TEXT("Arrest sweep phase %d at %.3f slot %d %s"),Phase,U,Sweeps.Slot,
                        Sweeps.Obstruction ? Sweeps.Obstruction : TEXT("fit"));
                    return false;
                }
            }
        }
        for (int K=0;K<4;++K)
        {
            if (!(Unreachable&(1<<K))) continue;
            // На потолочном захвате убираем уже сорванную кисть, даже
            // если она шагнула последней. Это завершение спасения, а не
            // новый шаг. Ниже восстановим историю из Base для выхода.
            auto& Held=P.Route.Last();
            if (Held.LastLanding==K) Held.LastLanding=-1;
            if (Held.LastPartner==K) Held.LastPartner=-1;
            const int Start=P.Route.Num();
            if (!P.ChangeBrace(K,FAnchor())) return false;
            P.Route.Last(1).OpenBeforeLoad=true;
            for (int J=Start;J<P.Route.Num();++J)
                if (!P.Clear(P.Route[J-1],P.Route[J],Sweeps,true)) return false;
        }
        P.End=P.Route.Last().Body;
        P.Route.Last().LastLanding=Base.LastLanding;
        P.Route.Last().LastPartner=Base.LastPartner;
        P.Checked=P.Route.Num()-1;
        P.TimedThrough=0;
        return P.Live(Host.Get()) && P.PrepareDynamics(P.Checked);
    };
    for (double Duration:{.12,.16,.20,.23,.25})
    for (int Site=0;Site<FMath::Max(1,Alternatives.Num());++Site)
    {
        if (!Alternatives.IsEmpty()) P.Goals[First]=Alternatives[Site];
        const double Touch=Flight ? AirTime : Duration;
        const double Brake=Flight ? (Duration+.04) : .18;
        if (!Attempt(Touch,Brake))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Arrest trial %.3f at sample %d missing %d"),Touch,P.Route.Num(),Unreachable);
            continue;
        }
        if (P.Assist && !PrepareUpperRigs()) return false;
        UE_LOG(LogTemp,Display,TEXT("Beholder arrest: %d lost, %d held, entry %s, reach %.3f brake %.3f depth %.1f"),
            Lost,Fixed.Num(),*V.ToString(),Touch,Brake,Depth);
        *this=MoveTemp(P);
        return Stance(Host.Get());
    }
    return false;
}
