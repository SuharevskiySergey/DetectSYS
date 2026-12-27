static TAutoConsoleVariable<float> RollSteer(TEXT("beholder.RollSteer"),1.f,
    TEXT("Next R run: signed steering demand (-1 mirror, 0 straight, 1 normal)."));
static TAutoConsoleVariable<float> RollGrip(TEXT("beholder.RollGrip"),.65f,
    TEXT("Next R run: coefficient of friction at the rolling contact."));
static TAutoConsoleVariable<int32> RollInvert(TEXT("beholder.RollInvert"),0,
    TEXT("Next R run: coast another half turn and stand up on the opposite side."));

// Integrate first, then solve the reach and return strokes against the
// resulting moving sockets. No heading or body transform is keyed to X.
bool FPlan::BuildRoll()
{
    using namespace GaitClaws;
    using namespace GaitRoll;
    const FSample Stowed=Route[0],Start=Route.Last();
    const auto Deck=Start.Feet[0].Claws[0];
    const FVector Origin=Center(Start),Up=FVector::UpVector;
    const auto Initial=Start.Body.GetRotation();
    const auto Lane=(Intent.GetLocation()-Origin).GetSafeNormal2D();
    const auto Across=Up^Lane;
    if (!Deck.Component.IsValid() || Deck.Normal.Z<.99999 || Uneven || Start.Count()!=8 ||
        !Origin.Equals(Start.Body.GetLocation(),.001) || Initial.GetAxisZ().Z<.99999 || Lane.IsZero()) return false;
    if (!Dynamics.Omega.IsNearlyZero() || (Dynamics.Velocity|Lane)<-.001 ||
        (Dynamics.Velocity|Lane)>70. || FVector::VectorPlaneProject(Dynamics.Velocity,Lane).Size()>.01) return false;
    const double Floor=Deck.Point.Z;
    const double Steer=Directed ? 0. : FMath::Clamp(double(RollSteer.GetValueOnGameThread()),-1.,1.);
    const double Gravity=-Host->GetWorld()->GetGravityZ();
    const FSurface Ground{Radius,Gravity,FMath::Max(0.,double(RollGrip.GetValueOnGameThread()))};
    if (Gravity<=0. || Radius<1.) return false;
    constexpr int Hz=144;
    constexpr double Dt=1./Hz;
    const double IBody=Ground.Inertia();
    TArray<FVector> Corners;
    for (int K=0;K<8;++K)
    {
        const auto& Eye=Stowed.Foot(K);
        if (K>=4)
        {
            auto* Module=ObjectField<UChildActorComponent>(Legs[FSample::Slot(K)].Get(),"HeadModule");
            auto* Head=Module ? Module->GetChildActor() : nullptr;
            auto* Rig=ObjectField<USceneComponent>(Head,"HeadRig");
            auto* Mesh=ObjectField<USceneComponent>(Head,"HeadMesh");
            if (!Rig || !Mesh) return false;
            Rig->SetTickGroup(TG_PostUpdateWork);
            Mesh->SetTickGroup(TG_PostUpdateWork);
            Mesh->AddTickPrerequisiteComponent(Rig);
        }
        for (int D=0;D<3;++D)
            for (int V=0;V<4;++V)
                Corners.Add(Initial.UnrotateVector(Eye.Head()-Origin+Eye.Rotation.RotateVector(Vertex(D,V,0.,LidScale))));
    }
    auto Height=[&](const FQuat& Q,FVector* Pivot=nullptr)
    {
        const FVector Down=Q.UnrotateVector(-Up);
        // Сначала выбрать по одной нижней вершине каждой кисти. Три
        // почти совпадающих острия не должны утроить жёсткость контакта.
        // Для двух нижних гнёзд порядок обхода не влияет на центр давления.
        FVector Low=FVector::ZeroVector,Other=Low;
        for (int K=0;K<8;++K)
        {
            FVector V=Corners[K*12];
            for (int J=1;J<12;++J)
                if ((Corners[K*12+J]|Down)>(V|Down)) V=Corners[K*12+J];
            if ((V|Down)>(Low|Down)) { Other=Low; Low=V; }
            else if ((V|Down)>(Other|Down)) Other=V;
        }
        // C²-огибающая: вне перехода совпадает с большей высотой.
        // Производная по высоте каждой детали даёт долю её реакции.
        // В точке равенства запас 3/16 ширины, а не вся ширина.
        auto Blend=[](FVector A,FVector B,double Width)
        {
            const double Gap=A.Z-B.Z;
            if (Gap>=Width) return B;
            if (Gap<=-Width) return A;
            const double U=.5*(1.+Gap/Width);
            auto Point=FMath::Lerp(A,B,U*U*(3.-2.*U));
            Point.Z=A.Z-Width*U*U*U*(2.-U);
            return Point;
        };
        const auto Tips=Blend(Q.RotateVector(Low),Q.RotateVector(Other),4.);
        const auto Contact=Blend(-Up*Radius,Tips,4.8);
        if (Pivot) *Pivot=Contact;
        return -Contact.Z;
    };

    // An index range denotes an actual stationary tripod. The forces used
    // here are also published by RollSupport and resolved into three toes.
    struct FPlant
    {
        int K,First,Last;
        FAnchor Site;
    };
    TArray<FPlant> Plants;
    FMotion M;
    M.Position=Origin;
    M.Orientation=Initial;
    M.Velocity=Dynamics.Velocity;
    M.Omega=Dynamics.Omega;
    GaitDynamics::FWrench Traction;
    int Pushes=0;
    const int Base=Route.Num()-1;
    Route.Last().OpenBeforeLoad=true;
    RollPath.SetNum(Route.Num());
    for (int J=0;J<=Base;++J) Route[J].RollIndex=J;
    RollPath.Last().Phase=TEXT("Стойка");
    auto Emit=[&](const TCHAR* Phase,bool OnDeck,bool Guard=true)->FRollSlice&
    {
        auto& S=Route.Add_GetRef(Stowed);
        S.RollIndex=RollPath.Num();
        auto& Info=RollPath.AddDefaulted_GetRef();
        Info.Phase=Phase;
        Info.ProtectEye=Guard;
        Info.Velocity=M.Velocity;
        Info.Omega=M.Omega;
        Info.Pushes=Pushes;
        Info.Slip=M.Slip;
        Info.Ground=Traction;
        Info.Friction=Ground.Friction;
        Traction={};
        if (OnDeck)
        {
            FVector Feature;
            M.Position.Z=Floor+Height(M.Orientation,&Feature)+Clearance;
            Info.Pivot=Deck;
            Info.Pivot.Point=M.Position+Feature-Up*Clearance;
        }
        S.Body.SetRotation(M.Orientation);
        S.Body.SetLocation(M.Position);
        S.Seconds=Dt;
        return Info;
    };
    auto Offset=[&](int K)
    {
        return Initial.UnrotateVector(Stowed.Foot(K).Head()-Origin);
    };
    for (int K=0;K<4;++K) Plants.Add({K,Base,Base,Start.Feet[K]});
    // Close the iris while still supported. The first nonzero angular
    // impulse is gated by the actual iris endpoint in DeployStand.
    constexpr int Ready=Hz/3;
    const auto Entry=M.Velocity;
    const auto Exit=Entry.GetClampedToMaxSize(8.);
    for (int J=1;J<=Ready;++J)
    {
        const FMotion Before=M;
        M.Velocity=FMath::Lerp(Entry,Exit,Smooth(double(J)/Ready));
        M.Advance(Before,Dt);
        Emit(TEXT("Подготовка к толчку"),false,J==Ready);
    }
    Route.Last().OpenBeforeLoad=true;
    for (int K=0;K<4;++K) RollPath.Last().Reaction[K]=Up*.25;

    // Four tripod suspension. Share the vertical reaction around the
    // requested centre of pressure, providing both the launch traction
    // and its matching pitch torque while the legs compress.
    FVector Mean=FVector::ZeroVector;
    for (const auto& A:Start.Feet) Mean+=A.Point*.25;
    double XX=0.,XY=0.,YY=0.;
    for (const auto& A:Start.Feet)
    {
        const auto R=A.Point-Mean;
        XX+=R.X*R.X; XY+=R.X*R.Y; YY+=R.Y*R.Y;
    }
    const double Det=XX*YY-XY*XY;
    if (Det<1.) return false;
    const double Drop=Origin.Z-Floor-Radius-Clearance;
    // Передние кисти должны сесть в гнёзда до первого подъёма на
    // огибающую когтей. Задняя пара начинает толчок, пока ещё есть ход.
    constexpr int Tuck=Hz/2;
    for (int J=1;J<=Hz;++J)
    {
        const double T=(J-.5)*Dt;
        const double Normal=1.-Drop*60.*T*(1.-T)*(1.-2.*T)/Gravity;
        const double Thrust=(10.-(Exit|Lane))*6.*T*(1.-T)/Gravity;
        const FVector COP=M.Position-Mean-Lane*((M.Position.Z-Floor+IBody/Radius)*Thrust/Normal);
        const FVector Weight((COP.X*YY-COP.Y*XY)/Det,(COP.Y*XX-COP.X*XY)/Det,0.);
        FImpulse Feet;
        FVector Forces[4];
        for (int K=0;K<4;++K)
        {
            Forces[K]=(Lane*Thrust+Up*Normal)*(.25+((Start.Feet[K].Point-Mean)|Weight));
            Feet.Add(Start.Feet[K].Point-M.Position,Forces[K]*(Gravity*Dt));
        }
        const auto Before=M;
        Feet.Apply(M,IBody);
        M.Advance(Before,Dt);
        M.Position.Z=Origin.Z-Drop*Smooth(J*Dt);
        auto& Info=Emit(TEXT("Опускание с разгоном"),J==Hz);
        for (int K=0;K<4;++K) Info.Reaction[K]=Forces[K];
    }
    const int Touch=Route.Num()-1;
    Route.Last().OpenBeforeLoad=true;
    for (auto& P:Plants) P.Last=Touch;
    auto Coast=[&]()
    {
        M=Ground.Step(M,FImpulse{},Dt,Height,Traction);
        Emit(TEXT("Качение по инерции"),true);
        if ((M.Velocity|Lane)>1. && (M.Omega|Across)>0. && Route.Num()<Hz*55) return true;
        UE_LOG(LogTemp,Warning,TEXT("Roll stalled at %.2f: %s %s"),M.Angle,*M.Velocity.ToString(),*M.Omega.ToString());
        return false;
    };
    // The body is already moving. Let the front pair leave the floor
    // before increasing the pressure behind the rolling contact.
    for (int J=0;J<Tuck;++J)
    {
        if (!Coast()) return false;
        RollPath.Last().Phase=TEXT("Втягивание на ходу");
    }
    auto Place=[&](int K,FVector Point)
    {
        Point.Z=Floor;
        FAnchor Seed=Stowed.Foot(K),Site;
        Seed.Rotation=M.Orientation*Initial.Inverse()*Seed.Rotation;
        if (!Probe(Point+Up,Point-Up,Site) || Site.Component!=Deck.Component ||
            !FitClaws(Seed,Site,LidRadius*LidScale+Clearance,false)) return false;
        Plants.Add({K,Route.Num()-1,Route.Num()-1,Site});
        return true;
    };
    // Choose the sockets that currently face back and out on opposite
    // sides. Angular travel is used for timing, never as a rotation setter.
    auto Usable=[&](int K)
    {
        const int I=FSample::Slot(K);
        auto* Leg=Legs[I].Get();
        return Leg && Flag(Leg,"bReady") && Flag(Leg,"bAllSectionsValid") &&
            Drivers[I].IsValid() && !Flag(Drivers[I].Get(),"Leg7ZMeleeActive");
    };
    auto Pair=[&](FVector Forward,bool Brake,int (&Keys)[2])
    {
        const FVector Side=Up^Forward;
        for (int L=0;L<2;++L)
        {
            const FVector Out=Side*(L ? 1. : -1.);
            double Best=-BIG_NUMBER;
            Keys[L]=-1;
            for (int K=0;K<8;++K)
            {
                const FVector V=M.Orientation.RotateVector(Offset(K));
                const double Rear=V|(Brake ? Forward : -Forward);
                if (Rear<12. || (V|Out)<10. || !Usable(K)) continue;
                const double Score=Rear+(V|Out)-.4*FMath::Abs(V.Z);
                if (Score>Best) { Best=Score; Keys[L]=K; }
            }
            if (Keys[L]<0) return false;
        }
        return true;
    };
    const double CruiseSpeed=134.;
    const double DesiredEnergy=.5*(1.+IBody/(Radius*Radius))*FMath::Square(CruiseSpeed);
    auto Energy=[&]()
    {
        return M.Kinetic(IBody)+Gravity*(Height(M.Orientation)-Radius);
    };
    // Foot pressure is in body weights. The small shear is directed
    // towards the centre; the unequal vertical arms do the steering.
    auto Stroke=[&](const int (&Ids)[2],double Left,double Right,const TCHAR* Phase,bool Brake)
    {
        FImpulse Feet;
        FVector Forces[2];
        for (int L=0;L<2;++L)
        {
            const auto& Site=Plants[Ids[L]].Site;
            const FVector R=Site.Point-M.Position;
            Forces[L]=(Up-R.GetSafeNormal2D()*.12)*(L ? Right : Left);
            Feet.Add(R,Forces[L]*(Gravity*Dt));
        }
        FMotion Next=Ground.Step(M,Feet,Dt,Height,Traction);
        if (Brake && (Next.Velocity|M.Velocity)<=0.)
        {
            // Dissipative stop: the final substep ends at rest rather
            // than applying the remaining brake impulse in reverse.
            if (Next.Velocity.Size2D()>5. || Next.Omega.Size()>.12)
            {
                UE_LOG(LogTemp,Warning,TEXT("Roll brake residual %.2f: %s %s"),M.Angle,*Next.Velocity.ToString(),*Next.Omega.ToString());
                return false;
            }
            // Запрос последнего ограниченного тормозного импульса. Проверка
            // совместно с опорами и трением выполняется в PrepareDynamics.
            const FVector BrakeForce=-Next.Velocity*(GaitDynamics::Mass*.01/Dt);
            const FVector BrakeTorque=-Next.Omega*(GaitDynamics::Inertia/Dt);
            GaitDynamics::FField BrakeField;
            BrakeField.Supply(BrakeForce,BrakeTorque,GaitDynamics::FieldLimit);
            if (!BrakeField.Applied.Force.Equals(BrakeForce,1.e-6) ||
                !BrakeField.Applied.Torque.Equals(BrakeTorque,1.e-7)) return false;
            const FVector V=Next.Velocity+BrakeForce*(100.*Dt/GaitDynamics::Mass);
            const FVector W=Next.Omega+BrakeTorque*(Dt/GaitDynamics::Inertia);
            Next=M;
            Next.Velocity=V;
            Next.Omega=W;
            Next.Advance(M,Dt);
            Next.Slip=Next.Velocity.Size();
        }
        M=Next;
        auto& Info=Emit(Phase,true);
        for (int L=0;L<2;++L)
        {
            auto& P=Plants[Ids[L]];
            Info.Reaction[P.K]=Forces[L];
            P.Last=Route.Num()-1;
        }
        return (M.Velocity|Lane)>=-1.e-8 && (M.Omega|Across)>=-1.e-8;
    };

    const double Turns=FMath::RoundToDouble((Intent.GetLocation()-Origin).Size2D()/(2.*UE_DOUBLE_PI*Radius*1.04));
    if (Turns<3. || Turns>12.) return false;
    const double StopAngle=360.*Turns+(!Directed && RollInvert.GetValueOnGameThread() ? 180. : 0.);
    for (int Beat=0;Beat<Turns;++Beat)
    {
        int Ids[2]={0,1};
        if (Beat)
        {
            // Alternate short and long coasts so the next pair can
            // take over from the opposite hemisphere after a half turn.
            const double Window=360.*Beat+55.-(Beat%2 ? 180. : 0.);
            while (M.Angle<Window) if (!Coast()) return false;
            const FVector Forward=M.Velocity.GetSafeNormal2D(),Side=Up^Forward;
            int Keys[2];
            if (!Pair(Forward,false,Keys)) return false;
            // Skip a stroke if drag has not consumed the speed reserve.
            if (Energy()>.94*DesiredEnergy) continue;
            for (int L=0;L<2;++L)
            {
                if (!Place(Keys[L],M.Position-Forward*55.+Side*(L ? 107. : -107.))) return false;
                Ids[L]=Plants.Num()-1;
            }
        }
        else
        {
            Ids[0]=Ids[1]=INDEX_NONE;
            for (int K=0;K<4;++K)
            {
                const auto R=Initial.RotateVector(Offset(K));
                if ((R|Lane)<-10. && FMath::Abs(R|Across)>10.) Ids[(R|Across)>0.]=K;
            }
            if (Ids[0]<0 || Ids[1]<0) return false;
        }
        const double Demand=Steer*.14*FMath::Sin(2.*UE_DOUBLE_PI*Beat/(Turns-1.));
        const FVector Heading=Lane*FMath::Cos(Demand)+Across*FMath::Sin(Demand);
        ++Pushes;
        Route.Last().OpenBeforeLoad=true;
        for (int J=0;Energy()<DesiredEnergy;++J)
        {
            if (J>=Hz) return false;
            const FVector Forward=M.Velocity.GetSafeNormal2D(),Side=Up^Forward;
            const FVector Lever=M.Position-(Plants[Ids[0]].Site.Point+Plants[Ids[1]].Site.Point)*.5;
            const double Width=.5*((Plants[Ids[1]].Site.Point-Plants[Ids[0]].Site.Point)|Side);
            const double Gain=(DesiredEnergy-Energy())/(1.4*FMath::Max(30.,M.Velocity.Size2D()));
            const double Error=(Heading|Side)*M.Velocity.Size2D();
            const double Ratio=Beat ? (Error*(Lever|Forward)/FMath::Max(1.,Gain)-(Lever|Side))/Width : 0.;
            const double Load=Beat ? .138 : .26;
            const double Bias=FMath::Clamp(Ratio,-1.+.072/Load,1.-.072/Load);
            const TCHAR* Phase=!Beat ? TEXT("Толчок задними лапами") : FMath::Abs(Bias)<.03 ?
                TEXT("Повторный разгон") : Bias>0. ? TEXT("Упор слева · вправо") : TEXT("Упор справа · влево");
            if (!Stroke(Ids,.5*Load*(1.+Bias),.5*Load*(1.-Bias),Phase,false)) return false;
        }
        Route.Last().OpenBeforeLoad=true;
        UE_LOG(LogTemp,Display,TEXT("Roll push %d: slots %d/%d angle %.2f pos %s velocity %s omega %s"),
            Pushes,FSample::Slot(Plants[Ids[0]].K),FSample::Slot(Plants[Ids[1]].K),M.Angle,
            *M.Position.ToString(),*M.Velocity.ToString(),*M.Omega.ToString());
    }

    while (M.Angle<StopAngle-33.) if (!Coast()) return false;
    const FVector Forward=M.Velocity.GetSafeNormal2D(),Side=Up^Forward;
    int Front[2],BrakeIds[2];
    if (!Pair(Forward,true,Front)) return false;
    for (int L=0;L<2;++L)
    {
        if (!Place(Front[L],M.Position+Forward*133.+Side*(L ? 105. : -105.))) return false;
        BrakeIds[L]=Plants.Num()-1;
    }
    Route.Last().OpenBeforeLoad=true;
    // Brake by the work still needed to exhaust the kinetic and downhill
    // energy. A finite lever and friction limit determine the stopping pose.
    for (int J=0;!M.Velocity.IsNearlyZero(1.e-8) || !M.Omega.IsNearlyZero(1.e-8);++J)
    {
        if (J>=Hz*2) return false;
        const FVector Arm=(Plants[BrakeIds[0]].Site.Point+Plants[BrakeIds[1]].Site.Point)*.5-M.Position;
        const double BrakeArc=FMath::DegreesToRadians(FMath::Max(.1,StopAngle-M.Angle));
        const double Load=FMath::Clamp(Energy()/(Gravity*BrakeArc*(Arm|Forward)),.08,.38);
        if (!Stroke(BrakeIds,.5*Load,.5*Load,TEXT("Торможение передними лапами"),true)) return false;
    }
    Route.Last().OpenBeforeLoad=true;
    // Keep the two brakes on the deck. In each rear quadrant pick the
    // closest usable socket to the new support, regardless of its old role.
    for (int L=0;L<2;++L)
    {
        const FVector Out=Side*(L ? 1. : -1.);
        const FVector Point=M.Position-Forward*105.+Out*105.;
        int Best=INDEX_NONE;
        double Distance=BIG_NUMBER;
        for (int K=0;K<8;++K)
        {
            if (K==Front[0] || K==Front[1] || !Usable(K)) continue;
            const FVector V=M.Orientation.RotateVector(Offset(K));
            if ((V|Out)<10. || (V|Forward)>-10.) continue;
            const double Reach=(M.Position+V-FVector(Point.X,Point.Y,Floor)).SizeSquared();
            if (Reach<Distance) { Best=K; Distance=Reach; }
        }
        if (Best==INDEX_NONE || !Place(Best,Point)) return false;
    }
    constexpr int Return=Hz*5/4;
    for (int J=1;J<=Return;++J)
    {
        auto& Info=Emit(TEXT("Возврат опор"),true,J<Return);
        for (int L=0;L<2;++L) Info.Reaction[Front[L]]=Up*.08;
    }
    Route.Last().OpenBeforeLoad=true;
    const int Rise=Route.Num()-1;
    const double Low=M.Position.Z;
    for (int J=1;J<=Return;++J)
    {
        // A quintic leaves just 0.000093 cm on the last tick, which
        // SceneComponent treats as no movement. Keep the endpoints at
        // rest while making the final extension resolvable even at 144 Hz.
        const double T=double(J)/Return;
        M.Position.Z=FMath::Lerp(Low,Origin.Z,FMath::Lerp(Smooth(T),T*T*(3.-2.*T),.1));
        Emit(TEXT("Подъём"),false,false);
    }
    const int Last=Route.Num()-1;
    for (int L=0;L<4;++L)
    {
        auto& P=Plants[Plants.Num()-4+L];
        if (L>=2) P.First=Rise;
        P.Last=Last;
    }
    End=Route.Last().Body;
    UE_LOG(LogTemp,Display,TEXT("Roll lane: %.3f cm, %.2f degrees, %d poses, stop %s"),M.Position.X-Origin.X,
        M.Angle,Route.Num(),*M.Orientation.Rotator().ToString());

    // Place the hands in world space throughout a stroke and reconstruct
    // every shaft from its exact socket and last-section tangent.
    auto Shape=[&](FSample& S,int K,const FAnchor& A,double Straighten)
    {
        const int I=FSample::Slot(K);
        const auto Frame=Roots[I]*S.Body;
        S.Foot(K)=A;
        S.Last[I]=(Frame.GetRotation().Inverse()*A.Rotation).GetNormalized();
        const FVector TipPoint=Frame.InverseTransformPosition(A.Head());
        const double Size=TipPoint.Size()/40.;
        auto& Points=S.Points[I];
        if (Size<=0. || Size>Limits[I]) return false;
        auto Seed=Stowed.Points[I];
        for (int L=1;L<=40;++L) Seed[L]=Stowed.Last[I].GetAxisZ()*(Size*L);
        if (!Arch(Seed,Seed.Last()-TipPoint,S.Last[I].GetAxisZ()*Size,
            Frame.InverseTransformVectorNoScale(Up),Limits[I],1.,0.,Points)) return false;
        for (int L=2;L<39 && Straighten>0.;++L)
            Points[L]=FMath::Lerp(Points[L],FMath::Lerp(Points[1],Points[39],(L-1)/38.),Straighten);
        return true;
    };
    // Airborne wrist. Approach from outside and above; lift clear before
    // the claws close. Unwind the wrist before all forty links reach zero.
    auto SwingArm=[&](const FPlant& P,int J,int At,double T)
    {
        auto& S=Route[J];
        const int K=P.K,I=FSample::Slot(K);
        if (!S.Points[I].Last().IsZero()) return false;
        const auto Frame=Roots[I]*S.Body;
        const auto BaseFrame=Roots[I]*Route[At].Body;
        const FVector Axis=Stowed.Last[I].GetAxisZ();
        const bool Outbound=J<At || P.Last==Touch;
        const bool LowSocket=P.Last==Touch || P.First==Rise;
        const double Turn=LowSocket ? Smooth((T-.025)/.72) : Smooth((T-.025)/.855);
        const FVector Raised=P.Site.Head()+Up*(LowSocket ? 21. : 20.)*Smooth(T/.25);
        FAnchor A;
        const auto Local=(BaseFrame.GetRotation().Inverse()*P.Site.Rotation).GetNormalized();
        const auto Rest=Frame.GetRotation()*Stowed.Last[I];
        const double Follow=Outbound ? 0. : Smooth(T/.20);
        A.Rotation=FQuat::Slerp(FQuat::Slerp(P.Site.Rotation,Rest,Turn),
            Frame.GetRotation()*FQuat::Slerp(Local,Stowed.Last[I],Turn),Follow);
        const FVector Lifted=FMath::Lerp(Frame.InverseTransformPosition(Raised),
            BaseFrame.InverseTransformPosition(Raised),Follow);
        // At the low front socket, align only once the shaft is short;
        // slewing a long arm towards the socket would plough into the lane.
        const double Align=LowSocket ? Smooth((T-.45)/.43) : Turn;
        const FVector Aim=FMath::Lerp(Lifted.GetSafeNormal(),Axis,Align).GetSafeNormal();
        const double Span=LowSocket ? FMath::Lerp(Lifted.Size(),3.,Smooth(T/.66))*(1.-Smooth((T-.86)/.14)) :
            Lifted.Size()*(1.-Smooth(T));
        // Keep a resolvable terminal tangent until the exact seating sample.
        const FVector EndPoint=Aim*FMath::Max(Span,.02);
        A.Point=Frame.TransformPosition(EndPoint);
        const double Open=1.-Smooth((T-.18)/.56);
        A.Angles=Open<.001 ? FVector::ZeroVector : P.Site.Angles*Open;
        A.Contoured=true;
        if (T>=.88)
        {
            S.Foot(K)=A;
            S.Last[I]=Stowed.Last[I];
            for (int L=1;L<=40;++L) S.Points[I][L]=EndPoint*(L/40.);
            return true;
        }
        return Shape(S,K,A,LowSocket ? Smooth(T/.54) : Smooth((T-.48)/.40));
    };
    for (const auto& P:Plants)
    {
        const int K=P.K;
        for (int J=FMath::Max(Base+1,P.First);J<=P.Last;++J)
            if (!Shape(Route[J],K,P.Site,0.)) return false;
        if (P.First>Base)
        {
            const int Span=P.First==Rise ? Return : P.Last==Last ? Hz*4/5 : Hz*3/5;
            if (P.First-Span<=Base) return false;
            for (int L=1;L<Span;++L)
                if (!SwingArm(P,P.First-L,P.First,double(L)/Span)) return false;
            Route[P.First].OpenBeforeLoad=true;
        }
        if (P.Last<Last)
        {
            const int Span=P.Last==Touch ? Tuck : Hz*11/10;
            if (P.Last+Span>=Last) return false;
            for (int L=1;L<Span;++L)
                if (!SwingArm(P,P.Last+L,P.Last,double(L)/Span)) return false;
            Route[P.Last+Span-Span/10].OpenBeforeLoad=true;
        }
    }
    for (int J=Base+1;J<=Last;++J)
    {
        auto& S=Route[J];
        const auto& Info=RollPath[J];
        int Lookouts=0;
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            if (!S.Points[I].Last().IsZero()) continue;
            const auto Frame=Roots[I]*S.Body;
            auto& A=S.Foot(K);
            A=FAnchor();
            A.Point=Frame.GetLocation();
            A.Rotation=Frame.GetRotation()*S.Last[I];
            double Blend=Smooth(double(J-Base)/Ready)*Smooth(double(Last-J)/Ready);
            for (int L=1;L<Hz/6 && L<J-Base && L<=Last-J;++L)
                if (!Route[J-L].Points[I].Last().IsZero() || !Route[J+L].Points[I].Last().IsZero())
                {
                    Blend*=Smooth(double(L-1)/(Hz/6));
                    break;
                }
            const double Open=Smooth((A.Rotation.GetAxisZ().Z+.38)/.61)*Blend;
            if (Open>=.001)
            {
                A.Angles=FVector(45.*Open);
                A.Contoured=true;
                if (A.Angles.X>=15.) ++Lookouts;
            }
        }
        if (Info.ProtectEye && !Lookouts)
        {
            UE_LOG(LogTemp,Warning,TEXT("Roll blind at %d"),J);
            return false;
        }
    }
    return RollClock(*this,Base);
}

bool FPlan::RollContact(const FSample& S) const
{
    if (!RollPath.IsValidIndex(S.RollIndex)) return false;
    const auto& Info=RollPath[S.RollIndex];
    if (Info.Pivot.Component.IsStale() || (Info.Pivot.Component.IsValid() && !PatchCurrent(Info.Pivot))) return false;
    for (int K=0;K<S.Count();++K)
    {
        if (S.Loaded(K) && !Current(S.Foot(K))) return false;
        if (!Info.Reaction[K].IsZero() && !S.Loaded(K)) return false;
    }
    return true;
}

bool FPlan::RollSupport(AActor* Body)
{
    const auto& S=Route[Cursor];
    auto* FieldShares=Field<FArrayProperty>(Body,"FootShares");
    if (!FieldShares || !CastField<FDoubleProperty>(FieldShares->Inner)) return false;
    const bool Valid=RollContact(S);
    if (!Valid) Effort={};
    auto& Shares=*FieldShares->ContainerPtrToValuePtr<TArray<double>>(Body);
    Shares.Init(0.,8);
    Reactions.Init(FVector::ZeroVector,8);
    for (int K=0;K<8;++K)
    {
        const int I=FSample::Slot(K);
        Reactions[K]=Effort.Feet[K]/GaitDynamics::Weight;
        Shares[I]=Reactions[K].Z;
        SetFlag(Drivers[I].Get(),"FootLocked",Shares[I]>0.);
        SetFlag(Drivers[I].Get(),"Leg7ZCarrying",Shares[I]>0.);
    }
    SetFlag(Body,"StanceValid",false);
    return Valid;
}
