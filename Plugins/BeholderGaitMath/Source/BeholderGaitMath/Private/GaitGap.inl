// Внутри Leap. Разные четвёрки на двух берегах. До отрыва гнёзда
// уходят ниже кромки; приёмные кисти уже разгоняются над разрывом.
namespace Gap
{
#include "GaitGapEffort.inl"
}

struct FGap : FBounds
{
    using FBounds::FBounds;
    FVector Mid;
    FAnchor Edge[8],FarBrace[4],Finish[4];
    int SideSign(int K) const { return K%2 ? 1 : -1; }
    int Row(int K) const { return K%4<2 ? -1 : 1; }

    FVector Drive(int K,double Tick) const
    {
        using namespace Gap;
        int J=1;
        while (J+1<int(UE_ARRAY_COUNT(Knots)) && Tick>Knots[J].Tick) ++J;
        const auto& L=Knots[J-1];
        const auto& R=Knots[J];
        const double T=(Tick-L.Tick)/(R.Tick-L.Tick);
        const int I=K&~1;
        return Forward*FMath::Lerp(L.Force[I],R.Force[I],T)+Up*FMath::Lerp(L.Force[I+1],R.Force[I+1],T);
    }

    // Поправка на смещение центроида несимметричной тройки кончиков
    // относительно глаза. Нужны фактические захваты, а не край коллизии.
    bool Sites(double Height)
    {
        Mid=P.Dynamics.Center+Forward*(.5*Step)-Up*Height;
        FAnchor Floor;
        if (P.Probe(Mid+Up*9.,Mid-Up*160.,Floor)) return false;
        for (int K=0;K<8;++K)
        {
            const int Bank=K<4 ? -1 : 1;
            const auto Lane=Side*(SideSign(K)*Gap::Lane[(K%4)/2]);
            const auto At=Mid+Forward*(Bank*168.)+Lane;
            auto& Foot=Edge[K];
            if (!Site(Start.Foot(K),At,Foot)) return false;
            const auto Fix=FVector::VectorPlaneProject(At-Foot.Head(),Up);
            if (!Site(Start.Foot(K),At+Fix,Foot) || !(Foot.Head()-At).Equals(Up*6.96,.001) ||
                Foot.Component!=(K<4 ? Start.Feet[0].Component : Edge[4].Component)) return false;
            if (K>=4) continue;
            const auto End=Goal.Center-Up*Height;
            if (!Site(Start.Foot(K),End-Forward*(Row(K)*36.)+Side*(SideSign(K)*109.),FarBrace[K]) ||
                !Site(Start.Foot(K+4),End-Forward*(Row(K)*105.)+Side*(SideSign(K)*105.),Finish[K])) return false;
        }
        return Edge[0].Component!=Edge[4].Component;
    }

    FVector Waiting(int K) const
    {
        const bool Rear=Row(K)<0;
        return Edge[K].Head()+Forward*((K<4 ? 1. : -1.)*(Rear ? 254. : 174.))+
            Up*((Rear ? 135. : 83.)-6.96);
    }

    // Увести ствол наружу от корпуса. Пока гнездо внизу, вывести его
    // к кромке со стороны разрыва, лишь затем подвести к тройке когтей.
    bool Wrap(FSample& B,int K,int Tick=0)
    {
        const int I=FSample::Slot(K);
        const auto Socket=P.Roots[I]*B.Body;
        const auto Root=Socket.GetLocation(),Tip=B.Foot(K).Head();
        const auto Out=(Root-P.Center(B)).GetSafeNormal();
        const auto Across=Forward*(K<4 ? 1. : -1.);
        const auto Width=Side*SideSign(K);
        const auto Lip=Mid-Across*150.;
        const double Distance=(Tip-Root).Size();
        const auto Back=-B.Foot(K).Rotation.GetAxisZ();
        B.Last[I]=(Socket.GetRotation().Inverse()*B.Foot(K).Rotation).GetNormalized();
        const auto First=Root+Out*FMath::Min(18.,.36*Distance);
        const auto Last=Tip+Back*FMath::Min(16.,.28*Distance);
        const auto Corner=Lip+Across*10.+Up*17.+Width*((Tip-Lip)|Width);
        const double Bend=Smooth((52.-((First-Lip)|Up))/47.)*Smooth((35.-((Tip-Lip)|Across))/34.);
        const auto Middle=(First+Last)*.5;
        const auto Low=First+Width*(Row(K)>0 ? 28. : 11.)+Up*14.-Across*(Row(K)>0 ? 9. : 0.);
        const double Deep=Smooth((27.-((First-Lip)|Up))/67.)*Bend;
        // При смене рядов внешний локоть опускается под внутренним.
        // Волна уходит к кисти и затухает до захвата на другой стороне.
        const int Phase=K<4 ? Gap::Count-Tick : Tick;
        const double Bow=Smooth((Phase-59.)/16.)*Smooth((94.-Phase)/9.);
        const auto Elbow=Row(K)>0 ? Width*3.+Across*21.-Up*41. : Width*10.+Up*5.;
        const auto Wrist=Row(K)>0 ? Width*14.+Across*36.-Up*48. : Width*11.+Up*8.;
        const FVector Control[]={Root,First,FMath::Lerp((First+Middle)*.5+Elbow*Bow,Low,Deep),
            FMath::Lerp(Middle+Wrist*Bow,Corner,Bend),Last,Tip};
        return Rig.Round(B,K,Start,1.,Control,UE_ARRAY_COUNT(Control),.18*Smooth((Distance-120.)/60.));
    }

    void Loose(FSample& B,int K,FVector Point,double Open) const
    {
        auto& Hand=B.Foot(K);
        const auto Socket=P.Roots[FSample::Slot(K)]*B.Body;
        const auto Ray=(Point-Socket.GetLocation()).GetSafeNormal();
        const auto& SiteHere=Edge[K];
        const auto Q=FQuat::FindBetweenNormals(SiteHere.Rotation.GetAxisZ(),Ray)*SiteHere.Rotation;
        Hand={};
        Hand.Point=Point;
        Hand.Normal=Up;
        Hand.Rotation=FQuat::Slerp(Q,SiteHere.Rotation,Open);
        Hand.Angles=GaitClaws::FreeAngles(SiteHere.Angles*Open);
    }

    // Смена распора при четырёх или восьми уже неподвижных кистях.
    // Угловое равновесие обеспечивает решатель с текущими плечами гнёзд.
    enum class ELoad { Even, Lower, Upper, Push, Catch };
    FVector Aim(ELoad Mode,int K) const
    {
        if (Mode==ELoad::Push || Mode==ELoad::Catch)
            return Drive(K,Mode==ELoad::Push ? 0. : Gap::Count)+Up*HeadWeight;
        if (Mode==ELoad::Even) return Up*(Weight*.125);
        return (Mode==ELoad::Lower)==(K<4) ? Up*(Weight*.25) : FVector::ZeroVector;
    }

    void Load(ELoad From,ELoad To)
    {
        constexpr int N=48;
        for (int J=0;J<N;++J)
        {
            FSample B=P.Route.Last();
            B.Seconds=.56/N;
            B.OpenBeforeLoad=J+1==N;
            auto& Pressure=P.BoundPressure.Add(P.Route.Num());
            for (int L=0;L<2;++L)
                for (int K=0;K<8;++K)
                    Pressure.Aim[L][K]=FMath::Lerp(Aim(From,K),Aim(To,K),(J+.5*(L+1))/N);
            Store(B);
        }
    }

    // Одинаковая расстановка с обеих сторон в зеркальной системе берега.
    // 0: на резерве переставить всю ходовую четвёрку к кромке.
    // 1: четвёрка на кромке держит вынос корпуса и подготовку свободных кистей.
    bool Approach(bool Return,bool Over)
    {
        const auto Base=P.Route.Last();
        const int Bank=Return ? 4 : 0;
        const double Sign=Return ? -1. : 1.;
        const auto Station=Return ? Goal.Center : P.Dynamics.Center;
        const auto Pivot=Station+Forward*(Sign*66.);
        const auto Hang=Mid-Forward*(Sign*82.)+Up*70.;
        const auto Rest=Over ? Pivot : Station;
        const auto Delta=(Over ? Hang : Pivot)-Rest;
        const double Pitch=Over ? Gap::Pitch : 0.;
        constexpr int N=192;
        constexpr double T=2.9;
        // В момент захвата вес свободных кистей меняет плечо: до захвата
        // оно идёт до глаза, после — до гнезда. Принять разницу угловым
        // ускорением, не требуя от другой четвёрки мгновенной смены тяги.
        double Accel=0.;
        for (int R=0;R<4;++R)
        {
            const auto& Anchor=Over ? (Return ? FarBrace[R] : Brace[R]) : Edge[R+Bank];
            Accel+=((Anchor.Head()-Pivot)|Forward)*(.01*HeadWeight/Inertia);
        }
        const double Window=Over ? .94 : 1.15;
        for (int J=1;J<=N;++J)
        {
            const double U=Return ? 1.-double(J)/N : double(J)/N;
            const double X=Smooth(U),D=Vines::Speed(U)*Sign/T;
            State.Center=Rest+Delta*X;
            State.Velocity=Delta*D;
            const double A=FMath::Min(1.,T*(Over ? U : 1.-U)/Window);
            const double V=1.-A;
            const double Tilt=.5*Accel*Window*Window*A*A*V*V*V*(1.+3.*A);
            const double Spin=Accel*Window*A*V*V*(1.+2.*A-9.*A*A);
            State.Orientation=FQuat(Side,(Return ? UE_DOUBLE_PI : 0.)+Sign*Pitch*X+Tilt)*P.Dynamics.Orientation;
            State.Omega=Side*(Sign*Pitch*D+Spin*Sign*(Over ? 1. : -1.));
            FSample B=Base;
            P.Orient(B,State.Orientation,State.Center);
            B.Seconds=T/N;
            B.OpenBeforeLoad=J==N;
            // Ориентир на оставшуюся четвёрку тот же, что на границе Load.
            // Иначе по ходу вращения накапливается внутренний распор,
            // который пришлось бы мгновенно сбросить при смене четвёрок.
            auto& Pressure=P.BoundPressure.Add(P.Route.Num());
            for (int K=0;K<8;++K)
                Pressure.Aim[0][K]=Pressure.Aim[1][K]=Aim(Return==Over ? ELoad::Upper : ELoad::Lower,K);
            FHands Out;
            for (int R=0;R<4;++R)
            {
                const int K=R+(Over ? 4-Bank : Bank);
                const auto& Foot=Over ? (Return ? FarBrace[R] : Brace[R]) : (Return ? Finish[R] : Start.Foot(R));
                const auto End=Over ? Waiting(K) : Edge[K].Head();
                const auto Arc=Over ? Side*(SideSign(K)*33.)+Up*32. : Up*24.;
                const auto Point=FMath::Lerp(Foot.Head(),End,X)+Arc*Vines::Dip(U);
                Out.Velocity[K]=(End-Foot.Head())*D+Arc*(Sign*Vines::Slope(U)/T);
                if (Over)
                {
                    Loose(B,K,Point,0.);
                    auto& Hand=B.Foot(K);
                    const double Open=Smooth((U-.32)/.5);
                    Hand.Rotation=FQuat::Slerp(Foot.Rotation,Hand.Rotation,Open);
                    Hand.Angles=GaitClaws::FreeAngles(Foot.Angles*(1.-Open));
                }
                else
                {
                    auto& Hand=B.Foot(K);
                    Hand={};
                    Hand.Point=Point;
                    Hand.Normal=Up;
                    Hand.Rotation=FQuat::Slerp(Foot.Rotation,Edge[K].Rotation,X);
                    Hand.Angles=GaitClaws::FreeAngles(FMath::Lerp(Foot.Angles,Edge[K].Angles,X));
                }
                if (J==N && (Return || !Over)) B.Foot(K)=Return ? Foot : Edge[K];
            }
            for (int K=0;K<8;++K)
            {
                const bool Ok=Over ? Wrap(B,K) : Rig.Shape(B,K,Start,1.);
                if (!Ok)
                {
                    UE_LOG(LogTemp,Display,TEXT("Gap approach %d %d: frame %d hand %d"),Return,Over,J,K);
                    return false;
                }
            }
            Store(B,Out);
        }
        return true;
    }

    // В последний полушаг все реакции уже равны нулю. Уточнить момент
    // от собственных весов и движущихся глаз по реальным гнёздам.
    bool Takeoff(FSample& B,const FHands& In,const FHands& Out,const FPlan::FPressure& Pressure)
    {
        auto Guess=State;
        for (int Pass=0;Pass<16;++Pass)
        {
            P.Orient(B,Guess.Orientation,Guess.Center);
            for (int K=0;K<8;++K)
            {
                const int I=FSample::Slot(K);
                B.Points[I].Last()=(P.Roots[I]*B.Body).InverseTransformPosition(B.Foot(K).Head());
            }
            auto Next=State;
            for (int L=0;L<2;++L)
            {
                const auto Hand=HandHalf(P,P.Route.Last(),B,In,Out,B.Seconds,L);
                FWrench W;
                for (int K=0;K<8;++K)
                {
                    const auto At=K<4 ? (P.Roots[FSample::Slot(K)]*B.Body).GetLocation() : B.Foot(K).Head();
                    W.Add((At-Guess.Center)*.01,Pressure.Aim[L][K]-Hand.Inertial[K]-Up*HeadWeight);
                }
                W.Force*=Mass/BodyMass;
                Next.Advance(W,.5*B.Seconds);
            }
            if (Next.Omega.Equals(Guess.Omega,1.e-11) && Next.Velocity.Equals(Guess.Velocity,1.e-9))
            {
                State=Next;
                return true;
            }
            Guess=Next;
        }
        return false;
    }

    bool Spring()
    {
        using namespace Gap;
        const int Base=P.Route.Num()-1;
        P.BoundWindows.Add({Base+Release,Base+Touch,Base+Count,Base+Count});
        auto Reference=State;
        FHands In;
        FVector Hands[8];
        for (int K=0;K<8;++K) Hands[K]=P.Route.Last().Foot(K).Head();
        FVector Offset,Speed,Roll,Spin;
        for (int J=1;J<=Count;++J)
        {
            FSample B=P.Route.Last();
            B.Seconds=Dt;
            B.OpenBeforeLoad=J==Release || J==Touch;
            B.Falling=J>Release && J<Touch;
            B.Ballistic=J>Release && J<=Touch;
            B.SupportNormal=Up;
            auto& Press=P.BoundPressure.Add(P.Route.Num());
            FHands Out=In;
            for (int L=0;L<2;++L)
            {
                FWrench W;
                W.Torque=Side*Moment[J-1][L];
                for (int K=0;K<8;++K)
                {
                    const auto F=Drive(K,J-.5*(1-L));
                    W.Force+=F*(Mass/BodyMass);
                    if (K<4 ? J<=Release : J>Touch)
                        Press.Aim[L][K]=F+Up*HeadWeight;
                    else
                    {
                        const auto DV=-(F+Up*HeadWeight)*(50.*Dt/HeadMass);
                        Hands[K]+=(Out.Velocity[K]+.5*DV)*(.5*Dt);
                        Out.Velocity[K]+=DV;
                    }
                }
                Reference.Advance(W,.5*Dt);
            }
            P.Orient(B,Reference.Orientation,Reference.Center);
            for (int K=0;K<8;++K)
            {
                if (K<4 ? J<=Release : J>=Touch)
                {
                    if (!Hands[K].Equals(Edge[K].Head(),1.e-5) || !Out.Velocity[K].IsNearlyZero(1.e-6)) return false;
                    B.Foot(K)=Edge[K];
                }
                else
                {
                    const double Time=FMath::Abs(J-(K<4 ? Release : Touch))*Dt;
                    Loose(B,K,Hands[K],1.-Smooth((Time-.18)/.31));
                }
            }
            if (J==Release)
            {
                if (!Takeoff(B,In,Out,Press)) return false;
            }
            else if (B.Ballistic)
            {
                if (!FlightStep(P,P.Route.Last(),B,State,In,Out)) return false;
                if (J==Touch)
                {
                    Offset=State.Center-Reference.Center;
                    Speed=State.Velocity-Reference.Velocity;
                    Roll=Turn(State.Orientation,Reference.Orientation);
                    Spin=State.Omega-Reference.Omega;
                }
            }
            else
            {
                State=Reference;
                if (J>Touch)
                {
                    // Невязку прогноза убирать управляемым торможением
                    // после захвата, сохраняя обе скорости в момент касания.
                    const double U=FMath::Min(1.,(J-Touch)*Dt),V=1.-U;
                    const double A=V*V*(1.+2.*U),D=-6.*U*V;
                    State.Center+=Offset*A+Speed*(U*V*V);
                    State.Velocity+=Offset*D+Speed*(V*(1.-3.*U));
                    State.Orientation=FQuat::MakeFromRotationVector(Roll*A+Spin*(U*V*V))*State.Orientation;
                    State.Omega+=Roll*D+Spin*(V*(1.-3.*U));
                }
            }
            P.Orient(B,State.Orientation,State.Center);
            for (int K=0;K<8;++K) if (!Wrap(B,K,J))
            {
                UE_LOG(LogTemp,Display,TEXT("Gap length %d hand %d at %s"),J,K,*(State.Center-Mid).ToString());
                return false;
            }
            Store(B,Out);
            In=Out;
        }
        return State.Center.Equals(Mid+Forward*82.+Up*70.,1.e-5) && State.Velocity.IsNearlyZero(1.e-6) &&
            State.Omega.IsNearlyZero(1.e-7) && State.Orientation.Equals(FQuat(Side,UE_DOUBLE_PI-Pitch)*P.Dynamics.Orientation,1.e-7);
    }

    bool Stow()
    {
        const auto A=P.Route.Last();
        const auto& Seats=Conditions.FindChecked(P.Host).Seats;
        constexpr int N=216;
        constexpr double T=1.8;
        for (int J=1;J<=N;++J)
        {
            const double U=1.-double(J)/N;
            FSample B=A;
            B.Seconds=T/N;
            B.OpenBeforeLoad=false;
            FHands Out;
            for (int K=0;K<4;++K)
            {
                const int I=FSample::Slot(K);
                if (!Seats[I]) return false;
                const auto Frame=P.Roots[I]*B.Body;
                const auto At=Frame.GetLocation();
                const auto Ray=A.Foot(K).Head()-At;
                const auto Elbow=(At-State.Center).GetSafeNormal()*64.+Side*(37.*SideSign(K));
                const double X=Smooth(U/.63),Y=Smooth((U-.21)/.79);
                auto& Hand=B.Foot(K);
                Hand={};
                Hand.Point=At+Elbow*(X-Y)+Ray*Y;
                Hand.Normal=Up;
                Hand.Angles=GaitClaws::FreeAngles(A.Foot(K).Angles*Smooth((U-.32)/.46));
                Hand.Rotation=FQuat::Slerp(Frame.GetRotation()*Seats[I].GetValue(),A.Foot(K).Rotation,Smooth((U-.19)/.57));
                const double DX=U<.63 ? Vines::Speed(U/.63)/.63 : 0.;
                const double DY=U>.21 ? Vines::Speed((U-.21)/.79)/.79 : 0.;
                Out.Velocity[K]=-(Elbow*(DX-DY)+Ray*DY)/T;
            }
            if (!Shape(B)) return false;
            Store(B,Out);
        }
        FSample Hold=P.Route.Last();
        Store(Hold);
        return true;
    }

    bool CrossGap(double Height)
    {
        Begin(P);
        if (Step<540. || Step>660. || !Sites(Height) || !Reach(false)) return false;
        Load(ELoad::Even,ELoad::Upper);
        if (!Approach(false,false)) return false;
        Load(ELoad::Upper,ELoad::Lower);
        if (!Approach(false,true)) return false;
        Load(ELoad::Lower,ELoad::Push);
        if (!Spring()) return false;
        Load(ELoad::Catch,ELoad::Upper);
        if (!Approach(true,true)) return false;
        Load(ELoad::Upper,ELoad::Lower);
        if (!Approach(true,false)) return false;
        Load(ELoad::Lower,ELoad::Upper);
        if (!Stow()) return false;
        return State.Center.Equals(Goal.Center,.001) && State.Orientation.Equals(Goal.Orientation.Quaternion(),1.e-8) &&
            P.PrepareDynamics(P.Route.Num()-1) && Validate(P);
    }
};
