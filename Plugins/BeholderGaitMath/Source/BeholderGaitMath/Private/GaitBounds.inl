// Внутри Motion. Один запрос охватывает и последнюю амортизацию.
// В отличие от прыжка к цели на прежних опорах, вся стойка должна
// переместиться на заказанное расстояние за заданное число отрывов.
namespace Leap
{
struct FBounds
{
    FPlan& P;
    const FGoal& Goal;
    const FSample Start;
    FaceStride::FPlanner Rig;
    FStroke Stroke;
    FState State;
    FVector Forward,Side;
    const FVector Up=FVector::UpVector;
    double Step;
    double AirReach=0.; // вынос кистей именно в безопорной фазе, см
    FAnchor Brace[4];

    FBounds(FPlan& Plan,const FGoal& Target):P(Plan),Goal(Target),Start(P.Route[0]),Rig(P),State(P.Dynamics),
        Forward(State.Orientation.GetAxisX()),Side(State.Orientation.GetAxisY()),
        Step(((Goal.Center-State.Center)|Forward)/Goal.Bounds) {}

    bool Site(const FAnchor& Seed,FVector At,FAnchor& Hit) const
    {
        Hit={};
        return P.Probe(At+Up*5.,At-Up*5.,Hit) && Hit.Normal.Z>.99999 && !Hit.Grip &&
            P.Plant(Seed,Hit,0.) && !Hit.SplitGrip() && FMath::Abs(Hit.Point.Z-At.Z)<.001;
    }

    bool Shape(FSample& B,double Blend=1.)
    {
        for (int K=0;K<8;++K)
            if (!Rig.Shape(B,K,Start,K<4 ? Blend : 1.))
            {
                UE_LOG(LogTemp,Verbose,TEXT("Bound reach %d slot %d center %s"),P.Route.Num(),FSample::Slot(K),
                    *P.Center(B).ToString());
                return false;
            }
        return true;
    }

    void Store(FSample& B,FHands Out={})
    {
        Out.Coupled=true;
        P.Route.Last().TailHands=MakeShared<FHands>(Out);
        B.TailHands.Reset();
        B.ExitVelocity=State.Velocity;
        P.RatesOfBody.Add({State.Velocity,State.Omega});
        P.Route.Add(MoveTemp(B));
    }

    // Переносить нагрузку частями: даже при неподвижном корпусе время
    // и фактические реакции должны меняться в каждом кадре.
    void Share(bool Fold)
    {
        constexpr int N=40;
        // Последний полушаг амортизации ещё имеет ускорение. Сначала
        // довести его до нуля, затем начать перенос веса на одну четвёрку.
        for (int J=Fold ? -1 : 0;J<N;++J)
        {
            FSample B=P.Route.Last();
            B.Seconds=J<0 ? 1./120. : .32/N;
            B.OpenBeforeLoad=Fold && J+1==N;
            auto& Press=P.BoundPressure.Add(P.Route.Num());
            for (int Half=0;Half<2;++Half)
            {
                const double T=J<0 ? 0. : (J+.5*(Half+1))/N;
                const double Share=(Fold ? 1.-T : T)*.125;
                for (int K=0;K<8;++K)
                    Press.Aim[Half][K]=Up*(Weight*(K<4 ? .25-Share : Share));
            }
            Store(B);
        }
        if (!Fold) P.LaunchBalance=P.Route.Num()-1;
    }

    // Вывести резерв снаружи от четырёх неподвижных ходовых лап.
    // Обратный ход начинается только после полной разгрузки резерва.
    bool Reach(bool Fold)
    {
        const FSample Source=P.Route.Last();
        constexpr double T=1.8;
        constexpr int N=216;
        for (int J=1;J<=N;++J)
        {
            const double U=Fold ? 1.-double(J)/N : double(J)/N;
            FSample B=Source;
            B.Seconds=T/N;
            B.OpenBeforeLoad=J==N;
            FHands Out;
            for (int K=4;K<8;++K)
            {
                const auto& Base=Start.Foot(K);
                const auto& SiteHere=Fold ? Source.Foot(K) : Brace[K-4];
                auto& Hand=B.Foot(K);
                const auto Socket=P.Roots[FSample::Slot(K)]*B.Body;
                const auto At=Socket.GetLocation();
                const auto Ray=SiteHere.Head()-At;
                const auto Away=(At-State.Center).GetSafeNormal();
                // Сначала вытягивание по оси гнезда, затем обход локтя
                // нижней лапы и спуск на заранее проверенные три кончика.
                const auto Elbow=Away*64.+Side*(FMath::Sign(Away|Side)*37.);
                const double A=Smooth(U/.63),D=Smooth((U-.21)/.79);
                Hand={};
                Hand.Point=At+Elbow*(A-D)+Ray*D;
                Hand.Normal=Up;
                Hand.Rotation=FQuat::Slerp(Base.Rotation,SiteHere.Rotation,Smooth((U-.19)/.57));
                Hand.Angles=GaitClaws::FreeAngles(SiteHere.Angles*Smooth((U-.32)/.46));
                if (J==N && !Fold) Hand=SiteHere;
                const double DA=U<.63 ? Vines::Speed(U/.63)/.63 : 0.;
                const double DD=U>.21 ? Vines::Speed((U-.21)/.79)/.79 : 0.;
                Out.Velocity[K]=(Elbow*(DA-DD)+Ray*DD)*((Fold ? -1. : 1.)/T);
            }
            if (!Shape(B,Fold ? 1. : Smooth(2.*U))) return false;
            Store(B,Out);
        }
        if (!Fold) Share(false);
        else
        {
            FSample Hold=P.Route.Last();
            Hold.OpenBeforeLoad=false;
            Hold.Seconds=1./120.;
            Store(Hold);
        }
        return true;
    }

    // Квинтика скорости без отката на приседе. Последний интервал —
    // постоянная горизонтальная и угловая скорость: в самом конце
    // разгрузки уже нет опор для создания момента или бокового усилия.
    bool Ground(bool Brake,FVector Rest,double Carry,double LaunchX,double Range)
    {
        const int N=Stroke.Acceleration.Num();
        const double H=Stroke.Half,T=(N-2)*H;
        const auto Base=P.Route.Last();
        const auto Sign=Brake ? -1. : 1.;
        const double V=Brake ? (State.Velocity|Forward) : LaunchX;
        // Вынос кистей вперёд под центром шара даёт ему угловой
        // импульс. Часть принять наклоном, часть — встречным вращением.
        const double Offset=Brake ? (Rest-State.Center)|Forward :
            .5*(Range+8.*HeadMass/BodyMass*AirReach-V*Stroke.Air);
        // Если корпус обгоняет кисти, после отрыва вес восьми глаз
        // действует позади центра. Встретить этот момент с запасом вращения.
        const double Lead=.5*(Range-AirReach);
        const auto Spin=Brake ? State.Omega : Side*(4.*HeadWeight*Lead*.01*Stroke.Air/Inertia-.009*AirReach/Stroke.Air);
        const auto Face=P.Dynamics.Orientation;
        const auto End=Brake ? State.Orientation : FQuat(Side,-.008*AirReach)*Face;
        const auto Theta=Turn(End,Face)-Spin*(Sign*2.*H);
        const double Rise=2.*(Offset-Carry*T-V*2.*H)/(V-Carry);
        if (Rise<=0. || Rise>T) return false;
        for (int J=0;J<N;J+=2)
        {
            for (int L=0;L<2;++L)
            {
                const int I=Brake ? N-1-J-L : J+L;
                const double DV=Stroke.Acceleration[I]*H;
                State.Center.Z+=(State.Velocity.Z+.5*DV)*H;
                State.Velocity.Z+=DV;
            }
            const double S=(Brake ? N-J-2 : J+2)*H;
            const double U=FMath::Min(S/T,1.),R=1.-U;
            const double Tail=FMath::Max(0.,S-T);
            const double F=Smooth(U),D=Vines::Speed(U)/T;
            const double L1=-T*U*U*U*R*(1.+3.*R);
            const double D1=U*U*(1.+2.*R-15.*R*R);
            const double X=FMath::Clamp((S-T+Rise)/Rise,0.,1.);
            const double Area=X*X*X*X*(2.5+X*(-3.+X));
            const double Height=State.Center.Z;
            State.Center=Rest+Forward*(Sign*(Carry*S+(V-Carry)*(Rise*Area+Tail)));
            State.Center.Z=Height;
            State.Velocity=Forward*FMath::Lerp(Carry,V,Smooth(X))+Up*State.Velocity.Z;
            State.Orientation=(FQuat::MakeFromRotationVector(Theta*F+Spin*(Sign*(L1+Tail)))*Face).GetNormalized();
            State.Omega=Theta*(Sign*D)+Spin*D1;
            FSample B=Base;
            B.Seconds=2.*H;
            B.Falling=B.Ballistic=false;
            B.OpenBeforeLoad=!Brake && J+2==N;
            P.Orient(B,State.Orientation,State.Center);
            if (!Shape(B)) return false;
            Store(B);
        }
        return true;
    }

    bool Flight()
    {
        const FSample Launch=P.Route.Last();
        const int N=4*FMath::CeilToInt(Stroke.Air*40.);
        FHands Hands;
        FAnchor Sites[8];
        for (int K=0;K<8;++K)
        {
            const auto& A=Launch.Foot(K);
            if (!Site(A,A.Point+Forward*AirReach,Sites[K]) ||
                !(Sites[K].Head()-A.Head()).Equals(Forward*AirReach,.001)) return false;
        }
        for (int J=1;J<=N;++J)
        {
            const double U=double(J)/N;
            const double Rate=16.*(U*U-2.*FMath::Square(FMath::Max(U-.25,0.))+
                2.*FMath::Square(FMath::Max(U-.75,0.)));
            FSample B=Launch;
            B.Seconds=Stroke.Air/N;
            B.Ballistic=true;
            B.Falling=J<N;
            B.OpenBeforeLoad=J==N;
            FHands Out;
            for (int K=0;K<8;++K)
            {
                auto& Hand=B.Foot(K);
                Hand=Sites[K];
                if (J==N) continue;
                Hand.Tripod=false;
                const auto Delta=Hand.Head()-Launch.Foot(K).Head();
                const double Lift=32.*FMath::Cube(Stroke.Air);
                Hand.Point+=Delta*(FreeSwing(U)-1.)+Up*(Lift*Vines::Dip(U));
                Out.Velocity[K]=(Delta*Rate+Up*(Lift*Vines::Slope(U)))/Stroke.Air;
            }
            if (!FlightStep(P,P.Route.Last(),B,State,Hands,Out) || !Shape(B)) return false;
            Store(B,Out);
            Hands=Out;
        }
        return true;
    }

    // После приземления подобрать лапы под уходящий вперёд корпус.
    // У каждой четвёрки один перенос. В середине обе уже держат свои
    // места, но новая четвёрка ещё принимает вес со старой.
    static constexpr double Level=1./120.,Shift=.28,SwingTime=1.28,LinkTime=Level+4.*Shift+2.*SwingTime;
    bool Gather(FVector End,bool Last)
    {
        const auto StartAt=State.Center;
        const auto Delta=End-StartAt;
        const auto Face=P.Dynamics.Orientation;
        auto Flow=[&](double Time)
        {
            double X=Time,D=1.;
            // На последнем цикле ускорять и тормозить только внутри
            // переносов. Тогда на передачах веса ускорение равно нулю.
            auto Change=[&](double StartTime,double DV)
            {
                const double U=FMath::Clamp((Time-StartTime)/SwingTime,0.,1.);
                X+=DV*(SwingTime*U*U*U*U*(2.5+U*(-3.+U))+FMath::Max(0.,Time-StartTime-SwingTime));
                D+=DV*Smooth(U);
            };
            if (Last)
            {
                Change(Level+Shift,.5);
                Change(Level+3.*Shift+SwingTime,-1.5);
            }
            State.Center=StartAt+Delta*(X/LinkTime);
            State.Velocity=Delta*(D/LinkTime);
        };
        double Time=0.;
        auto Relay=[&](double A,double B,double Duration)
        {
            const int N=FMath::RoundToInt(80.*Duration);
            for (int J=1;J<=N;++J)
            {
                FSample S=P.Route.Last();
                S.Seconds=Duration/N;
                S.OpenBeforeLoad=J==N;
                Flow(Time+J*S.Seconds);
                P.Orient(S,Face,State.Center);
                if (!Shape(S)) return false;
                auto& Pressure=P.BoundPressure.Add(P.Route.Num());
                for (int H=0;H<2;++H)
                {
                    const double Upper=FMath::Lerp(A,B,(J-.5*(1-H))/N);
                    for (int K=0;K<8;++K)
                        Pressure.Aim[H][K]=Up*(Weight*.25*(K<4 ? 1.-Upper : Upper));
                }
                Store(S);
            }
            Time+=Duration;
            return true;
        };
        // Сначала погасить остаток вертикального ускорения. При одновременной
        // передаче нагрузки пришлось бы сложить оба приращения усилия.
        if (!Relay(.5,.5,Level) || !Relay(.5,1.,Shift)) return false;
        for (int Bank:{0,4})
        {
            if (Bank && !Relay(1.,0.,2.*Shift)) return false;
            const auto Base=P.Route.Last();
            FAnchor Next[4];
            double A=0.,B=0.;
            const auto From=State.Center;
            Flow(Time+SwingTime);
            for (int K=Bank;K<Bank+4;++K)
            {
                const auto& Foot=Base.Foot(K);
                auto& At=Next[K-Bank];
                const auto Advance=Forward*(Step-AirReach);
                if (!Site(Foot,Foot.Point+Advance,At) || !(At.Head()-Foot.Head()).Equals(Advance,.001)) return false;
                // Согласовать смену плеча веса кистей в обоих концах дуги.
                A+=((Foot.Head()-From)|Forward)*(.01*HeadWeight/Inertia);
                B+=((At.Head()-State.Center)|Forward)*(.01*HeadWeight/Inertia);
            }
            constexpr int N=128;
            for (int J=1;J<=N;++J)
            {
                const double U=double(J)/N,R=1.-U;
                const double M=A*R*R*(1.+4.*U)+B*U*U*(1.+4.*R),V=U*R;
                const double DM=A*R*(2.-12.*U)+B*U*(12.*R-2.);
                const double Angle=.5*SwingTime*SwingTime*V*V*M;
                FSample S=Base;
                S.Seconds=SwingTime/N;
                S.OpenBeforeLoad=J==N;
                Flow(Time+SwingTime*U);
                State.Orientation=FQuat(Side,Angle)*Face;
                State.Omega=Side*(SwingTime*V*((R-U)*M+.5*V*DM));
                P.Orient(S,State.Orientation,State.Center);
                FHands Hands;
                for (int K=Bank;K<Bank+4;++K)
                {
                    const auto& Foot=Base.Foot(K);
                    const auto& Target=Next[K-Bank];
                    const auto Arc=Up*20.+Side*((K%2 ? 1. : -1.)*(Bank ? 32. : -26.));
                    auto& Hand=S.Foot(K);
                    if (J==N) { Hand=Target; continue; }
                    Hand.Tripod=false;
                    Hand.Point=FMath::Lerp(Foot.Point,Target.Point,Smooth(U))+Arc*Vines::Dip(U);
                    Hands.Velocity[K]=((Target.Point-Foot.Point)*Vines::Speed(U)+Arc*Vines::Slope(U))/SwingTime;
                }
                if (!Shape(S)) return false;
                Store(S,Hands);
            }
            Time+=SwingTime;
        }
        return Relay(0.,.5,Shift);
    }

    bool Try(double Air,double Depth)
    {
        Begin(P);
        P.BoundWindows.Reset();
        P.BoundPressure.Reset();
        State=P.Dynamics;
        // У восьми одновременных опор удвоен градиент СУММАРНОЙ
        // реакции. Каждый отдельный вектор проверяет LimitEffort.
        if (!Stroke.Build(BodyMass,Depth,Air,2.*P.ForceRate()*.92) || !Reach(false)) return false;
        for (int I=0;I<Goal.Bounds;++I)
        {
            const FVector At=P.Dynamics.Center+Forward*(I*Step);
            const bool Long=Step>AirReach;
            const double Range=Long ? .65*Step : Step;
            const double Speed=Long ? .64*Step : .38*Step/Air;
            const double Carry=Long ? (Step-Range)/LinkTime : .075*Step;
            if (!Ground(false,At,I ? Carry : 0.,Speed,Range)) return false;
            const int Launch=P.Route.Num()-1;
            if (!Flight()) return false;
            const int Land=P.Route.Num()-1;
            const bool Last=I+1==Goal.Bounds;
            if (!Ground(true,At+Forward*Range,Long || !Last ? Carry : 0.,Speed,Range)) return false;
            const int Bottom=P.Route.Num()-1;
            if (Long && !Gather(At+Forward*Step,Last)) return false;
            P.BoundWindows.Add({Launch,Land,Bottom,P.Route.Num()-1});
        }
        if (!State.Center.Equals(Goal.Center,.001) || !State.Velocity.IsNearlyZero(1.e-7) ||
            !State.Omega.IsNearlyZero(1.e-8) || !State.Orientation.Equals(Goal.Orientation.Quaternion(),1.e-8)) return false;
        Share(true);
        if (!Reach(true)) return false;
        UE_LOG(LogTemp,Verbose,TEXT("Bound trial %.2f air %.4f depth %.2f transfer %d launch %d land %d"),
            Step,Air,Depth,P.LaunchBalance,P.BoundWindows[0].Launch,P.BoundWindows[0].Landing);
        // Не выполнять тысячи трассировок для уже невозможного толчка.
        return P.PrepareDynamics(P.Route.Num()-1) && Validate(P);
    }
};

#include "GaitGap.inl"
#include "GaitCatPlan.inl"

static bool Bounds(FPlan& P,const FGoal& Goal,TOptional<FWindowScore>& CheckedScore)
{
    const auto& S=P.Route[0];
    const auto& Q=P.Dynamics.Orientation;
    const auto Delta=Goal.Center-P.Dynamics.Center;
    const bool Feline=Goal.Pounce || Goal.CruiseSpeed>0. || P.Host->ActorHasTag("BeholderJumpStand");
    const auto& Current=Conditions.FindChecked(P.Host).Order;
    const bool Walking=Current && Current->Method=="Walk" && !Current->Reached;
    const bool OnStride=Feline && !Goal.WalkApproach && P.Effort.Hands.Coupled &&
        (Walking || (P.Dynamics.Velocity|Delta.GetSafeNormal2D())>.001);
    const bool Link=OnStride && Goal.Pounce && Goal.Bounds==1 && S.Count()==4 && !S.Falling &&
        !S.Arrest && S.Partner<0 && S.Swing<4 && P.Effort.Field.Spent==0.;
    if (!IsTelekinesisSuppressed(P.Host.Get()) || (!OnStride && (!Still(P) || !Balanced(P))) || S.Missing ||
        Holds(S)!=(Link && S.Swing>=0 ? 3 : 4) || (!Link && S.Swing>=0) || Q.GetAxisZ().Z<(Link ? .995 : .999999) ||
        (!Goal.Velocity.IsZero() && !(Goal.CruiseSpeed>0. && !Goal.Jump && Current && Current->Navigator==P.Owner)) ||
        !Goal.AngularVelocity.IsZero() || Delta.Size2D()<.001 ||
        (!Feline && ((Delta|Q.GetAxisX())<=0. || FMath::Abs(Delta.Z)>.001 ||
                     FMath::Abs(Delta|Q.GetAxisY())>.001))) return false;
    for (int K=0;K<4;++K)
        if ((K!=S.Swing && (!S.Loaded(K) || S.Feet[K].Normal.Z<.99999 || S.Feet[K].Grip)) ||
            !S.Points[2*K+1].Last().IsZero()) return false;
    P.FootDrive=true;
    if (Feline) return Cat::Build(P,Goal,CheckedScore);
    if (!UpperSeats(P)) return false;
    FGap Jump(P,Goal);
    const double Height=P.Dynamics.Center.Z-S.Feet[0].Point.Z;
    // Изменение мирового ускорения свободной кисти ограничено Rate/m.
    // От нулевых v,a до нулевых v,a за t: вынос не более j*t³/32.
    const double Rate=P.ForceRate();
    if (!(Rate>0.) || Rate>1.e6 || Height<=68.) return false;
    const bool Exchange=(FQuat(Jump.Side,UE_DOUBLE_PI)*Q).Equals(Goal.Orientation.Quaternion(),1.e-8);
    if (!Exchange && !Q.Equals(Goal.Orientation.Quaternion(),1.e-8)) return false;
    // Четыре места снаружи от локтей ходовых лап.
    for (int K=4;K<8;++K)
    {
        const auto Axis=(P.HandAt(S,K)-P.Dynamics.Center).GetSafeNormal();
        const auto At=P.Dynamics.Center+Jump.Forward*(FMath::Sign(Axis|Jump.Forward)*36.)+
            Jump.Side*(FMath::Sign(Axis|Jump.Side)*109.)-Jump.Up*Height;
        if (!Jump.Site(S.Foot(K),At,Jump.Brace[K-4])) return false;
    }
    if (Exchange) return Goal.Bounds==1 && Jump.CrossGap(Height) && P.PrepareUpperRigs();
    Jump.AirReach=Jump.Step>10. ? 5. : Jump.Step;
    const double MinAir=FMath::Pow(32.*Jump.AirReach*HeadMass/(Rate*100.),1./3.);
    for (double Air:{MinAir*1.135,MinAir*1.18})
    {
        if (Air>.9 || Air<.04) continue;
        for (double Depth:{Height-67.,Height-58.})
            if (Jump.Try(Air,Depth)) return P.PrepareUpperRigs();
    }
    return false;
}
}
