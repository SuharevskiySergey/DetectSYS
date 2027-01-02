// Внутри GaitSurface. Разрез кадра и целый интервал пользуются одной
// плотной интегральной кривой. Индекс следующей посадки не сдвигается.
bool FPlan::CatShape(FSample& S,const GaitPounce::FPose& Pose,double Elapsed) const
{
    const auto& Path=*CatPath;
    const auto State=Path.State(Pose);
    Orient(S,State.Orientation,State.Center);
    S.ExitVelocity=State.Velocity;
    for (int K=0;K<S.Count();++K)
    {
        const int I=FSample::Slot(K);
        auto& Foot=S.Foot(K);
        const auto Frame=Roots[I]*S.Body;
        if (K>=4)
        {
            Foot.Point=Frame.GetLocation();
            Foot.Rotation=Frame.GetRotation()*S.Last[I];
            continue;
        }
        const auto Hand=Pose.Hand[K];
        const auto At=Path.World(Hand);
        if (!Foot.Tripod)
        {
            Foot.Point=At;
            Foot.Offset=FVector::ZeroVector;
            // При выносе над гнездом отвесная кисть загибается назад в
            // собственную лапу. В воздухе следовать за осью, на подходе к
            // плите снова направить когти вниз, без накопления поворота.
            const auto Axis=(At-Frame.GetLocation()).GetSafeNormal();
            const double Lift=FMath::SmoothStep(.24,.48,Hand.Z)*FMath::SmoothStep(-.48,-.06,Axis.Z);
            const auto Turn=FQuat::FindBetweenNormals(-FVector::UpVector,Axis);
            Foot.Rotation=(FQuat::Slerp(FQuat::Identity,Turn,Lift)*Path.Down[K]).GetNormalized();
            if (Path.Linked)
            {
                const double U=FMath::SmoothStep(0.,.25,Elapsed-Path.ReleaseTime[K]);
                Foot.Rotation=FQuat::Slerp(Path.EntryRotation[K],Foot.Rotation,U);
                Foot.Angles=FMath::Lerp(Path.EntryAngles[K],Path.DownAngles[K],U);
            }
            if (Path.Surface && Foot.Grip>0.)
            {
                // Выход с уступа: пока когти не вышли из материала, проверить
                // каждый кончик на исходной плите. Нулевая реакция уже задана
                // маской интервала. Вычитание заглубления в Head не должно
                // сдвинуть свободную кисть с её интегральной траектории.
                bool Inside=false;
                for (int J=0;J<3;++J)
                {
                    const auto& Patch=Foot.Claws[J];
                    const auto Tip=At+Foot.Rotation.RotateVector(GaitClaws::Tip(J,Foot.Angles[J],LidScale));
                    if (((Tip-Patch.Point)|Patch.Normal)>=0.) continue;
                    FPatch Material;
                    if (!Probe(Tip+Patch.Normal,Tip-Patch.Normal,Material,true) ||
                        Material.Component!=Patch.Component || Material.Grip<=0. || Material.Normal.Z<.999999 ||
                        ((Material.Point-Tip)|Material.Normal)>.801) return false;
                    Inside=true;
                }
                if (Inside) Foot.Offset=-Foot.Normal*.8;
                else Foot.Grip=0.;
            }
        }
        else if (!Foot.Head().Equals(At,.0008)) return false;
        S.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
        const FVector Tip=Frame.InverseTransformPosition(Foot.Head());
        if (!CatChain(S.Points[I],Tip,S.Last[I].GetAxisZ(),Limits[I])) return false;
        // На стыке с ходьбой арка может быть ещё изогнута. Убираем только
        // её поперечное отклонение, не двигая ни гнездо, ни кисть.
        if (Path.Linked && Elapsed<.2)
        {
            const double Left=1.-FMath::SmoothStep(0.,.2,Elapsed);
            auto& Chain=S.Points[I];
            // Длину последней секции смешиваем вдоль текущей оси кисти.
            // Старый вектор изгиба здесь повернул бы кисть относительно неё.
            Chain.Last(1)-=S.Last[I].GetAxisZ()*(Path.WristDelta[K]*Left);
            for (int J=1;J<Chain.Num();++J)
            {
                if (J<Chain.Num()-2) Chain[J]+=Path.EntryBend[K][J]*Left;
                if ((Chain[J]-Chain[J-1]).Size()>Limits[I]) return false;
            }
        }
    }
    S.Falling=!S.Loaded(0) && !S.Loaded(1) && !S.Loaded(2) && !S.Loaded(3);
    return true;
}

// Реакция закреплённой кисти даёт корпусу усилие в гнезде, а весу
// навершия — опору в центре кисти. Момент берём из той же квадратуры,
// что и FInterval::Torque. Независимого скручивания привода здесь нет.
struct FStrideContact
{
    FVector Forces[3];

    bool Resolve(const GaitPounce::FPath& Path,const GaitPounce::FInterval& Step,
        const FAnchor& Foot,int K,double Until,double Width=0.)
    {
        const auto Mean=(Foot.Claws[0].Point+Foot.Claws[1].Point+Foot.Claws[2].Point)/3.;
        const auto Hand=Step.Start.Hand[K];
        const auto End=Step.At(1.);
        const auto A=Step.Drive[K]+Step.Push[K];
        const auto M0=Step.SupportMoment(Step.Start,K,A);
        const auto M1=Step.SupportMoment(End,K,A+Step.Change[K]);
        auto Moment=[&](double U)
        {
            const double T=U*Step.Dt;
            const auto G=Step.Start.G+Step.Start.V*T+(Step.Accel+Step.Jerk*(U/3.))*(.5*T*T);
            return M0+(M1-M0)*U+((G-Hand)^(A+Step.Change[K]*U));
        };
        const double Mid=Until-.5*Width,D=.38729833462074169*Width;
        const auto Total=Path.Frame.RotateVector(Step.Reaction(K,Mid));
        const auto Couple=Width ? (Moment(Mid-D)+Moment(Mid+D))*(5./18.)+Moment(Mid)*(4./9.) : Moment(Mid);
        const auto Target=Path.Frame.RotateVector(Couple)+(((Path.World(Hand)-Mean)*.01)^Total);
        return Distribute(Foot,Mean,Total,Target);
    }

    bool Distribute(const FAnchor& Foot,FVector Mean,FVector Total,FVector Target)
    {
        // Минимальная по норме добавка без изменения суммы сил:
        // f_i = F/3 + w × r_i,  (Σ (|r_i|² I − r_i r_iᵀ)) w = M.
        FVector R[3],Col[3];
        for (auto& Axis:Col) Axis=FVector::ZeroVector;
        for (int I=0;I<3;++I)
        {
            R[I]=(Foot.Claws[I].Point-Mean)*.01;
            for (int J=0;J<3;++J)
            {
                Col[J][J]+=R[I].SizeSquared();
                Col[J]-=R[I]*R[I][J];
            }
        }
        const double Det=Col[0]|(Col[1]^Col[2]);
        if (!(Det>1.e-14)) return false;
        const auto W=((Col[1]^Col[2])*Target.X+(Col[2]^Col[0])*Target.Y+(Col[0]^Col[1])*Target.Z)/Det;
        auto Sum=FVector::ZeroVector,Torque=Sum;
        for (int I=0;I<3;++I)
        {
            Forces[I]=Total/3.+(W^R[I]);
            Sum+=Forces[I];
            Torque+=R[I]^Forces[I];
        }
        return Sum.Equals(Total,.00001) && Torque.Equals(Target,.00001);
    }
};

bool FPlan::CatAdvance(int J,double Seconds,GaitDynamics::FState& State,GaitDynamics::FForces& Forces,
    GaitDynamics::FForces* First,FSample* Partial) const
{
    using namespace GaitDynamics;
    const auto& Path=*CatPath;
    const auto& A=Route[J-1];
    const auto& B=Route[J];
    const auto Slice=Path.Slices[J];
    const auto& Step=Path.Steps[Slice.Step];
    const double U=Slice.Until-B.Seconds/Step.Dt;
    const double V=Partial ? U+Seconds/Step.Dt : Slice.Until;
    const bool Kick=!Path.Pace.Num() && U<1.e-10 && !Step.Mask && Slice.Step>0 && Path.Steps[Slice.Step-1].Mask;
    if (Seconds<=0. || V>1.+1.e-9 || U< -1.e-9 || !OnFeet() || ForceRate()!=3500.) return false;
    const auto Base=Kick ? Path.Steps[Slice.Step-1].At(1.) : Step.At(U);
    const auto Entry=Path.State(Base);
    if (!State.Center.Equals(Entry.Center,.00001) || !State.Orientation.Equals(Entry.Orientation,1.e-8) ||
        !State.Velocity.Equals(Entry.Velocity,.00001) || !State.Omega.Equals(Entry.Omega,1.e-7)) return false;
    const auto ExitPose=Step.At(V);
    const auto Final=Path.State(ExitPose);
    if (Partial)
    {
        *Partial=A;
        Partial->Swing=INDEX_NONE;
        Partial->Seconds=Seconds;
        Partial->OpenBeforeLoad=false;
        for (int K=0;K<4;++K)
            if (!Step.Held(K)) Partial->Feet[K].Tripod=false;
        FSweepBatch Batch;
        if (!CatShape(*Partial,ExitPose,Slice.Elapsed-B.Seconds+Seconds) ||
            !Clear(A,*Partial,Batch,true) || !Clear(*Partial,B,Batch,true)) return false;
    }
    const auto& Pose=Partial ? *Partial : B;
    if (!Center(Pose).Equals(Final.Center,1.e-6) || !Pose.Body.GetRotation().Equals(Final.Orientation,1.e-8) ||
        Final.Omega.Size()>SpinLimit()) return false;
    const auto Up=FVector::UpVector;
    auto Load=[&](double T,const GaitPounce::FPose& Part,FForces& Out)
    {
        const auto Alpha=Step.Angular(Part,T),W=Part.Omega();
        auto Rotating=[&](FVector R){return (Alpha^R)+(W^(W^R));};
        const auto Acc=Step.Accel+Step.Jerk*T-Rotating(Part.Bias());
        Out.Hands.Coupled=true;
        for (int K=0;K<8;++K)
        {
            if (K>=4)
            {
                // Верхние глаза не участвуют в толчке. Удержание в гнезде
                // воспринимает только инерцию, привод продолжает нести вес.
                const auto Arm=Part.Q.RotateVector(GaitPounce::Arm(K));
                Out.Hands.Velocity[K]=Path.Frame.RotateVector(Part.Velocity()+(W^Arm))*100.;
                Out.Hands.Inertial[K]=Path.Frame.RotateVector(Acc+Rotating(Arm))*HeadMass;
                Out.Hands.Seat[K]=-Out.Hands.Inertial[K];
                if (Path.Linked)
                {
                    const auto Delta=Path.SeatDelta[K-4];
                    const double Time=Slice.Elapsed-(Slice.Until-T)*Step.Dt;
                    Out.Hands.Seat[K]-=Delta-Delta.GetClampedToMaxSize(Time*ForceRate());
                }
                continue;
            }
            const auto Drive=Path.Frame.RotateVector(Step.Drive[K]+Step.Change[K]*T);
            Out.Hands.Velocity[K]=Path.Frame.RotateVector(Part.Speed[K])*100.;
            if (Step.Held(K))
            {
                Out.Hands.Suspension[K]=Path.Frame.RotateVector(Step.Push[K]);
                Out.Feet[K]=Drive+Out.Hands.Suspension[K]+Up*HeadWeight;
            }
            else Out.Hands.Inertial[K]=-Drive-Up*HeadWeight;
            if (Kick) Out.Hands.Tension[K]=Step.Impulse[K];
        }
        Out.Total.Force=Path.Frame.RotateVector(Acc+Up*Gravity)*Mass;
        Out.Total.Torque=Path.Frame.RotateVector(Alpha)*Inertia;
    };
    FForces Mid,Last;
    Load(.5*(U+V),Step.At(.5*(U+V)),Mid);
    Load(V,ExitPose,Last);
    for (int K=0;K<4;++K)
    {
        if (!Forces.Hands.Velocity[K].Equals(Path.Frame.RotateVector(Base.Speed[K])*100.,.00001)) return false;
        if (!Step.Held(K)) continue;
        const auto StartLoad=Mid.Feet[K]*2.-Last.Feet[K];
        // Обычный шаг может уже тянуть когтями за пол. При передаче
        // не усиливать этот натяг и не отпускать захват скачком.
        const double Floor=Path.Surface ? FMath::Min(0.,Forces.Feet[K].Z) : Slice.Step<Path.WalkIntervals ?
            FMath::Min(0.,Path.Steps[0].Reaction(K,0.).Z) : 0.;
        if (!A.Loaded(K) || !Pose.Loaded(K) || StartLoad.Z<Floor-.0001 || Last.Feet[K].Z<Floor-.0001 ||
            FMath::Max(StartLoad.Size(),Last.Feet[K].Size())>MaterialLoad(*this,Pose.Foot(K)))
        {
            UE_LOG(LogTemp,Verbose,TEXT("Bound load refused step %d slot %d held %d/%d floor %.6f z %.6f to %.6f"),
                Slice.Step,2*K,A.Loaded(K),Pose.Loaded(K),Floor,StartLoad.Z,Last.Feet[K].Z);
            return false;
        }
        if (Path.Pace.Num())
        {
            const auto& Foot=Pose.Foot(K);
            for (double At:{U,.5*(U+V),V})
            {
                FStrideContact Tips;
                if (!Tips.Resolve(Path,Step,Foot,K,At)) return false;
                for (int I=0;I<3;++I)
                    if (Tips.Forces[I].Size()>SurfaceStrength(*this,Foot.Claws[I]))
                    {
                        UE_LOG(LogTemp,Verbose,TEXT("Bound tip overload step %d slot %d toe %d force %.3f limit %.3f"),
                            Slice.Step,2*K,I,Tips.Forces[I].Size(),SurfaceStrength(*this,Foot.Claws[I]));
                        return false;
                    }
            }
        }
    }
    if (!LimitEffort(Pose,Forces,Mid,Seconds*.5,nullptr,J,0.,true) ||
        !LimitEffort(Pose,Mid,Last,Seconds*.5,nullptr,J,0.,true))
    {
        UE_LOG(LogTemp,Verbose,TEXT("Bound drive refused step %d at %s"),Slice.Step,*Final.Center.ToString());
        return false;
    }
    State=Final;
    Forces=MoveTemp(Last);
    if (First) *First=MoveTemp(Mid);
    return true;
}
