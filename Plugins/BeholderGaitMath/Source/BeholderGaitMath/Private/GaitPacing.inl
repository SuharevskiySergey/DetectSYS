// Сквозной темп разрешён только с полностью проверенным продолжением.
// Считаем оба цикла из текущего состояния, включая торможение в конце
// второго. На стыке у них одна касательная, без стоячего хвоста первого.
void FPlan::JoinStride()
{
    if (TriedJoin || !Ahead || Handoff<=Cursor+1 || FinalSpeed || !StrideTimes.IsValidIndex(Handoff) ||
        Ahead->Baking.IsValid() || Ahead->Checked+1!=Ahead->Route.Num() ||
        !Ahead->ArrivalEnd || !Ahead->StrideTimes.IsValidIndex(Ahead->TravelEnd()) ||
        !Traffic->Moving.IsEmpty() || Prescribed || Ahead->Prescribed) return;
    TriedJoin=true;
    const FVector A=Center(Route[Handoff])-Dynamics.Center;
    const FVector B=Center(Ahead->Route[Ahead->TravelEnd()])-Center(Route[Handoff]);
    if ((A.GetSafeNormal()|B.GetSafeNormal())<.995 || !Ahead->SupportsCurrent(&Ahead->Route[0])) return;

    // Остаток уже начатого интервала может быть короче минимального
    // нового шага. Довести его до узла с прежней скоростью выхода:
    // растягивание этого остатка потребовало бы резкого торможения.
    const int Start=BetweenSamples ? Cursor+1 : Cursor;
    auto Trial=Continuation(Route[Start]);
    Trial->Dynamics=Dynamics;
    if (BetweenSamples)
    {
        GaitDynamics::FForces Forces;
        if (!Integrate(Start,Trial->Dynamics,Forces)) return;
    }
    const int Joint=Handoff-Start;
    Trial->Route.Reserve(Joint+1+Ahead->Checked);
    for (int J=Start+1;J<=Handoff;++J)
    {
        auto& S=Trial->Route.Add_GetRef(Route[J]);
        S.Seconds=StrideTimes[J];
    }
    for (int J=1;J<=Ahead->Checked;++J)
    {
        auto& S=Trial->Route.Add_GetRef(Ahead->Route[J]);
        if (J<=Ahead->TravelEnd()) S.Seconds=Ahead->StrideTimes[J];
    }
    Trial->FinalSpeed=Ahead->FinalSpeed;
    if (!Trial->PrepareDynamics(Trial->Route.Num()-1,true)) return;
    for (int J=1;J<=Joint;++J)
    {
        Route[Start+J].Seconds=Trial->Route[J].Seconds;
        RatesOfBody[Start+J]=Trial->RatesOfBody[J];
    }
    for (int J=1;J<=Ahead->Checked;++J)
        Ahead->Route[J].Seconds=Trial->Route[Joint+J].Seconds;
    JoinedStride=true;
}

// Промежуточное состояние — часть физического шага. Запрашиваем его у
// того же интегратора, затем проверяем оба новых интервала. При отказе
// сохраняются исходная пара поз и неиспользованное время.
bool FPlan::FrameSample(int J,double Seconds,FSample& Pose,GaitDynamics::FState& State,
    GaitDynamics::FForces& First,GaitDynamics::FForces& Last) const
{
    using namespace GaitDynamics;
    const auto& A=Route[J-1];
    const auto& B=Route[J];
    if (Seconds<.0002 || B.Seconds-Seconds<.0002 || A.Count()!=B.Count() ||
        A.Falling || B.Falling || A.Arrest || B.Arrest || A.Missing!=B.Missing ||
        A.PushFeet || B.PushFeet || A.RimPivot || B.RimPivot ||
        (A.Swing>=0 && B.Swing>=0 && (A.Swing!=B.Swing || A.Partner!=B.Partner))) return false;

    FState Cut=State;
    if (!Integrate(J,Cut,Last,&First)) return false;
    Cut=State;
    const double Half=B.Seconds*.5;
    Cut.Advance(First.Total,FMath::Min(Seconds,Half));
    if (Seconds>Half) Cut.Advance(Last.Total,Seconds-Half);

    const double U=Seconds/B.Seconds;
    Pose=A;
    Pose.Seconds=Seconds;
    Pose.MidSwing=Pose.OpenBeforeLoad=false;
    Pose.Drop=FMath::Lerp(A.Drop,B.Drop,U);
    Pose.Transfer=FMath::Lerp(A.Transfer,B.Transfer,U);
    Pose.ExitVelocity=Cut.Velocity;
    if (A.Swing<0) { Pose.Swing=B.Swing; Pose.Partner=B.Partner; }
    Orient(Pose,Cut.Orientation,Cut.Center);
    for (int K=0;K<A.Count();++K)
    {
        const int I=FSample::Slot(K);
        const auto Frame=Roots[I]*Pose.Body;
        const auto& From=A.Foot(K);
        const auto& To=B.Foot(K);
        auto& Foot=Pose.Foot(K);
        const auto& P=A.Points[I];
        const auto& Q=B.Points[I];
        auto& Points=Pose.Points[I];
        if (P.Num()!=41 || Q.Num()!=41) return false;
        if (K==Pose.Swing || K==Pose.Partner)
        {
            Foot.Tripod=false;
            Foot.Rotation=FQuat::Slerp(From.Rotation,To.Rotation,U);
            Foot.Angles=GaitClaws::FreeAngles(FMath::Lerp(From.Angles,To.Angles,U));
            Foot.Point+=FMath::Lerp(From.Head(),To.Head(),U)-From.Head();
        }
        else if (A.FreeSeat(I) && B.FreeSeat(I))
        {
            Foot.Point+=Frame.GetLocation()-From.Head();
            Foot.Rotation=Frame.GetRotation()*Pose.Last[I];
            continue;
        }
        else if (!A.Loaded(K) || !B.Loaded(K) || !From.SameSupport(To)) return false;

        // Компенсация поворота гнезда: опорная кисть остаётся в мире,
        // переносимая движется в той же фазе, что и корпус. У последней
        // секции должны совпадать и ось, и положение конца.
        Pose.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
        const double Length=FMath::Lerp((P[40]-P[39]).Size(),(Q[40]-Q[39]).Size(),U);
        if (Length<.0001) return false;
        Points[40]=Frame.InverseTransformPosition(Foot.Head());
        Points[39]=Points[40]-Pose.Last[I].GetAxisZ()*Length;
        const FVector Fix=Points[39]-FMath::Lerp(P[39],Q[39],U);
        for (int L=1;L<=40;++L)
        {
            if (L<39) Points[L]=FMath::Lerp(P[L],Q[L],U)+Fix*Smooth(double(L-1)/38.);
            if ((Points[L]-Points[L-1]).Size()>Limits[I]) return false;
        }
    }
    FSweepBatch Batch;
    if (!Clear(A,Pose,Batch,true) || !Clear(Pose,B,Batch,true)) return false;
    auto AtCut=State;
    if (!IntegrateSpan(A,Pose,{Cut.Velocity,Cut.Omega},AtCut,Last,&First)) return false;
    auto EndState=AtCut;
    FForces Tail;
    FSample EndPose=B;
    EndPose.Seconds-=Seconds;
    if (!IntegrateSpan(Pose,EndPose,RatesOfBody[J],EndState,Tail,nullptr)) return false;
    State=AtCut;
    return true;
}
