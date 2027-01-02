// Внутри Motion::Leap::Cat. Общая порционная проверка будущего движения.
// Прогноз не публикует позу и не владеет часами.
struct FRouteCheck
{
    TSharedPtr<FPlan> Candidate;
    TSharedPtr<const FInput> Input;
    TSharedPtr<GaitPounce::FPath> Path;
    uint32 Revision=0;
    FWindowScore Score;
    TOptional<FWindowScore::FCursor> Cursor;
    TArray<FAnchor> Catches;
    bool Done=false;

    // Между порциями и в кадре команды заново запросить весь объём
    // движения. Повторно используем проверку только для неподвижных
    // мешей с неизменными коллизиями, без приёмников импульса.
    struct FSurface
    {
        TWeakObjectPtr<UStaticMesh> Mesh;
        FTransform Frame;
        FGuid Geometry;
        TArray<FName> Tags;
        ECollisionChannel Type;
        ECollisionResponse Visibility;
        bool Rated;
    };
    FBox Corridor{ForceInit};
    TMap<TWeakObjectPtr<UPrimitiveComponent>,FSurface> Surfaces;

    bool Scene(const FPlan& P,bool Capture=false)
    {
        if (Revision!=Conditions.FindChecked(P.Host).LoadRevision || !P.OnFeet() ||
            P.ForceRate()!=Input->Request.Rate || P.SpinLimit()!=Input->Request.Limit) return false;
        TSet<TWeakObjectPtr<UPrimitiveComponent>> Seen;
        for (const auto* Query:{&P.BoundsQuery,&P.ContactQuery})
        {
            TArray<FOverlapResult> Hits;
            P.Host->GetWorld()->OverlapMultiByObjectType(Hits,Corridor.GetCenter(),FQuat::Identity,
                FCollisionObjectQueryParams::AllObjects,FCollisionShape::MakeBox(Corridor.GetExtent()),*Query);
            for (const auto& Hit:Hits)
            {
                auto* C=Cast<UStaticMeshComponent>(Hit.GetComponent());
                if (!IsValid(C) || C->GetClass()!=UStaticMeshComponent::StaticClass() ||
                    !C->GetStaticMesh() || !C->GetBodySetup() || C->IsSimulatingPhysics() ||
                    !C->GetComponentVelocity().IsZero() || !IsValid(C->GetOwner()) ||
                    C->GetOwner()->Implements<UBeholderContactReceiver>()) return false;
                if (Seen.Contains(C)) continue;
                Seen.Add(C);
                const bool Rated=HasLoadLimit(C) && Math::KnowsSupport(P.Host.Get(),C->GetOwner());
                if (Capture)
                {
                    Surfaces.Add(C,FSurface{C->GetStaticMesh(),C->GetComponentTransform(),
                        C->GetBodySetup()->BodySetupGuid,C->ComponentTags,C->GetCollisionObjectType(),
                        C->GetCollisionResponseToChannel(ECC_Visibility),Rated});
                    continue;
                }
                const auto* Old=Surfaces.Find(C);
                if (!Old || Old->Mesh!=C->GetStaticMesh() || Old->Geometry!=C->GetBodySetup()->BodySetupGuid ||
                    !Old->Frame.Equals(C->GetComponentTransform(),0.) || Old->Tags!=C->ComponentTags ||
                    Old->Type!=C->GetCollisionObjectType() || Old->Rated!=Rated ||
                    Old->Visibility!=C->GetCollisionResponseToChannel(ECC_Visibility)) return false;
            }
        }
        return !Seen.IsEmpty() && Seen.Num()==Surfaces.Num();
    }

    bool CheckPortion()
    {
        auto& P=*Candidate;
        const auto Discard=[this](){Candidate.Reset(); return true;};
        if (!Cursor)
        {
            for (const auto& S:P.Route) Corridor+=P.Center(S);
            // Гнездо в пределах шара, за ним полный вылет, кисть и когти.
            double Reach=P.Radius;
            for (int I=0;I<8;++I)
                Reach=FMath::Max(Reach,P.Radius+40.*P.Limits[I]*(P.Roots[I]*P.Route[0].Body).GetScale3D().X+
                    FMath::Max(P.Eyes[I],77.*P.LidScale));
            Corridor=Corridor.ExpandBy(Reach+10.);
            if (!Scene(P,true)) return Discard();
            Cursor.Emplace(P);
        }
        else if (!Scene(P)) return Discard();
        FSweepBatch Batch;
        const double Until=FPlatformTime::Seconds()+.006;
        while (P.Checked+1<P.Route.Num())
        {
            const int J=P.Checked+1;
            const auto& A=P.Route[J-1];
            const auto& B=P.Route[J];
            // Step интегрирует те же два полушага, что PrepareDynamics.
            if (!P.Clear(A,B,Batch,true) || !Score.Step(P,J,*Cursor,P.ForceRate())) return Discard();
            for (int K=0;K<4;++K)
                if (B.Loaded(K) && !A.Loaded(K)) Catches.Add(B.Foot(K));
            P.Checked=J;
            if (FPlatformTime::Seconds()>=Until) return false;
        }
        Done=true;
        return true;
    }
};

struct FWalkPreview : FRouteCheck
{
    TArray<TFuture<TSharedPtr<GaitPounce::FPath>>> Jobs;
    int At=INDEX_NONE;
    double Tail=0.;
    FTransform EndOfSpan;

    // Искать первое пересечение внутри полушага. Скорость на нём линейна:
    // ограничиваем поиск растущим участком, даже если к концу шар тормозит.
    static double Crossing(const FForceSpan& Span,FVector Gate,FVector Along)
    {
        const double Half=.5*Span.Duration;
        for (int I=0;I<2;++I)
        {
            double L=I*Half,R=L+Half;
            const double A=Span.At(L).Velocity|Along,B=Span.At(R).Velocity|Along;
            if (FMath::Max(A,B)<=1.) continue;
            if (A<=1.) L+=Half*(1.-A)/(B-A);
            else if (B<=1.) R-=Half*(1.-B)/(A-B);
            if (((Span.At(R).Center-Gate)|Along)<=0.) continue;
            for (int Pass=0;Pass<42;++Pass)
            {
                const double Mid=.5*(L+R);
                if (((Span.At(Mid).Center-Gate)|Along)>0.) R=Mid; else L=Mid;
            }
            // Стенд запрашивает прыжок строго после порога. Оставлять
            // разрезу с обеих сторон не меньше минимального шага интегратора.
            const double T=FMath::Max(.00021,R+.000001);
            return Span.Duration-T<.00021 ? Span.Duration : T;
        }
        return 0.;
    }

    void Start(const FPlan& P,const FGoal& Approach,const FGoal& Jump,FVector Gate,FVector Along)
    {
        auto Trial=From(P);
        bool More=false;
        if (!Trial || !Still(P) || !Balanced(P) || !Walk(*Trial,Approach,More) ||
            !Trial->CanSplitDrive() || !Trial->ReachLoads.IsEmpty() || !Trial->Shell.GetLocation().IsZero()) return;
        auto State=Trial->Dynamics;
        auto Effort=Trial->Effort;
        for (int J=1;J<=Trial->Checked;++J)
        {
            FForceSpan Span;
            if (!Trial->PrepareSpan(J,State,Effort,Span,true,false)) return;
            const double Time=Crossing(Span,Gate,Along);
            if (!Time)
            {
                State=Span.Finish;
                Effort=Span.End;
                continue;
            }
            FSample S=Trial->Route[J];
            EndOfSpan=S.Body;
            Tail=Span.Duration-Time;
            if (Tail>0.)
            {
                Trial->PounceAt=J;
                Trial->PounceTail=Tail;
                GaitDynamics::FForces First;
                if (!Trial->FrameSample(J,Span.Duration-Tail,S,State,First,Effort,&Span)) return;
            }
            else
            {
                State=Span.Finish;
                Effort=Span.End;
            }
            if (((S.Body.GetLocation()-Gate)|Along)<=0. || (State.Velocity|Along)<=1.) return;
            auto Future=Trial->Continuation(S);
            Future->Dynamics=State;
            Future->Effort=Effort;
            auto Entry=From(*Future);
            if (!Entry || S.Count()!=4 || S.Partner>=0 || S.Missing) return;
            Entry->PouncePreview.Reset();
            Entry->FootDrive=true;
            const auto Data=MakeShared<FInput>();
            auto& Forecast=*P.PouncePreview;
            if (!Prepare(*Entry,Jump,*Data) || !SeedMatches(Forecast,*Data)) return;
            At=J;
            Input=Data;
            Candidate=Entry;
            Revision=Conditions.FindChecked(P.Host).LoadRevision;
            for (int I=0;I<Data->Trials.Num();++I)
            {
                // Только числа: фон не удерживает FPlan, акторов или мир.
                auto Seed=Forecast.Estimates[I].Get();
                Jobs.Add(Async(EAsyncExecution::ThreadPool,[Data,I,Seed=MoveTemp(Seed)]() mutable
                {
                    return Seeded(*Data,I,MoveTemp(Seed));
                }));
            }
            return;
        }
    }

    bool Advance()
    {
        if (Done || !Candidate) return true;
        for (const auto& Job:Jobs) if (!Job.IsReady()) return false;
        if (!Path)
        {
            for (auto& Job:Jobs)
                if (auto Solved=Job.Get(); Solved && (!Path || Solved->Score<Path->Score)) Path=Solved;
            Jobs.Reset();
            if (!Path || !Route(*Candidate,Path.ToSharedRef(),Input->Request,Input->Seed,true))
            {
                Candidate.Reset();
                return true;
            }
        }
        if (!CheckPortion()) return false;
        if (Done)
            UE_LOG(LogTemp,Display,TEXT("Bound walk forecast at %d poses %d catches %d"),At,Candidate->Route.Num(),Catches.Num());
        return true;
    }

    void Arm(FPlan& P) const
    {
        if (Done && Candidate && P.Route.IsValidIndex(At) && P.Route[At].Body.Equals(EndOfSpan,1.e-7) &&
            P.Route[At].Seconds>Tail)
        {
            P.PounceAt=At;
            P.PounceTail=Tail;
        }
    }

    bool Take(FPlan& P,const FInput& Actual,TOptional<FWindowScore>& Out)
    {
        if (!Done || !Candidate || !Input->Matches(Actual) || !Scene(P)) return false;
        auto& Expected=*Candidate;
        const auto& A=P.Route[0];
        const auto& B=Expected.Route[0];
        if (A.Count()!=B.Count() || A.Swing!=B.Swing || A.Missing!=B.Missing || !A.Body.Equals(B.Body,1.e-7) ||
            !P.Effort.Impacts.IsEmpty() || P.Tubes!=Expected.Tubes || P.Eyes!=Expected.Eyes ||
            P.Radius!=Expected.Radius || P.LidScale!=Expected.LidScale) return false;
        for (int K=0;K<8;++K)
        {
            const int I=FSample::Slot(K);
            if (A.Points[I]!=B.Points[I] || !A.Last[I].Equals(B.Last[I],1.e-9) ||
                !P.Roots[I].Equals(Expected.Roots[I],0.) || P.Limits[I]!=Expected.Limits[I] ||
                P.Widths[I]!=Expected.Widths[I] || P.Bends[I]!=Expected.Bends[I] || P.Types[I]!=Expected.Types[I] ||
                !P.Effort.Drive(K).Equals(Expected.Effort.Drive(K),1.e-8) ||
                !P.Effort.Feet[K].Equals(Expected.Effort.Feet[K],1.e-8) ||
                !P.Effort.Hands.Velocity[K].Equals(Expected.Effort.Hands.Velocity[K],1.e-7)) return false;
            if (K<4 && (A.Loaded(K)!=B.Loaded(K) || !A.Foot(K).SameSupport(B.Foot(K)) ||
                A.Foot(K).Angles!=B.Foot(K).Angles || A.Foot(K).Rotation!=B.Foot(K).Rotation)) return false;
        }
        const auto Source=Plans.FindRef(P.Host);
        if (!Source || Source->PounceAt!=At || Source->Cursor!=At-(Tail>0. ? 1 : 0) ||
            Source->BetweenSamples!=(Tail>0.) || (Tail>0. && FMath::Abs(Source->Route[At].Seconds-Tail)>1.e-10) ||
            !Source->Live(P.Host.Get())) return false;
        for (const auto& Catch:Catches) if (!P.Current(Catch)) return false;
        // Попробовать первый интервал с реальной тягой. Даже при совпадении
        // не переносить часы, импульсы и состояние из прогноза в исполнителя.
        auto State=P.Dynamics;
        auto Effort=P.Effort;
        if (!Expected.Integrate(1,State,Effort)) return false;
        Expected.Route[0]=A;
        P.Route=MoveTemp(Expected.Route);
        P.BoundWindows=MoveTemp(Expected.BoundWindows);
        P.RatesOfBody=MoveTemp(Expected.RatesOfBody);
        P.CatPath=Path;
        P.Prescribed=true;
        P.End=P.Route.Last().Body;
        P.Checked=P.TimedThrough=Expected.Checked;
        P.TimedForceRate=P.ForceRate();
        Out=Score;
        Candidate.Reset();
        UE_LOG(LogTemp,Display,TEXT("Bound walk forecast matched at %d"),At);
        return true;
    }
};
