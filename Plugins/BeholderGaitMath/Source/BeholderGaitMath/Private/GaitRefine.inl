// При редких кадрах короткая дуга может закончиться раньше, чем
// опубликованы перенос веса, середина взмаха, раскрытие и касание.
// Зарезервировать время на самой дуге до первого отрыва. Увеличение
// длительности меняет производные, включая обе соседние опоры.
static void PaceLandings(FPlan& P,int Last,double Period,TFunctionRef<void()> Update)
{
    TArray<double> Original;
    int Start=0;
    double Time=0.;
    for (int J=1;J<=Last;++J)
    {
        Time+=P.Route[J].Seconds;
        if (P.Route[J].Swing>=0 || P.Route[J-1].Swing<0) continue;
        int Lift=J-1,Mid=0,Open=0;
        for (;Lift>Start && P.Route[Lift].Swing>=0;--Lift)
        {
            if (P.Route[Lift].MidSwing) Mid=Lift;
            if (P.Route[Lift].OpenBeforeLoad) Open=Lift;
        }
        const double Target=(3.+double(Lift>Start))*Period;
        if (Time<Target && Mid && Open>Mid)
        {
            if (Original.IsEmpty())
            {
                Original.SetNumZeroed(Last+1);
                for (int I=1;I<=Last;++I) Original[I]=P.Route[I].Seconds;
            }
            double Swing=0.;
            for (int I=Lift+1;I<=J;++I) Swing+=Original[I];
            const double Ratio=1.+(Target-Time)/Swing;
            for (int I=Lift+1;I<=J;++I) P.Route[I].Seconds*=Ratio;
        }
        Time=0.;
        Start=J;
    }
    if (Original.IsEmpty()) return;
    Update();
    auto State=P.Dynamics;
    auto Loads=P.Effort;
    for (int J=1;J<=Last;++J)
        if (!P.Integrate(J,State,Loads))
        {
            for (int I=1;I<=Last;++I) P.Route[I].Seconds=Original[I];
            Update();
            UE_LOG(LogTemp,Verbose,TEXT("Landing clock declined at %d"),J);
            return;
        }
    UE_LOG(LogTemp,Verbose,TEXT("Landing clock period %.5f at %s"),Period,*P.Dynamics.Center.ToString());
}

// После растяжения соседей перегруженного отсчёта на дуге часто
// остаётся большой запас. Ищем более короткий график на той же геометрии.
// Каждый вариант начинается с фактических девяти скоростей и восьми тяг.
// При уточнении шага ограничиваем изменение темпа по физическому времени,
// независимо от числа отсчётов между захватами.
static bool RefineClock(FPlan& P,int Last,TConstArrayView<double> Minimum,TFunctionRef<void()> Update,
    bool Walking=false)
{
    using namespace GaitDynamics;
    const double Rate=P.ForceRate();
    TArray<double> Best,Gain,Trial;
    Best.SetNumZeroed(Last+1);
    Gain.SetNumZeroed(Last+1);
    Trial.SetNumZeroed(Last+1);
    double Original=0.;
    for (int J=1;J<=Last;++J) Original+=Best[J]=P.Route[J].Seconds;
    const bool LongArc=Last>128;
    const bool Grade=Walking && LongArc && P.Vault && P.Route[1].TerrainDt>0.;
    auto Restore=[&](int J,double Stretch,int Pass)
    {
        // Неудачная стыковка в конце длинного пути не отменяет ускорение
        // в его начале. Если перегрузка переходит на соседей, постепенно
        // расширить зону возврата к уже проверенным интервалам.
        const int Neighbors=Walking ? 2+Pass : LongArc ? 2+Pass/2 : 2;
        const double Keep=Walking ? (Stretch>1.15 || Pass>=3 ? 0. : .4) : (Stretch>1.5 || Pass>=6 ? 0. : .38);
        for (int I=FMath::Max(1,J-Neighbors);I<=FMath::Min(Last,J+Neighbors);++I)
            Gain[I]*=Keep;
    };
    // Степень 1/3 — оценка по рывку. При перераспределении веса
    // ограничение линейное, поэтому оставляем время по обоим критериям.
    auto Measure=[&](int Pass)
    {
        const bool Initial=Pass<0;
        auto State=P.Dynamics;
        auto F=P.Effort;
        bool Valid=true;
        for (int J=1;J<=Last;++J)
        {
            FForces Mid;
            const auto Before=F;
            double Stretch=1.;
            const double T=P.Route[J].Seconds;
            if (!P.Integrate(J,State,F,&Mid,Initial && Walking ? nullptr : &Stretch))
            {
                if (Initial) return false;
                Stretch=BIG_NUMBER;
                State={P.Center(P.Route[J]),P.RatesOfBody[J].Linear,P.RatesOfBody[J].Angular,
                    P.Route[J].Body.GetRotation()};
                F=Before;
            }
            if (Stretch>1.)
            {
                Valid=false;
                // Пересчитать и соседей: скорость на стыке зависит
                // от обеих длительностей, а момент — от всех гнёзд.
                Restore(J,Stretch,Pass);
            }
            else if (Initial)
            {
                double Used=0.;
                for (int K=0;K<8;++K)
                {
                    Used=FMath::Max3(Used,(Mid.Drive(K)-Before.Drive(K)).Size(),(F.Drive(K)-Mid.Drive(K)).Size());
                    if (P.OnFeet())
                        Used=FMath::Max3(Used,(Mid.Feet[K]-Before.Feet[K]).Size(),(F.Feet[K]-Mid.Feet[K]).Size());
                }
                const double Factor=FMath::Pow(FMath::Min(1.,(Walking ? 2.04 : 2.1)*Used/(Rate*T)),1./3.);
                Gain[J]=FMath::Clamp(1.-FMath::Max(Factor,Minimum[J]/T),0.,Walking ? .55 : .68);
            }
        }
        return Valid;
    };
    if (!Measure(-1)) return false;
    if ((P.FinalSpeed && (Walking || !P.FinalSpeed->Linear.IsNearlyZero() || !P.FinalSpeed->Angular.IsNearlyZero())) ||
        (Walking && !P.CruiseExit.IsNearlyZero()))
        Gain[Last]=0.;
    if (!P.Dynamics.Velocity.IsNearlyZero() || !P.Dynamics.Omega.IsNearlyZero()) Gain[1]=0.;
    double Saved=0.;
    // На длинном склоне один стык может отклонить ускорение остальных
    // переносов. Расширять зону возврата, пока это ещё даёт выигрыш.
    for (int Pass=0;Pass<(Grade ? 14 : Walking ? 7 : LongArc ? 16 : 9);++Pass)
    {
        // На плотной сетке резкий скачок темпа сам создаёт перегрузку.
        // Ограничиваем разницу соседей в обе стороны, не меняя поз.
        for (int D:{1,-1})
            for (int L=1;L<Last;++L)
            {
                const int J=D>0 ? 1+L : Last-L;
                const double Spread=Walking ? .65*FMath::Min(Best[J],Best[J-D]) : FMath::Min(.15,.012+.35*Best[J]);
                Gain[J]=FMath::Min(Gain[J],Gain[J-D]+Spread);
            }
        if (LongArc || Walking)
        {
            // Изменение длительности влияет на обе производные. Сгладить
            // стык с замедленной зоной в обе стороны, не нарушая минимум
            // и не отбирая время у уже восстановленного участка.
            Trial=Gain;
            for (int J=2;J<Last;++J)
                Gain[J]=FMath::Min(Gain[J],.25*(Trial[J-1]+2.*Trial[J]+Trial[J+1]));
        }
        Saved=0.;
        for (int J=1;J<=Last;++J)
        {
            Trial[J]=Best[J]*(1.-Gain[J]);
            Saved+=Best[J]-Trial[J];
        }
        if (Saved<(Walking && !Grade ? .01 : .005)*Original) break;
        for (int J=1;J<=Last;++J) P.Route[J].Seconds=Trial[J];
        Update();
        if (!Measure(Pass)) continue;
        // Последняя проба без допусков планирования, как при публикации.
        auto State=P.Dynamics;
        auto F=P.Effort;
        int J=1;
        for (;J<=Last;++J) if (!P.Integrate(J,State,F)) break;
        if (J>Last)
        {
            UE_LOG(LogTemp,Verbose,TEXT("%sClock %.3f -> %.3f (%d trials, %d intervals)"),
                Walking ? TEXT("Walk ") : TEXT(""),Original,Original-Saved,Pass+1,Last);
            return true;
        }
        Restore(J,BIG_NUMBER,Pass);
    }
    for (int J=1;J<=Last;++J) P.Route[J].Seconds=Best[J];
    Update();
    return false;
}
