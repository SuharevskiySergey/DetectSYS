// Прямая на четырёх нижних лапах. Узел хранит либо свободную кисть с
// импульсом, либо захват с параметрами пружины. При смене числа опор
// нет второго интегратора и переинициализации состояния корпуса.
struct FFleet
{
    const FRequest& Request;
    int Last=0,Local=0,DurationIndex=0;
    std::vector<FKnot> Nodes;
    std::vector<FPose> Guess;
    FValues X;
    struct FBeat { double At,Speed,Air,Lag,Gap,Along; };
    struct FStroke { double Lift,Touch; int Slot,Previous; };
    std::vector<FBeat> Beats;
    std::vector<FStroke> Strokes;
    std::vector<double> Times;
    double Duration=0.;
    int Proof=-1;
    const FResult* BrakeSeed=nullptr;
    int BrakeAt=0;
    GaitCat::FSpring Latched[4];
    FWork InitialWork;

    // Высоту определяет уже принятый захват. На обычной ходовой
    // площадке веки стоят чуть ниже, чем на стенде прыжков.
    double Ground(int K) const
    {
        if (Request.Surface) return Request.ExitHand[K].Z;
        return Request.ExitSpeed>0. ? std::min(Request.Start.Hand[K].Z,Request.ExitHand[K].Z) : Height;
    }
    double Deck(int K,double AlongPath) const
    {
        const auto& Edges=Request.Seams[K%2];
        const auto& Heights=Request.Levels[K%2];
        int Lane=0;
        while (Lane<Edges.Num() && AlongPath>=Edges[Lane]) ++Lane;
        return Ground(K)+(Lane<Heights.Num() ? Heights[Lane] : 0.);
    }

    // Короткий выход: максимум один перенос на лапу. Передачи рассчитываем
    // вместе с разгоном и остановкой, не строим квадрат в каждой точке поиска.
    bool Approach(int Pattern)
    {
        const int Keep=Pattern==2 ? 0 : Request.Keep;
        const double Tau=Weight/(4.*Request.Rate);
        double T=0.,Unload=0.,Strength=1.;
        for (int K=0;K<4;++K)
        {
            Strength=std::min(Strength,Request.Strength[K]);
            Unload=std::max(Unload,(Request.Drive[K]+FVector::UpVector*HeadWeight).Size()/Request.Rate);
        }
        const double Transfer=std::max(Tau,Unload)/Strength;
        T=Transfer+.2;
        const double Aim=std::min(Request.Cruise,std::sqrt(Request.Goal.X*R)/Transfer);
        const double Blend=std::clamp((Aim+Request.Start.Travel().X)*Tau/R,0.,1.);
        int First=Pattern==1 ? 3 : 2;
        auto Starts=[&](int K){return ((1<<K)|(1<<(3-K)))&~Keep&~Request.Recent;};
        if (!Starts(First)) First^=1;
        for (int J=0;J<2;++J)
        {
            int K=First^J;
            if ((Keep&(1<<K)) || (Strokes.empty() && (Request.Recent&(1<<K)))) K=3-K;
            if (Keep&(1<<K)) continue;
            if (Strokes.empty() && (Request.Recent&(1<<K))) return false;
            const int L=3-K;
            const bool Pair=!(Keep&(1<<L));
            double Reach=(Request.ExitHand[K]-Request.Start.Hand[K]).Size();
            if (Pair) Reach=std::max(Reach,(Request.ExitHand[L]-Request.Start.Hand[L]).Size());
            // Ограничение рывка свободного навершия и время снять нагрузку
            // второй лапы. Это затравка; проверяется весь вектор тяги.
            const double Air=std::max(.64,std::cbrt(60.*HeadMass*Reach/Request.Rate))+(Pattern==1 ? .22 : .10);
            const double Lag=!Pair ? 0. : Request.Single ? Air+Transfer : std::max(.13,Air*(1.-.74*Blend));
            const double Gap=Transfer*(Pattern==1 ? 2.5 : 2.1);
            Beats.push_back({T,Aim,Air,Lag,Gap,0.});
            Strokes.push_back({T,T+Air,K,-1});
            if (Pair) Strokes.push_back({T+Lag,T+Lag+Air,L,-1});
            T+=Air+Lag+Gap;
        }
        if (Beats.empty())
        {
            T=std::max(Transfer*4.,std::cbrt(60.*Group*Request.Goal.X/(4.*Request.Rate)));
            Beats.push_back({0.,Aim,T,0.,0.,0.});
        }
        Duration=T;
        const double Speed=2.*Request.Goal.X/(Duration+.5*(Beats.back().Air+Beats.back().Lag)-
            .5*(Beats.front().Air+Beats.front().Lag)+Beats.back().At-Beats.front().At);
        double Prev=0.;
        for (auto& B:Beats)
        {
            B.Speed=Speed;
            const double Mid=B.At+.5*(B.Air+B.Lag);
            if (!Prev) Prev=.5*Mid;
            B.Along=(Mid-Prev)*Speed;
        }
        return true;
    }

    // Сначала выбираем перекрытие во времени, затем решаем сразу весь
    // разгон и торможение. Внутри диагонали Lag — сдвиг двух взмахов,
    // Gap — время от посадки второй кисти до первого следующего отрыва.
    double Schedule(int N,double Aim,double Air,double Gap,double Lag,int Pattern=0)
    {
        Beats.clear();
        Strokes.clear();
        // Время снять четверть веса с одной лапы. Оцениваем достижимую
        // скорость в прямом и обратном проходах (включая запас на отдачу).
        double Strength=1.,Unload=0.;
        for (int K=0;K<4;++K)
        {
            Strength=std::min(Strength,Request.Strength[K]);
            Unload=std::max(Unload,(Request.Drive[K]+FVector::UpVector*HeadWeight).Size()/Request.Rate);
        }
        const double Tau=Weight/(4.*Request.Rate);
        const double Start=std::max(.54,Unload+.12);
        const double Capacity=Strength*Tau/std::max(Tau,Unload);
        const double Incoming=std::max(0.,Request.Start.Travel().X);
        auto SpeedAt=[&](int J)
        {
            // Каждая передача добавляет доступный импульс. На короткой
            // прямой окна разгона и торможения могут встретиться до рыси.
            const double Gain=R/Tau*Capacity;
            auto Ramp=[&](double Cycles)
            {
                return Gain*(.41+.51*Cycles+.075*Cycles*Cycles);
            };
            return std::min(Aim,std::min(Incoming+Ramp(J),Ramp(N-1-J)));
        };
        auto Blend=[](double U)
        {
            U=std::clamp(U,0.,1.);
            return U*U*(3.-2.*U);
        };
        int Prior[4]={-1,-1,-1,-1};
        int LastLift=Request.Recent;
        // Если последняя диагональ заканчивается на будущей поворотной
        // кисти, отразить чередование до расчёта сил. Не снимать только
        // что поставленную лапу и не уводить шар против входной скорости.
        int Phase=int(Request.Surface && (Request.Recent&(1<<2)));
        if (!Pattern && Request.FirstPivot==3-((N%2 ? 2 : 3)^Phase)) Phase^=1;
        double T=Start;
        for (int J=0;J<N;++J)
        {
            const double V=SpeedAt(J);
            const double Pace=V*Tau/R;
            const double A=.64+(Air-.64)*Blend((Pace-.1)/2.6);
            const double Pair=Blend((Pace-.26)/1.9);
            const double D=std::max(Request.WalkOnly ? Lag : Lag*Blend((Pace-2.65)/.65),(1.-Pair)*.74);
            // Если следующая опора должна уже тормозить, увеличить время
            // на четырёх захватах до начала её взмаха. Сдвиг между парами
            // проходит через одну опору, а затем может стать отрицательным.
            const double P=J+1<N ? std::min(V,SpeedAt(J+1))*Tau/R : 0.;
            const double Brake=1.08/(1.+.56*P+.8*P*P);
            double G=J+1==N ? .54 : Brake+(Gap-Brake)*Blend((P-2.35)/.76);
            // При входе в бег сначала меняем по одной опоре: вторая
            // отрывается в момент касания первой. Для полного отрыва
            // нужен разгон и запас торможения ещё на соседних тактах.
            if (G<0. && J>0 && J+2<N)
            {
                const double Outer=std::min(SpeedAt(J-1),SpeedAt(J+2))*Tau/R;
                G=std::max(G,-2.*Lag+Gap*Blend((Outer-2.72)/.55));
            }
            // По обе стороны обязательного контакта нужен ход привода:
            // распределить вес между четырьмя, затем разгрузить новую пару.
            if (Request.ProofFoot>=0 && J==N-2) G=std::max(G,3.*Tau);
            if (std::abs(G)<.008) G=0.;
            if (std::abs(G+D)<.008) G=-D;
            if (std::abs(G+2.*D)<.008) G=-2.*D;
            // Альтернатива при разгоне и торможении: разгрузить передние
            // раньше задних (при торможении наоборот). За две передачи
            // каждая лапа по-прежнему делает ровно один перенос.
            const bool Ends=Pattern==1 && (J<2 || J>=N-2);
            const int Bank=Ends ? (J<2 ? (J%2 ? 0 : 2) : (J==N-1 ? 2 : 0)) : J%2 ? 3 : 2;
            int K=Bank^Phase;
            int Other=Ends ? K^1 : 3-K;
            // На стыке диагонали с поперечной парой ведущая кисть
            // может только что закончить взмах. Сменить порядок до
            // расчёта сил. При синхронном отрыве проверить обе кисти.
            if (LastLift&(1<<K)) std::swap(K,Other);
            if (LastLift&((1<<K)|(D==0. ? 1<<Other : 0))) return 0.;
            LastLift=(1<<Other)|(D==0. ? 1<<K : 0);
            Beats.push_back({T,V,A,D,G,0.});
            auto Swing=[&](int Slot,double At)
            {
                Strokes.push_back({At,At+A,Slot,Prior[Slot]});
                Prior[Slot]=int(Strokes.size())-1;
            };
            Swing(K,T);
            Swing(Other,T+D);
            T+=A+D+G;
        }
        Duration=T;
        double Prev=0.,Speed=Request.Start.V.X,S=0.;
        for (auto& B:Beats)
        {
            const double Mid=B.At+.5*(B.Air+B.Lag);
            S+=.5*(Mid-Prev)*(B.Speed+Speed);
            B.Along=S;
            Prev=Mid;
            Speed=B.Speed;
        }
        S+=.5*(Duration-Prev)*(Speed+Request.ExitSpeed);
        for (auto& B:Beats)
        {
            B.Along*=Request.Goal.X/S;
            B.Speed*=Request.Goal.X/S;
        }
        return S;
    }

    double Along(double T,double& Speed) const
    {
        double Prev=0.,From=0.,V=Request.Start.V.X;
        for (int J=0;J<=int(Beats.size());++J)
        {
            const bool End=J==int(Beats.size());
            const auto& B=Beats[End ? J-1 : J];
            const double Mid=End ? Duration : B.At+.5*(B.Air+B.Lag);
            if (T<=Mid || End)
            {
                const double U=(T-Prev)/(Mid-Prev);
                Speed=V+((End ? Request.ExitSpeed : B.Speed)-V)*U;
                return From+.5*(T-Prev)*(V+Speed);
            }
            Prev=Mid;
            From=B.Along;
            V=B.Speed;
        }
        return 0.;
    }

    void Setup()
    {
        std::vector<double> Edges{Duration};
        for (auto& B:Strokes)
        {
            Edges.push_back(B.Lift);
            Edges.push_back(B.Touch);
        }
        std::sort(Edges.begin(),Edges.end());
        Times.push_back(0.);
        for (double T:Edges)
        {
            const double From=Times.back();
            if (T-From<1.e-7) continue;
            const int N=int(std::ceil((T-From)/.073));
            for (int I=1;I<=N;++I) Times.push_back(From+(T-From)*I/N);
        }
        Last=int(Times.size())-1;
        if (Request.ProofFoot>=0 && Beats.size()>=2)
        {
            const auto& B=Beats[Beats.size()-2];
            const double Mid=B.At+B.Air+B.Lag+.5*B.Gap;
            Proof=int(std::lower_bound(Times.begin(),Times.end(),Mid-1.e-6)-Times.begin());
        }
        for (int I=0;I<=Last;++I)
        {
            const double T=Times[I];
            double Speed;
            const double Center=Along(T,Speed);
            auto& S=Guess.emplace_back(Request.Start);
            S.G.X=Center;
            S.G.Z+=(Request.Surface && Beats.size()<=2 ? .10 : .52)*std::min(1.,Speed*.7);
            S.V=FVector(Speed,0.,0.);
            if (I==Last)
            {
                S.Q=Request.Face;
                S.G=Request.Goal+S.Bias();
                S.SetVelocity(FVector(Request.ExitSpeed,0.,0.),FVector::ZeroVector);
            }
            auto& B=Nodes.emplace_back();
            B.Dt=I ? T-Times[I-1] : 0.;
            B.Grip=0;
            B.First=int(X.size());
            B.Body=Append(X,S.G);
            Append(X,S.V);
            Append(X,FVector::ZeroVector);
            Append(X,FVector::ZeroVector);
            for (int K=0;K<4;++K)
            {
                int Prev=-1,Next=-1;
                for (int J=0;J<int(Strokes.size());++J)
                {
                    if (Strokes[J].Slot!=K) continue;
                    if (Strokes[J].Lift<T-1.e-7) Prev=J;
                    else { Next=J; break; }
                }
                const bool Air=Prev>=0 && Strokes[Prev].Touch>=T-1.e-7;
                const bool Touch=Air && Strokes[Prev].Touch<=T+1.e-7;
                const bool Lift=Next>=0 && Strokes[Next].Lift<=T+1.e-7;
                if (Prev<0) B.Grip|=1<<K;
                if (!Air) B.Mask|=1<<K;
                if (Touch) B.Arrival|=1<<K;
                if (Lift) B.Release|=1<<K;
                B.Free[K]=B.Foot[K]=B.Drive[K]=-1;
                const double Side=K%2 ? 1. : -1.;
                auto Site=[&](int L,int Rhs)
                {
                    if (L<0) return Request.Start.Hand[K];
                    if (Rhs<0)
                    {
                        // На проходной цели последняя пара сразу ставит
                        // кисти под следующий шаг, ещё до передачи веса.
                        if (Request.Surface || Request.ExitSpeed>0.) return Request.ExitHand[K];
                        return GaitCat::Walking.Contact(K>=2,Side)+FVector(Request.Goal.X,0.,0.);
                    }
                    double V;
                    const double X0=Along(.5*(Strokes[L].Touch+Strokes[Rhs].Lift),V);
                    return FVector(X0+(K>=2 ? .59 : -.32),Side*(K>=2 ? .90 : .33),Ground(K));
                };
                S.Hand[K]=Site(Prev,Next);
                S.Speed[K]=FVector::ZeroVector;
                const auto Up=FVector::UpVector;
                FVector Force=Up*(-HeadWeight*.001);
                if (Air && !Touch)
                {
                    const auto& Flight=Strokes[Prev];
                    const double A=Flight.Touch-Flight.Lift;
                    const double U=(T-Flight.Lift)/A,V=U*(1.-U);
                    const auto From=Site(Flight.Previous,Prev);
                    const auto Delta=S.Hand[K]-From;
                    const double Arch=Request.Surface ? 2.8 : 1.8;
                    S.Hand[K]=From+Delta*(U*U*U*(10.+U*(6.*U-15.)))+Up*(Arch*V*V);
                    S.Speed[K]=(Delta*(30.*V*V)+Up*(2.*Arch*V*(1.-2.*U)))/A;
                    Force-=(Delta*(60.*V*(1.-2.*U))+Up*(2.*Arch*(1.-6.*V)))*(.01/(A*A));
                    B.Free[K]=Append(X,S.Hand[K]);
                    Append(X,S.Speed[K]*.25);
                }
                else
                {
                    const double Left=Prev>=0 ? T-Strokes[Prev].Touch : 1.;
                    const double Right=Next>=0 ? Strokes[Next].Lift-T : 1.;
                    if (Prev>=0 && Next>=0)
                    {
                        const auto Arm0=Arm(K);
                        const double H=Request.Start.G.Z+.52-Offset-R-Ground(K);
                        const double W=S.Hand[K].Y-Arm0.Y;
                        double Unused;
                        const double Reach=.5*(Along(Strokes[Next].Lift,Unused)-Along(Strokes[Prev].Touch,Unused));
                        const double Rest=std::sqrt(H*H+W*W+Reach*Reach);
                        B.Foot[K]=Append(X,FVector(S.Hand[K].X,Rest,1.));
                        X.push_back(S.Hand[K].Y);
                    }
                    const double Load=std::min(1.42,std::min(Left,Right)*2.7);
                    Force.Z+=Load;
                }
                if (!Lift && !Touch && I && I<Last) B.Drive[K]=Append(X,Force);
            }
            B.End=int(X.size());
            if (I)
                for (int D=Nodes[I-1].First;D<B.End;++D) B.Variables.push_back(D);
        }
        Local=DurationIndex=int(X.size());
        X.push_back(1.);
    }
    double Floor(int K) const
    {
        double Level=Ground(K);
        if (!Request.Surface) return Level;
        for (double Z:Request.Levels[K%2]) Level=std::min(Level,Ground(K)+Z);
        return std::min(Request.Start.Hand[K].Z,Level);
    }

    // Изменение финиша на уже проверенной прямой. До границы перерасчёта
    // действуют прежние силы. Оттуда берём и состояние свободных кистей,
    // и пружины ещё не отпущенных захватов. Старое торможение даёт только
    // начальное приближение: заново решаем каждый последующий интервал.
    void Brake(const FResult& Source,int From,int To)
    {
        BrakeSeed=&Source;
        BrakeAt=To;
        Last=Source.Steps.Num()-To;
        const auto& Entry=Source.Steps[From];
        InitialWork=Entry.Work;
        const auto Shift=Request.Goal-Source.Steps.Last().At(1.).Center();
        const auto OffsetAtCut=Request.Start.G-Source.Steps[To].Start.G-Shift;
        const double Approach=Request.Goal.X-Request.Start.G.X;
        int Fixed=Entry.Mask,Final[4]{};
        for (int K=0;K<4;++K)
        {
            Latched[K]=Entry.Spring[K];
            for (int J=To;J<Source.Steps.Num();++J)
                if (!Source.Steps[J].Held(K)) Final[K]=J-To+1;
        }
        for (int I=0;I<=Last;++I)
        {
            const auto& Prev=Source.Steps[To+std::max(0,I-1)];
            const auto& Next=Source.Steps[To+std::min(I,Last-1)];
            auto& B=Nodes.emplace_back();
            B.Dt=I ? Prev.Dt : 0.;
            B.Mask=Prev.Mask;
            B.Release=B.Mask & ~Next.Mask;
            B.Arrival=Next.Mask & ~B.Mask;
            Fixed&=B.Mask;
            B.Grip=Fixed;
            Duration+=B.Dt;
            Times.push_back(Duration);
            auto& S=Guess.emplace_back(I==Last ? Prev.At(1.) : Next.Start);
            S.G+=Shift;
            // Распределить разницу длины между целыми диагоналями
            // и новой дистанцией по оставшимся шагам, не по первому.
            const double Fraction=std::clamp((S.G.X-OffsetAtCut.X-Request.Start.G.X)/Approach,0.,1.);
            const auto Correction=OffsetAtCut*(1.-Fraction*Fraction*(3.-2.*Fraction));
            if (I<Last) S.G+=Correction;
            B.First=int(X.size());
            B.Body=Append(X,S.G);
            Append(X,S.V);
            Append(X,Turn(S.Q,Request.Start.Q));
            Append(X,S.L/Moment);
            for (int K=0;K<4;++K)
            {
                S.Hand[K]+=Shift;
                if (I<Final[K]) S.Hand[K]+=FVector(Correction.X,0.,0.);
                B.Free[K]=B.Foot[K]=B.Drive[K]=-1;
                if (Fixed&(1<<K)) S.Hand[K]=Request.Start.Hand[K];
                else if (!((B.Mask|Next.Mask)&(1<<K)))
                {
                    B.Free[K]=Append(X,S.Hand[K]);
                    Append(X,S.Speed[K]*.25);
                }
                else if (I<Final[K])
                {
                    const auto& Spring=Prev.Held(K) ? Prev.Spring[K] : Next.Spring[K];
                    B.Foot[K]=Append(X,FVector(S.Hand[K].X,Spring.Rest,Spring.K/20000.));
                    X.push_back(S.Hand[K].Y);
                }
                if (I && I<Last && !((B.Release|B.Arrival)&(1<<K)))
                    B.Drive[K]=Append(X,Next.Drive[K]*.001);
            }
            B.End=int(X.size());
            if (I)
                for (int D=Nodes[I-1].First;D<B.End;++D) B.Variables.push_back(D);
        }
        Local=DurationIndex=int(X.size());
        X.push_back(1.);
    }

    FPose Pose(const FValues& Data,int I) const
    {
        if (!I) return Request.Start;
        const auto& B=Nodes[I];
        auto S=Guess[I];
        if (I==Last) return S;
        S.G=Read(Data,B.Body);
        S.V=Read(Data,B.Body+3);
        S.Q=FQuat::MakeFromRotationVector(Read(Data,B.Body+6))*Request.Start.Q;
        S.L=Read(Data,B.Body+9)*Moment;
        for (int K=0;K<4;++K)
        {
            if (const int D=B.Free[K];D>=0)
            {
                S.Hand[K]=Read(Data,D);
                S.Speed[K]=Read(Data,D+3)*4.;
            }
            if (const int D=B.Foot[K];D>=0) S.Hand[K]=FVector(Data[D],Data[D+3],Deck(K,Data[D]));
        }
        return S;
    }
    FVector Force(const FValues& Data,int I,int K) const
    {
        if (!I) return Request.Drive[K];
        if (I==Last) return FVector::UpVector*(Group*Gravity*.25);
        const int D=Nodes[I].Drive[K];
        return D<0 ? -FVector::UpVector*HeadWeight : Read(Data,D)*1000.;
    }
    void Step(const FValues& Data,int I,const FPose& End,FInterval& T) const
    {
        const auto& B=Nodes[I];
        T.Start=Pose(Data,I-1);
        T.Dt=B.Dt;
        T.Mask=B.Mask;
        T.UnloadWrist=true;
        for (int K=0;K<4;++K)
        {
            T.Drive[K]=Force(Data,I-1,K);
            T.Change[K]=Force(Data,I,K)-T.Drive[K];
            if (const int D=B.Foot[K];D>=0 && T.Held(K))
                T.Spring[K]={Data[D+1],Data[D+2]*20000.,(B.Release&(1<<K)) ? 0. : 100.};
            else if (BrakeSeed && (B.Grip&(1<<K)))
            {
                T.Spring[K]=Latched[K];
                if (B.Release&(1<<K)) T.Spring[K].C=0.;
            }
        }
        T.Load(End);
    }
    // При линейном изменении усилия свободная кисть описывает кубическую
    // кривую. Её четыре контрольные точки должны остаться по одну сторону
    // кромки: весь интервал либо перед стенкой, либо уже над площадкой.
    void ClearLip(const FInterval& T,const FPose& S,int K,FResidual& E) const
    {
        const auto& Lip=Request.Lip[K];
        const auto& Start=Request.Start.Hand[K];
        const auto& End=Request.ExitHand[K];
        const auto A=T.Start.Hand[K],B=S.Hand[K];
        double Front=0.,Low=0.;
        for (const auto H:{A,A+T.Start.Speed[K]*(T.Dt/3.),B-S.Speed[K]*(T.Dt/3.),B})
        {
            Front=std::max(Front,(H-Start)|Lip.Along);
            // Запас 2 мм плавно снять у самой посадки. Высота здесь
            // относится к центру кисти с уже подобранным раскрытием.
            const double Margin=std::clamp(((End-H)|Lip.Along)*.05,0.,.002);
            Low=std::max(Low,End.Z+Margin-H.Z);
        }
        E.Below(std::min(Front-Lip.Run,Low));
    }
    void Equations(const FValues& Data,int I,FResidual& E) const
    {
        const auto S=Pose(Data,I);
        const auto& B=Nodes[I];
        FInterval T;
        Step(Data,I,S,T);
        const auto A=T.At(1.);
        auto Match=[&](FVector V){ E.Equal(V.X); E.Equal(V.Y); E.Equal(V.Z); };
        Match((A.G-S.G)*4.);
        Match(A.V-S.V);
        Match(Turn(A.Q,S.Q)*2.);
        Match((A.L-S.L)/Moment);
        const auto Up=FVector::UpVector;
        const double V=Guess[I].V.X;
        E.Below(.35*V-S.Velocity().X);
        E.Below(.4*V-S.Travel().X);
        E.Below(S.Velocity().X-V*1.55-.23);
        E.Below(std::abs(S.G.Z-Guess[I].G.Z)-(Request.WalkOnly ? .115 : .15));
        E.Below(std::abs(S.G.Y)-.11);
        E.Below(std::abs(S.G.X-Guess[I].G.X)-(Proof>=0 ? .55 : .32));
        E.Below(S.Omega().Size()-std::min(2.3,Request.Limit*.95));
        E.Below(.976-S.Q.GetAxisZ().Z);
        E.Below(SurfaceFacing-S.Q.GetAxisX().X);
        if (I==Proof)
        {
            // Не проверять отдельную опору на пике отдачи. Пройти порог
            // c небольшой поперечной скоростью и близкими долями веса.
            // Узел до порога; первый подшаг за ним проверит CheckSupport.
            E.Equal(S.Center().X-Request.ProofAt+.001);
            E.Below(std::abs(S.V.Y)-.045);
            E.Below(std::abs(S.V.Z)-.045);
            E.Below(std::abs(S.V.X-std::min(.38,Request.Cruise))-.045);
            E.Below(S.Omega().Size()-.045);
            E.Below(.999-S.Q.GetAxisZ().Z);
            E.Below(.999-S.Q.GetAxisX().X);
            for (int K=0;K<4;++K)
                E.Below(((Force(Data,I,K)-Up*(Group*Gravity*.25)).Size()-45.)*.001);
            const double At=S.Hand[Request.ProofFoot].X;
            E.Below(At-Request.ProofFar+.26);
            E.Below(.5*(Request.ProofNear+Request.ProofFar)-.10-At);
        }
        if (Proof>=0 && std::abs(I-Proof)<=1)
            for (int K=0;K<4;++K)
                if (B.Foot[K]>=0) E.Below(Data[B.Foot[K]+1]-S.Span(K).Size()+.001);
        for (int K=0;K<4;++K)
        {
            const int P=B.Foot[K];
            if (!T.Held(K))
            {
                Match((A.Hand[K]-S.Hand[K])*2.);
                Match((A.Speed[K]-S.Speed[K])*.25);
                if (Request.Lip[K].Run>0.) ClearLip(T,S,K,E);
                if (B.Free[K]>=0)
                {
                    // При нулевой нагрузке в начале взмаха зазор набирается
                    // как t³, а не t²: ускорение кисти тоже начинается с нуля.
                    // В середине сохранить высоту над полом в полном объёме.
                    const double Rise=Guess[I].Hand[K].Z-Floor(K);
                    const double Envelope=Request.Surface ? std::min(1.,std::sqrt(std::max(0.,Rise)/.175)) : 1.;
                    E.Below(Floor(K)+.60*Rise*Envelope-S.Hand[K].Z);
                    E.Below(S.Hand[K].Z-Ground(K)-.23);
                    E.Below(Request.Surface && Request.ExitHand[K].X<Request.Start.Hand[K].X ? S.Speed[K].X : -S.Speed[K].X);
                }
                if (P>=0)
                {
                    // Кисть целиком на одном настиле. Корректировать
                    // посадку вместе с импульсами, не двигать её в Route.
                    if (Request.Surface && Request.Seams[K%2].Num())
                    {
                        double Clearance=1.;
                        for (double Edge:Request.Seams[K%2])
                        {
                            const double AlongEdge=S.Hand[K].X-Edge;
                            Clearance=std::min(Clearance,std::max(AlongEdge-Request.ToeBack[K],-AlongEdge-Request.ToeFront[K]));
                        }
                        E.Below(.002-Clearance);
                    }
                    E.Below(Data[P+1]-S.Span(K).Size()+.001);
                    E.Below(-Data[P+1]);
                    E.Below(.001-Data[P+2]);
                    E.Below(Data[P+2]-3.);
                }
            }
            else
            {
                if (P>=0)
                {
                    const int D=Nodes[I-1].Foot[K];
                    for (int J=0;J<4;++J) E.Equal(2.*(Data[P+J]-Data[D+J]));
                    if (B.Release&(1<<K))
                    {
                        E.Below(Data[P+1]-T.Start.Span(K).Size()+.001);
                        E.Below(Data[P+1]-S.Span(K).Size()+.001);
                    }
                }
                else if (BrakeSeed && (B.Release&(1<<K)))
                {
                    E.Below(Latched[K].Rest-T.Start.Span(K).Size()+.001);
                    E.Below(Latched[K].Rest-S.Span(K).Size()+.001);
                }
                for (double U:{0.,1.})
                {
                    const auto Load=T.Reaction(K,U);
                    // Остаточный натяг допустим только на входном захвате.
                    // После отрыва нельзя снова использовать его как допуск
                    // при разгрузке пружины на следующей площадке.
                    const double Prior=U>0. ? T.Reaction(K,0.).Z :
                        (B.Grip&(1<<K)) ? Request.Drive[K].Z+HeadWeight : 0.;
                    const double FloorZ=Request.Surface ? std::min(0.,Prior) : 0.;
                    E.Below((FloorZ-Load.Z)*.001);
                    E.Below(Load.Size()*.001-14.);
                }
            }
            const auto D=S.Span(K),F=Force(Data,I,K);
            E.Below(((D-Up*Wrist).Size()+Wrist)-2.43);
            E.Below(.027+(S.Q.RotateVector(Arm(K))|D));
            const double Across=Request.Surface ? (S.Q.GetAxisY()|(S.Hand[K]-S.Center())) : S.Hand[K].Y;
            E.Below(.23-(K%2 ? Across : -Across));
            E.Below(((D^F.GetSafeNormal()).Size()+.09)*.4+F.Size()/(LegLimit*Request.Strength[K])-1.);
            E.Below((T.Change[K].Size()-Request.Rate*.985*T.Dt)*.001);
            if (K>=2)
            {
                // Передняя обходит заднюю снаружи. Плоскость проходит
                // через обе точки задней лапы; не сводим проверку к глазам.
                const auto Rear=S.Span(K-2).GetSafeNormal();
                const auto Mount=S.Socket(K)-S.Socket(K-2);
                const auto Hand=S.Hand[K]-S.Hand[K-2];
                auto Project=[&](FVector X){return X-Rear*(X|Rear);};
                const auto N=Request.Surface && Beats.size()<=2 && Request.Keep ?
                    PairNormal(Rear,Mount,Hand) :
                    Project(S.Q.RotateVector(FVector(.32,K%2 ? 1. : -1.,0.))).GetSafeNormal();
                E.Below(MountGap-(N|Mount));
                E.Below(HandGap-(N|Hand));
                E.Below(HeadGap-Hand.Size());
            }
        }
    }

    FResult::EPace Mode(int I,int& Beat) const
    {
        using EPace=FResult::EPace;
        if (BrakeSeed) return BrakeSeed->Pace[BrakeAt+I-1];
        const double Mid=.5*(Times[I-1]+Times[I]);
        // Перекрытие диагоналей (в том числе последний полёт) относится
        // к отдающей паре до касания обеих её кистей.
        while (Beat+1<int(Beats.size()) && Mid>=Beats[Beat+1].At &&
            Mid>=Beats[Beat].At+Beats[Beat].Lag+Beats[Beat].Air) ++Beat;
        const auto& B=Beats[Beat];
        const auto& Next=Beats[std::min(Beat+1,int(Beats.size())-1)];
        if (Request.Surface && Beats.size()<=2)
            return B.Lag>0. && B.Lag<B.Air ? EPace::Fast : EPace::Step;
        const bool Paired=Strokes[Beat*2].Slot+Strokes[Beat*2+1].Slot==3;
        const bool Flying=B.Gap<-B.Lag-Next.Lag-1.e-7;
        return Flying ? EPace::Gallop : B.Gap<0. ? EPace::Run :
            B.Lag>=B.Air ? EPace::Step : Paired && B.Lag<.05*B.Air ? EPace::Trot : EPace::Fast;
    }

    bool Finish(FResult& Out) const
    {
        auto Work=InitialWork;
        int Beat=0;
        double Cost=0.,Time=0.,Distance=0.;
        Out.Steps.Reserve(Last);
        Out.Pace.Reserve(Last);
        for (int I=1;I<=Last;++I)
        {
            Out.Pace.Add(Mode(I,Beat));
            auto& T=Out.Steps.AddDefaulted_GetRef();
            T.Work=Work;
            Step(X,I,Pose(X,I),T);
            if (!T.Mask && Request.WalkOnly) return false;
            const auto End=T.At(1.);
            Work=T.Ledger(End,1.);
            if (!(T.Dt>.0004 && Work.Lost>=T.Work.Lost-1.e-5)) return false;
            Out.Seconds+=T.Dt;
            if (End.G.X>.3*Request.Goal.X && End.G.X<.7*Request.Goal.X)
            {
                Time+=T.Dt;
                Distance+=End.Center().X-T.Start.Center().X;
            }
            for (int K=0;K<4;++K)
            {
                const double Rate=T.Change[K].Size()/T.Dt;
                Out.PeakRate=std::max(Out.PeakRate,Rate);
                const auto A=T.Reaction(K,0.),Z=T.Reaction(K,1.);
                Out.Peak=std::max(Out.Peak,std::max(A.Size(),Z.Size()));
                if ((Nodes[I].Release&(1<<K)) && Z.Size()>.00001) return false;
                if (I>1 && !Nodes[I-1].Mask && T.Held(K) && T.Spring[K].Stroke(T.Start.Span(K).Size())>1.e-8)
                    return false;
                Cost+=T.Dt*(Rate*Rate*1.e-9+T.Drive[K].SizeSquared()*1.e-8);
            }
            // Перепроверить рычаг до запястья между узлами. В мире будут
            // дополнительно проверены все 41 точки и три кончика каждой кисти.
            for (int J=0;J<=8;++J)
            {
                const double U=J/8.;
                const auto S=T.At(U);
                if (S.Travel().X< -1.e-6 || S.Velocity().X< -1.e-6 || S.Omega().Size()>Request.Limit) return false;
                for (int K=0;K<4;++K)
                {
                    const auto D=S.Span(K),W=D-FVector::UpVector*Wrist;
                    const auto F=T.Drive[K]+T.Change[K]*U,N=F.GetSafeNormal();
                    const double Lever=std::max((D^N).Size(),(W^N).Size());
                    const double Cap=LegLimit*Request.Strength[K]*(1.-Lever/2.5);
                    if (S.Hand[K].Z<Floor(K)-1.e-8 || W.Size()+Wrist>2.5 || F.Size()>Cap) return false;
                    Out.Reserve=std::min(Out.Reserve,1.-F.Size()/std::max(1.,Cap));
                }
            }
            Cost+=T.Dt*(.12*End.V.Z*End.V.Z+.04*End.Omega().SizeSquared());
        }
        if (Out.PeakRate>Request.Rate || Work.Stored>1.e-6) return false;
        if (BrakeSeed) return true;
        if (Time<=0.) return false;
        Out.Score=std::abs(Distance/Time-Request.Cruise)*12.+.18*Out.Seconds+
            .00012*Out.Peak+Cost*.25+.00005*Work.Lost+1.-Out.Reserve;
        if (Request.Surface) Out.Score+=Strokes.size();
        return std::isfinite(Out.Score);
    }
};
