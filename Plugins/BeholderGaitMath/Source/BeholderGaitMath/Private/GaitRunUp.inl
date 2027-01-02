// Шаговая часть разбега на плоском участке. В отличие от прыжка, в
// воздухе не более одной кисти. Неподвижные тройки, перенос веса и взмахи
// используют тот же интегратор с линейно меняющимися векторами тяги.
struct FRunUp
{
    const FRequest& Request;
    int Last=0,Local=0,DurationIndex=0;
    std::vector<FKnot> Nodes;
    std::vector<FPose> Guess;
    FValues X;

    double CruiseSpeed=0.;
    bool Depart=false,Moving=false;
    void Setup(double Exit,bool AfterLanding=false)
    {
        Depart=AfterLanding;
        Moving=Depart || Request.OnStride;
        CruiseSpeed=Depart ? Request.Start.Velocity().X : Exit;
        constexpr int Air=10;
        int Order[]={2,1,3,0,1,2,0,3};
        const FVector Forward(1.,0.,0.),Up=FVector::UpVector;
        FPose Position=Request.Start;
        const double Distance=Request.Approach;
        const int Swings=Distance<1.6 ? 4 : 8;
        if (Moving && !Depart)
        {
            // Продолжить взмах. Если все на полу, начать с отстающей
            // задней кисти. Каждые четыре взмаха охватывают всю четвёрку.
            const int First=Request.Swing>=0 ? Request.Swing : Position.Hand[0].X<Position.Hand[1].X ? 0 : 1;
            Order[0]=First; Order[1]=3-First;
            Order[2]=First<2 ? 1-First : First-2;
            Order[3]=3-Order[2];
            if (Swings==8)
                for (int I=0;I<4;++I) Order[4+I]=Order[I];
        }
        // Загрузку меняем по диагоналям. Это лишь начальное приближение:
        // фактические реакции трёх опор решаются независимо в каждом узле.
        auto WeightOn=[](int Swing,int K)
        {
            return Swing<0 ? .25 : K==Swing || K+Swing==3 ? 0. : .5;
        };
        auto Knot=[&](double Dt,int Swing,int Mask,int Before,int After,double U)
        {
            auto& B=Nodes.emplace_back();
            B.Dt=Dt;
            B.Mask=Mask;
            B.First=int(X.size());
            Guess.push_back(Position);
            B.Body=Append(X,Position.G);
            Append(X,FVector::ZeroVector);
            Append(X,FVector::ZeroVector);
            Append(X,FVector::ZeroVector);
            for (int K=0;K<4;++K)
            {
                const double Share=WeightOn(Before,K)*(1.-U)+WeightOn(After,K)*U;
                B.Drive[K]=Dt>0. && (K!=After || U<1.) ?
                    Append(X,Up*((Share*Weight-HeadWeight)*.001)) : -1;
                B.Free[K]=-1;
                if (K==Swing && U<1.)
                {
                    B.Free[K]=Append(X,Position.Hand[K]);
                    Append(X,Position.Speed[K]*.25);
                }
                if (K==Swing && U>=1.) B.Arrival|=1<<K;
            }
            B.End=int(X.size());
            if (Nodes.size()>1)
                for (int J=Nodes[Nodes.size()-2].First;J<B.End;++J) B.Variables.push_back(J);
        };
        Knot(0.,-1,15,-1,-1,0.);
        double Duration=0.;
        for (int J=0;J<=Swings;++J)
        {
            const int Before=J ? Order[J-1] : -1,After=J<Swings ? Order[J] : -1;
            const bool Incoming=!J && Moving && !Depart;
            const int N=Incoming ? (Request.Swing>=0 ? 0 : 12) : !J || J==Swings ? 6 : Before+After==3 ? 2 : 11;
            const bool Reversing=Incoming && N && Request.Start.Travel().X<=1.e-9;
            for (int M=1;M<=N;++M) Knot(Reversing && M==1 ? .16 : .08,-1,15,Before,After,double(M)/N);
            Duration+=(N+int(Reversing))*.08;
            if (J==Swings) break;
            const int K=After;
            const auto Start=Position.Hand[K];
            const double Side=(K&1) ? 1. : -1.;
            const auto End=J<Swings-4 ? Start+Forward*(Distance*.5) :
                (Depart ? GaitCat::Walking : GaitCat::Normal).Contact(K>=2,Side)+FVector(Distance,Request.Goal.Y,0.);
            // Текущая диагональ может ещё принимать вес. Дать приводу
            // два такта на изменение тяги прямо во время первого взмаха:
            // ни паузы, ни дополнительного касания перед разгоном.
            const double Transfer=Incoming ? 2.*.08 : 0.;
            const double SwingTime=Moving ? Transfer+std::max(.65,.59*std::cbrt((End-Start).Size())) : .60;
            for (int M=1;M<=Air;++M)
            {
                const double U=double(M)/Air,V=U*(1.-U);
                Position.Hand[K]=Start+(End-Start)*(U*U*(3.-2.*U))+Up*(1.6*V*V);
                Position.Speed[K]=((End-Start)*(6.*V)+Up*(3.2*V*(1.-2.*U)))/SwingTime;
                Knot(SwingTime/Air,K,15^(1<<K),K,K,U);
            }
            Duration+=SwingTime;
        }
        Last=int(Nodes.size())-1;
        Local=DurationIndex=int(X.size());
        X.push_back(1.);
        double T=0.;
        for (int I=0;I<=Last;++I)
        {
            const auto& B=Nodes[I];
            T+=B.Dt;
            const double U=T/Duration;
            const double Entry=Request.Start.V.X;
            const double Along=Distance*U*U*(3.-2.*U)-Exit*Duration*U*U*(1.-U)+Entry*Duration*U*(1.-U)*(1.-U);
            Guess[I].G+=Forward*Along;
            Guess[I].V=Forward*(6.*U*(1.-U)*Distance/Duration+Exit*U*(3.*U-2.)+Entry*(1.-U)*(1.-3.*U));
            if (Moving && I==Last)
            {
                Guess[I].Q=Request.Face;
                Guess[I].G=Request.Goal+Guess[I].Bias();
                Guess[I].SetVelocity(Forward*Exit,FVector::ZeroVector);
            }
            X[B.Body]=Guess[I].G.X;
            X[B.Body+3]=Guess[I].V.X;
        }
    }

    FPose Pose(const FValues& Data,int I) const
    {
        if (!I) return Request.Start;
        const auto& B=Nodes[I];
        auto S=Guess[I];
        if (I!=Last)
        {
            S.G=Read(Data,B.Body);
            S.V=Read(Data,B.Body+3);
            S.Q=FQuat::MakeFromRotationVector(Read(Data,B.Body+6))*Request.Start.Q;
            S.L=Read(Data,B.Body+9)*Moment;
        }
        for (int K=0;K<4;++K)
            if (const int D=B.Free[K];D>=0)
            {
                S.Hand[K]=Read(Data,D);
                S.Speed[K]=Read(Data,D+3)*4.;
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
        T.Start=Pose(Data,I-1);
        T.Dt=Nodes[I].Dt;
        T.Mask=Nodes[I].Mask;
        for (int K=0;K<4;++K)
        {
            T.Drive[K]=Force(Data,I-1,K);
            T.Change[K]=Force(Data,I,K)-T.Drive[K];
        }
        T.Load(End);
    }

    void Equations(const FValues& Data,int I,FResidual& E) const
    {
        const auto S=Pose(Data,I);
        FInterval T;
        Step(Data,I,S,T);
        const auto A=T.At(1.);
        auto Match=[&](FVector Error){ E.Equal(Error.X); E.Equal(Error.Y); E.Equal(Error.Z); };
        Match((A.G-S.G)*4.);
        Match(A.V-S.V);
        Match(Turn(A.Q,S.Q)*2.);
        Match((A.L-S.L)/Moment);
        const auto Up=FVector::UpVector;
        const double Pace=std::min(1.,(Depart ? Last-I : I)/24.);
        const double Floor=(Moving ? .45 : .65)*Pace*CruiseSpeed;
        E.Below(Floor-S.Velocity().X);
        E.Below((Moving ? .4 : .6)*Pace*CruiseSpeed-S.Travel().X);
        E.Below(S.Velocity().X-(Moving ? .42 : 1.22*CruiseSpeed));
        if (Moving)
        {
            // На четырёх захватах Walk может ещё тормозить, даже когда
            // скорость уже нулевая. Средняя контрольная точка квадратичной
            // скорости тогда задана входной силой, изменить её нельзя.
            // Погасить унаследованный обратный ход в первом интервале,
            // не обнуляя ни скорость, ни тягу привода в момент команды.
            const bool Braking=!Depart && I==1 && T.Mask==15 &&
                (T.Start.Travel().X<=1.e-9 || T.Start.Velocity().X<=1.e-9);
            if (!Depart && I==1 && T.Mask==15 && !Braking && T.Accel.X<0.)
            {
                // Отрицательная контрольная точка ещё не означает откат.
                // На четвёрке минимум скорости системы там, где тяга
                // проходит через ноль, либо в конце интервала.
                const auto Low=T.At(T.Jerk.X> -T.Accel.X ? -T.Accel.X/T.Jerk.X : 1.);
                E.Below(std::min(1.e-5,T.Start.Velocity().X*.1)-Low.Velocity().X);
                E.Below(std::min(1.e-5,T.Start.Travel().X*.1)-Low.Travel().X);
            }
            else
            {
                const auto Mid=T.At(Braking ? .75 : .5);
                E.Below(-Mid.Velocity().X);
                E.Below(Braking ? -Mid.Travel().X : -(Mid.Travel()*2.-(T.Start.Travel()+S.Travel())*.5).X);
            }
        }
        E.Below(FMath::Abs(S.G.Z-Request.Start.G.Z)-.035);
        E.Below(FMath::Abs(S.G.Y-Request.Goal.Y*(double(I)/Last))-.055);
        E.Below(S.Omega().Size()-.45);
        E.Below(.995-S.Q.GetAxisZ().Z);
        for (int K=0;K<4;++K)
        {
            if (!T.Held(K))
            {
                Match((A.Hand[K]-S.Hand[K])*2.);
                Match((A.Speed[K]-S.Speed[K])*.25);
                if (!(Nodes[I].Arrival&(1<<K)))
                {
                    E.Below(Height+.65*(Guess[I].Hand[K].Z-Height)-S.Hand[K].Z);
                    E.Below(S.Hand[K].Z-Height-.18);
                    E.Below(-S.Speed[K].X);
                }
            }
            else
            {
                const double Pull=Request.OnStride && !Depart && S.Hand[K]==Request.Start.Hand[K] ?
                    std::min(0.,Request.Drive[K].Z+HeadWeight) : 0.;
                E.Below((Pull-T.Reaction(K,1.).Z)*.001);
            }
            const auto D=S.Span(K),F=Force(Data,I,K);
            E.Below(((D-Up*Wrist).Size()+Wrist)-2.48);
            E.Below(.025+(S.Q.RotateVector(Arm(K))|D));
            E.Below(((D^F.GetSafeNormal()).Size()+.08)*.4+F.Size()/(LegLimit*Request.Strength[K])-1.);
            E.Below((T.Change[K].Size()-Request.Rate*.985*T.Dt)*.001);
        }
    }
};
