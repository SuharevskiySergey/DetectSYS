#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace GaitPounce
{
// Каждое уравнение связывает два соседних узла и несколько общих
// параметров контакта. Храним верхнюю ленту JᵀJ, правую кайму (общие
// столбцы) и правую часть. Для серии память растёт с числом узлов.
struct FNormal
{
    int Local,Count;
    // Два узла: 12 переменных корпуса, 4 × 3 тяги, до 4 × 6 свободных
    // кистей. При захвате вместо как минимум шести — пять интегралов.
    static constexpr int Band=2*(12+4*3+4*6);
    std::vector<double> Buffer;
    std::vector<int> Width;

    FNormal(int N,int Size):Local(N),Count(Size),Buffer(Size*(Band+Size-N+1)),Width(Size) {}
    double* Row(int I) { return Buffer.data()+I*(Band+Count-Local+1); }
    int Column(int I,int J) const { return J<Local ? J-I : Band+J-Local; }

    void Add(const int* Id,const double* Gradient,int N,double Residual,double Factor)
    {
        for (int A=0;A<N;++A)
        {
            int I=Id[A];
            double* Into=Row(I);
            const double Scale=Gradient[A]*Factor;
            int B=A;
            for (;B<N && Id[B]<Local;++B) Into[Id[B]-I]+=Scale*Gradient[B];
            if (B>A) Width[I]=std::max(Width[I],Id[B-1]-I+1);
            for (;B<N;++B) Into[Band+Id[B]-Local]+=Scale*Gradient[B];
            Into[Band+Count-Local]-=Scale*Residual;
        }
    }

    bool Solve(double Damping,std::vector<double>& Delta)
    {
        for (int I=0;I<Count;++I)
        {
            auto* A=Row(I);
            const int Begin=Column(I,I),End=Band+Count-Local+1;
            A[Begin]+=Damping;
            if (!(A[Begin]>0.)) return false;
            const double Inv=1./A[Begin];
            if (I<Local)
            {
                for (int D=1;D<Width[I];++D)
                {
                    if (A[D]==0.) continue;
                    auto* B=Row(I+D);
                    Width[I+D]=std::max(Width[I+D],Width[I]-D);
                    const double K=A[D]*Inv;
                    for (int J=D;J<Width[I];++J) B[J-D]-=K*A[J];
                    for (int J=Band;J<End;++J) B[J]-=K*A[J];
                }
            }
            // Исключение каждого локального неизвестного также меняет
            // уравнения общих длительностей, захватов и амортизаторов.
            for (int D=std::max(Local,I+1);D<Count;++D)
            {
                const int Col=Column(I,D);
                if (A[Col]==0.) continue;
                auto* B=Row(D);
                const double K=A[Col]*Inv;
                for (int J=Col;J<End;++J) B[J]-=K*A[J];
            }
        }
        Delta.resize(Count);
        for (int I=Count-1;I>=0;--I)
        {
            auto* A=Row(I);
            double X=A[Band+Count-Local];
            for (int D=1;D<Width[I];++D) X-=A[D]*Delta[I+D];
            for (int J=std::max(Local,I+1);J<Count;++J) X-=A[Band+J-Local]*Delta[J];
            Delta[I]=X/A[Column(I,I)];
            if (!std::isfinite(Delta[I])) return false;
        }
        return true;
    }
};

struct FResidual
{
    static constexpr int Capacity=192;
    double Values[Capacity];
    bool Limit[Capacity];
    int Count=0;
    void Add(double V,bool Bounded)
    {
        if (Count>=Capacity)
        {
            Values[Capacity-1]=INFINITY;
            return;
        }
        Limit[Count]=Bounded;
        Values[Count++]=V;
    }
    void Equal(double V) { Add(V,false); }
    void Below(double V) { Add(V,true); }
    double Error(int I) const { return Limit[I] && Values[I]<0. ? 0. : Values[I]; }
};

struct FError
{
    double Peak=0.,Sum=0.;
    int Where=0,Index=0;
    void Add(int I,const FResidual& Row)
    {
        for (int K=0;K<Row.Count;++K)
        {
            double V=Row.Error(K);
            Sum+=V*V;
            if (std::abs(V)>Peak)
            {
                Peak=std::abs(V);
                Where=I;
                Index=K;
            }
        }
    }
};

struct FBarrier
{
    double Slack[FResidual::Capacity]{},Price[FResidual::Capacity]{};
    void Start(const FResidual& Row,double Mu)
    {
        for (int K=0;K<Row.Count;++K)
        {
            Slack[K]=std::max(.003,-Row.Values[K]);
            Price[K]=Mu/Slack[K];
        }
    }
};

// Производные считаем локально: при изменении одного гнезда не нужно
// повторно интегрировать предыдущие и последующие отрывы.
struct FJacobian
{
    static constexpr int Columns=FNormal::Band+48;
    double J[FResidual::Capacity][Columns];
    template<class T>
    void Accumulate(FNormal& Matrix,std::vector<double>& X,const FResidual& Base,
        const std::vector<int>& Variables,T Evaluate,double Mu,const FBarrier& Wall)
    {
        const int N=int(Variables.size());
        constexpr double H=1.e-7;
        for (int I=0;I<N;++I)
        {
            auto& Param=X[Variables[I]];
            const double Original=Param;
            Param+=H;
            FResidual Sample;
            Evaluate(Sample);
            Param=Original;
            for (int K=0;K<Base.Count;++K) J[K][I]=(Sample.Values[K]-Base.Values[K])/H;
        }
        int Id[Columns];
        double G[Columns];
        for (int K=0;K<Base.Count;++K)
        {
            int Size=0;
            for (int A=0;A<N;++A)
                if (J[K][A]!=0.)
                {
                    Id[Size]=Variables[A];
                    G[Size++]=J[K][A];
                }
            const double V=Base.Values[K];
            if (Base.Limit[K]) Matrix.Add(Id,G,Size,V+Wall.Slack[K]+Mu/Wall.Price[K],Wall.Price[K]/Wall.Slack[K]);
            else Matrix.Add(Id,G,Size,V,1.);
        }
    }
};
}
