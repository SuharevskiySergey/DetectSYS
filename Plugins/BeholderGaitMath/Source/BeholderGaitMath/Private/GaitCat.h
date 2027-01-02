#pragma once

#include "GaitDynamics.h"

// Плоское начальное приближение для GaitPounce. СИ, X вперёд, Z вверх.
// Используется только при подготовке исходных узлов оптимизатора.
namespace GaitCat
{
using namespace GaitDynamics;
constexpr double R=.27537853240966797;
constexpr double Group=BodyMass+4.*HeadMass, Offset=4.*HeadMass*R/Group;
constexpr double Moment=Inertia+8.*HeadMass*R*R-Group*Offset*Offset;
constexpr double Wrist=.0625,Height=.0698;
// В стартовой стойке проекция центра шара находится между парами.
// Передняя пара держит плиту, пока оба гнезда не пройдут над кистями.
constexpr double Rise=2.67,Run=13.,Lane=.65,Rear=-.078,Front=.82;
struct FStance
{
    double Z,Back,Lead,Width;
    FVector Contact(bool Ahead,double Side) const
    {
        return FVector(Ahead ? Lead : Back,Side*(Ahead ? Width : R),Height);
    }
};
constexpr FStance Raised{Rise,Rear,Front,Lane};
// В низкой стойке до отрыва меньше вертикального хода. Передние кисти
// выносим дальше: при проходе корпуса над ними работают обе пружины.
constexpr FStance Normal{1.05,-.1,1.4346980871907387,.7};
constexpr FStance Walking{1.05,-.58,.68,.65};
inline FVector Plane(FVector V) { return FVector(V.X,0.,V.Z); }
inline FVector Rotate(FVector V,double Q)
{
    const double S=FMath::Sin(Q),C=FMath::Cos(Q);
    return FVector(C*V.X+S*V.Z,V.Y,C*V.Z-S*V.X);
}
inline FVector Perp(FVector V) { return FVector(V.Z,0.,-V.X); }
inline FVector Arm(int K,double Q) { return Rotate(FVector(K ? R : -R,R,-R),Q); }
inline FVector Bias(double Q) { return Rotate(FVector(0.,0.,Offset),Q); }
inline double Cross(FVector A,FVector B) { return A.Z*B.X-A.X*B.Z; }

struct FBody
{
    FVector G=FVector::ZeroVector,V=FVector::ZeroVector; // центр группы, не шара
    double Q=0.,W=0.;
    FVector Hand[2],Speed[2];
    FVector Center() const { return G-Bias(Q); }
    FVector Socket(int K) const { return Center()+Arm(K,Q); }
    FVector Span(int K) const { return Socket(K)-Hand[K]; }
    FVector Velocity() const { return V-Perp(Bias(Q))*W; }
    FVector SystemVelocity() const { return (Group*V+2.*HeadMass*(Speed[0]+Speed[1]))/Mass; }
};

struct FSpring
{
    double Rest=0.,K=0.,C=0.;
    double Stroke(double Length) const { return K>0. ? FMath::Max(0.,Rest-Length) : 0.; }
    // Энергия сразу двух симметричных пружин.
    double Stored(double Length) const { return K*FMath::Square(Stroke(Length)); }
};

struct FWork
{
    double Compression=0.,Stored=0.,Returned=0.,Lost=0.,Caught=0.;
    double StrokePeak=0.;
};

struct FStep
{
    FBody Start;
    double Dt=0.;
    bool Hold[2]{};
    FSpring Spring[2];
    FVector Drive[2],Change[2],Push[2];
    double DampWork=0.,ReturnWork=0.;
    double CatchImpulse=0.;
    FWork Work;
    FVector Accel,Jerk;
    double Torque[2]{};

    // Две кисти достигают ограничения одновременно. Последнее звено
    // вертикально. Импульс направлен вдоль хорды, с равной отдачей
    // группе и моментом относительно G. Отскок проверяем по потере энергии.
    bool Catch()
    {
        auto& S=Start;
        const auto D=S.Span(0),Axis=D.GetSafeNormal(),Line=D-FVector::UpVector*Wrist;
        const auto A=Arm(0,S.Q)-Bias(S.Q);
        const double Speed=Line|(S.V+Perp(A)*S.W-S.Speed[0]);
        if (Speed<=0. || FMath::Abs(Line.Size()+Wrist-2.5)>.00001) return false;
        const double Lever=Cross(A,Axis);
        const double Inv=(Line|Axis)*(1./HeadMass+2./Group)+2.*Lever*Cross(A,Line)/Moment;
        if (!(Inv>0.)) return false;
        CatchImpulse=1.035*Speed/Inv;
        const auto Energy=[&](){return .5*(Group*S.V.SizeSquared()+Moment*S.W*S.W)+HeadMass*S.Speed[0].SizeSquared();};
        const double Before=Energy();
        S.V-=Axis*(2.*CatchImpulse/Group);
        S.W-=2.*Lever*CatchImpulse/Moment;
        S.Speed[0]+=Axis*(CatchImpulse/HeadMass);
        if (Energy()>Before) return false;
        Work.Lost+=Before-Energy();
        Work.Caught+=2.*CatchImpulse;
        return true;
    }

    void Load(const FBody& End)
    {
        Accel=-FVector::UpVector*Gravity;
        Jerk=FVector::ZeroVector;
        Torque[0]=Torque[1]=0.;
        DampWork=ReturnWork=0.;
        for (int K=0;K<2;++K)
        {
            const auto& S=Spring[K];
            Push[K]=FVector::ZeroVector;
            if (Hold[K])
            {
                const auto A=Start.Span(K),B=End.Span(K);
                const double L=A.Size(),M=B.Size(),V=FMath::Max(0.,(L-M)/Dt);
                // Дискретный градиент энергии, в том числе пересечение
                // границы свободного хода. Работа пары равна −Δ(k*x²).
                const double X=S.Stroke(L)+S.Stroke(M);
                const double Press=.5*S.K*X*X/(FMath::Abs(S.Rest-L)+FMath::Abs(S.Rest-M)+1.e-12);
                const double Damping=S.C*V*V*V/(V*V+.04);
                DampWork+=2.*Damping*V*Dt;
                ReturnWork+=FMath::Max(0.,S.Stored(L)-S.Stored(M));
                Push[K]=(A+B)*((Press+Damping)/(L+M));
                Torque[0]+=Cross(Arm(K,Start.Q)-Bias(Start.Q),Drive[K]+Push[K]);
                Torque[1]+=Cross(Arm(K,End.Q)-Bias(End.Q),Drive[K]+Change[K]+Push[K]);
            }
            Accel+=Plane(Drive[K]+Push[K])*(2./Group);
            Jerk+=Change[K]*(2./Group);
        }
    }

    // У свободной кисти плечо берётся до навершия: компенсирующий
    // момент исключает внешний момент от внутренней пары сил.
    double Angular(double U) const
    {
        double Sum=FMath::Lerp(Torque[0],Torque[1],U);
        const double T=Dt*U;
        for (int K=0;K<2;++K)
            if (!Hold[K])
            {
                const auto A=-Drive[K]/HeadMass-FVector::UpVector*Gravity-Accel;
                const auto B=-Change[K]/HeadMass-Jerk;
                const auto Lever=Start.Hand[K]-Start.G+(Start.Speed[K]-Start.V)*T+(A+B*(U/3.))*(T*T*.5);
                Sum+=Cross(Lever,Drive[K]+Change[K]*U);
            }
        return Sum*(2./Moment);
    }

    FBody At(double U) const
    {
        const double T=Dt*U;
        FBody S=Start;
        auto Ramp=[&](FVector& P,FVector& V,FVector A,FVector B)
        {
            P+=V*T+(A+B*(U/3.))*(T*T*.5);
            V+=(A+B*(U*.5))*T;
        };
        Ramp(S.G,S.V,Accel,Jerk);
        for (int K=0;K<2;++K)
            if (!Hold[K]) Ramp(S.Hand[K],S.Speed[K],-Drive[K]/HeadMass-FVector::UpVector*Gravity,-Change[K]/HeadMass);
        // Три узла Гаусса точно интегрируют момент (степень 4) и его
        // первый интеграл при любом разрезе линейного профиля тяги.
        constexpr double D=.38729833462074169;
        const double A=Angular(U*(.5-D))*5./18.,B=Angular(.5*U)*4./9.,C=Angular(U*(.5+D))*5./18.;
        S.Q+=S.W*T+T*T*((.5+D)*A+.5*B+(.5-D)*C);
        S.W+=T*(A+B+C);
        return S;
    }

    // Сжатие зависит от положения в конце интервала. Решаем совместно
    // две координаты центра масс и поворот. Нет подстановки целевой позы.
    bool Solve(FBody& Out)
    {
        FBody Guess=Start;
        auto Residual=[&](const FBody& B)
        {
            Load(B);
            Out=At(1.);
            return FVector(Out.G.X-B.G.X,Out.Q-B.Q,Out.G.Z-B.G.Z);
        };
        for (int Pass=0;Pass<12;++Pass)
        {
            const auto Error=Residual(Guess);
            if (Error.ContainsNaN()) return false;
            if (Error.SizeSquared()<1.e-28) return true;
            FVector J[3];
            for (int I=0;I<3;++I)
            {
                auto Next=Guess;
                (I==1 ? Next.Q : Next.G[I])+=1.e-7;
                J[I]=(Residual(Next)-Error)*1.e7;
            }
            const double Det=J[0]|(J[1]^J[2]);
            if (FMath::Abs(Det)<1.e-10) return false;
            Guess.G.X-=(Error|(J[1]^J[2]))/Det;
            Guess.Q-=(Error|(J[2]^J[0]))/Det;
            Guess.G.Z-=(Error|(J[0]^J[1]))/Det;
        }
        return false;
    }

    FWork Ledger(const FBody& S,double U=1.) const
    {
        auto Result=Work;
        Result.Stored=Result.Compression=0.;
        // У демпфера одна средняя скорость на интервал. При разрезе
        // публикуем долю его работы и возврата. Локальный разворот внутри
        // интервала не может вычесть уже рассеянную энергию.
        Result.Lost+=U*DampWork;
        Result.Returned+=U*ReturnWork;
        double Retained=0.;
        for (int K=0;K<2;++K)
        {
            const auto& Law=Spring[K];
            const double L=Start.Span(K).Size(),M=S.Span(K).Size();
            Retained+=Law.Stored(L);
            Result.Stored+=Law.Stored(M);
            Result.Compression=FMath::Max(Result.Compression,Law.Stroke(M));
        }
        // Смена настройки в начале интервала может только снять преднатяг.
        Result.Lost+=Work.Stored-Retained;
        // Короткое сжатие может целиком пройти между кадрами. Запоминаем
        // запас в узлах интегрирования, от первого касания до отрыва.
        if (!Hold[0] && !Hold[1]) Result.StrokePeak=0.;
        else if (U>=1.) Result.StrokePeak=FMath::Max(Work.StrokePeak,Result.Stored);
        return Result;
    }
};

// При большой жёсткости опор микроскопическая ошибка интегрирования
// усиливается от одного толчка к следующему. Подстраиваем только тягу
// закреплённых лап. По X,Z отслеживаем импульс группы, по Y — его момент.
// Отклонение выше численной погрешности не исправляем: отвергаем профиль.
struct FRegulator
{
    FVector Correction[2]={FVector::ZeroVector,FVector::ZeroVector};
    FVector Error=FVector::ZeroVector,Integral=FVector::ZeroVector;
    double Peak=0.;

    bool Advance(FStep& Step,FBody& Body,FVector Reference,bool Release,double Rate)
    {
        const FVector Masses(Group,Moment,Group);
        const double Dt=Step.Dt;
        const auto Residual=[&](const FBody& Predicted)
        {
            auto Delta=Predicted.V-Body.V;
            Delta.Y=Predicted.W-Body.W;
            return Delta-Reference/Masses;
        };
        for (int K=0;K<2;++K)
        {
            Step.Drive[K]+=Correction[K];
            Step.Change[K]-=Correction[K];
            Correction[K]=FVector::ZeroVector;
        }
        FBody Trial;
        if (!Step.Solve(Trial)) return false;
        if (!Release && (Step.Hold[0] || Step.Hold[1]))
        {
            constexpr double Gain=9.;
            // У двух лап линейно нарастающая поправка за Dt даёт
            // суммарный импульс Dt·ΔF. На одной паре приоритет у момента.
            // Конечная поправка становится начальной тягой следующего
            // интервала. Полная компенсация за один шаг раскачивает её
            // знак на длинной серии. Остаток учитываем после интеграции.
            constexpr double Relaxation=.75;
            const auto Need=-Masses*Relaxation*(Residual(Trial)/Dt+Error*(2.*Gain)+Integral*(Gain*Gain));
            const FVector F=Plane(Need);
            auto Lever=[&](int K){return Plane(Arm(K,Trial.Q)-Bias(Trial.Q));};
            if (Step.Hold[0] && Step.Hold[1])
            {
                const auto A=Lever(0),B=Lever(1),D=A-B;
                const auto Couple=Perp(D)*((Need.Y-Cross(A+B,F*.5))/D.SizeSquared());
                Correction[0]=F*.5+Couple;
                Correction[1]=F*.5-Couple;
            }
            else
            {
                const int K=Step.Hold[0] ? 0 : 1;
                const auto A=Lever(K);
                Correction[K]=F+Perp(A)*((Need.Y-Cross(A,F))/A.SizeSquared());
            }
            for (int K=0;K<2;++K)
            {
                Peak=FMath::Max(Peak,Correction[K].Size());
                if (Peak>.01 || Correction[K].ContainsNaN()) return false;
                Step.Change[K]+=Correction[K];
            }
            if (!Step.Solve(Trial)) return false;
        }
        for (const auto& Change:Step.Change)
            if (Change.Size()>Rate*Dt) return false;
        const auto Diff=Residual(Trial);
        Integral+=(Error+Diff*.5)*Dt;
        Error+=Diff;
        Body=Trial;
        return true;
    }
};

struct FSlice
{
    int Step;
    double Until;
    double Elapsed=0.;
};

}
