// Внутри Motion::Leap. Стендовые профили определяют усилие во времени,
// не координаты. Даже точку следующего контакта получаем после интеграции.
namespace Cat
{
struct FPhase { int Count; double Seconds; };
struct FSetting { int Pair,From,To; double Travel,Stiffness,Resistance; };
struct FDrive
{
    double RearX,RearZ,FrontX,FrontZ;
    double Impulse[3];
    FVector At(int Pair) const { return Pair ? FVector(FrontX,0.,FrontZ) : FVector(RearX,0.,RearZ); }
};
struct FControl
{
    TConstArrayView<FPhase> Timing;
    TConstArrayView<FSetting> Support;
    TConstArrayView<FDrive> Drive;
    double Unload; // доля интервалов захвата для снятия преднатяга
};

#include "GaitCatDrive.inl"

// На четырёх захватах в начале приёма обе пары тормозят, в конце
// подготовки — разгоняют. На промежуточной посадке нужны оба участка.
struct FSharedGrip
{
    FVector2D Total=FVector2D::ZeroVector;
    FVector2D Brake=FVector2D::ZeroVector;
    FVector2D Launch=FVector2D::ZeroVector;
    FVector2D AtSlowest=FVector2D::ZeroVector;
    bool Receiving=true;

    void Consider(const FVector2D& Impulse)
    {
        if (Impulse.X+Impulse.Y<AtSlowest.X+AtSlowest.Y) AtSlowest=Impulse;
    }

    double Minimum(double EntrySpeed) const
    {
        return EntrySpeed+(AtSlowest.X+AtSlowest.Y)/GaitDynamics::Mass;
    }

    void Add(const GaitCat::FStep& Step)
    {
        // Точный интеграл по интервалу: линейная тяга, постоянная
        // реакция подвески, две зеркальные лапы. Вес по X равен нулю.
        // У свободной пары усилия внутренние, в импульс опор не входят.
        FVector2D Start=FVector2D::ZeroVector,Change=FVector2D::ZeroVector;
        for (int K=0;K<2;++K)
        {
            if (!Step.Hold[K]) continue;
            Start[K]=Step.Drive[K].X+Step.Push[K].X;
            Change[K]=Step.Change[K].X;
        }
        const FVector2D J=(Start*2.+Change)*Step.Dt;
        // На промежуточной опоре скорость не падает до нуля. Отделяем
        // торможение от разгона по минимуму скорости всех девяти масс.
        // Ноль суммарной реакции может лежать внутри интервала.
        const double A=Start.X+Start.Y,B=Change.X+Change.Y;
        if (A<0. && A+B>0.)
        {
            const double U=-A/B;
            Consider(Total+(Start*2.+Change*U)*(Step.Dt*U));
        }
        Total+=J;
        Consider(Total);
        Receiving=Receiving && J.X<0. && J.Y<0.;
        if (Receiving) Brake+=J;
        if (J.X>0. && J.Y>0.) Launch+=J;
        else Launch=FVector2D::ZeroVector;
    }
};

static bool Build(FPlan& P,const FGoal& Goal)
{
    const auto& Control=Goal.Bounds==1 ? Crossing : Series;
    if (4*Goal.Bounds+1!=Control.Timing.Num() || !(Control.Unload>0. && Control.Unload<=1.) ||
        P.ForceRate()!=3500. ||
        !P.Dynamics.Orientation.Equals(Goal.Orientation.Quaternion(),1.e-8)) return false;
    auto Path=MakeShared<GaitCat::FPath>();
    Path->Face=P.Dynamics.Orientation;
    Path->Origin=P.Dynamics.Center-FVector::UpVector*(100.*GaitCat::Rise);
    GaitCat::FBody Body;
    Body.G=FVector::UpVector*(GaitCat::Rise+GaitCat::Offset);
    Body.Hand[0]=FVector(GaitCat::Rear,GaitCat::R,GaitCat::Height);
    Body.Hand[1]=FVector(GaitCat::Front,GaitCat::Lane,GaitCat::Height);
    Body.Speed[0]=Body.Speed[1]=FVector::ZeroVector;
    for (int K=0;K<8;++K)
    {
        const auto& S=P.Route[0];
        const auto Socket=(P.Roots[FSample::Slot(K)]*S.Body).GetLocation();
        const double Sign=FMath::Sign((Socket-P.Dynamics.Center)|Path->Face.GetAxisY());
        auto At=GaitCat::Arm((K%4)/2,0.);
        At.Y*=Sign;
        if (K>=4) At.Z=-At.Z;
        if (!Socket.Equals(Path->World(Body.Center()+At),.0001)) return false;
        if (K<4)
        {
            Path->Down[K]=S.Foot(K).Rotation;
            auto Hand=Body.Hand[K/2];
            Hand.Y*=Sign;
            if (!P.HandAt(S,K).Equals(Path->World(Hand),.0008)) return false;
        }
    }
    Begin(P);
    P.CatPath=Path;
    Path->Slices.Add({INDEX_NONE,0.});
    Path->Steps.Reserve(Control.Drive.Num()-1);
    GaitCat::FWork Work;
    GaitCat::FRegulator Regulator;
    double Rest[2]{},PreviousSpeed=0.,FrontRelease=0.,CarryMinimum=0.;
    FVector2D SharedPush=FVector2D::ZeroVector;
    int Node=0,Launch=0,Land=0;
    // От первого касания до нового отрыва (или покоя) допускается
    // одно сжатие. Смена опор 2 → 4 → 2 не начинает новый присед.
    enum class EStroke { Start, Compress, Extend };
    EStroke Stroke=EStroke::Start;
    for (int Phase=0;Phase<Control.Timing.Num();++Phase)
    {
        const auto Timing=Control.Timing[Phase];
        const int Stage=Phase%4;
        const bool Front=Stage==3 || Stage==0;
        const bool Rear=Stage==0 || Stage==1;
        FSharedGrip Grip;
        const double EntrySpeed=Body.SystemVelocity().X;
        if (Stage==3) Stroke=EStroke::Start;
        if (Stage==2)
        {
            Launch=P.Route.Num()-1;
            const double Speed=Body.SystemVelocity().X;
            const double RearGain=GaitDynamics::Mass*(Speed-FrontRelease);
            if (Stroke!=EStroke::Extend || Speed<=PreviousSpeed || Body.SystemVelocity().Z<=0. ||
                RearGain<=0. || RearGain>=SharedPush.X+SharedPush.Y ||
                SharedPush.X+RearGain<=SharedPush.Y) return false;
            PreviousSpeed=Speed;
        }
        for (int N=0;N<Timing.Count;++N)
        {
            auto& Step=Path->Steps.AddDefaulted_GetRef();
            Step.Start=Body;
            Step.Work=Work;
            Step.Dt=Timing.Seconds/Timing.Count;
            Step.Hold[0]=Rear;
            Step.Hold[1]=Front;
            if (Stage==2 && !N && !Step.Catch())
            {
                UE_LOG(LogTemp,Display,TEXT("Bound catch %d length %.10f"),Node,
                    (Body.Span(0)-FVector::UpVector*GaitCat::Wrist).Size()+GaitCat::Wrist);
                return false;
            }
            if (!Control.Drive.IsValidIndex(Node+1)) return false;
            for (int K=0;K<2;++K)
            {
                Step.Drive[K]=Control.Drive[Node].At(K);
                Step.Change[K]=Control.Drive[Node+1].At(K)-Step.Drive[K];
            }
            for (const auto& Law:Control.Support)
            {
                if (Node<Law.From || Node+1>=Law.To) continue;
                const int K=Law.Pair;
                if (!Step.Hold[K]) return false;
                if (Node==Law.From) Rest[K]=Body.Span(K).Size()-Law.Travel;
                // Снижать преднатяг можно лишь с потерей остатка энергии.
                const double Left=double(Law.To-Node-1)/(Law.To-Law.From);
                const double Scale=K || Law.To==Control.Drive.Num()-1 ?
                    FMath::Min(1.,FMath::Square(Left/Control.Unload)) : 1.;
                Step.Spring[K]={Rest[K],Law.Stiffness*Scale,Law.Resistance*Scale};
            }
            const auto& Target=Control.Drive[Node].Impulse;
            if (!Regulator.Advance(Step,Body,FVector(Target[0],Target[1],Target[2]),
                Stage<2 && N+1==Timing.Count,P.ForceRate()))
            {
                UE_LOG(LogTemp,Display,TEXT("Bound integration %d peak %.9g"),Node,Regulator.Peak);
                return false;
            }
            if (Rear || Front) Grip.Add(Step);
            const auto NextWork=Step.Ledger(Body);
            if (NextWork.Lost+1.e-7<Work.Lost+Step.DampWork) return false;
            Work=NextWork;
            ++Node;
            const int Pieces=FMath::CeilToInt(Step.Dt*120.);
            for (int Part=1;Part<=Pieces;++Part)
            {
                const bool Last=N+1==Timing.Count && Part==Pieces;
                const double U=double(Part)/Pieces;
                const auto Here=Step.At(U);
                const auto Speed=Here.Velocity();
                constexpr double Epsilon=1.e-5; // м/с
                const bool Down=Speed.Z< -Epsilon,Up=Speed.Z>Epsilon;
                if (Speed.X< -Epsilon || Here.SystemVelocity().X< -Epsilon ||
                    (Stage!=2 && ((Up && Stroke==EStroke::Start) || (Down && Stroke==EStroke::Extend))))
                {
                    UE_LOG(LogTemp,Display,TEXT("Bound reversal %d:%d velocity %.8f %.8f"),Node,Part,Speed.X,Speed.Z);
                    return false;
                }
                if (Stage!=2 && (Down || Up)) Stroke=Down ? EStroke::Compress : EStroke::Extend;
                auto S=P.Route.Last();
                S.Seconds=Step.Dt/Pieces;
                S.Ballistic=Stage==2;
                S.OpenBeforeLoad=Last;
                for (int K=0;K<4;++K)
                {
                    const int Pair=K/2;
                    if (Step.Hold[Pair]) continue;
                    auto& Foot=S.Feet[K];
                    Foot.Tripod=false;
                    if (!Last || Stage!=3-Pair) continue;
                    auto Hand=Here.Hand[Pair];
                    Hand.Y*=FMath::Sign(((P.Roots[2*K]*S.Body).GetLocation()-P.Center(S))|Path->Face.GetAxisY());
                    auto Seed=Foot;
                    Seed.Rotation=Path->Down[K];
                    if (!Here.Speed[Pair].IsNearlyZero(1.e-7) ||
                        !P.CatSite(Seed,Path->World(Hand),Foot))
                    {
                        UE_LOG(LogTemp,Display,TEXT("Bound missed site %d pair %d X %.9f Z %.9f speed %.10g"),
                            Node,Pair,Hand.X,Hand.Z,Here.Speed[Pair].Size());
                        return false;
                    }
                }
                if (!P.CatShape(S,Here))
                {
                    UE_LOG(LogTemp,Display,TEXT("Bound reach %d:%d"),Node,Part);
                    return false;
                }
                const auto State=Path->State(Here);
                P.RatesOfBody.Add({State.Velocity,State.Omega});
                Path->Slices.Add({Node-1,U});
                P.Route.Add(MoveTemp(S));
            }
        }
        // От первого касания до следующего отрыва: передние → четыре
        // → задние. Финишное торможение в этот участок не входит.
        const double Minimum=Grip.Minimum(EntrySpeed);
        if (Stage==3) CarryMinimum=Minimum;
        else if (Phase>=4 && Stage<2)
        {
            CarryMinimum=FMath::Min(CarryMinimum,Minimum);
            if (Stage==1)
            {
                constexpr double MinRetention=.85; // только промежуточные посадки серии
                UE_LOG(LogTemp,Display,TEXT("Bound carry %d entry %.9f minimum %.9f exit %.9f"),
                    Phase/4,PreviousSpeed,CarryMinimum,Body.SystemVelocity().X);
                if (CarryMinimum<MinRetention*PreviousSpeed) return false;
            }
        }
        if (Rear && Front)
        {
            const bool First=Phase==0,Last=Phase+1==Control.Timing.Num();
            const double ExitSpeed=Body.SystemVelocity().X;
            const double Delta=GaitDynamics::Mass*(ExitSpeed-EntrySpeed);
            // Сравниваем импульс четырёх опор с импульсом одной пары.
            // Вклад каждой пары за весь разгон и приём считаем отдельно.
            const auto Brake=-Grip.AtSlowest;
            const double FrontBrake=GaitDynamics::Mass*(PreviousSpeed-EntrySpeed);
            if (!First && (Brake.X<=0. || Brake.Y<=0. || FrontBrake<=0. ||
                FrontBrake>=Brake.X+Brake.Y || Brake.Y+FrontBrake<=Brake.X)) return false;
            if (!Last)
            {
                SharedPush=Grip.Total-Grip.AtSlowest;
                // Передние ещё держат захваты, обе пары наклонены назад.
                if (Stroke!=EStroke::Extend || Body.Velocity().Z<=0. ||
                    SharedPush.X<=0. || SharedPush.Y<=0. ||
                    Body.Span(0).X<=0. || Body.Span(1).X<=0.) return false;
                FrontRelease=ExitSpeed;
            }
            UE_LOG(LogTemp,Display,TEXT("Bound minimum %d speed %.9f shared %.6f %.6f Ns"),
                Phase/4,Minimum,Grip.AtSlowest.X,Grip.AtSlowest.Y);
            UE_LOG(LogTemp,Display,TEXT("Bound grip %d brake %.6f %.6f launch %.6f %.6f net %.6f %.6f delta %.6f Ns"),
                Phase/4,Grip.Brake.X,Grip.Brake.Y,Grip.Launch.X,Grip.Launch.Y,Grip.Total.X,Grip.Total.Y,Delta);
            if (FMath::Abs(Grip.Total.X+Grip.Total.Y-Delta)>1.e-6 ||
                (!First && (Grip.Brake.X>=0. || Grip.Brake.Y>=0.)) ||
                (!Last && (Grip.Launch.X<=0. || Grip.Launch.Y<=0.)) ||
                (First && Grip.Total.Y<=0.) ||
                (Last && Grip.Total.X>=0.)) return false;
        }
        if (Stage==2) Land=P.Route.Num()-1;
        if (Stage==3)
        {
            // Задние коснулись до окончания сжатия. Обе кисти каждой
            // пары впереди своих гнёзд, общий центр масс ещё движется.
            if (Body.Velocity().Z>=0. || Body.SystemVelocity().X<=0. ||
                Body.Span(0).X>=0. || Body.Span(1).X>=0.) return false;
            P.BoundWindows.Add({Launch,Land,P.Route.Num()-1,P.Route.Num()-1});
        }
    }
    const auto End=Path->State(Body);
    if (Stroke!=EStroke::Extend || Node+1!=Control.Drive.Num() || !End.Center.Equals(Goal.Center,.001) ||
        !End.Orientation.Equals(Goal.Orientation.Quaternion(),1.e-7) ||
        !End.Velocity.IsNearlyZero(1.e-7) || !End.Omega.IsNearlyZero(1.e-9))
    {
        UE_LOG(LogTemp,Display,TEXT("Bound end position %.9g velocity %.9g pitch %.9g omega %.9g"),
            (End.Center-Goal.Center).Size(),End.Velocity.Size(),Body.Q,Body.W);
        return false;
    }
    UE_LOG(LogTemp,Display,TEXT("Bound computed %d holds %d returned %.3f J dissipated %.3f J impulse %.4f Ns trim %.9g N"),
        Node,P.BoundWindows.Num(),Work.Returned,Work.Lost,Work.Caught,Regulator.Peak);
    return P.PrepareDynamics(P.Route.Num()-1) && Validate(P);
}
}
