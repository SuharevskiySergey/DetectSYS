namespace Tether
{
static bool Box(UPrimitiveComponent* C,FTransform& Frame,FVector& Half);
static bool Shape(const FPlan& P,FSample& B,int K,const FBeholderInertialHand& H,FVector Point,
    const FVector* Last=nullptr);
// И на плановой дуге, и при переходе к инерции длина одной секции
// резервируется на направление неподвижной кисти.
static void SetCorner(GaitDynamics::FTetherGuide& G,FVector Lip,FVector Socket,FVector Tip,
    double Half,double Thickness,double Link,double Scale,double Width)
{
    G.Axis=G.Near^G.Far;
    const double Arc=FVector::VectorPlaneProject(Socket-Lip,G.Axis).Size();
    const double Tube=Scale*GaitFilm::ShaftRadius(Width,FMath::Max(0.,Arc-2.*Link)/Scale);
    const double Pad=G.Offset(Lip,Socket,Tip,Tube,Link);
    G.HalfSpan=Half-Pad;
    G.Depth=Thickness>0. ? Thickness+2.*Pad : 0.;
}
}

// A transfer is planned in the frame of two measured faces. Coordinates
// along the edge are independent of the order of the sockets on the shell.
namespace Edge
{
#include "GaitSling.inl"
// Данные уже измеренных граней и ориентиров. Без ссылки на живой план:
// подгонка числовой кривой может закончиться после отмены команды.
struct FStroke
{
    FVector From,To,N,M,D,Side,Lip,Far;
    const FSample Initial;
    int Lead[2]{},Rear[2]{},Hands[2]{},FarHands[2]{};
    double Thickness=0.,Angle=0.,Rise=0.;
    bool Reverse=false,Thin=false,Inside=false,Flip=false;
    // Each guide belongs to a contact event, not to a frame of the game.
    // Keep roll unwrapped: a full turn ends at the initial quaternion.
    struct FGuide
    {
        int Index;
        FVector Center;
        double Roll;
        double Time=0.;
    };
    TArray<FGuide> Guides;
    TArray<double> SocketBias;
    // Indices in the contact clock, not fixed animation frames.
    int ArcStart=0,ArcGrip=0,ArcEnd=0;
    bool Launching=false;
    bool Vault=false;
    bool Overlap=false;
    TOptional<FQuat> RimFrame;
    double ResumeDistance=0.,ResumeRoll=0.;
    int StartPush=0;
    FVector EntryVelocity=FVector::ZeroVector,ExitVelocity=FVector::ZeroVector;
    FVector EdgeCenter=FVector::ZeroVector;
    double HalfEdge=0.;
    TWeakObjectPtr<UPrimitiveComponent> EdgeBox;
    double Takeoff=0.,Runout=0.,LandingCarry=0.;
    static constexpr double Degree=UE_DOUBLE_PI/180.;
    double LaunchRoll=44.*Degree,ReachRoll=180.*Degree,ExchangeRoll=250.*Degree;
    double UnwindRoll=300.*Degree,BrakeRoll=342.*Degree;
    double CatchAngle=0.,EntryDistance=0.,PushDistance=0.;
    double ArcRadius=0.,InsetArc=0.,GripDistance=0.;
    static constexpr double ExitInset=105.;
    FVector ArcOrigin=FVector::ZeroVector;
    int Prepared=0;
    explicit FStroke(const FSample& Start):Initial(Start) {}
};

struct FPlanner : FStroke
{
    FPlan& P;
    FPlanner(FPlan& Plan,FStroke&& Path):FStroke(MoveTemp(Path)),P(Plan) {}
    explicit FPlanner(FPlan& Plan,bool Continuous=false):FStroke(Plan.Route.Last()),P(Plan)
    {
        if (Continuous) Guides.Add({P.Route.Num()-1,P.Center(Initial),0.});
    }

    void Guide(FVector Point,double Roll=0.)
    {
        if (!Guides.IsEmpty() && Guides.Last().Index<P.Route.Num()-1)
            Guides.Add({P.Route.Num()-1,Point,Roll});
    }

    bool Detect(FVector Goal,FVector Normal)
    {
        if (!Normal.IsUnit()) return false;
        From=P.Center(Initial);
        // Add only the local shell offset. Adding two world positions
        // first can round the final height differently on every approach.
        To=Goal+(From-Initial.Body.GetLocation());
        N=Initial.Up();
        M=Normal;
        FAnchor A,B;
        if (!P.Probe(From,From-N*148.,A) || !P.Probe(To,To-M*148.,B) ||
            (A.Normal|N)<.999 || (B.Normal|M)<.999) return false;
        N=A.Normal; M=B.Normal;
        const double Dot=N|M;
        if (Dot>.999)
        {
            Rise=(B.Point-A.Point)|N;
            Reverse=Rise<0.;
            if (Reverse) { Swap(From,To); Swap(A,B); Rise=-Rise; }
            if (Rise<32. || Rise>155.) return false;
            D=FVector::VectorPlaneProject(To-From,N).GetSafeNormal();
            // The riser is geometry only. It never supplies a contact.
            FHitResult Face;
            if (!P.Host->GetWorld()->LineTraceSingleByChannel(Face,A.Point+N*(Rise*.5),
                B.Point-N*(Rise*.5),ECC_Visibility,P.ContactQuery) || (Face.ImpactNormal|D)>-.99) return false;
            Lip=Face.Location-N*(Rise*.5);
            Far=Lip+N*Rise;
        }
        else if (Dot<-.999)
        {
            Thin=true;
            Thickness=(A.Point-B.Point)|N;
            if (A.Component!=B.Component || Thickness<3. || Thickness>380. ||
                (Thickness>72. && Thickness<240.)) return false;
            // Search for a common free edge. Neither a second sheet nor
            // the thin end cap can stand in for the underside.
            double Best=BIG_NUMBER;
            const auto Frame=Initial.Body.GetRotation();
            for (FVector Axis:{Frame.GetAxisX(),-Frame.GetAxisX(),Frame.GetAxisY(),-Frame.GetAxisY(),
                Frame.GetAxisZ(),-Frame.GetAxisZ()})
            {
                // Search in the current support plane, including after a
                // transfer which changed the set of walking sockets.
                if (FMath::Abs(Axis|N)>.001) continue;
                FHitResult Rim;
                const FVector Mid=A.Point-N*Thickness*.5;
                if (!P.Host->GetWorld()->LineTraceSingleByChannel(Rim,Mid+Axis*240.,Mid,
                    ECC_Visibility,P.ContactQuery) || Rim.GetComponent()!=A.Component.Get() ||
                    (Rim.ImpactNormal|Axis)<.99) continue;
                const double Dist=(Rim.Location-Mid)|Axis;
                if (Dist>=Best) continue;
                Best=Dist;
                D=Axis;
                Lip=Rim.Location+N*Thickness*.5;
                Far=Lip-N*Thickness;
            }
            if (Best==BIG_NUMBER) return false;
            Angle=UE_DOUBLE_PI;
        }
        else
        {
            if (Dot<-.6 || Dot>.65) return false;
            D=FVector::VectorPlaneProject(M,N).GetSafeNormal();
            Lip=A.Point+D*(((B.Point-A.Point)|M)/(D|M));
            Far=Lip;
            Angle=FMath::Acos(Dot);
        }
        Side=(N^D).GetSafeNormal();
        Flip=Thickness<240. && !Rise && P.NeedsExchange(N,M);
        if (Flip && !Thin && FMath::Abs(Dot)<1.e-5 && A.Component==B.Component)
        {
            FTransform Box;
            FVector Half;
            if (Tether::Box(A.Component.Get(),Box,Half))
            {
                const auto Top=Box.InverseTransformVector(N).GetAbs();
                const auto Face=Box.InverseTransformVector(M).GetAbs();
                if (Top.GetMax()>.99999 && Face.GetMax()>.99999)
                {
                    EdgeCenter=Lip+Side*((Box.GetLocation()-Lip)|Side);
                    HalfEdge=Box.InverseTransformVector(Side).GetAbs()|Half;
                    EdgeBox=A.Component;
                }
            }
        }
        if (!Flip && !Rise) Guides.Reset();
        // Opposite faces of a thick slab are resolved as two ordinary
        // corners below. On the way back the sole may still be inverted.
        if (!Initial.SupportNormal.IsZero() && !Flip && Thickness<240.) return false;
        const FVector Exit=FQuat(Side,Angle).RotateVector(D);
        const double Inset=(Lip-From)|D,Outset=(To-Far)|Exit;
        if (!Side.IsUnit() || FMath::Abs((To-From)|Side)>4. ||
            Inset<120. || Inset>190. || Outset<120. || Outset>190.) return false;
        // Match both sides separately; a return trip swaps front and rear.
        for (int J=0;J<2;++J)
        {
            Lead[J]=Rear[J]=Hands[J]=FarHands[J]=-1;
            for (int K=0;K<8;++K)
            {
                const auto Radial=((P.Roots[FSample::Slot(K)]*Initial.Body).GetLocation()-P.Center(Initial)).GetSafeNormal();
                if ((Radial|Side)*(J ? 1. : -1.)<.25) continue;
                if (!Initial.Loaded(K))
                {
                    if ((Radial|D)*(Reverse ? -1. : 1.)>.25) Hands[J]=K;
                    else if ((Radial|D)<-.25) FarHands[J]=K;
                }
                else if ((Radial|D)>.25) Lead[J]=K;
                else if ((Radial|D)<-.25) Rear[J]=K;
            }
            if (Lead[J]<0 || Rear[J]<0 || Hands[J]<0) return false;
            if (Thin && Thickness<240. && FarHands[J]<0) return false;
        }
        return true;
    }

    // A rounded control polygon keeps the end tangents even when the
    // shaft has to bend around the lip. Resample by distance, not by
    // curve parameter: no single telescopic section takes up the slack.
    bool Shape(FSample& S,int K,const FSample& Start,double Blend) const
    {
        const int I=FSample::Slot(K);
        const auto Frame=P.Roots[I]*S.Body;
        const FVector Root=Frame.GetLocation();
        const auto& Foot=S.Foot(K);
        const FVector Tip=Foot.Head();
        const FVector Out=(Root-P.Center(S)).GetSafeNormal();
        const FVector Back=-Foot.Rotation.GetAxisZ();
        const double Span=(Root-Tip).Size();
        auto& Points=S.Points[I];
        S.Last[I]=(Frame.GetRotation().Inverse()*Foot.Rotation).GetNormalized();
        if (Span<1.e-7)
        {
            Points.Init(FVector::ZeroVector,41);
            return true;
        }
        FVector Control[8];
        int Count=0;
        Control[Count++]=Root;
        Control[Count++]=Root+Out*FMath::Min(Thin ? 27. : 36.,.36*Span);
        const double Depth=(Root-Tip)|Back;
        FVector Wrist=Tip+Back*FMath::Min(Thin ? 20. : Flip ? 24. : 32.,.34*Span);
        // Route the elbow through the outside quadrant if the root is
        // behind the plane of its own planted wrist.
        if (Thin)
        {
            const FVector Mid=(Lip+Far)*.5;
            const double Height=(Tip-Mid)|N;
            const double RootHeight=(Root-Mid)|N;
            const double Across=(Root-Mid)|D,Reach=(Tip-Mid)|D,Lateral=(Tip-Mid)|Side;
            const bool LongLanding=K==FarHands[0] || K==FarHands[1];
            if (Vault && !LongLanding)
            {
                // As the sockets come over the wrists, shorten both
                // handles without changing the fixed end directions.
                // Leave the full bend for the long braking stroke.
                const double Pitch=Initial.Body.GetRotation().AngularDistance(S.Body.GetRotation())/Degree;
                const double Straight=Smooth((Pitch-28.)/35.);
                Control[1]=Root+(Control[1]-Root)*(1.-.75*Straight);
                Wrist=Tip+(Wrist-Tip)*(1.-.50*Straight);
            }
            // The new rear hooks pass outside the first pair, then unwind
            // as the roll brings their sockets around to the far face.
            const double Bow=LongLanding ?
                Smooth((FMath::Abs(Lateral)-40.)/70.)*Smooth((Across+100.)/100.) : 0.;
            Control[1]+=(Control[1]-Root)*(.15*Bow);
            FVector Rest=(Control[1]+Wrist)*.5+(D*10.+Side*(FMath::Sign(Lateral)*40.)-N*25.)*Bow;
            if (S.PushFeet&(1<<K))
            {
                const double Pitch=Initial.Body.GetRotation().AngularDistance(S.Body.GetRotation());
                const double WeightPush=Smooth(Pitch/.25)*(1.-Smooth((Pitch-.45)/.17));
                const FVector Line=P.Center(S)+S.PushAxis-Tip;
                Rest=FMath::Lerp(Rest,Tip+Line*.46,WeightPush);
            }
            // Once the socket is clear of the rim the elbow can unwind
            // over a longer arc instead of snapping across the mid-plane.
            const bool NearFace=Height>0.;
            const double Range=Guides.IsEmpty() ? 35. : 35.+50.*Smooth((Across-5.)/45.);
            // With the leading roll the root can already clear the top
            // corner. Only wrap the shaft while the lip is in its way.
            const double WrapWeight=Vault && NearFace ? Smooth((Thickness*.5+16.-RootHeight)/34.) :
                Smooth((Range-RootHeight*FMath::Sign(Height))/Range);
            const double Around=Overlap ? 32. : 15.;
            const double Weight=WrapWeight*
                Smooth((FMath::Abs(Height)-2.)/15.)*Smooth(NearFace ? (36.-Reach)/45. : (Around-Reach)/40.);
            if (Weight>0. || !Guides.IsEmpty())
            {
                // The departing wrist has to clear both corners even when
                // the socket is outside but the first bend is still inside.
                const FVector Rim=Mid+D*(NearFace ? 22. : Overlap ? 24. : 18.)+Side*Lateral;
                const double Cross=Weight*Smooth(NearFace ? (56.-((Control[1]-Mid)|D))/50. : (35.-Across)/35.);
                // During an early turn the socket can still be above the
                // plate. Keep the proximal bend level with it until it
                // passes the lip, then wrap the shaft around the far corner.
                const double Lower=Thickness*.5+22.;
                const double Bend=FMath::Lerp(-Lower,Thickness*.5+20.,Smooth((RootHeight+Lower)/65.));
                const FVector Outside=NearFace ? Rim+N*Bend+Side*(.4*((Root-Tip)|Side)) :
                    Rim+N*(Thickness*.5+24.);
                Control[Count++]=FMath::Lerp((Control[1]+Rest)*.5,Outside,Cross);
                Control[Count++]=FMath::Lerp(Rest,Rim+N*(Height+(NearFace ? (Vault ? 4. : 11.) : -24.)),Weight);
                if (!Guides.IsEmpty())
                {
                    // At zero weight represent the two relaxed quadratics
                    // by their exact half-spans. Removing a control outright
                    // would snap the elbow on the way around the end cap.
                    const double Relax=1.-Smooth(Weight/.65);
                    Control[1]=FMath::Lerp(Control[1],(Root+Control[1])*.5,Relax);
                    Control[3]=FMath::Lerp(Control[3],(Rest+Wrist)*.5,Relax);
                    Wrist=FMath::Lerp(Wrist,(Wrist+Tip)*.5,Relax);
                }
            }
        }
        else if (Flip)
        {
            // Only wrap a shaft when its wrist is beyond the lip and the
            // socket is still on the other side. A long rear foot lifting
            // straight off the floor must not detour back to the corner.
            const FVector R=Root-Lip,H=Tip-Lip;
            const double Cross=FMath::Max(Smooth((30.-(R|M))/48.)*Smooth((4.-(H|N))/40.),
                Smooth((30.-(R|N))/48.)*Smooth((4.-(H|M))/40.));
            const FVector Rest=(Control[1]+Wrist)*.5;
            FVector Corner=Lip+(N+M)*19.+Side*(H|Side);
            if (HalfEdge>0. && S.Loaded(K) && Foot.Component==EdgeBox)
            {
                // При перехвате и при срыве одна и та же развёртка ребра.
                // Для пассивной связи важен путь до основания кисти. Сама
                // форма при запасе длины скруглена и проверяется целиком.
                const bool Receiving=(Foot.Normal|M)>.999;
                GaitDynamics::FTetherGuide G;
                G.Near=Receiving ? N : M;
                G.Far=Receiving ? M : N;
                const double Scale=Frame.GetScale3D().X;
                const double Link=Scale*P.Limits[I];
                G.Wrist=Foot.Rotation.GetAxisZ()*(Link-1.e-9);
                Tether::SetCorner(G,EdgeCenter,Root,Tip-G.Wrist,HalfEdge,0.,Link,Scale,P.Widths[I]);
                FVector Point;
                const double Length=G.Path(Root,Tip,Point);
                if (Length>0.)
                {
                    const double Spare=(Points.Num()-1)*Link-Length;
                    if (Spare<0.) return false;
                    if (Spare<Link)
                    {
                        // На предельном вылете не проводить сплайн сквозь
                        // кромку. Звенья лежат на тех же ветвях, что и трос.
                        FBeholderInertialHand Hand;
                        Hand.Position=Tip;
                        Hand.Anchored=true;
                        return Tether::Shape(P,S,K,Hand,Point);
                    }
                    S.Guided|=1<<K;
                    const double Pad=HalfEdge-G.HalfSpan;
                    const double Bend=1.-((Point-Root).GetSafeNormal()|(Tip-G.Wrist-Point).GetSafeNormal());
                    Corner=FMath::Lerp(Corner,Point+(N+M)*FMath::Min(19.-Pad,.25*Spare),Smooth(Bend/.5));
                }
            }
            // In a continuous roll retain the relaxed control too. Adding
            // it halfway through changes the curve even at zero weight.
            if (Cross>0. || !Guides.IsEmpty()) Control[Count++]=FMath::Lerp(Rest,Corner,Cross);
        }
        else if (!Inside && !Rise && Depth<53. && Span>40.)
        {
            const double Weight=Smooth((53.-Depth)/53.)*Smooth((Span-40.)/28.);
            const FVector Rest=(Control[1]+Wrist)*.5;
            const FVector Corner=Lip+(N+M)*42.+Side*((Tip-Lip)|Side);
            const double Needs=Smooth((22.-FMath::Min((Tip-Lip)|N,(Tip-Lip)|M))/30.);
            if (Needs>0.) Control[Count++]=FMath::Lerp(Rest,Corner,Weight*Needs);
        }
        Control[Count++]=Wrist;
        Control[Count++]=Tip;
        return Round(S,K,Start,Blend,Control,Count);
    }

    bool Round(FSample& S,int K,const FSample& Start,double Blend,const FVector* Control,int Count,double Reserve=0.) const
    {
        return Chain(P,S,K,Start,Blend,Control,Count,Reserve,RimFrame.IsSet(),Lip);
    }
    static bool Chain(const FPlan& Plan,FSample& S,int K,const FSample& Start,double Blend,
        const FVector* Control,int Count,double Reserve,bool PlantedFrame,FVector EdgeLip)
    {
        const int I=FSample::Slot(K);
        const auto Frame=Plan.Roots[I]*S.Body;
        const FVector Root=Control[0],Tip=Control[Count-1];
        const FVector Out=(Root-Plan.Center(S)).GetSafeNormal();
        const FVector Back=-S.Foot(K).Rotation.GetAxisZ();
        const double Scale=Frame.GetScale3D().X;
        auto& Points=S.Points[I];
        FVector Curve[82];
        double Arc[82]={};
        int Used=0;
        Curve[0]=Root;
        for (int J=1;J<Count-1;++J)
        {
            const FVector A=J==1 ? Root : (Control[J-1]+Control[J])*.5;
            const FVector B=J==Count-2 ? Tip : (Control[J]+Control[J+1])*.5;
            for (int L=1;L<=16;++L)
            {
                const double T=L/16.,U=1.-T;
                Curve[++Used]=A*(U*U)+Control[J]*(2.*T*U)+B*(T*T);
                Arc[Used]=Arc[Used-1]+(Curve[Used]-Curve[Used-1]).Size();
            }
        }
        const double Step=Arc[Used]/40.;
        int Index=1;
        for (int J=1;J<40;++J)
        {
            // На полном вылете выравнивание крайних звеньев по касательной
            // удлиняет соседние. Оставить им запас за счёт середины дуги.
            const double Target=Step*(J+Reserve*(J-20)/18.);
            while (Index<Used && Arc[Index]<Target) ++Index;
            const double W=(Target-Arc[Index-1])/FMath::Max(1.e-10,Arc[Index]-Arc[Index-1]);
            FVector At=FMath::Lerp(Curve[Index-1],Curve[Index],W);
            if (J==1) At=Root+Out*Step;
            if (J==39) At=Tip+Back*Step;
            Points[J]=Frame.InverseTransformPosition(At);
        }
        Points[40]=Frame.InverseTransformPosition(Tip);
        if (Blend<1.)
        {
            // Translate the seed continuously along its length as the
            // wrist lifts. Blending unshifted points would concentrate
            // the entire displacement in the last two links.
            const auto& Old=Start.Points[I];
            const FVector Shift=Points[40]-Old[40];
            const bool Planted=PlantedFrame && Start.Loaded(K) && S.Loaded(K);
            const auto Turn=S.Last[I]*Start.Last[I].Inverse();
            const double WristLength=Planted ? FMath::Lerp((Old[38]-Old[39]).Size(),
                (Points[38]-Points[39]).Size(),Blend) : 0.;
            for (int J=1;J<39;++J)
            {
                // После проседания сохранить концевую касательную старого
                // изгиба в мире. Сдвиг по номеру секции ломал её у кисти
                // при подъёме гнезда над неподвижным захватом.
                const auto Seed=Planted ? FMath::Lerp(Old[J],Points[40]+Turn.RotateVector(Old[J]-Old[40]),
                    Smooth((J-1)/35.)) : Old[J]+Shift*(J/40.);
                Points[J]=FMath::Lerp(Seed,Points[J],Blend);
            }
            Points[39]=Points[40]-S.Last[I].GetAxisZ()*FMath::Lerp((Old[40]-Old[39]).Size(),Step/Scale,Blend);
            if (WristLength>0.)
            {
                // Длину звена перед кистью менять отдельно от направления.
                // Хорда между изгибами короче обоих звеньев: при развороте
                // вокруг захвата она подтягивала ствол к последней секции.
                const auto Link=Points[38]-Points[39];
                const double Chord=Link.Size();
                if (!(Chord>0.)) return false;
                const auto Offset=Link*((WristLength-Chord)/Chord);
                for (int J=2;J<=38;++J) Points[J]+=Offset*Smooth((J-1)/37.);
            }
        }
        for (int J=1;J<=40;++J)
            if ((Points[J]-Points[J-1]).Size()>Plan.Limits[I])
            {
                UE_LOG(LogTemp,Verbose,TEXT("Edge length slot %d link %d %.3f of %.3f arc %.3f socket %s tip %s"),
                    I,J,(Points[J]-Points[J-1]).Size()*Scale,Plan.Limits[I]*Scale,Arc[Used],
                    *(Root-EdgeLip).ToString(),*(Tip-EdgeLip).ToString());
                return false;
            }
        return true;
    }

    struct FReach
    {
        int K;
        FAnchor Site;
        FVector Via=FVector::ZeroVector;
    };

    bool Beat(int K,const FAnchor& Goal,FVector Position,FQuat Facing,FVector Waypoint=FVector::ZeroVector,
        FVector Carry=FVector::ZeroVector,const FReach* Other=nullptr)
    {
        const FSample A=P.Route.Last();
        if (A.Repeated(K)) return false;
        const int Base=P.Route.Num();
        const bool Moving=K<0;
        // When a reserve must be seated or removed at this exact station,
        // compress under gravity, then rise back to the prescribed centre.
        // Guided strokes already include their own shell path.
        constexpr double Compression=2.5;
        const bool Compress=Other && Guides.IsEmpty() && Carry.IsZero();
        const bool Advancing=Compress || !Carry.IsZero();
        const int Partner=Other ? Other->K : -1;
        const FVector Origin=P.Center(A);
        const bool Extend=!Moving && !A.Foot(K).Tripod;
        const bool Fold=!Moving && !Goal.Tripod;
        double Distance=Moving ? (Position-Origin).Size() : (A.Foot(K).Head()-Goal.Head()).Size();
        if (Other) Distance=FMath::Max(Distance,(A.Foot(Partner).Head()-Other->Site.Head()).Size());
        // The lock and the short coast after withdrawal can each fit
        // between two wrist flights. Sampling them like a long rotation
        // exhausts the per-frame publication budget.
        const double Sweep=Vault && Moving ? Facing.AngularDistance(Orientation(Guides.Last().Roll)) : 0.;
        const int BodySamples=Guides.IsEmpty() ? 48 : Vault && Moving && Sweep<15.*Degree ?
            FMath::Max(48,FMath::RoundToInt(Sweep*6./Degree)) : Thin && Moving && !Facing.Equals(A.Body.GetRotation()) ?
            320 : Flip ? 160 : Inside ? 96 : 48;
        const bool Prepare=Moving && Origin.Equals(Position,.001) && Facing.Equals(A.Body.GetRotation());
        // Для сквозного входа оставляем конечный отрезок на перераздачу
        // ускорения. Сетка неподвижного выравнивания превращала первый
        // миллиметр в торможение с последующим движением назад.
        const bool Through=Prepare && Flip && !Thin && !Guides.IsEmpty() && Base==1 &&
            !P.Dynamics.Velocity.IsNearlyZero() && FMath::Abs(Angle-.5*UE_DOUBLE_PI)<.001;
        const int Count=Through ? 3 : Moving ? FMath::Max(BodySamples,FMath::CeilToInt(Distance*.8)) : 96;
        double Duration=FMath::Max(.65,Distance/(Moving ? 62. : 128.));
        FHang Hang;
        if (Inside && Guides.IsEmpty() && !Moving && !Other && !Fold && !Extend)
            Hang.Prepare(P,A,K,Count,Duration);
        const bool MovingBody=Moving || Advancing || Hang.Active();
        double Period=0.;
        // Resolve a fast wrist turn more finely instead of leaving one
        // indivisible, long joint interval in the middle of the swing.
        const int Resolution=!Moving && !Guides.IsEmpty() ? 16 : 1;
        int Stride=Resolution;
        double LastBias=Extend ? 1. : 0.;
        for (int At=0;At<Count*Resolution;)
        {
            const int Next=At+Stride;
            // An inserted sample must never duplicate a contact event.
            const int J=Next%Resolution ? INDEX_NONE : Next/Resolution;
            const double T=double(Next)/(Count*Resolution),W=Smooth(T);
            // A folded wrist follows its socket. The staging pose cannot
            // see the turn induced by blending that motion into the world
            // arc. Resolve the blend before fitting the moving shell.
            // A zero-length shaft retains the last published orientation.
            // Finish transporting the wrist before the mandatory open pose
            // at 79%, even if the entire final tuck fits in one game tick.
            const double Seat=Thin && Fold ? .22 : .18;
            const double Bias=(Extend || Fold) && !Guides.IsEmpty() ?
                1.-Smooth(((Extend ? T : 1.-T)-Seat)/.20) : 0.;
            if (Inside && Stride>1 && FMath::Abs(Bias-LastBias)>.02)
            {
                Stride/=2;
                continue;
            }
            auto& S=P.Route.Add_GetRef(A);
            S.Seconds=Duration*Stride/(Count*Resolution*P.Tempo);
            S.Sling.Reset();
            S.Prime=S.Airborne=0;
            S.CatchPair=0;
            S.Acceleration=S.ExitVelocity=FVector::ZeroVector;
            S.MidSwing=!Moving && J==(Hang.Active() ? FMath::RoundToInt(Hang.Peak*Count) : Count/2);
            S.OpenBeforeLoad=!Moving && J==Count*4/5;
            S.Swing=J==Count ? -1 : K;
            S.Partner=J==Count ? -1 : Partner;
            S.RimPivot=Launching && (Moving || Fold || J!=Count);
            S.InCurl=false;
            const double LoadPhase=Compress ? 4.*W*(1.-W) : W;
            const FVector Shift=Compress ? FVector::DownVector*(Compression*LoadPhase) : Carry*W;
            if (Advancing) S.Body.AddToTranslation(Shift);
            Hang.Apply(P,S,T);
            auto Reach=[&](int Index,const FAnchor& Target,FVector Via)
            {
                const auto& Old=A.Foot(Index);
                auto& Foot=S.Foot(Index);
                Foot=FAnchor();
                const double Turn=Smooth((T-.22)/.56);
                Foot.Rotation=FQuat::Slerp(Old.Rotation,Target.Rotation,Turn);
                if (Flip && (Extend || Fold || (!Thin && !Via.IsZero() && !Guides.IsEmpty())))
                {
                    // Guide the wrist sideways between the planted shafts.
                    const auto Outward=Side*FMath::Sign(((Extend ? Target.Head() : Old.Head())-Lip)|Side);
                    const auto Bend=FQuat::FindBetweenNormals(Foot.Rotation.GetAxisZ(),Outward);
                    // При восстановлении после короткого перехвата верхние
                    // кисти ближе к торцу. Развернуть их наружу до прохода
                    // над углом, иначе конец лапы загибается обратно в ствол.
                    const bool NearRim=RimFrame && Fold && !Via.IsZero() && ((Lip-Old.Point)|D)<45.;
                    const double Spread=NearRim && T<.5 ? Smooth((T-.18)/.12) :
                        Smooth((FMath::Min(T,1.-T)-.22)/.16);
                    Foot.Rotation=FQuat::Slerp(FQuat::Identity,Bend,Spread)*Foot.Rotation;
                }
                if (Thin && !Via.IsZero() && !Extend && !Fold)
                {
                    const auto Spin=FQuat(Side,Angle)*Old.Rotation;
                    Foot.Rotation=FQuat(Side,(Turn-1.)*Angle)*FQuat::Slerp(Spin,Target.Rotation,Turn);
                    // Point the travelling eye out along the rim. Twisting
                    // directly through 180 degrees above the cap folds the
                    // last links back into the incoming shaft.
                    const FVector Outward=Side*FMath::Sign((Via-Lip)|Side);
                    const FQuat Bend=FQuat::FindBetweenNormals(Foot.Rotation.GetAxisZ(),Outward);
                    Foot.Rotation=FQuat::Slerp(FQuat::Identity,Bend,Smooth((FMath::Min(T,1.-T)-.20)/.11))*Foot.Rotation;
                }
                Foot.Angles=FMath::Lerp(Old.Angles,Target.Angles,Turn);
                // As in Deploy and ReleaseBraces, use the exact closed
                // rim until the three contacts define a stable plane.
                // Any slice can be the visible one at a given frame rate.
                if ((Extend && Turn<.001) || (Fold && Turn>.999))
                    Foot.Angles=FVector::ZeroVector;
                Foot.Normal=T<.5 ? Old.Normal : Target.Normal;
                Foot.Grip=T<.22 ? Old.Grip : T>.78 ? Target.Grip : 0.;
                if (Foot.Grip>0.) Foot.Offset=-Foot.Normal*.8;
                const bool Around=Thin && !Via.IsZero();
                // При переходе от одного ребра к следующему длинный отрыв
                // по нормали проходит сквозь соседнюю опорную лапу. На той
                // же грани ведём кисть ближе к стене до выхода из-под неё.
                const bool AlongFace=Flip && !Thin && !Extend && !Fold && (Old.Normal|Target.Normal)>.999;
                double LiftHeight=Around || AlongFace ? 12. : 24.;
                if (AlongFace && FMath::Abs(Old.Normal.Z)<.01 && ((Origin-Old.Head())|D)>2.*P.Radius &&
                    ((Target.Head()-Old.Head())|D)>0.)
                {
                    // Кисть отстала больше чем на диаметр шара. Здесь
                    // соседняя лапа проходит прямо над запястьем. Сначала
                    // вывести когти на одно звено и пройти под этой лапой.
                    const int Slot=FSample::Slot(Index);
                    LiftHeight=FMath::Min(LiftHeight,P.Limits[Slot]*(P.Roots[Slot]*A.Body).GetScale3D().X);
                }
                const FVector Lift=Old.Head()+(Extend ? Old.Rotation.GetAxisZ()*40. : Old.Normal*LiftHeight);
                const double Clearance=Thin && Extend ? 12. : Around ? 15. : 24.;
                // The returning socket turns towards the far face while
                // the claws close. Tuck sooner to clear that face even
                // when the wrist crosses the lip at maximum pace.
                const double Tuck=Around && Fold ? 23. : 40.;
                const FVector Land=Target.Head()+(Fold ? Target.Rotation.GetAxisZ()*Tuck : Target.Normal*Clearance);
                if (T<.22) Foot.Point=FMath::Lerp(Old.Head(),Lift,Smooth(T/.22));
                else if (T>.78) Foot.Point=FMath::Lerp(Land,Target.Head(),Smooth((T-.78)/.22));
                else if (Via.IsZero()) Foot.Point=FMath::Lerp(Lift,Land,Turn);
                else if (Thin)
                {
                    const FVector Out=Via+N*(Thickness*.5+32.),In=Via-N*(Thickness*.5+32.);
                    const double Path=(T-.22)/.56;
                    Foot.Point=Path<.33 ? FMath::Lerp(Lift,Out,Smooth(Path/.33)) :
                        Path<.67 ? FMath::Lerp(Out,In,Smooth((Path-.33)/.34)) : FMath::Lerp(In,Land,Smooth((Path-.67)/.33));
                }
                else Foot.Point=Turn<.5 ? FMath::Lerp(Lift,Via,Smooth(Turn*2.)) :
                    FMath::Lerp(Via,Land,Smooth(Turn*2.-1.));
                // Carry the seated end of the arc with the socket while
                // keeping the loaded end fixed in world coordinates.
                if (Advancing && (Extend || Fold)) Foot.Point+=Shift*(Extend ? 1.-Turn : Turn);
                if (J==Count)
                {
                    Foot=Target;
                    if (Fold) Foot.Point+=Carry;
                    if (Foot.Tripod) S.Missing&=~(1<<Index);
                }
            };
            if (Moving)
                P.Orient(S,FQuat::Slerp(A.Body.GetRotation(),Facing,W),FMath::Lerp(Origin,Position,W));
            else
            {
                Reach(K,Goal,Waypoint);
                if (Other) Reach(Partner,Other->Site,Other->Via);
                if (J==Count)
                {
                    S.LastLanding=K;
                    S.LastPartner=Partner;
                }
            }
            for (int L=0;L<8;++L)
            {
                const bool Held=L!=K && L!=Partner;
                if (!MovingBody && Held) continue;
                const int Slot=FSample::Slot(L);
                if (Held && !A.Loaded(L))
                {
                    const auto Root=P.Roots[Slot]*S.Body;
                    S.Foot(L).Point=Root.GetLocation();
                    S.Foot(L).Rotation=Root.GetRotation()*S.Last[Slot];
                    continue;
                }
                if (Advancing && Held)
                {
                    // Continue the loaded chain from its previous arch.
                    // Morphing a taut tripod to the edge template changes
                    // its terminal section even on the first tiny shift.
                    const auto Root=P.Roots[Slot]*S.Body;
                    const auto& Seed=A.Points[Slot];
                    const auto Tip=Root.InverseTransformPosition(A.Foot(L).Head());
                    const auto Out=(Root.GetLocation()-P.Center(S)).GetSafeNormal2D();
                    const auto Bow=Root.InverseTransformVectorNoScale(A.Foot(L).Normal+Out*.7);
                    const auto Terminal=A.Last[Slot].GetAxisZ()*(Seed[40]-Seed[39]).Size();
                    if (!Arch(Seed,Seed.Last()-Tip,Terminal,Bow,P.Limits[Slot],LoadPhase,0.,S.Points[Slot],true))
                        return Fail(TEXT("carry"),L,J);
                }
                else
                {
                    // Do not snap from a walking arch to the withdrawal
                    // curve in one sample: the peak joint speed would
                    // then stretch the whole beat to several seconds.
                    const double Blend=Advancing && Fold ? Smooth(FMath::Min(1.,T/.22)) : Prepare ? W : 1.;
                    if (!Shape(S,L,A,Blend)) return Fail(TEXT("reach"),L,J);
                }
            }
            // Пространственная дискретизация дуги кисти не ограничивает
            // скорость деформации: дробим путь и время одной долей.
            if (Stride>1 && (S.Seconds>((Inside || Vault) ? 1./180. : .012) ||
                (!Thin && !Inside && (S.Foot(K).Head()-P.Route.Last(1).Foot(K).Head()).Size()>2.)))
            {
                P.Route.Pop(EAllowShrinking::No);
                Stride/=2;
                continue;
            }
            if (!Guides.IsEmpty())
            {
                SocketBias.Add(S.Swing>=0 ? Bias : 0.);
                LastBias=Bias;
            }
            At=Next;
            if (J>=0) Stride=Resolution;
        }
        if (Moving && !Guides.IsEmpty())
        {
            // The preparation morph and the four-contact portions all
            // belong to the same clock. Joint limits are solved below
            // on the actual moving pose, not this staging pose.
            // During vault staging the last swing still has its starting
            // orientation. Price only the angle left after that swing.
            const double Radians=Vault ? Sweep : Facing.AngularDistance(A.Body.GetRotation());
            const double Time=Through ? .86 : Vault ? FMath::Max(.1,Radians) : Prepare ? .34 : Radians>.1 ? FMath::Max(1.25,Distance/88.) :
                FMath::Clamp(Distance/125.,.38,1.18);
            for (int J=Base;J<P.Route.Num();++J) P.Route[J].Seconds=Time/Count;
            if (Prepare) Prepared=P.Route.Num()-1;
            return true;
        }
        if (Moving) Period=FMath::Max(Period,FMath::Sqrt(6.*Distance/165.)/Count);
        if (Advancing) Period=FMath::Max(Period,FMath::Sqrt((Compress ? 30.*Compression : 6.*Carry.Size())/165.)/Count);
        if (MovingBody)
        {
            if (!P.TimeBeat(Base,Duration/Count,Period)) return Fail(TEXT("load"),K,0);
        }
        // The launch poses have no physical meaning until the moving
        // shell and its angular acceleration are fitted in CarryThrough.
        else if (!Launching && (!Balance(P.Route[Base],Origin,K) || !Balance(P.Route.Last(),Origin,-1)))
            return Fail(TEXT("load"),K,0);
        if (!Moving && Goal.Tripod)
        {
            P.Route.Last().Foot(K).LandingIndex=P.Landings.Add(Goal);
            if (Other) P.Route.Last().Foot(Partner).LandingIndex=P.Landings.Add(Other->Site);
        }
        return true;
    }

    // Both wrists share every sample, including a subdivision required by
    // just one joint. Try the same two sites singly if the coupled arc fails.
    bool TryPair(const FReach& A,const FReach& B,FVector Carry=FVector::ZeroVector)
    {
        const auto& Start=P.Route.Last();
        // При нашагивании вокруг внешнего угла снятие целого ряда
        // оставляет все несущие гнёзда с одной стороны шара. Без поля
        // сохранить пятую опору, пока соседняя кисть не переставлена.
        if (!Flip && !Inside && !Rise && P.OnFeet() && Start.Loaded(A.K)) return false;
        if (!P.PairEdges || A.Site.Tripod!=B.Site.Tripod || A.Site.SplitGrip() || B.Site.SplitGrip() ||
            !Start.CanPair(A.K,B.K,Launching) ||
            (!A.Site.Tripod && !Start.Loaded(A.K))) return false;
        const int Base=P.Route.Num(),Marks=P.Landings.Num(),Bias=SocketBias.Num();
        if (Beat(A.K,A.Site,{},FQuat::Identity,A.Via,Carry,&B))
        {
            // A continuous roll still has to move the sockets and fit the
            // load clock. Sweep that final route in the usual preflight.
            if (!Guides.IsEmpty()) { P.RetrySingles=!Inside && !Thin; return true; }
            if (P.ClearBeat(Base)) return true;
        }
        P.Route.SetNum(Base,EAllowShrinking::No);
        P.Landings.SetNum(Marks,EAllowShrinking::No);
        SocketBias.SetNum(Bias,EAllowShrinking::No);
        return false;
    }

    bool Fail(const TCHAR* What,int K,int Frame) const
    {
        UE_LOG(LogTemp,Display,TEXT("Edge %s foot %d local %d pose %d at %s"),What,K,Frame,P.Route.Num(),
            *P.Center(P.Route.Last()).ToString());
        return false;
    }
    FQuat Orientation(double Turn) const
    {
        // Preserve the sign of the continuous quaternion at one revolution
        // without carrying sin(pi) roundoff into the next walking stance.
        const FQuat Start=RimFrame ? RimFrame.GetValue() : Initial.Body.GetRotation();
        return Turn==2.*UE_DOUBLE_PI ? Start*-1. : FQuat(Side,Turn)*Start;
    }
    bool Move(FVector Point,double Turn=0.)
    {
        return Beat(-1,FAnchor(),Point,Orientation(Turn));
    }

    // Quintic Hermite with shared monotone tangents and zero acceleration
    // on both sides of each knot. Contact changes need not be speed zeros.
    static double Tangent(double A,double B)
    {
        return A*B>0. ? 2.*A*B/(A+B) : 0.;
    }

    // Integral of a cubic speed ramp, a cruise and the mirrored ramp.
    // Match both endpoint speeds and zero acceleration, even after the
    // joint solver changes a span's duration.
    static double Glide(double T,double Length,double In,double Out)
    {
        constexpr double Ramp=.30;
        const double Cruise=(Length-.5*Ramp*(In+Out))/(1.-Ramp);
        auto Ease=[&](double X,double Speed)
        {
            const double U=X/Ramp;
            return X*(Speed+(Cruise-Speed)*U*U*(1.-.5*U));
        };
        if (T<Ramp) return Ease(T,In);
        if (T>1.-Ramp) return Length-Ease(1.-T,Out);
        return Cruise*T+.5*Ramp*(In-Cruise);
    }

    // Follow the broad faces' common tangent and a true semicircle.
    // The shell can turn independently of the direction of travel.
    FVector OnArc(double Distance) const
    {
        const double Sweep=FMath::Clamp(Distance/ArcRadius,0.,UE_DOUBLE_PI);
        return ArcOrigin+ArcRadius*(N*FMath::Cos(Sweep)+D*FMath::Sin(Sweep))
            +D*(FMath::Min(0.,Distance)-FMath::Max(0.,Distance-UE_DOUBLE_PI*ArcRadius));
    }

    // Use the same angular clock for all four transfers. The push and
    // brake integrate a smooth speed ramp; the two hinges share the
    // intervening angular velocity, including the brief four-foot catch.
    void FitVaultClock()
    {
        double SecondsPerRadian=0.;
        for (int J=StartPush;J<Guides.Num();++J)
        {
            const auto& A=Guides[J-1];
            const auto& B=Guides[J];
            const double Sweep=(B.Roll-A.Roll)*((J==StartPush || J==Guides.Num()-1) ? 2. : 1.);
            double Dt=0.;
            for (int I=A.Index+1;I<=B.Index;++I) Dt+=P.Route[I].Seconds;
            Guides[J].Time=Dt/Sweep;
            SecondsPerRadian=FMath::Max(SecondsPerRadian,Guides[J].Time);
        }
        for (int J=StartPush;J<Guides.Num();++J)
            for (int I=Guides[J-1].Index+1;I<=Guides[J].Index;++I)
                P.Route[I].Seconds*=SecondsPerRadian/Guides[J].Time;
    }

    // Arc length as a function of the unwrapped shell angle. The sockets
    // lead the centre most as it rounds the lip. Match velocity through
    // each guide so neither contact exchange interrupts the inertial roll.
    double VaultDistance(double Roll,double* Rate=nullptr) const
    {
        const double Arc=UE_DOUBLE_PI*ArcRadius;
        const double Pitch[]={LaunchRoll,120.*Degree,ReachRoll,225.*Degree,ExchangeRoll,
                              275.*Degree,310.*Degree,BrakeRoll};
        const double Travel[]={Takeoff,.293*Arc,.50*Arc,.605*Arc,.718*Arc,
                               .855*Arc,Arc+.14*P.Radius+LandingCarry,Runout};
        constexpr int Last=UE_ARRAY_COUNT(Pitch)-1;
        auto Slope=[&](int J){return (Travel[J+1]-Travel[J])/(Pitch[J+1]-Pitch[J]);};
        if (Roll<=Pitch[0] || Roll>=Pitch[Last])
        {
            const bool End=Roll>=Pitch[Last];
            if (Rate) *Rate=Slope(End ? Last-1 : 0);
            return Travel[End ? Last : 0];
        }
        int J=0;
        while (Roll>Pitch[J+1]) ++J;
        const double Span=Pitch[J+1]-Pitch[J],V=Slope(J);
        const double In=J>0 ? Tangent(Slope(J-1),V) : V;
        const double Out=J+1<Last ? Tangent(V,Slope(J+1)) : V;
        return Travel[J]+Glide((Roll-Pitch[J])/Span,Travel[J+1]-Travel[J],In*Span,Out*Span);
    }

    void VaultPose(FSample& S,double At,int Section) const
    {
        const auto& A=Guides[Section-1];
        const auto& B=Guides[Section];
        const double T=FMath::Clamp((At-A.Time)/(B.Time-A.Time),0.,1.);
        const bool Push=Section==StartPush,Brake=Section==Guides.Num()-1;
        if (Push)
        {
            S.RimPivot=true;
            S.PushFeet=(1<<Rear[0])|(1<<Rear[1]);
            S.PushAxis=N*(.7*P.Radius);
        }
        const double U=Brake ? 1.-T : T;
        const double Ramp=U*U*U*(2.-U);
        const double Roll=FMath::Lerp(A.Roll,B.Roll,Push ? Ramp : Brake ? 1.-Ramp : T);
        FVector Center;
        if (Push || Brake)
        {
            double Rate=0.;
            VaultDistance(Push ? LaunchRoll : BrakeRoll,&Rate);
            const double Span=(B.Roll-A.Roll)*2.;
            const double Travel=(B.Center-A.Center)|D;
            const double Enter=Push ? Tangent(((A.Center-Guides[Section-2].Center)|D)*
                (B.Time-A.Time)/(A.Time-Guides[Section-2].Time),Travel) : -Rate*Span;
            Center=A.Center+D*Glide(T,Travel,Enter,Push ? Rate*Span : 0.)+N*(((B.Center-A.Center)|N)*Smooth(T));
            if (T>=1.) Center=B.Center;
        }
        else Center=OnArc(VaultDistance(Roll));
        P.Orient(S,Orientation(Roll),Center);
    }

    // The two free wrists can take different times. Use the longer
    // interval for both slopes so neither reverses at the handoff.
    double GripWindow() const
    {
        const double At=Guides[ArcGrip].Time;
        return FMath::Max(At-Guides[ArcGrip-1].Time,Guides[ArcGrip+1].Time-At);
    }

    double ArcLength() const { return ArcRadius*UE_DOUBLE_PI+ExitInset-InsetArc; }
    double GripSpeed() const { return 5./GripWindow(); }

    double PushSpeed() const
    {
        return PushDistance/(Guides[ArcStart].Time-Guides[ArcStart-2].Time);
    }

    // Integrate the thrust from rest into a coasting turn. The two
    // wrists may take different times after the hind pair lets go.
    double LaunchRate() const
    {
        const double Mid=.5*(Guides[ArcStart-3].Time+Guides[ArcStart-2].Time);
        return CatchAngle/(Guides[ArcStart].Time-Mid);
    }

    double ExitTangent() const
    {
        const auto& Outer=Guides[ArcEnd];
        const auto& Adjacent=Guides[ArcEnd+1];
        const auto& Inner=Guides[ArcGrip+1];
        const double Hand=FMath::Abs(Inner.Time-Guides[ArcGrip].Time);
        const double Run=ArcLength()-GripDistance-GripSpeed()*Hand;
        const double Approach=((Outer.Center-Adjacent.Center)|D)/(Outer.Time-Adjacent.Time);
        return Tangent(Approach,Run/(Inner.Time-Outer.Time));
    }

    void RollSheet(FSample& S,double At,int Section) const
    {
        const auto& Begin=Guides[ArcStart];
        if (RimFrame && Section<ArcGrip)
        {
            // Начинаем в фактической стойке на двух гранях. Плавно убрать
            // смещение после торможения, выйти на общую дугу с касательной
            // пары, которая ещё только готовится занять дальнюю грань.
            const double Duration=Guides[ArcGrip-1].Time;
            const double T=FMath::Clamp(At/Duration,0.,1.);
            const double Hand=Guides[ArcGrip].Time-Duration;
            const double Omega=21.*Degree/GripWindow();
            const double Speed=GripSpeed();
            const double W=Smooth(T),Exit=Duration*T*T*T*(1.-T)*(4.-3.*T);
            const double Travel=FMath::Lerp(ResumeDistance,GripDistance-Hand*Speed,W)-Speed*Exit;
            const double Turn=FMath::Lerp(ResumeRoll,Angle-Hand*Omega,W)-Omega*Exit;
            const auto Tilt=Initial.Body.GetRotation()*Orientation(ResumeRoll).Inverse();
            const auto Offset=From-OnArc(ResumeDistance);
            auto Center=OnArc(Travel)+Offset*(1.-W);
            // При потере поля на подъёме шар может осесть почти на грань.
            // Сначала вернуть запас под выходящими из гнёзд секциями:
            // при смене изгиба их касательная ещё направлена к плите.
            const double Sag=Offset|N;
            if (Sag>0. && (From-Far|M)>0. && ResumeRoll>Angle)
            {
                const double Raised=Smooth(FMath::Min(1.,At/Guides[1].Time));
                Center-=N*(Sag*(Raised-W));
            }
            P.Orient(S,(FQuat::Slerp(Tilt,FQuat::Identity,W)*Orientation(Turn)).GetNormalized(),Center);
            return;
        }
        if (Section<=ArcStart)
        {
            const auto& ReleaseAt=Guides[ArcStart-2];
            const auto& Preload=Guides[ArcStart-3];
            const double Span=ReleaseAt.Time-Preload.Time;
            const double U=FMath::Clamp((At-Preload.Time)/Span,0.,1.);
            const double Coast=FMath::Max(0.,At-ReleaseAt.Time);
            const double Roll=LaunchRate()*(Span*U*U*U*(1.-.5*U)+Coast);
            FVector Center=OnArc(EntryDistance+PushSpeed()*(At-Begin.Time));
            if (Section==ArcStart-2)
            {
                const FVector Run=ReleaseAt.Center-Preload.Center;
                const auto& Prev=Guides[ArcStart-4];
                const double In=Tangent(((Preload.Center-Prev.Center)|D)/(Preload.Time-Prev.Time),(Run|D)/Span);
                Center=Preload.Center+D*Glide(U,Run|D,In*Span,PushSpeed()*Span)+N*((Run|N)*Smooth(U));
            }
            P.Orient(S,Orientation(Roll),Center);
            return;
        }
        const auto& Before=Guides[ArcGrip-1];
        const auto& Six=Guides[ArcGrip];
        const auto& After=Guides[ArcGrip+1];
        const auto& End=Guides[ArcEnd];
        const double Omega=FMath::DegreesToRadians(21.)/GripWindow();
        const double Speed=GripSpeed();
        double Roll=Angle+Omega*(At-Six.Time);
        double Travel=GripDistance+Speed*(At-Six.Time);
        if (Section<ArcGrip || Section>ArcGrip+1)
        {
            // Work backwards from the lower tangent on the way out.
            const bool Exit=Section>ArcGrip+1;
            const auto& Outer=Exit ? End : Begin;
            const double Span=Exit ? End.Time-After.Time : Before.Time-Begin.Time;
            const double T=FMath::Clamp(FMath::Abs(At-Outer.Time)/Span,0.,1.);
            const double Hand=Exit ? After.Time-Six.Time : Six.Time-Before.Time;
            const double Run=(Exit ? ArcLength()-GripDistance : GripDistance-EntryDistance)-Speed*Hand;
            const double V=Exit ? -ExitTangent() : PushSpeed();
            Roll=Glide(T,Angle-Omega*Hand-(Exit ? 0. : CatchAngle),Exit ? 0. : LaunchRate()*Span,Omega*Span);
            Travel=Glide(T,Run,V*Span,Speed*Span);
            if (Exit) { Roll=2.*Angle-Roll; Travel=ArcLength()-Travel; }
            else { Roll+=CatchAngle; Travel+=EntryDistance; }
        }
        P.Orient(S,Orientation(Roll),OnArc(Travel));
    }

    void Stroke(FSample& S,int Section,double At) const
    {
        if (Vault && Section>=StartPush)
        {
            VaultPose(S,At,Section);
            return;
        }
        if (Thin && Section>=ArcStart-2 && Section<=ArcEnd)
        {
            RollSheet(S,At,Section);
            return;
        }
        const auto& A=Guides[Section-1];
        const auto& B=Guides[Section];
        const auto& Prev=Guides[FMath::Max(0,Section-2)];
        const auto& Next=Guides[FMath::Min(Section+1,Guides.Num()-1)];
        const double Span=B.Time-A.Time;
        const double T=FMath::Clamp((At-A.Time)/Span,0.,1.),U=1.-T;
        const double W=Smooth(T),In=Span*T*U*U*U*(1.+3.*T),Out=Span*U*T*T*T*(1.+3.*U);
        auto Curve=[&](double P0,double P1,double P2,double P3,FVector Axis=FVector::ZeroVector)
        {
            const double V=(P2-P1)/Span;
            const double V0=Thin && !Vault && Section==ArcEnd+1 ? (Axis==D ? ExitTangent() : 0.) :
                Section>1 ? Tangent((P1-P0)/(A.Time-Prev.Time),V) : (EntryVelocity|Axis);
            const double V1=Thin && Section==(Vault ? StartPush-1 : ArcStart-3) && Axis!=D ? 0. :
                Section+1<Guides.Num() ? Tangent(V,(P3-P2)/(Next.Time-B.Time)) : (ExitVelocity|Axis);
            return FMath::Lerp(P1,P2,W)+In*V0-Out*V1;
        };
        FVector Center=A.Center;
        for (FVector Axis:{D,N,Side})
            Center+=Axis*Curve((Prev.Center-A.Center)|Axis,0.,(B.Center-A.Center)|Axis,(Next.Center-A.Center)|Axis,Axis);
        const double Roll=Curve(Prev.Roll,A.Roll,B.Roll,Next.Roll);
        P.Orient(S,Orientation(Roll),Center);
    }

    // При повороте звена больше чем на прямой угол хорда между двумя
    // формами может сложить изгиб даже при свободных крайних позах.
    // Заложить запас длины в ОБА узла до расчёта сил. Тогда и середины
    // двух частей при любом дроблении используют одну и ту же кривую.
    static bool OpenBend(TArray<FVector>& A,TArray<FVector>& B,double Limit)
    {
        FVector Left[40],Right[40];
        Left[1]=Right[1]=FVector::ZeroVector;
        bool Changed=false;
        for (int J=2;J<40;++J)
        {
            Left[J]=Left[J-1];
            Right[J]=Right[J-1];
            const FVector X=A[J]-A[J-1],Y=B[J]-B[J-1];
            if ((X|Y)>=0.) continue;
            const double L=X.Size(),R=Y.Size(),Chord=(X+Y).Size();
            if (!(Chord>0.)) return false;
            // В середине стремимся получить среднюю длину вместо
            // длины среднего вектора. Ограничение общее для обоих узлов.
            const double Extra=FMath::Min((L+R)/Chord,Limit/FMath::Max(L,R))-1.;
            if (Extra<=0.) continue;
            Left[J]+=X*Extra;
            Right[J]+=Y*Extra;
            Changed=true;
        }
        if (!Changed) return true;
        // Распределить обратный сдвиг вдоль ствола. Ни крайние секции,
        // ни траектории навершия и гнезда не смещаются.
        for (int J=2;J<39;++J)
        {
            const double T=Smooth((J-1)/38.);
            A[J]+=Left[J]-Left[39]*T;
            B[J]+=Right[J]-Right[39]*T;
        }
        for (int J=2;J<40;++J)
            if ((A[J]-A[J-1]).Size()>Limit || (B[J]-B[J-1]).Size()>Limit) return false;
        return true;
    }

    bool CarryThrough()
    {
        if (Guides.Num()<2) return true;
        // После измерения уступа Mantle тоже заканчивается одной кривой.
        // Составной обход толстой грани требует ещё одной пробы в мире.
        if (P.StageSheet && (Thin || Rise>0.) && Thickness<240. && Guides[0].Index==0 && FClockTask::Eligible(P))
        {
            auto Task=MakeShared<FClockTask>(P);
            auto Work=Task->Snapshot(P);
            if (!Work) return false;
            Task->ShortExchange=Vault;
            Task->Stroke=Async(EAsyncExecution::ThreadPool,
                [Work,Path=MoveTemp(static_cast<FStroke&>(*this))]() mutable -> TSharedPtr<FPlan>
                {
                    const double Start=FPlatformTime::Seconds();
                    FPlanner Fit(*Work,MoveTemp(Path));
                    const bool Fits=Fit.CarryThrough();
                    UE_LOG(LogTemp,Verbose,TEXT("Edge worker %d poses %.3f ms fit %d"),
                        Work->Route.Num(),(FPlatformTime::Seconds()-Start)*1000.,Fits);
                    return Fits ? Work : nullptr;
                });
            P.ClockTask=MoveTemp(Task);
            return true;
        }
        auto& Route=P.Route;
        const int Start=Guides[0].Index,End=Route.Num()-1;
        if (Guides.Last().Index!=End) return false;
        // An inside stroke stages the wrists at a fixed station. Its last
        // guide, not that staging pose, specifies the final translation.
        const bool SameFrame=Inside || Rise>0. || Thin;
        const FVector Finish=SameFrame ? Guides.Last().Center+(Initial.Body.GetLocation()-P.Center(Initial)) :
            Route[End].Body.GetLocation();
        const int Mode=P.RequestedPace ? P.RequestedPace : (Thin ? 2 : 3);
        const double PaceScale=Mode==1 ? 1.45 : Mode==2 ? 1.08 : Mode==3 ? .96 : .84;
        if (SocketBias.Num()!=End-Start) return false;
        for (int I=Start+1;I<=End;++I) Route[I].Seconds*=PaceScale;

        TArray<double> Scale;
        double Stretch=1.;
        for (int Pass=0;Pass<6;++Pass)
        {
            if (Vault) FitVaultClock();
            Scale.Init(1.,Guides.Num());
            int Section=1;
            double At=0.;
            for (int I=Start+1;I<=End;++I)
            {
                At+=Route[I].Seconds;
                if (I==Guides[Section].Index) Guides[Section++].Time=At;
            }
            Stretch=1.;
            Section=1;
            At=0.;
            for (int I=Start+1;I<=End;++I)
            {
                auto& S=Route[I];
                At+=S.Seconds;
                const FVector Was=P.Center(S);
                const FQuat OldRotation=S.Body.GetRotation();
                if (HalfEdge>0.) S.Guided=0;
                Stroke(S,Section,At);
                // Уточняем только конечную точку. Склеивание близких поз
                // меняет знак начального ускорения при расчёте касательных.
                if (I==End && S.Body.GetLocation().Equals(Finish)) S.Body.SetLocation(Finish);
                for (int K:{S.Swing,S.Partner})
                {
                    if (K<0) continue;
                    const double Bias=SocketBias[I-Start-1];
                    auto& Foot=S.Foot(K);
                    if (Bias>0. && (Thin ? (S.RimPivot || (Overlap && Section>=ArcStart-1 && Section<=ArcStart)
                        || Section==ArcGrip || Section==ArcGrip+1) : Flip && Section==StartPush+1))
                    {
                        // Blend the turning socket into the free end only.
                        // A planted tripod always stays in world space.
                        const FQuat Delta=FQuat::Slerp(FQuat::Identity,S.Body.GetRotation()*OldRotation.Inverse(),Bias);
                        Foot.Point=Was+Delta.RotateVector(Foot.Point-Was);
                        Foot.Rotation=(Delta*Foot.Rotation).GetNormalized();
                    }
                    Foot.Point+=(P.Center(S)-Was)*Bias;
                }
                const double Blend=I<Prepared ? Smooth(double(I-Start)/(Prepared-Start)) : 1.;
                for (int K=0;K<8;++K)
                {
                    const int Slot=FSample::Slot(K);
                    if (S.Swing!=K && S.Partner!=K && !S.Loaded(K))
                    {
                        const auto Root=P.Roots[Slot]*S.Body;
                        S.Foot(K).Point=Root.GetLocation();
                        S.Foot(K).Rotation=Root.GetRotation()*S.Last[Slot];
                        continue;
                    }
                    if (!Shape(S,K,Initial,Blend)) return Fail(TEXT("stroke reach"),K,I);
                }
                if (I>Start+1)
                {
                    auto& Previous=Route[I-1];
                    Previous.Acceleration=GaitDrive::Acceleration(P.Center(Route[I-2]),P.Center(Previous),P.Center(S),
                        Previous.Seconds,S.Seconds);
                    if (Thin)
                    {
                        const auto Q=Previous.Body.GetRotation();
                        const FVector W0=(Q*Route[I-2].Body.GetRotation().Inverse()).ToRotationVector()/Previous.Seconds;
                        const FVector W1=(S.Body.GetRotation()*Q.Inverse()).ToRotationVector()/S.Seconds;
                        // Solid sphere, unit mass. The interval between
                        // the two velocity midpoints is half their sum.
                        const double Inertia=1.e4*GaitDynamics::Inertia/GaitDynamics::Mass;
                        const double Dt=.5*(Previous.Seconds+S.Seconds);
                        Previous.Moment=(W1-W0)*(Inertia/(980.*Dt));
                    }
                    const double Factor=FMath::Sqrt(Previous.Acceleration.Size()/215.);
                    Scale[Section]=FMath::Max(Scale[Section],Factor);
                }
                Stretch=FMath::Max(Stretch,Scale[Section]);
                if (I==Guides[Section].Index) ++Section;
            }
            if (Stretch<=1. || Pass==5) break;
            for (int J=1;J<Guides.Num();++J)
            {
                for (int I=Guides[J-1].Index+1;I<=Guides[J].Index;++I)
                {
                    auto& Dt=Route[I].Seconds;
                    Dt*=Scale[J];
                }
            }
        }
        if (Thin && Thickness<240.)
            for (int I=Start+2;I<=End;++I)
            {
                auto& A=Route[I-1];
                auto& B=Route[I];
                for (int K:{B.Swing,B.Partner})
                {
                    if (K<0 || (K!=A.Swing && K!=A.Partner)) continue;
                    const int Slot=FSample::Slot(K);
                    if (!OpenBend(A.Points[Slot],B.Points[Slot],P.Limits[Slot]))
                        return Fail(TEXT("stroke bend"),K,I);
                }
            }
        // One uniform dilation preserves the shape and its derivatives.
        // Test the actual load through lift, flight and touchdown, including
        // neighbours on opposite sides of each old beat boundary.
        Route[End].Acceleration=FVector::ZeroVector;
        for (int Pass=0;Pass<5;++Pass)
        {
            bool Fits=true;
            for (int I=Start+1;I<=End;++I)
            {
                auto& S=Route[I];
                S.Seconds*=Stretch;
                S.Acceleration/=Stretch*Stretch;
                if (Thin) S.Moment/=Stretch*Stretch;
                if (!Fits) continue;
                if (Thin && Thickness<240.)
                {
                    // Плечи сил меняются на протяжении дуги. Не заменять
                    // гнёзда центрами кистей и не требовать, чтобы пара
                    // без помощи поля создавала момент вокруг своей оси.
                    GaitDynamics::FForces Reactions;
                    const GaitDynamics::FWrench Demand{
                        (FVector::UpVector+S.Acceleration/980.)*GaitDynamics::Weight,
                        S.Moment*(GaitDynamics::Weight*.01)};
                    // В фоновой пробе не разыменовывать компоненты. Все
                    // шесть кончиков проверяются при приёме кривой в мире.
                    Fits=(!S.RimPivot || P.Frozen.IsSet() || RimContacts(S)) &&
                        P.Coupled(Route[I-1],S,Demand,{},Reactions,0,nullptr);
                    if (Fits && S.RimPivot)
                        for (int K=0;K<S.Count();++K)
                            if (S.Loaded(K) && Route[I-1].Loaded(K) && Reactions.Feet[K].IsNearlyZero()) Fits=false;
                }
                else Fits=Balance(S,P.Center(S),S.Swing);
                if (!Fits)
                {
                    if (Pass==4)
                    {
                        if (Flip && !Thin && UE_LOG_ACTIVE(LogTemp,Verbose))
                        {
                            UE_LOG(LogTemp,Verbose,TEXT("Edge balance %d center %s acceleration %s swing %d partner %d"),
                                I,*P.Center(S).ToString(),*S.Acceleration.ToString(),S.Swing,S.Partner);
                            for (int K=0;K<S.Count();++K)
                                if (S.Loaded(K))
                                    UE_LOG(LogTemp,Verbose,TEXT("Edge stance slot %d at %s grip %.3f"),
                                        FSample::Slot(K),*S.Foot(K).Point.ToString(),S.Foot(K).Grip);
                        }
                        return Fail(TEXT("stroke load"),S.Swing,I);
                    }
                }
            }
            if (Fits)
            {
                P.Pace=Mode;
                UE_LOG(LogTemp,Verbose,TEXT("Edge stroke %d..%d pace %d"),Start,End,Mode);
                return true;
            }
            Stretch=1.25;
        }
        return false;
    }
    bool FindSite(int K,FVector Point,FVector Normal,bool Hook,FAnchor& Site) const
    {
        // Search in the receiving plane only. A vertical riser or an
        // adjacent step may be much closer than the requested handhold.
        const auto& Stance=P.Route.Last();
        const auto Frame=P.Roots[FSample::Slot(K)]*Stance.Body;
        const FVector Across=Side^Normal;
        for (double Shift:{0.,5.,-5.,10.,-10.,16.,-16.})
        for (FVector Axis:{Side,Across})
        {
            if (Shift==0. && Axis==Across) continue;
            const FVector At=Point+Axis*Shift;
            FAnchor Found;
            if (!P.Probe(At+Normal*8.,At-Normal*8.,Found,Hook) || (Found.Normal|Normal)<.999 ||
                FMath::Abs((Found.Point-At)|Normal)>.25 || (Hook && Found.Grip<=0.) ||
                !P.Plant(Stance.Foot(K),Found)) continue;
            if ((Found.Head()-Frame.GetLocation()).Size()>40.*P.Limits[FSample::Slot(K)]*Frame.GetScale3D().X)
                continue;
            Site=Found;
            return true;
        }
        return false;
    }
    bool Pair(const int* Bank,FVector Point,FVector Normal,double Width,bool Hook=false,FVector Via=FVector::ZeroVector)
    {
        const int First=P.Route.Last().Repeated(Bank[0]) ? 1 : 0;
        FReach Targets[2];
        for (int L=0;L<2;++L)
        {
            const int J=First^L,K=Bank[J];
            const FVector Offset=Side*(J ? Width : -Width);
            const FVector At=Point+Offset;
            Targets[L].K=K;
            if (!FindSite(K,At,Normal,Hook,Targets[L].Site)) return Fail(TEXT("site"),K,0);
            if (!Via.IsZero()) Targets[L].Via=Via+Offset;
        }
        // A split bank can give way under the first hook. Establish one
        // reserve at a time before committing the other to the climb.
        const auto& Start=P.Route.Last();
        const bool Split=Rise && !Start.Loaded(Bank[0]) &&
            Algo::AnyOf(Start.Feet,[&](const FAnchor& A){return A.Component!=Start.Feet[0].Component;});
        return TogetherOrSingle(Targets,!Split);
    }

    bool TogetherOrSingle(const FReach (&Targets)[2],bool Together=true)
    {
        if (Together)
        {
            // A braced pull-up or rotating step may have no fitted stroke.
            // Spend a little of the approach on each exchange, but keep
            // the planted endpoints fixed and test the moving load first.
            if (Guides.IsEmpty() && !Flip)
            {
                const FVector Ahead=Reverse ? -D : D;
                if (TryPair(Targets[0],Targets[1],Ahead*6.)) return true;
            }
            if (TryPair(Targets[0],Targets[1])) return true;
        }
        if (Launching) return false;
        for (const auto& R:Targets)
            if (!Beat(R.K,R.Site,{},FQuat::Identity,R.Via)) return false;
        return true;
    }

    bool Release(const int* Bank,bool AroundLip=false)
    {
        const int First=P.Route.Last().Repeated(Bank[0]) ? 1 : 0;
        FReach Targets[2];
        for (int L=0;L<2;++L)
        {
            const int J=First^L,K=Bank[J],I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*P.Route.Last().Body;
            Targets[L].K=K;
            // The withdrawing wrists must clear the two rows already
            // carrying the load. Pass outside them before folding home.
            if (AroundLip) Targets[L].Via=(Lip+Far)*.5+D*58.+Side*(J ? 111. : -111.);
            auto& Seat=Targets[L].Site;
            Seat.Point=Frame.GetLocation();
            Seat.Rotation=Frame.GetRotation()*Initial.Last[I];
            if (Flip)
            {
                const auto Q=P.Route.Last().Foot(K).Rotation;
                const FVector Axis=Frame.GetRotation().GetAxisX();
                if (Thin)
                {
                    // Transport the tripod's heading through the socket
                    // at the angle where this row reopens on the return,
                    // so aligning it to the ground on return undoes this
                    // bend instead of leaving the outer claw turned out.
                    const double Reopen=AroundLip ? ReachRoll : UnwindRoll;
                    const FQuat Half(Side,Vault ? -Reopen-Guides.Last().Roll : UE_DOUBLE_PI);
                    const FQuat Bend=FQuat::FindBetweenNormals(Q.GetAxisZ(),Half.RotateVector(Axis));
                    Seat.Rotation=(Half.Inverse()*Bend*Q).GetNormalized();
                }
                else Seat.Rotation=(FQuat::FindBetweenNormals(Q.GetAxisZ(),Axis)*Q).GetNormalized();
            }
        }
        const int FirstFree=P.Route.Num();
        if (!TogetherOrSingle(Targets)) return false;
        if (Overlap && !Guides.IsEmpty() && P.Route[FirstFree].Partner>=0)
        {
            // Между касанием новой пары и снятием старой провести вес
            // по дуге на шести захватах. Иначе AllowTransfers вставляет
            // неподвижные копии касания, обнуляя касательную у 180°.
            const auto Grip=P.Route[FirstFree-1];
            const int Lift=P.Route[FirstFree].Swing;
            constexpr int Steps=4;
            const double HandTime=FMath::Min(Grip.Seconds,P.Route[FirstFree].Seconds);
            for (int J=0;J<Steps;++J)
            {
                auto Relay=Grip;
                Relay.Seconds=HandTime;
                Relay.RelayLeft=Steps-1-J;
                Relay.Transfer=double(J+1)/Steps;
                Relay.Unload=Lift;
                P.Route.Insert(MoveTemp(Relay),FirstFree+J);
                SocketBias.Insert(0.,FirstFree-1-Guides[0].Index+J);
            }
        }
        return true;
    }

    bool DoublePivot(FVector Mid)
    {
        Vault=true;
        const double Approach=FMath::Clamp((P.Dynamics.Velocity|D)/100.,-1.,1.);
        const double Spin=FMath::Clamp(P.Dynamics.Omega|Side,-1.,1.);
        const double Extra=FMath::Clamp((Thickness-24.)/12.,0.,1.);
        InsetArc=.38*P.Radius-1.5*Approach;
        LaunchRoll+=(Spin-Approach)*Degree;
        ExchangeRoll+=(Extra+Spin-Approach)*Degree;
        UnwindRoll+=Extra*Degree;
        BrakeRoll-=(Extra+FMath::Max(0.,Approach))*Degree;
        const double Depth=FMath::Min(Thickness*.5+72.,102.-Thickness*.5);
        ArcRadius=FMath::Sqrt(FMath::Square(InsetArc+37.)+Depth*Depth);
        ArcOrigin=Mid-D*InsetArc;
        const double Pivot=((P.Route.Last().Foot(Lead[0]).Point+P.Route.Last().Foot(Lead[1]).Point)*.5-Lip)|D;
        Takeoff=Pivot-19.-5.*N.Z+InsetArc;
        // Leave enough support behind the centre to start a transverse
        // ground stride. Carry the shell farther before seating that pair.
        LandingCarry=M.Z>.999 ? 25. : 0.;
        Runout=UE_DOUBLE_PI*ArcRadius+82.+LandingCarry-InsetArc;
        auto At=[&](double Roll){return OnArc(VaultDistance(Roll));};
        const double Lock=(4.+Extra+FMath::Abs(Spin))*Degree;
        Guide(OnArc(Takeoff-35.)-N*14.);
        StartPush=Guides.Num();
        if (!Move(At(LaunchRoll),LaunchRoll)) return false;
        Guide(At(LaunchRoll),LaunchRoll);
        Launching=true;
        if (!Release(Rear)) return false;
        Guide(At(92.*Degree),92.*Degree);
        if (!Move(At(ReachRoll),ReachRoll)) return false;
        Guide(At(ReachRoll),ReachRoll);
        if (!Pair(Hands,Far-D*21.,M,65.,true)) return false;
        Guide(At(ExchangeRoll-Lock),ExchangeRoll-Lock);
        Launching=false;
        if (!Move(At(ExchangeRoll+Lock),ExchangeRoll+Lock)) return false;
        Guide(At(ExchangeRoll+Lock),ExchangeRoll+Lock);
        Launching=true;
        if (!Release(Lead,true)) return false;
        Guide(At(288.*Degree),288.*Degree);
        if (!Move(At(UnwindRoll),UnwindRoll)) return false;
        Guide(At(UnwindRoll),UnwindRoll);
        if (!Pair(FarHands,Far-D*(195.+LandingCarry),M,105.,true)) return false;
        Guide(At(BrakeRoll),BrakeRoll);
        Launching=false;
        if (!Move(To,2.*Angle)) return false;
        Guide(To,2.*Angle);
        P.Route.Last().SupportNormal=(P.Route.Last().Body.GetRotation().GetAxisZ()|M)>.99999 ? FVector::ZeroVector : M;
        return CarryThrough();
    }

    bool RoundSheet(bool ShortExchange=true)
    {
        // A static, beat-by-beat retry would bypass the fitted circle
        // and stop at every station. Only retry with a full stroke.
        if (Guides.IsEmpty()) return false;
        // The rim is a guide, never a third landing plane. Set a narrower
        // fulcrum than the outside lane used to approach from either face.
        P.ChangingFeet=true;
        const bool NeedGrip=Initial.Foot(Lead[0]).Grip<=0. || Initial.Foot(Lead[1]).Grip<=0.;
        const bool SetRear=NeedGrip || ((Lip-Initial.Foot(Rear[0]).Point)|D)>225. ||
            ((Lip-Initial.Foot(Rear[1]).Point)|D)>225.;
        const bool Bare=P.OnFeet();
        if (SetRear)
        {
            // Set the thrust pair first so it can load while the two
            // forward feet find their fulcrum. No repeated last foot.
            if (!Move(From+D*48.)) return false;
            Guide(From+D*(Bare ? 8. : 40.)-N*6.);
            if (!Pair(Rear,Lip-D*190.,N,86.,true)) return false;
            Guide(From+D*(Bare ? 22. : 48.)-N*14.);
        }
        if (!Pair(Lead,Lip-D*(ShortExchange ? 31. : 54.),N,86.,true)) return false;
        const FVector Mid=(Lip+Far)*.5;
        if (ShortExchange) return DoublePivot(Mid);
        const FVector Rim=Mid+D*39.;
        // Fit a circle through the six-foot pose, leaving a tangent
        // approach on each broad face. Start rotating on the approach.
        InsetArc=.38*P.Radius;
        // Leave reach for the opposite hook: its socket is still above
        // the plate as the body rises. Limit the sum of both offsets.
        const double GripDepth=FMath::Min(Thickness*.5+72.,102.-Thickness*.5);
        const double GripReach=InsetArc+37.;
        ArcRadius=FMath::Sqrt(GripReach*GripReach+GripDepth*GripDepth);
        ArcOrigin=Mid-D*InsetArc;
        GripDistance=ArcRadius*(UE_DOUBLE_PI-FMath::Atan2(GripReach,GripDepth));
        const double Pivot=((P.Route.Last().Foot(Lead[0]).Point+P.Route.Last().Foot(Lead[1]).Point)*.5-Lip)|D;
        // Release just behind the pivot above, just beyond it below:
        // gravity reverses relative to the starting face. Keep the
        // centre over the two tripods until the hooks have landed.
        const double Launch=Pivot-6.*N.Z;
        EntryDistance=Pivot+11.+InsetArc;
        PushDistance=EntryDistance-InsetArc-Launch;
        CatchAngle=FMath::DegreesToRadians(56.);
        Guide(OnArc(Pivot-38.+InsetArc)-N*13.);
        if (!Move(Lip-D*29.+N*65.)) return false;
        Guide(OnArc(EntryDistance-PushDistance));
        // Без поля пара гнёзд не задаёт момент вокруг соединяющей их оси.
        // На длинной дуге успеваем зацепиться снизу до снятия заднего ряда.
        Overlap=Bare;
        Launching=!Overlap;
        auto Catch=[&]() { return Pair(Hands,Far-D*21.,M,65.,true,Rim); };
        if (!(Overlap ? Catch() : Release(Rear))) return false;
        // This guide marks completion of the tuck. Its position is
        // evaluated from elapsed time, not from the number of samples.
        Guide(OnArc(EntryDistance-PushDistance));
        if (!(Overlap ? Release(Rear) : Catch())) return false;
        Launching=false;
        Guide(OnArc(EntryDistance),CatchAngle);
        ArcStart=Guides.Num()-1;

        // These staging poses seed wrist reach and joint timing. RollSheet
        // replaces their centres and orientations before sweep validation.
        const double Quarter=Angle*.5;
        for (const auto& Pose:{
            TPair<FVector,double>(Lip+D*79.+N*62.,Quarter*.55),
            TPair<FVector,double>(Mid+D*96.,Quarter),
            TPair<FVector,double>(Far+D*79.+M*62.,Quarter*1.45),
            TPair<FVector,double>(Far+D*39.+M*68.,Angle)})
        {
            if (!Move(Pose.Key,Pose.Value)) return false;
            Guide(Pose.Key,Pose.Value);
        }

        return FinishSheet(Bare);
    }

    bool FinishSheet(bool Bare)
    {
        const double Quarter=Angle*.5;
        // At half a turn, seat the other two free sockets underneath
        // before the old lip pair gives up its grip and folds away.
        if (!Pair(FarHands,Far-D*(Bare ? 53. : 71.),M,Bare ? 86. : 105.,true)) return false;
        Guide(Far+D*37.+M*72.,Angle);
        ArcGrip=Guides.Num()-1;
        if (!Release(Lead,true)) return false;
        Guide(Far+D*34.+M*76.,Angle);
        // The original hooks stay planted through the second half. No
        // foot changes face while loaded. Finish on the opposite quartet.
        const double Full=2.*Angle;
        for (const auto& Pose:{
            TPair<FVector,double>(Far+D*8.+M*87.,Quarter*2.5),
            TPair<FVector,double>(Far-D*33.+M*98.,Quarter*3.),
            TPair<FVector,double>(Far-D*76.+M*104.,Quarter*3.5),
            TPair<FVector,double>(Far-D*105.+M*105.,Full)})
        {
            if (!Move(Pose.Key,Pose.Value)) return false;
            Guide(Pose.Key,Pose.Value);
        }
        ArcEnd=Guides.Num()-1;
        Guides[ArcEnd].Center=OnArc(ArcLength());
        if (!Pair(FarHands,Far-D*(Bare ? 191. : 220.),M,Bare ? 86. : 105.,true)) return false;
        Guide(FMath::Lerp(Guides[ArcEnd].Center,To,.63),Full);
        if (!Move(To,Full)) return false;
        Guide(To,Full);
        P.Route.Last().SupportNormal=(P.Route.Last().Body.GetRotation().GetAxisZ()|M)>.99999 ? FVector::ZeroVector : M;
        return CarryThrough();
    }

    // После торможения исходная плоскость корпуса уже не указывает на
    // опору. Восстанавливаем базис по двум парам захватов и грани цели.
    // Старые интервалы, посадки и расчётные реакции не переносим.
    bool ResumeSheet(FVector Destination,FVector Normal)
    {
        if (Initial.Count()!=8 || Initial.Swing>=0 || Initial.Partner>=0 ||
            FMath::Abs(Normal.Z)<.99999 || Guides.IsEmpty()) return false;
        From=P.Center(Initial);
        To=Destination+(From-Initial.Body.GetLocation());
        FPatch Goal;
        if (!P.Probe(To,To-Normal*148.,Goal) || (Goal.Normal|Normal)<.99999) return false;
        M=Goal.Normal;
        N=-M;
        FVector Near=FVector::ZeroVector;
        int NearCount=0,FarCount=0;
        for (int K=0;K<8;++K)
        {
            if (!Initial.Loaded(K))
            {
                if (!Initial.FreeSeat(FSample::Slot(K))) return false;
                continue;
            }
            const auto& A=Initial.Foot(K);
            if (A.Component!=Goal.Component || !P.Current(A) || A.SplitGrip() || A.Grip<=0.) return false;
            if ((A.Normal|N)>.99999) { Near+=A.Point; ++NearCount; }
            else if ((A.Normal|M)>.99999) ++FarCount;
            else return false;
        }
        if (NearCount!=2 || FarCount!=2) return false;
        Thickness=(Near*.5-Goal.Point)|N;
        if (Thickness<3. || Thickness>72.) return false;
        const FVector Mid=Goal.Point+N*(Thickness*.5);
        const auto Outside=FVector::VectorPlaneProject(From-Mid,N).GetSafeNormal();
        FHitResult Rim;
        if (!P.Host->GetWorld()->LineTraceSingleByChannel(Rim,Mid+Outside*240.,Mid,ECC_Visibility,P.ContactQuery) ||
            Rim.GetComponent()!=Goal.Component.Get() || (Outside|Rim.ImpactNormal)<.99) return false;
        D=Rim.ImpactNormal;
        Side=(N^D).GetSafeNormal();
        const double Inset=(Rim.Location-Mid)|D;
        if (Inset<120. || Inset>190. || !Side.IsUnit() || FMath::Abs((From-To)|Side)>4.) return false;
        Far=Goal.Point+D*Inset;
        Lip=Far+N*Thickness;
        Thin=Flip=Overlap=P.ChangingFeet=true;
        Angle=UE_DOUBLE_PI;
        const auto Q=Initial.Body.GetRotation();
        const auto Up=Q.GetAxisZ();
        ResumeRoll=FMath::Atan2((Up|D)*N.Z,Up.Z);
        if (ResumeRoll<0.) ResumeRoll+=2.*Angle;
        const auto Aligned=FQuat(Side,-ResumeRoll)*Q;
        RimFrame=(FQuat::FindBetweenNormals(Aligned.GetAxisZ(),FVector::UpVector)*Aligned).GetNormalized();
        for (int J=0;J<2;++J)
        {
            Lead[J]=Hands[J]=FarHands[J]=-1;
            for (int K=0;K<8;++K)
            {
                const auto Radial=RimFrame->RotateVector(P.Roots[FSample::Slot(K)].GetLocation().GetSafeNormal());
                if ((Radial|Side)*(J ? 1. : -1.)<.25) continue;
                if (!Initial.Loaded(K))
                {
                    if ((Radial|D)<-.25 && (Radial|N)>.25) FarHands[J]=K;
                }
                else if ((Initial.Foot(K).Normal|N)>.999) Lead[J]=K;
                else Hands[J]=K;
            }
            if (Lead[J]<0 || Hands[J]<0 || FarHands[J]<0) return false;
        }
        InsetArc=.38*P.Radius;
        const double Depth=FMath::Min(Thickness*.5+72.,102.-Thickness*.5);
        ArcRadius=FMath::Sqrt(FMath::Square(InsetArc+37.)+Depth*Depth);
        ArcOrigin=(Lip+Far)*.5-D*InsetArc;
        GripDistance=ArcRadius*(Angle-FMath::Atan2(InsetArc+37.,Depth));
        ResumeDistance=ArcRadius*FMath::Atan2((From-ArcOrigin)|D,(From-ArcOrigin)|N);
        if (!(ResumeDistance>0.) || !P.PrepareUpperRigs()) return false;
        // У свободных гнёзд нет треножника. Их пустота уже проверена;
        // далее изменения контакта задаются постановкой и отрывом.
        P.Route[0].Missing=0;
        P.Route[0].Guided=P.Route[0].InterceptMask=0;
        if (!Move(From,ResumeRoll)) return false;
        Guide(From,ResumeRoll);
        if (!Move(OnArc(GripDistance-5.),Angle)) return false;
        Guide(OnArc(GripDistance-5.),Angle);
        if (!FinishSheet(true)) return false;
        P.End=P.Route.Last().Body;
        UE_LOG(LogTemp,Display,TEXT("Edge resumed at %s roll %.2f thickness %.2f poses %d"),
            *From.ToString(),ResumeRoll/Degree,Thickness,P.Route.Num());
        return true;
    }

    // Шесть захватов: сначала разгон на задней паре, затем перенос
    // нагрузки на две пары у кромки. Не вставлять покой между касанием
    // и отрывом: точки передачи входят в ту же кривую, что и переворот.
    bool DriveOver(double Height,double Turn)
    {
        const auto Grip=P.Route.Last();
        StartPush=Guides.Num();
        constexpr int Count=32;
        const double Rate=P.ForceRate();
        if (!(Rate>0.) || !FMath::IsFinite(Rate)) return false;
        // Оценить запас четырёх будущих опор в позе перехвата. Для
        // подъёма работа против тяжести нужна уже до освобождения пары.
        // Эту оценку используем только для выбора начального темпа:
        // сила и момент в каждом полушаге рассчитываются заново.
        const auto& Status=Conditions.FindChecked(P.Host);
        const double Lift=FMath::Max(0.,D.Z);
        double Capacity=0.;
        for (int K:{Lead[0],Lead[1],Hands[0],Hands[1]})
        {
            const int I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*Grip.Body;
            const double Limit=Status.Health[I]*GaitDynamics::Capacity(Grip.Points[I],
                (Grip.Points[I].Num()-1)*P.Limits[I],Frame.GetRotation().UnrotateVector(FVector::UpVector));
            Capacity+=FMath::Min(Limit,MaterialLoad(P,Grip.Foot(K)));
        }
        const double Reserve=FMath::Clamp(Capacity/GaitDynamics::Weight,1.,2.);
        const double Seconds=FMath::Max(1.2,GaitDynamics::Weight/(1.1*Rate))*(1.+.3*Lift)*2./Reserve;
        const double Reach=FMath::Min(15.-2.*Lift,7.5*Reserve);
        UE_LOG(LogTemp,Verbose,TEXT("Edge drive support %.1f approach %.3f lift %.2f stroke %.2f duration %.4f"),
            Capacity,EntryVelocity|D,Lift,Reach,Seconds);
        for (int J=1;J<=Count;++J)
        {
            auto& S=P.Route.Add_GetRef(Grip);
            S.Seconds=Seconds/Count;
            S.OpenBeforeLoad=S.MidSwing=false;
            SocketBias.Add(0.);
        }
        Guide(Lip-D*(77.-Reach)+N*Height,Turn/36.);
        return true;
    }

    // Между последовательными переносами выделить время для разгрузки
    // прямо на кривой. После её подгонки AllowTransfers уже не потребуется
    // вставлять в месте посадки две копии одной и той же позы.
    void MovingRelays()
    {
        const int Start=Guides[0].Index;
        for (int J=P.Route.Num()-1;J>Start+1;--J)
        {
            const int K=P.Route[J].Swing,Other=P.Route[J].Partner;
            const auto& A=P.Route[J-1];
            constexpr int Count=12;
            if (K<0 || A.Swing>=0 || !A.Loaded(K) || A.RelayLeft>=0) continue;
            if (P.Route[J-2].Swing<0)
            {
                // Если между взмахами уже есть ход корпуса, разгружаем
                // лапу вдоль него. Не ждать последнего миллиметра перед
                // отрывом и не занимать сам интервал прежней посадки.
                int Begin=J-1;
                while (Begin>Start+1 && J-Begin<Count && P.Route[Begin-2].Swing<0 &&
                    P.Route[Begin-1].Loaded(K)) --Begin;
                for (int L=Begin;L<J;++L)
                {
                    auto& S=P.Route[L];
                    S.Unload=K;
                    S.RelayLeft=J-L-1;
                    S.Transfer=double(L+1-Begin)/(J-Begin);
                }
                continue;
            }
            // Узлы задают ход корпуса между двумя взмахами. Брать шаг
            // сетки самих взмахов: секунды передачи подберёт общий расчёт
            // тяги. Иначе почти весь ход приходится на неподвижные кисти.
            const double Dt=FMath::Max(A.Seconds,P.Route[J].Seconds);
            auto Hold=A;
            Hold.Seconds=Dt;
            Hold.OpenBeforeLoad=Hold.MidSwing=false;
            Hold.Unload=K;
            Hold.RelayPair=Other<0 ? 0 : (1<<K)|(1<<Other);
            for (int L=0;L<Count;++L)
            {
                Hold.Transfer=double(L+1)/Count;
                Hold.RelayLeft=Count-L-1;
                P.Route.Insert(Hold,J+L);
                SocketBias.Insert(0.,J-Start-1+L);
            }
            for (auto& Key:Guides) if (Key.Index>=J) Key.Index+=Count;
        }
    }

    // Пока когти ещё не врезаны, проекция веса должна оставаться
    // внутри треугольника трёх опор. Ищем наименьший боковой перенос
    // без отступления от ребра. После первого касания пересчитываем
    // треугольник: новая кисть уже способна воспринимать растяжение.
    bool SetPivots(double Inset,double Width,const FAnchor* Exact=nullptr,
        FVector Carry=FVector::ZeroVector,FVector Reach=FVector::ZeroVector)
    {
        const int First=Initial.Repeated(Lead[0]) ? 1 : Initial.Repeated(Lead[1]) ? 0 :
            int((EntryVelocity|Side)<0.);
        for (int L=0;L<2;++L)
        {
            const int J=First^L,K=Lead[J];
            const auto& Stance=P.Route.Last();
            FAnchor Site;
            if (Exact) Site=Exact[J];
            else if (!FindSite(K,Lip-D*Inset+Side*(J ? Width : -Width),N,true,Site)) return false;
            const auto Along=From+Carry+Reach*L+D*(2.+4.*L)-N*(5.+5.*L);
            const auto Through=D*1.25-N*1.5;
            FVector Brace=Along;
            bool Found=false;
            for (double Shift=0.;Shift<=24.;Shift+=1.5)
            {
                Brace=Along+Side*(J ? -Shift : Shift);
                // Проверка по обе стороны от будущей линии нагрузки:
                // заложить место под торможение в конце переноса.
                if (BalanceAt(Stance,Brace,K,{},nullptr) &&
                    BalanceAt(Stance,Brace+Through+D*2.,K,{},nullptr))
                {
                    Found=true;
                    break;
                }
            }
            if (!Found || !Move(Brace)) return false;
            UE_LOG(LogTemp,Verbose,TEXT("Edge pivot %d along %.3f across %.3f"),FSample::Slot(K),
                (Brace-From)|D,(Brace-From)|Side);
            Guide(Brace);
            if (!Beat(K,Site,{},FQuat::Identity)) return false;
            Guide(Brace+Through);
        }
        return true;
    }

    bool Descend();

    bool TurnOver()
    {
        // The leading side, not the opposite quartet, becomes the sole.
        // D goes to -M and N to Exit. Roll forward about N x D (clockwise
        // from +Side). Keep each slerp strictly below a half-turn.
        const FVector Exit=FQuat(Side,Angle).RotateVector(D);
        const double Turn=Angle+.5*UE_DOUBLE_PI;
        const bool Drive=!Guides.IsEmpty() && FMath::Abs(Angle-.5*UE_DOUBLE_PI)<.001;
        if (Drive)
        {
            // Вход в первый поворот — реальная скорость предыдущего шага.
            // У составного обхода только последняя грань является целью.
            if (!Guides[0].Index) EntryVelocity=P.Dynamics.Velocity;
            if (P.FinalSpeed && To.Equals(P.Intent.GetLocation(),.1)) ExitVelocity=P.FinalSpeed->Linear;
            if (!EntryVelocity.IsNearlyZero())
            {
                const double Along=FMath::Clamp((EntryVelocity|D)*.46,1.,4.5);
                const double Across=FMath::Clamp((EntryVelocity|Side)*.46,-5.,5.);
                Guide(From+D*Along+Side*Across);
            }
        }
        if (Drive && HalfEdge>0. && (N.Z>.99999 || M.Z<-.99999)) return Descend();
        const auto Near=Lip+Exit*19.;
        const bool Compact=IsTelekinesisSuppressed(P.Host.Get());
        const auto Deep=Lip+Exit*(Compact ? 56. : 68.);
        const auto Via=Lip+(N+M)*44.;
        P.ChangingFeet=true;
        // Prepare the leading row for tension before reaching over the
        // edge. It stays planted throughout the roll, including the
        // interval when only this row and the new hooks support the body.
        const bool FarRow=((Lip-Initial.Foot(Lead[0]).Point)|D)>90. ||
            ((Lip-Initial.Foot(Lead[1]).Point)|D)>90.;
        const bool NeedGrip=Initial.Foot(Lead[0]).Grip<=0. || Initial.Foot(Lead[1]).Grip<=0.;
        // На вертикали обе пары могут остаться у предыдущей кромки.
        // Ввести страховку ещё на ходу. При коротком подходе заранее
        // разгрузить оставшуюся диагональ, сместив центр к захватам.
        const bool Wall=Compact && FarRow && FMath::Abs(N.Z)<.01;
        const bool Run=Drive && !P.ShortRunup;
        P.RetryRunup|=Run && (NeedGrip || Wall);
        if (Wall)
        {
            const auto Brace=From+D*(Run ? 5. : -32.);
            if (FarHands[0]<0 || FarHands[1]<0 || !Move(Brace)) return false;
            Guide(Brace);
            if (!Pair(FarHands,Brace-N*105.-D*45.,N,153.,true,Brace-D*61.)) return false;
            Guide(Run ? Brace+D*4.-N*4. : Brace);
        }
        const bool Shift=Run && NeedGrip && N.Z>.999 && !Wall;
        if (Shift)
        {
            if (!SetPivots(Compact ? 46. : 34.,Compact ? 73. : 88.)) return false;
        }
        else if (NeedGrip)
        {
            const auto Gather=Run ? From+D*3.-N*6. : From-D*18.;
            if (!Move(Gather)) return false;
            Guide(Gather);
        }
        // Без поля первая переставленная кисть несёт диагональ, пока
        // вторая ещё в воздухе. Уменьшить плечо до начала поворота.
        if (!Shift && (NeedGrip || FarRow) &&
            !Pair(Lead,Lip-D*(Compact ? 46. : 34.),N,Compact ? 73. : 88.,true)) return false;
        // On consecutive edges, step the trailing row down only after
        // opening up the short support span left by the previous roll.
        if (Wall) Guide(Run ? From+D*14.-N*8. : From-D*24.);
        if (FarRow && !Pair(Rear,Lip-D*235.,N,Wall ? 81. : 105.,true)) return false;
        if (Wall)
        {
            Guide(Run ? From+D*18.-N*12. : From-D*12.);
            if (!Release(FarHands)) return false;
        }
        if (Run && (Wall || NeedGrip)) Guide(From+D*(Wall ? 23. : 6.)-N*15.);
        else if (NeedGrip || FarRow) Guide(NeedGrip && Compact ? From-D*17. : From-D*(NeedGrip ? 12. : -8.)-N*15.);
        // Опустить шар к ребру до перехвата, чтобы верхняя пара могла
        // создать поперечный распор при освобождении задних лап.
        const double Height=Compact ? 64. : 68.;
        if (!Move(Lip-D*70.+N*Height)) return false;
        Guide(Lip-D*80.+N*73.);
        if (!Pair(Hands,Deep,M,76.,true,Via)) return false;
        Guide(Lip-D*(Drive ? 77. : 69.)+N*Height);
        if (Drive && !DriveOver(Height,Turn)) return false;
        const int Lift=P.Route.Num();
        if (!Release(Rear)) return false;
        if (Drive)
        {
            // После разгрузки вес кисти даёт момент уже относительно
            // гнезда. Оставить на этот переход ход корпуса, а не один
            // миллиметровый отсчёт с почти нулевой скоростью отрыва.
            double Change=0.;
            for (int K:Rear)
            {
                const auto& A=P.Route[Lift-1];
                const auto Root=(P.Roots[FSample::Slot(K)]*A.Body).GetLocation();
                Change+=GaitDynamics::HeadWeight*((A.Foot(K).Head()-Root)^FVector::UpVector).Size()/P.Radius;
            }
            // Время уборки назначаем ДО построения касательной. У длинной
            // лапы масса кисти и первое изменение плеча ограничивают темп
            // гораздо сильнее, чем скорость линейного втягивания.
            const double Rate=P.ForceRate();
            const double Transition=FMath::Max(.09,Change/Rate);
            if (P.Route[Lift].Partner>=0)
            {
                double Duration=0.;
                for (int I=Lift+1;I<P.Route.Num();++I) Duration+=P.Route[I].Seconds;
                const double Swing=FMath::Max(1.,3.*GaitDynamics::Weight/Rate);
                const double Scale=FMath::Max(1.,Swing/Duration);
                for (int I=Lift+1;I<P.Route.Num();++I) P.Route[I].Seconds*=Scale;
            }
            P.Route[Lift].Seconds=FMath::Max(P.Route[Lift].Seconds,Transition);
            const int Begin=Guides[StartPush-1].Index+1;
            for (int I=Begin;I<Lift;++I)
            {
                auto& S=P.Route[I];
                S.Unload=P.Route[Lift].Swing;
                S.RelayLeft=Lift-I-1;
                S.Transfer=double(I-Begin+1)/(Lift-Begin);
                S.RelayPair=(1<<S.Unload)|(P.Route[Lift].Partner>=0 ? 1<<P.Route[Lift].Partner : 0);
                S.PushAxis=D;
            }
            Guide(Lip-D*20.+N*(Height-2.),Turn*.18);
        }
        else Guide(Lip-D*57.+N*Height);
        if (!Move(Lip+M*65.+N*58.,Turn*.5)) return false;
        Guide(Lip+M*65.+N*58.,Turn*.5);
        const int Brake=P.Route.Num();
        if (!Move(Lip+M*78.+Exit*6.,Turn)) return false;
        if (Drive && Exit.Z>.5)
            for (int I=Brake;I<P.Route.Num();++I)
                P.Route[I].CatchPair=(1<<Hands[0])|(1<<Hands[1]);
        Guide(Lip+M*79.+Exit*3.,Turn);
        if (!Pair(Lead,Near,M,88.,true,Via)) return false;
        Guide(Lip+M*90.+Exit*40.,Turn);
        const bool Upright=(P.Route.Last().Body.GetRotation().GetAxisZ()|M)>.99999;
        // Both rows are still close to the lip. On level ground step the
        // hooks across the centre while the lip pair can still carry the
        // shell, before moving out of the three-foot transfer envelope.
        if (Upright && M.Z>.999)
        {
            const auto Deck=Lip+Exit*((To-Lip)|Exit);
            if (!Move(Lip+Exit*96.+M*105.,Turn)) return false;
            Guide(Lip+Exit*75.+M*99.,Turn);
            if (!Pair(Hands,Deck+Exit*(Compact ? 48. : 96.),M,Compact ? 80. : 96.)) return false;
            Guide(FMath::Lerp(Lip+Exit*75.+M*99.,To,.55),Turn);
        }
        if (!Move(To,Turn)) return false;
        if (!ExitVelocity.IsNearlyZero())
        {
            // Стыковать скорости на последних сантиметрах хода по стене,
            // а не в последнем отсчёте всей дуги. Проверка нагрузки остаётся
            // общей с предыдущей перестановкой и следующим прогнозом.
            // При фиксированной выходной скорости длина последнего
            // интервала должна покрыть и разгон за его вторую половину.
            // Не дробить эти сантиметры на короткие участки, которые
            // расчёт тяги впоследствии растянет независимо друг от друга.
            constexpr double Span=1.;
            constexpr int Steps=2;
            Guide(To-ExitVelocity*Span,Turn);
            const auto Finish=P.Route.Last();
            for (int J=0;J<Steps;++J)
            {
                P.Route.Add_GetRef(Finish).Seconds=Span/Steps;
                SocketBias.Add(0.);
            }
        }
        Guide(To,Turn);
        if (Drive) MovingRelays();
        P.Route.Last().SupportNormal=Upright ? FVector::ZeroVector : M;
        return CarryThrough();
    }

    bool Wrap()
    {
        if (Thin) return RoundSheet();
        if (Flip) return TurnOver();
        const FVector Exit=FQuat(Side,Angle).RotateVector(D);
        const double Half=Angle*.5;
        const FVector Radial=FQuat(Side,Half).RotateVector(N);
        const FVector Apex=Lip+Radial*89.;
        const FVector Via=Lip+Radial*55.;
        const FVector Entry=Lip+N*92.;
        const FVector Leave=Far+M*92.;
        // Вращающий шаг без смены рабочей четвёрки. При переносе
        // диагонали три нижних гнезда не всегда уравновешивают вес.
        // Подхватить новую грань до перестановки первой ходовой лапы
        // и отпустить страховку только после расширения новой стойки.
        const bool Brace=P.OnFeet();
        if (!Pair(Hands,Lip-D*38.,N,149.,true) ||
            !Move(Lip-D*78.+N*96.) ||
            !Pair(Rear,Lip-D*130.,N,84.,true) ||
            !Pair(Lead,Lip-D*32.,N,101.,true) || !Release(Hands) ||
            !Move(Lip+N*90.-D*15.,Angle*.06) ||
            !Move(Entry,Angle*.23) ||
            (Brace && !Pair(Hands,Far+Exit*28.,M,139.,true,Via)) ||
            !Pair(Lead,Far+Exit*32.,M,101.,true,Via) ||
            !Move(Apex,Half)) return false;
        for (int J=0;J<2;++J)
        {
            const double Sign=J ? 1. : -1.;
            FAnchor A,B;
            const FVector Old=Lip-D*32.+Side*(Sign*84.);
            const FVector Next=Far+Exit*130.+Side*(Sign*101.);
            if (!FindSite(Rear[J],Old,N,true,A) || !FindSite(Lead[J],Next,M,true,B) ||
                !Beat(Rear[J],A,{},FQuat::Identity) || !Beat(Lead[J],B,{},FQuat::Identity)) return false;
        }
        if (!Move(Leave,Angle*.77) ||
            !Pair(Rear,Far+Exit*32.,M,84.,true,Via) ||
            !Move(Far+M*90.+Exit*15.,Angle*.94) ||
            !Move(Far+M*96.+Exit*78.,Angle) ||
            !Pair(Lead,To-M*105.+Exit*105.,M,105.,true) ||
            (Brace && !Release(Hands)) ||
            !Move(To,Angle) ||
            !Pair(Rear,To-M*105.-Exit*105.,M,105.)) return false;
        return true;
    }

    bool Mantle(bool Assisted)
    {
        const bool Compact=IsTelekinesisSuppressed(P.Host.Get());
        const double Stride=Compact ? 46. : 105.;
        const double Spread=Compact ? 78. : 105.;
        const FVector Over=Far-D*44.+N*48.;
        const FVector Low=Lip-D*(Compact && Reverse ? 67. : 82.)+N*FMath::Max(113.,Rise+74.);
        const FVector High=Far+D*76.+N*92.;
        const FVector Middle=Far+N*77.;
        if (!Reverse)
        {
            if (Assisted)
            {
                if (!Pair(Hands,Far+D*48.,N,65.,true) || !Pair(Rear,Lip-D*145.,N,90.,true)) return false;
            }
            else
            {
                // Shift onto the leading feet before drawing the rear
                // pair in. Their grip must support each single-foot lift.
                if (!Move(From+D*40.)) return false;
                Guide(From+D*40.-N*5.,.035);
                if (!Pair(Rear,Lip-D*172.,N,78.,true)) return false;
                Guide(From+D*50.-N*3.);
            }
            // Reach the high bank during the first push. Most of the lift
            // now happens against the high claws, with the rear row driving.
            if (!Move(Low)) return false;
            Guide(Lip-D*96.+N*(105.+Rise*.20),-.075);
            if (!Pair(Lead,Far+D*(Compact ? 48. : 103.),N,Compact ? 78. : 113.,true,Over)) return false;
            Guide(Lip-D*75.+N*(105.+Rise*.46),-.13);
            if ((Assisted && !Release(Hands)) || !Pair(Rear,Lip-D*48.,N,90.,true)) return false;
            Guide(Lip-D*53.+N*(105.+Rise*.60),-.12);
            if (!Move(Middle)) return false;
            Guide(Lip-D*24.+N*(105.+Rise*.71),-.08);
            if (!Pair(Rear,Far+D*29.,N,93.,true,Over)) return false;
            Guide(Lip+D*23.+N*(105.+Rise*.79),.035);
            if (!Move(High)) return false;
            Guide(Far+D*59.+N*92.,.065);
            if (!Pair(Lead,To-N*105.+D*Stride,N,Spread,true)) return false;
            Guide(FMath::Lerp(Far+N*96.,To,.63),.04);
            if (!Move(To)) return false;
            // Finish the pull into the last two landings, leaving room
            // for the trailing foot to brake the body on the upper bank.
            Guide(FMath::Lerp(Far+N*100.,To,.84),.02);
            if (!Pair(Rear,To-N*105.-D*Stride,N,Spread)) return false;
            Guide(To);
        }
        else
        {
            // Leave a wider triangle on the high bank while moving
            // the second trailing foot without the extra grips.
            if ((Assisted && !Pair(Hands,Far+D*38.,N,150.,true)) || !Move(High)) return false;
            Guide(FMath::Lerp(Far+N*96.,To,.64),-.03);
            if (!Pair(Lead,Far+D*(Assisted ? 103. : 130.),N,113.,true) ||
                !Pair(Rear,Far+D*29.,N,93.,true) || (Assisted && !Release(Hands))) return false;
            if (Compact && !Pair(Lead,Far+D*48.,N,78.,true)) return false;
            Guide(Far+D*52.+N*91.,-.055);
            if (!Move(Middle)) return false;
            Guide(Lip+D*22.+N*(105.+Rise*.78),-.065);
            if (!Pair(Rear,Lip-D*48.,N,90.,true,Over)) return false;
            Guide(Lip-D*24.+N*(105.+Rise*.70),-.10);
            if (!Move(Low)) return false;
            Guide(Lip-D*57.+N*(105.+Rise*.61),-.135);
            if (!Pair(Rear,Lip-D*145.,N,90.,true)) return false;
            Guide(Lip-D*76.+N*(105.+Rise*.49),-.15);
            if (!Pair(Lead,From-N*105.+D*Stride,N,Spread,true,Over)) return false;
            Guide(Lip-D*103.+N*(105.+Rise*.14),-.065);
            if (!Move(From)) return false;
            Guide(FMath::Lerp(Lip+N*105.,From,.87)-N*5.,.035);
            if (!Pair(Rear,From-N*105.-D*Stride,N,Spread)) return false;
            Guide(From);
        }
        return CarryThrough();
    }

    bool Step(FVector Normal)
    {
        const int Base=P.Route.Num(),Marks=P.Landings.Num();
        if (Mantle(false))
        {
            // Leave collision checks in the ordinary time-sliced preflight.
            if (Guides.IsEmpty()) P.EdgeRetryNormal=Normal;
            return true;
        }
        // Nothing has been published. Retry from the same prepared
        // stance, without retaining speculative touchdown guards.
        if (!Guides.IsEmpty()) return false;
        P.Route.SetNum(Base,EAllowShrinking::No);
        P.Landings.SetNum(Marks,EAllowShrinking::No);
        return Mantle(true);
    }
};
#include "GaitSlingPath.inl"
}

bool FPlan::PrepareUpperRigs() const
{
    for (int I=1;I<8;I+=2)
    {
        auto* Module=ObjectField<UChildActorComponent>(Legs[I].Get(),"HeadModule");
        auto* Head=Module ? Module->GetChildActor() : nullptr;
        auto* Rig=ObjectField<USceneComponent>(Head,"HeadRig");
        auto* Mesh=ObjectField<USceneComponent>(Head,"HeadMesh");
        if (!Rig || !Mesh) return false;
        Rig->SetTickGroup(TG_PostUpdateWork);
        Mesh->SetTickGroup(TG_PostUpdateWork);
        Mesh->AddTickPrerequisiteComponent(Rig);
    }
    return true;
}

bool FPlan::CrossEdge(FVector Destination,FVector Normal,bool Continuous)
{
    Edge::FPlanner Planner(*this,Continuous);
    if (!Planner.Detect(Destination,Normal) || (PreviewNormal.IsZero() && !PrepareUpperRigs())) return false;
    if (Continuous && (!Planner.Guides.IsEmpty() || Planner.Thickness>=240.))
    {
        EdgeRetryNormal=Normal;
        RetrySeparate=true;
    }
    UE_LOG(LogTemp,Display,TEXT("Edge plan angle %.1f thickness %.2f rise %.2f limit %.2f radius %.2f"),
        FMath::RadiansToDegrees(Planner.Angle),Planner.Thickness,Planner.Rise,Limits[0],Radius);
    if (Planner.Thickness>=240.)
    {
        // A deep end face can carry an intermediate stance. Validate
        // both turns before leaving the original face, in one command.
        const FVector Half=(Planner.Lip+Planner.Far)*.5+Planner.D*105.;
        Edge::FPlanner First(*this,Continuous);
        if (!First.Detect(Half,Planner.D) || !First.Move(First.From) || !First.Wrap()) return false;
        Edge::FPlanner Last(*this,Continuous);
        if (!Last.Detect(Destination,Normal) || (Last.Flip && !Last.Move(Last.From)) || !Last.Wrap()) return false;
    }
    else if (!Planner.Move(Center(Route[0])) || !(Planner.Rise>0. ? Planner.Step(Normal) : Planner.Wrap()))
    {
        // Если узкая смена опор не проходит, заново проверить вариант
        // с более ранним зацепом и длительным удержанием прежней пары.
        if (!Continuous || !Planner.Thin || !Planner.Vault || Cursor) return false;
        return OverlapSheet(Destination,Normal);
    }
    End=Route.Last().Body;
    return true;
}

bool FPlan::OverlapSheet(FVector Destination,FVector Normal)
{
    Route.SetNum(1,EAllowShrinking::No);
    Landings.Reset();
    Checked=TimedThrough=0;
    ChangingFeet=false;
    Edge::FPlanner Overlap(*this,true);
    if (!Overlap.Detect(Destination,Normal) || !Overlap.Move(Center(Route[0])) ||
        !Overlap.RoundSheet(false)) return false;
    End=Route.Last().Body;
    return true;
}

// Only a preflight refusal can change the chosen strategy. Once a
// transfer starts the usual live checks and lost-contact recovery own it.
bool FPlan::RetryEdge()
{
    if (Cursor || EdgeRetryNormal.IsZero()) return false;
    const FVector Normal=EdgeRetryNormal;
    TimedThrough=0;
    RatesOfBody.Reset();
    if (RetryRunup)
    {
        RetryRunup=false;
        ShortRunup=true;
        Route.SetNum(1,EAllowShrinking::No);
        Landings.Reset();
        Checked=0;
        Pace=1;
        ChangingFeet=false;
        UE_LOG(LogTemp,Display,TEXT("Edge retry with shorter runup"));
        if (CrossEdge(Intent.GetLocation(),Normal,true)) return true;
    }
    if (RetrySingles)
    {
        // A different wrist timing changes the entire fitted stroke.
        // Rebuild from the original contact set, never splice after lift.
        RetrySingles=false;
        PairEdges=false;
        Route.SetNum(1,EAllowShrinking::No);
        Landings.Reset();
        Checked=0;
        Pace=1;
        ChangingFeet=false;
        if (CrossEdge(Intent.GetLocation(),Normal,true)) return true;
    }
    EdgeRetryNormal=FVector::ZeroVector;
    Route.SetNum(1,EAllowShrinking::No);
    Landings.Reset();
    Checked=0;
    if (RetrySeparate)
    {
        RetrySeparate=false;
        Pace=1;
        ChangingFeet=false;
        UE_LOG(LogTemp,Display,TEXT("Edge retry with separate transfers"));
        return CrossEdge(Intent.GetLocation(),Normal,false);
    }
    Edge::FPlanner Planner(*this);
    if (!Planner.Detect(Intent.GetLocation(),Normal) || Planner.Rise<=0. ||
        !Planner.Move(Center(Route[0])) || !Planner.Mantle(true)) return false;
    End=Route.Last().Body;
    return true;
}

// If a hold breaks during a transfer, unload it immediately and let
// the remaining grasps carry the shell up to that leg's next placement.
// This is only possible when every intervening pose still balances.
bool FPlan::CatchEdge()
{
    auto& Held=Route[Cursor];
    uint8 Lost=0;
    for (int K=0;K<Held.Count();++K)
        if (Held.Loaded(K) && !Current(Held.Foot(K))) Lost|=1<<K;
    if (!Lost) return false;
    Held.Missing|=Lost;
    if (!Stance(Host.Get()) || !SupportsCurrent(&Held)) return false;
    for (int J=Cursor+1;Lost && J<Route.Num();++J)
    {
        auto& S=Route[J];
        for (int K:{S.Swing,S.Partner}) if (K>=0) Lost&=~(1<<K);
        S.Missing|=Lost;
        if (!Balance(S,Center(S),S.Swing)) return false;
    }
    return !Lost;
}
