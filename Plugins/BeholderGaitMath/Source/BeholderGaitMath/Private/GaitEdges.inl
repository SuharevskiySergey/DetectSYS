// A transfer is planned in the frame of two measured faces. Coordinates
// along the edge are independent of the order of the sockets on the shell.
namespace Edge
{
struct FPlanner
{
    FPlan& P;
    FVector From,To,N,M,D,Side,Lip,Far;
    const FSample Initial;
    int Lead[2],Rear[2],Hands[2];
    double Thickness=0.,Angle=0.,Rise=0.;
    bool Reverse=false,Thin=false,Inside=false,Flip=false;
    explicit FPlanner(FPlan& Plan):P(Plan),Initial(P.Route.Last()) {}

    bool Detect(FVector Goal,FVector Normal)
    {
        if (!Normal.IsUnit()) return false;
        From=P.Center(Initial);
        To=Goal+From-Initial.Body.GetLocation();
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
                // On the underside the old leading face is the sole.
                // The old vertical axis now runs along the sheet.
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
            Lead[J]=Rear[J]=Hands[J]=-1;
            for (int K=0;K<8;++K)
            {
                const auto Radial=((P.Roots[FSample::Slot(K)]*Initial.Body).GetLocation()-P.Center(Initial)).GetSafeNormal();
                if ((Radial|Side)*(J ? 1. : -1.)<.25) continue;
                if (!Initial.Loaded(K))
                {
                    if ((Radial|D)*(Reverse ? -1. : 1.)>.25) Hands[J]=K;
                }
                else if ((Radial|D)>.25) Lead[J]=K;
                else if ((Radial|D)<-.25) Rear[J]=K;
            }
            if (Lead[J]<0 || Rear[J]<0 || Hands[J]<0) return false;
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
        const double Scale=Frame.GetScale3D().X;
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
        Control[Count++]=Root+Out*FMath::Min(Thin ? 32. : 36.,.36*Span);
        const double Depth=(Root-Tip)|Back;
        const FVector Wrist=Tip+Back*FMath::Min(Thin ? 20. : Flip ? 24. : 32.,.34*Span);
        // Route the elbow through the outside quadrant if the root is
        // behind the plane of its own planted wrist.
        if (Thin)
        {
            const FVector Mid=(Lip+Far)*.5;
            const double Height=(Tip-Mid)|N;
            const double RootHeight=(Root-Mid)|N;
            const double Weight=Smooth((35.-RootHeight*FMath::Sign(Height))/35.)*
                Smooth((FMath::Abs(Height)-2.)/15.)*Smooth((15.-((Tip-Mid)|D))/40.);
            const FVector Rest=(Control[1]+Wrist)*.5;
            const FVector Rim=Mid+D*18.+Side*((Tip-Mid)|Side);
            if (Weight>0.)
            {
                // When both ends lie inside the lip, clear both corners.
                // Let the first bend relax as the socket passes the rim.
                const double Cross=Weight*Smooth((35.-((Root-Mid)|D))/35.);
                const FVector Outside=Rim-N*(FMath::Sign(Height)*(Thickness*.5+24.));
                Control[Count++]=FMath::Lerp((Control[1]+Rest)*.5,Outside,Cross);
                Control[Count++]=FMath::Lerp(Rest,Rim+N*(Height+FMath::Sign(Height)*24.),Weight);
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
            const FVector Corner=Lip+(N+M)*19.+Side*(H|Side);
            if (Cross>0.) Control[Count++]=FMath::Lerp(Rest,Corner,Cross);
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
            while (Index<Used && Arc[Index]<Step*J) ++Index;
            const double W=(Step*J-Arc[Index-1])/FMath::Max(1.e-10,Arc[Index]-Arc[Index-1]);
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
            for (int J=1;J<39;++J)
                Points[J]=FMath::Lerp(Old[J]+Shift*(J/40.),Points[J],Blend);
            Points[39]=Points[40]-S.Last[I].GetAxisZ()*FMath::Lerp((Old[40]-Old[39]).Size(),Step/Scale,Blend);
        }
        for (int J=1;J<=40;++J)
            if ((Points[J]-Points[J-1]).Size()>P.Limits[I]) return false;
        return true;
    }

    bool Beat(int K,const FAnchor& Target,FVector Position,FQuat Facing,FVector Via=FVector::ZeroVector,
        FVector Carry=FVector::ZeroVector)
    {
        const FSample A=P.Route.Last();
        if (A.Repeated(K)) return false;
        const int Base=P.Route.Num();
        const bool Moving=K<0;
        const bool Advancing=!Carry.IsZero();
        const auto& Old=Moving ? A.Feet[0] : A.Foot(K);
        const FVector Origin=P.Center(A);
        const bool Extend=!Moving && !Old.Tripod;
        const bool Fold=!Moving && !Target.Tripod;
        const double Distance=Moving ? (Position-Origin).Size() : (Old.Head()-Target.Head()).Size();
        const int Count=Moving ? FMath::Max(48,FMath::CeilToInt(Distance*.8)) : 96;
        const bool Prepare=Moving && Origin.Equals(Position,.001) && Facing.Equals(A.Body.GetRotation());
        double Duration=FMath::Max(.65,Distance/(Moving ? 62. : 128.));
        FHang Hang;
        if (Inside && !Moving && !Fold && !Extend) Hang.Prepare(P,A,K,Count,Duration);
        const bool MovingBody=Moving || Advancing || Hang.Active();
        double Period=0.;
        for (int J=1;J<=Count;++J)
        {
            auto& S=P.Route.Add_GetRef(A);
            const double T=double(J)/Count,W=Smooth(T);
            S.Seconds=Duration/(Count*P.Tempo);
            S.Acceleration=S.ExitVelocity=FVector::ZeroVector;
            S.MidSwing=!Moving && J==(Hang.Active() ? FMath::RoundToInt(Hang.Peak*Count) : Count/2);
            S.OpenBeforeLoad=!Moving && J==Count*4/5;
            S.Swing=J<Count ? K : -1;
            S.Partner=-1;
            S.InCurl=false;
            if (Advancing) S.Body.AddToTranslation(Carry*W);
            Hang.Apply(P,S,T);
            if (Moving)
                P.Orient(S,FQuat::Slerp(A.Body.GetRotation(),Facing,W),FMath::Lerp(Origin,Position,W));
            else
            {
                auto& Foot=S.Foot(K);
                Foot=FAnchor();
                const double Turn=Smooth((T-.22)/.56);
                Foot.Rotation=FQuat::Slerp(Old.Rotation,Target.Rotation,Turn);
                if (Flip && (Extend || Fold))
                {
                    // Guide the wrist sideways between the planted shafts.
                    const auto Outward=Side*FMath::Sign(((Extend ? Target.Head() : Old.Head())-Lip)|Side);
                    const auto Bend=FQuat::FindBetweenNormals(Foot.Rotation.GetAxisZ(),Outward);
                    Foot.Rotation=FQuat::Slerp(FQuat::Identity,Bend,Smooth((FMath::Min(T,1.-T)-.22)/.16))*Foot.Rotation;
                }
                if (Thin && !Via.IsZero() && !Extend)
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
                const FVector Lift=Old.Head()+(Extend ? Old.Rotation.GetAxisZ()*40. : Old.Normal*24.);
                const double Clearance=Thin && Extend ? 12. : 24.;
                const FVector Land=Target.Head()+(Fold ? Target.Rotation.GetAxisZ()*40. : Target.Normal*Clearance);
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
                if (Advancing && (Extend || Fold)) Foot.Point+=Carry*(W*(Extend ? 1.-Turn : Turn));
                if (J==Count)
                {
                    Foot=Target;
                    if (Fold) Foot.Point+=Carry;
                    if (Foot.Tripod) Foot.LandingIndex=P.Landings.Num();
                    S.LastLanding=K;
                    S.LastPartner=-1;
                }
            }
            for (int L=0;L<8;++L)
            {
                if (!MovingBody && L!=K) continue;
                const int Slot=FSample::Slot(L);
                if (L!=K && !A.Loaded(L))
                {
                    const auto Root=P.Roots[Slot]*S.Body;
                    S.Foot(L).Point=Root.GetLocation();
                    S.Foot(L).Rotation=Root.GetRotation()*S.Last[Slot];
                    continue;
                }
                if (Advancing && L!=K)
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
                    if (!Arch(Seed,Seed.Last()-Tip,Terminal,Bow,P.Limits[Slot],W,0.,S.Points[Slot],true))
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
                const auto& Prev=P.Route.Last(1);
                const double Joint=FMath::Max(PeakTurn(Prev.Points[Slot],S.Points[Slot]),
                    FMath::RadiansToDegrees(Prev.Last[Slot].AngularDistance(S.Last[Slot])));
                const double Limit=1.025*Joint/P.Rates[Slot];
                S.Seconds=FMath::Max(S.Seconds,Limit);
                Period=FMath::Max(Period,Limit);
            }
        }
        if (Moving) Period=FMath::Max(Period,FMath::Sqrt(6.*Distance/165.)/Count);
        if (Advancing) Period=FMath::Max(Period,FMath::Sqrt(6.*Carry.Size()/165.)/Count);
        if (MovingBody)
        {
            if (!P.TimeBeat(Base,Duration/Count,Period)) return Fail(TEXT("load"),K,0);
        }
        else if (!Balance(P.Route[Base],Origin,K) || !Balance(P.Route.Last(),Origin,-1))
            return Fail(TEXT("load"),K,0);
        if (!Moving && Target.Tripod) P.Landings.Add(Target);
        return true;
    }

    bool Fail(const TCHAR* What,int K,int Frame) const
    {
        UE_LOG(LogTemp,Display,TEXT("Edge %s foot %d local %d pose %d at %s"),What,K,Frame,P.Route.Num(),
            *P.Center(P.Route.Last()).ToString());
        return false;
    }
    bool Move(FVector Point,double Turn=0.)
    {
        return Beat(-1,FAnchor(),Point,FQuat(Side,Turn)*Initial.Body.GetRotation());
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
        for (int L=0;L<2;++L)
        {
            const int J=First^L,K=Bank[J];
            const FVector Offset=Side*(J ? Width : -Width);
            const FVector At=Point+Offset;
            FAnchor Site;
            if (!FindSite(K,At,Normal,Hook,Site)) return Fail(TEXT("site"),K,0);
            if (!Beat(K,Site,{},FQuat::Identity,Via.IsZero() ? Via : Via+Offset)) return false;
        }
        return true;
    }
    bool Release(const int* Bank)
    {
        const int First=P.Route.Last().Repeated(Bank[0]) ? 1 : 0;
        for (int L=0;L<2;++L)
        {
            const int J=First^L,K=Bank[J],I=FSample::Slot(K);
            const auto Frame=P.Roots[I]*P.Route.Last().Body;
            FAnchor Seat;
            Seat.Point=Frame.GetLocation();
            Seat.Rotation=Frame.GetRotation()*Initial.Last[I];
            if (Flip)
            {
                const auto Q=P.Route.Last().Foot(K).Rotation;
                Seat.Rotation=(FQuat::FindBetweenNormals(Q.GetAxisZ(),Frame.GetRotation().GetAxisX())*Q).GetNormalized();
            }
            if (!Beat(K,Seat,{},FQuat::Identity)) return false;
        }
        return true;
    }

    bool TurnOver()
    {
        // The leading side, not the opposite quartet, becomes the sole.
        // D goes to -M and N to Exit. Roll forward about N x D (clockwise
        // from +Side). Keep each slerp strictly below a half-turn.
        const FVector Exit=FQuat(Side,Angle).RotateVector(D);
        const double Turn=Angle+.5*UE_DOUBLE_PI;
        const auto Near=Lip+Exit*19.;
        const auto Deep=Lip+Exit*68.;
        const auto Via=Lip+(N+M)*44.;
        P.ChangingFeet=true;
        // Prepare the leading row for tension before reaching over the
        // edge. It stays planted throughout the roll, including the
        // interval when only this row and the new hooks support the body.
        const bool FarRow=((Lip-Initial.Foot(Lead[0]).Point)|D)>90. ||
            ((Lip-Initial.Foot(Lead[1]).Point)|D)>90.;
        const bool NeedGrip=Initial.Foot(Lead[0]).Grip<=0. || Initial.Foot(Lead[1]).Grip<=0.;
        if (NeedGrip && !Move(From-D*18.)) return false;
        if ((NeedGrip || FarRow) && !Pair(Lead,Lip-D*(Thin ? 58. : 34.),N,Thin ? 76. : 88.,true)) return false;
        // On consecutive edges, step the trailing row down only after
        // opening up the short support span left by the previous roll.
        if ((Thin || FarRow) && !Pair(Rear,Lip-D*(Thin ? 195. : 235.),N,105.,true)) return false;
        if (Thin)
        {
            // The end cap never carries weight. Reach around it from
            // above, then pivot on two tripods on each broad face.
            // Keep the hooks in the inner lane. The old leading feet
            // pass outside them before the hooks can step under the deck.
            const FVector Rim=(Lip+Far)*.5+D*39.;
            if (!Move(Lip-D*29.+N*65.) ||
                !Pair(Hands,Far-D*21.,M,65.,true,Rim) ||
                !Release(Rear) ||
                !Move(Lip+D*89.+N*63.,Turn/3.) ||
                !Move(Far+D*89.+M*63.,Turn*2./3.) ||
                !Move(Far-D*5.+M*69.,Turn) ||
                !Pair(Lead,Far-D*58.,M,105.,true,Rim) ||
                !Move(Far-D*40.+M*105.,Turn) ||
                !Pair(Hands,To-M*105.+Exit*56.,M,96.,true)) return false;
        }
        else if (!Move(Lip-D*70.+N*68.) ||
                 !Pair(Hands,Deep,M,76.,true,Via) ||
                 !Release(Rear) ||
                 !Move(Lip+M*65.+N*58.,Turn*.5) ||
                 !Move(Lip+M*78.+Exit*6.,Turn) ||
                 !Pair(Lead,Near,M,88.,true,Via)) return false;
        const bool Upright=(P.Route.Last().Body.GetRotation().GetAxisZ()|M)>.99999;
        // Both rows are still close to the lip. On level ground step the
        // hooks across the centre while the lip pair can still carry the
        // shell, before moving out of the three-foot transfer envelope.
        if (!Thin && Upright && M.Z>.999)
        {
            const auto Deck=Lip+Exit*((To-Lip)|Exit);
            if (!Move(Lip+Exit*96.+M*105.,Turn) ||
                !Pair(Hands,Deck+Exit*96.,M,96.)) return false;
        }
        if (!Move(To,Turn)) return false;
        P.Route.Last().SupportNormal=Upright ? FVector::ZeroVector : M;
        return true;
    }

    bool Wrap()
    {
        if (Flip) return TurnOver();
        const FVector Exit=FQuat(Side,Angle).RotateVector(D);
        const double Half=Angle*.5;
        const FVector Radial=FQuat(Side,Half).RotateVector(N);
        const FVector Apex=Lip+Radial*89.;
        const FVector Via=Lip+Radial*55.;
        const FVector Entry=Lip+N*92.;
        const FVector Leave=Far+M*92.;
        if (!Pair(Hands,Lip-D*38.,N,149.,true) ||
            !Move(Lip-D*78.+N*96.) ||
            !Pair(Rear,Lip-D*130.,N,84.,true) ||
            !Pair(Lead,Lip-D*32.,N,101.,true) || !Release(Hands) ||
            !Move(Lip+N*90.-D*15.,Angle*.06) ||
            !Move(Entry,Angle*.23) ||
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
            !Move(To,Angle) ||
            !Pair(Rear,To-M*105.-Exit*105.,M,105.)) return false;
        return true;
    }

    bool Mantle(bool Assisted)
    {
        const FVector Over=Far-D*44.+N*48.;
        const FVector Low=Lip-D*82.+N*FMath::Max(113.,Rise+74.);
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
                if (!Move(From+D*40.) || !Pair(Rear,Lip-D*172.,N,78.,true)) return false;
            }
            if (!Move(Low) ||
                !Pair(Lead,Far+D*103.,N,113.,true,Over) ||
                (Assisted && !Release(Hands)) || !Pair(Rear,Lip-D*48.,N,90.,true) || !Move(Middle) ||
                !Pair(Rear,Far+D*29.,N,93.,true,Over) || !Move(High) ||
                !Pair(Lead,To-N*105.+D*105.,N,105.,true) || !Move(To) ||
                !Pair(Rear,To-N*105.-D*105.,N,105.)) return false;
        }
        else
        {
            // Leave a wider triangle on the high bank while moving
            // the second trailing foot without the extra grips.
            if ((Assisted && !Pair(Hands,Far+D*38.,N,150.,true)) || !Move(High) ||
                !Pair(Lead,Far+D*(Assisted ? 103. : 130.),N,113.,true) || !Pair(Rear,Far+D*29.,N,93.,true) ||
                (Assisted && !Release(Hands)) ||
                !Move(Middle) || !Pair(Rear,Lip-D*48.,N,90.,true,Over) ||
                !Move(Low) || !Pair(Rear,Lip-D*145.,N,90.,true) ||
                !Pair(Lead,From-N*105.+D*105.,N,105.,true,Over) ||
                !Move(From) || !Pair(Rear,From-N*105.-D*105.,N,105.)) return false;
        }
        return true;
    }

    bool Step(FVector Normal)
    {
        const int Base=P.Route.Num(),Marks=P.Landings.Num();
        if (Mantle(false))
        {
            // Leave collision checks in the ordinary time-sliced preflight.
            P.StepRetryNormal=Normal;
            return true;
        }
        // Nothing has been published. Retry from the same prepared
        // stance, without retaining speculative touchdown guards.
        P.Route.SetNum(Base,EAllowShrinking::No);
        P.Landings.SetNum(Marks,EAllowShrinking::No);
        return Mantle(true);
    }
};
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

bool FPlan::CrossEdge(FVector Destination,FVector Normal)
{
    Edge::FPlanner Planner(*this);
    if (!Planner.Detect(Destination,Normal) || !PrepareUpperRigs()) return false;
    UE_LOG(LogTemp,Display,TEXT("Edge plan angle %.1f thickness %.2f rise %.2f limit %.2f radius %.2f"),
        FMath::RadiansToDegrees(Planner.Angle),Planner.Thickness,Planner.Rise,Limits[0],Radius);
    if (Planner.Thickness>=240.)
    {
        // A deep end face can carry an intermediate stance. Validate
        // both turns before leaving the original face, in one command.
        const FVector Half=(Planner.Lip+Planner.Far)*.5+Planner.D*105.;
        Edge::FPlanner First(*this);
        if (!First.Detect(Half,Planner.D) || !First.Move(First.From) || !First.Wrap()) return false;
        Edge::FPlanner Last(*this);
        if (!Last.Detect(Destination,Normal) || (Last.Flip && !Last.Move(Last.From)) || !Last.Wrap()) return false;
    }
    else if (!Planner.Move(Center(Route[0])) || !(Planner.Rise>0. ? Planner.Step(Normal) : Planner.Wrap())) return false;
    End=Route.Last().Body;
    return true;
}

// Only a preflight refusal can change the chosen strategy. Once a
// transfer starts the usual live checks and lost-contact recovery own it.
bool FPlan::RetryStepWithGrips()
{
    if (Cursor || StepRetryNormal.IsZero()) return false;
    const FVector Normal=StepRetryNormal;
    StepRetryNormal=FVector::ZeroVector;
    Route.SetNum(1,EAllowShrinking::No);
    Landings.Reset();
    Checked=0;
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
        if (S.Swing>=0) Lost&=~(1<<S.Swing);
        S.Missing|=Lost;
        if (!Balance(S,Center(S),S.Swing)) return false;
    }
    return !Lost;
}
