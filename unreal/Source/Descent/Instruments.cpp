#include "DescentMode.h"
#include "CanvasItem.h"
#include <algorithm>
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "InputCoreTypes.h"

namespace
{
using Ink = FLinearColor;
Ink Hex(uint32 RGB, float Alpha = 1)
{
    Ink C = Ink::FromSRGBColor(FColor(RGB >> 16, RGB >> 8, RGB));
    C.A = Alpha;
    return C;
}

const Ink White=Hex(0xF1F2F2), Muted=Hex(0xBCBFC3), Dim=Hex(0x92979D);
const Ink Amber=Hex(0xEAC071), Red=Hex(0xF29A85), Safe=Hex(0xABD2BA);
const Ink Night=Hex(0x111316), Panel=Hex(0x121518,.89f), Rule=Hex(0x44484C);
const TCHAR* Cases[]={TEXT("Cliff, 40 m drop"), TEXT("Range bias, +40 m"), TEXT("Frozen altimeter"),
                      TEXT("Unmapped cliff"), TEXT("Level terrain"), TEXT("Atlas Crater, northwest rim")};
const TCHAR* Views[]={TEXT("Chase"),TEXT("Profile"),TEXT("Overhead")};

// Two cached, north-up relief sheets. Meter coordinates are east and south
// from handoff. Derive hillshade and contour lines from flight truth, never
// from the navigation map. Only UV bounds and the track change each frame.
struct Sheet
{
    double Width, Height, Interval;
    int Columns, Rows;

    UTexture2D* Build(const HeightGrid& Grid, FVector2D Center) const
    {
        TArray<FColor> Pixels;
        Pixels.SetNumUninitialized(Columns*Rows);
        double Dx=Width/Columns, Dy=Height/Rows;
        for(int j=0;j<Rows;++j)
        for(int i=0;i<Columns;++i)
        {
            double X=Center.X+(i+.5)*Dx-Width*.5, Y=Center.Y+(j+.5)*Dy-Height*.5;
            double Z=Grid.Sample(X,Y);
            double A=(Grid.Sample(X+Dx,Y)-Grid.Sample(X-Dx,Y))*.5;
            double B=(Grid.Sample(X,Y+Dy)-Grid.Sample(X,Y-Dy))*.5;
            double Slope=FMath::Sqrt(A*A+B*B);
            double Light=(.55+.73*A/Dx+.65*B/Dy)/FMath::Sqrt(1.+FMath::Square(Slope/Dx));
            double Delta=FMath::Abs(Z-Interval*FMath::RoundToDouble(Z/Interval));
            double Ridge=1.-FMath::SmoothStep(.32,1.6,Delta/FMath::Max(.0001,Slope));
            double Tone=52.+117.*Light+FMath::Clamp((Z+55.)*.44,-28.,28.)-38.*Ridge;
            int Grey=FMath::Clamp(FMath::RoundToInt(Tone),29,204);
            Pixels[j*Columns+i]=FColor(Grey-3,Grey,Grey+2);
        }
        auto* T=UTexture2D::CreateTransient(Columns,Rows,PF_B8G8R8A8,NAME_None,
            TConstArrayView64<uint8>(reinterpret_cast<const uint8*>(Pixels.GetData()),Pixels.Num()*sizeof(FColor)));
        T->AddressX=TA_Clamp;
        T->AddressY=TA_Clamp;
        T->Filter=TF_Bilinear;
        T->UpdateResource();
        return T;
    }
};
const Sheet Regional{1080,648,10,1200,720}, LocalSite{160,100,1,800,500};

// Measure using the same canvas font and device scale as the draw call.
struct AlignedLabel : FCanvasTextItem
{
    using FCanvasTextItem::FCanvasTextItem;
    void AlignRight() { Position.X-=GetTextSize(1.f).X; }
};

struct Display
{
    UCanvas* Canvas;
    ADescentMode& Sim;
    double Scale, H;
    FVector2D Mouse;
    bool Click, Held, InspectPlot;
    bool& Menu;
    bool& Dragging;
    UTexture2D *Overview, *Detail, *Orbital;

    void Rect(double X, double Y, double W, double Height, Ink C)
    {
        if (W<=0 || Height<=0) return;
        FCanvasTileItem Tile({X*Scale,Y*Scale}, {W*Scale,Height*Scale}, C);
        Tile.BlendMode = SE_BLEND_Translucent;
        Canvas->DrawItem(Tile);
    }

    void Line(double X, double Y, double X2, double Y2, double Width, Ink C)
    {
        Canvas->K2_DrawLine({X*Scale,Y*Scale},{X2*Scale,Y2*Scale},FMath::Max(1.,Width*Scale),C);
    }

    void Text(double X,double Y,const FString& Label,double Size,Ink C,bool Bold=false,bool Center=false,bool AlignRight=false)
    {
        FSlateFontInfo Font(GEngine->GetMediumFont(),FMath::RoundToFloat(Size*Scale*.75),
                            Bold ? FName("Bold") : FName("Regular"));
        AlignedLabel Item(FVector2D(X*Scale,Y*Scale),FText::FromString(Label),Font,C);
        if (AlignRight) Item.AlignRight();
        Item.bCentreX=Center;
        Item.bCentreY=true;
        Canvas->DrawItem(Item);
    }

    void Right(double X,double Y,const FString& Label,double Size,Ink C=White,bool Bold=false)
    {
        Text(X,Y,Label,Size,C,Bold,false,true);
    }

    bool Hit(double X, double Y, double W, double Height) const
    {
        return Mouse.X >= X && Mouse.Y >= Y && Mouse.X < X+W && Mouse.Y < Y+Height;
    }

    void Ring(FVector2D P,double R,double Thick,Ink C)
    {
        for(int i=0;i<24;++i)
        {
            double T=i*UE_PI/12., U=(i+1)*UE_PI/12.;
            Line(P.X+R*FMath::Cos(T),P.Y+R*FMath::Sin(T),P.X+R*FMath::Cos(U),P.Y+R*FMath::Sin(U),Thick,C);
        }
    }

    void Target(FVector2D P)
    {
        for(int Pass=0;Pass<2;++Pass)
        {
            Ink C=Pass ? Amber : Night;
            double Weight=Pass ? 2. : 4.;
            Ring(P,6,Weight,C);
            for(int Sign : {-1,1})
            {
                Line(P.X+Sign*4,P.Y,P.X+Sign*10,P.Y,Weight,C);
                Line(P.X,P.Y+Sign*4,P.X,P.Y+Sign*10,Weight,C);
            }
        }
    }

    // A single planar projection for map imagery, trail, markers and scale.
    // Project the center of the pads, the same reference as touchdown miss.
    void Map(int Side,double X,double Y,double W,double Height)
    {
        const auto& Lane=Sim.Lanes[Side];
        const auto& Guidance=Sim.Config.Guidance;
        FVector2D Aim(Guidance.TargetX,Guidance.TargetY);
        FVector Foot=Lane.Craft->GetActorTransform().TransformPosition({0,0,-100.*Sim.Config.Vehicle.LegOffset})*.01;
        if (Lane.Contact)
        {
            const Vec3 Scored=FootPosition(Lane.Simulation->Result().Touchdown,Sim.Config.Vehicle);
            Foot={Scored.X,Scored.Y,Scored.Z};
        }
        FVector2D Now(Foot.X,Foot.Y);
        const double Range=(Now-Aim).Size();
        // Hold the handoff overview, then zoom with height above the site.
        // Framing by range alone would pin the two markers in place.
        double Altitude=Foot.Z-TerrainHeight(Sim.Ground,Aim.X,Aim.Y);
        double Zoom=FMath::SmoothStep(0.,560.,Altitude);
        const double Span=FMath::Max(40.+700.*Zoom,1.4*Range);
        const double Factor=W/Span;
        FVector2D Center=Aim*(1.-.5*Zoom);
        auto Frame=[](double Value,double A,double B,double Limit)
        {
            if (FMath::Abs(B-A)>2*Limit) return (A+B)*.5;
            return FMath::Clamp(Value,FMath::Max(A,B)-Limit,FMath::Min(A,B)+Limit);
        };
        Center.X=Frame(Center.X,Now.X,Aim.X,.38*Span);
        Center.Y=Frame(Center.Y,Now.Y,Aim.Y,.32*Height/Factor);
        FVector2D Screen(X+W*.5,Y+Height*.5);
        auto Point=[&](FVector2D P) {return Screen+(P-Center)*Factor;};
        const FVector2D Upper=Center-FVector2D(W,Height)*(.5/Factor);
        const FVector2D Size=FVector2D(W,Height)/Factor;
        auto Texture=[&](UTexture2D* T,FVector2D UV,FVector2D Extent,double Alpha)
        {
            if(T && Alpha>0.)
                Canvas->K2_DrawTexture(T,{X*Scale,Y*Scale},{W*Scale,Height*Scale},UV,Extent,
                                       Ink(1,1,1,Alpha),BLEND_Translucent);
        };
        bool Large=Sim.Single;
        const bool Atlas=Sim.Ground.Grid!=nullptr;
        double Fine=1.-FMath::SmoothStep(55.,92.,Span);
        const double Title=Large ? 36 : 0, Footer=Large ? 35 : 26;
        Rect(X,Y-Title,W,Height+Title+Footer,Panel);
        if (Large)
        {
            Text(X+13,Y-18,TEXT("Landing area"),15,White,true);
            Right(X+W-13,Y-18,FString::Printf(TEXT("%.1f m to target"),Range),14,Muted);
        }
        if(Atlas)
        {
            auto DrawSheet=[&](UTexture2D* T,const Sheet& S,FVector2D Origin,double Opacity)
            {
                FVector2D Extent(S.Width,S.Height);
                Texture(T,(Upper-Origin)/Extent+FVector2D(.5,.5),Size/Extent,Opacity);
            };
            DrawSheet(Overview,Regional,Aim*.5,1.);
            DrawSheet(Detail,LocalSite,Aim,Fine);
            // Same PDS registration as M_Atlas. Fade near the resolution
            // limit so the final inset shows only the local topography.
            FVector2D Density=FVector2D(1.016431566,1.)/1.7;
            Texture(Orbital,(FVector2D(2048.66825,2048.98714)+Upper*Density)/4096.,
                    Size*Density/4096.,.32*FMath::SmoothStep(110.,380.,Span));
        }
        else
        {
            Rect(X,Y,W,Height,Hex(0x545B61));
            if(Sim.Ground.Type==TerrainType::Step)
            {
                double Edge=Point({Sim.Ground.X0,0}).X;
                Rect(X,Y,FMath::Clamp(Edge-X,0.,W),Height,Hex(0x858C90));
                if(Edge>X+1 && Edge<X+W-1)
                {
                    Line(Edge,Y,Edge,Y+Height,2,Night);
                    if(Edge<X+W-63) Text(Edge+6,Y+21,TEXT("-40 m"),13,White);
                }
            }
        }
        double Bar=Span>540 ? 100 : Span>250 ? 50 : Span>100 ? 20 : Span>53 ? 10 : 5;
        const Ink GridColor=Hex(0xF2F3F5,.19f);
        for(double U=FMath::CeilToDouble(Upper.X/Bar)*Bar;U<Upper.X+Size.X;U+=Bar)
            Rect(Point({U,0}).X,Y,1,Height,GridColor);
        for(double V=FMath::CeilToDouble(Upper.Y/Bar)*Bar;V<Upper.Y+Size.Y;V+=Bar)
            Rect(X,Point({0,V}).Y,W,1,GridColor);

        FVector2D A=Point(Now), B=Point(Aim);
        FVector2D Direction=(B-A).GetSafeNormal();
        for(double K=10.;K<(B-A).Size()-12.;K+=9.)
        {
            auto D=A+Direction*K, E=D+Direction*4.;
            Line(D.X,D.Y,E.X,E.Y,1.5,White);
        }

        // Iterate backward to the map edge. Never show future samples after a seek.
        const auto& Rows=Lane.Simulation->Result().Log;
        auto End=std::upper_bound(Rows.begin(),Rows.end(),Sim.Time,
            [](double Time,const FlightRow& Row){return Time<Row.Time;});
        TArray<FVector2D,TInlineAllocator<160>> Trail;
        Trail.Add(A);
        while(End!=Rows.begin())
        {
            FVector2D Last=Trail.Last();
            const auto& Row=*--End;
            auto Pad=Row.Pos+Rotate(Row.Att,{0,0,-Sim.Config.Vehicle.LegOffset});
            auto P=Point({Pad.X,Pad.Y});
            bool Outside=P.X<X || P.X>X+W || P.Y<Y || P.Y>Y+Height;
            if (Outside)
            {
                auto Delta=P-Last;
                double T=1.;
                if(Delta.X!=0) T=FMath::Min(T,((Delta.X>0 ? X+W : X)-Last.X)/Delta.X);
                if(Delta.Y!=0) T=FMath::Min(T,((Delta.Y>0 ? Y+Height : Y)-Last.Y)/Delta.Y);
                P=Last+T*Delta;
            }
            if ((P-Last).SizeSquared()>=4. || End==Rows.begin() || Outside) Trail.Add(P);
            if (Outside) break;
        }
        for(int Pass=0;Pass<2;++Pass)
        for(int i=1;i<Trail.Num();++i)
        {
            auto P=Trail[i-1], Q=Trail[i];
            Line(P.X,P.Y,Q.X,Q.Y,Pass ? 1.9 : 3.8,Pass ? White : Night);
        }
        Target(B);
        Ring(A,4.5,3.8,Night);
        Ring(A,2.7,5.,White);
        const double North=X+W-18;
        Text(North,Y+13,TEXT("N"),12,White,true,true);
        Line(North,Y+21,North,Y+37,1.5,White);
        Line(North-4,Y+28,North,Y+21,1.5,White);
        Line(North+4,Y+28,North,Y+21,1.5,White);
        double Base=Y+Height-12, Length=Bar*Factor;
        Rect(X+9,Base-15,Length+52,22,Hex(0x090B0E,.72f));
        Line(X+16,Base,X+16+Length,Base,2,White);
        for(double DX : {0.,Length}) Line(X+16+DX,Base,X+16+DX,Base-6,1.4,White);
        Text(X+23+Length,Base-4,FString::Printf(TEXT("%.0f m"),Bar),12,White);
        double F=Y+Height+Footer*.5;
        if(Large)
        {
            Line(X+13,F,X+28,F,1.5,White);
            Ring({X+28,F},2,4,White);
            Text(X+39,F,TEXT("Lander"),13,Muted);
            Target({X+116,F});
            Text(X+132,F,TEXT("Target"),13,Muted);
            Right(X+W-12,F,Atlas ? (Fine>.99 ? TEXT("1 m contours") : Fine<.01 ?
                  TEXT("10 m contours") : TEXT("Relief")) : TEXT("Synthetic"),12,Muted);
        }
        else
        {
            Text(X+9,F,TEXT("Target range"),12,Muted);
            Right(X+W-9,F,FString::Printf(TEXT("%.1f m"),Range),13);
        }
    }

    static const TCHAR* State(const FlightRow& S)
    {
        return S.State==Belief::Terrain ? TEXT("Terrain change") :
               S.State==Belief::SensorFault ? TEXT("Sensor fault") :
               S.Call!=Verdict::NoEvent ? TEXT("Unresolved") : TEXT("Tracking");
    }
    static const TCHAR* Vote(Verdict V)
    {
        return V==Verdict::Terrain ? TEXT("Terrain") : V==Verdict::Fault ? TEXT("Fault") :
               V==Verdict::CantTell ? TEXT("Uncertain") : TEXT("Standby");
    }

    void Header()
    {
        Rect(0,0,1440,48,Night);
        Rect(0,47,1440,1,Rule);
        Text(23,24,TEXT("Lunar descent"),19,White,true);
        Rect(170,14,1,20,Rule);
        bool Selector=Hit(181,4,292,39);
        if(Selector || Menu) Rect(181,4,292,39,Hex(0x272A2E));
        Text(195,24,Cases[Sim.Case],16,White);
        Line(450,22,455,27,1.5,Muted);
        Line(455,27,460,22,1.5,Muted);
        if(Selector && Click) { Menu=!Menu; Click=false; }
        if(Sim.GraphVisible())
        {
            auto Option=[&](double X,int Key,const TCHAR* Label)
            {
                bool Hot=Hit(X,4,128,39);
                Text(X+10,24,Label,14,Hot ? White : Muted);
                if(Hot && Click && !Menu) Sim.Action(Key);
            };
            Rect(486,14,1,20,Rule);
            Option(497,19,Sim.RawRange ? TEXT("Slant range  [L]") : TEXT("Vertical  [L]"));
            Option(633,20,Sim.Recent ? TEXT("Last 6 s  [X]") : TEXT("Full trace  [X]"));
            Rect(766,14,1,20,Rule);
        }
        if(Sim.Case==5)
        {
            bool Hot=Hit(771,0,197,46);
            Text(790,24,Sim.Config.MapCompensation ? TEXT("Terrain aiding on") : TEXT("Terrain aiding off"),
                 14,Hot ? White : Muted);
            Right(944,24,TEXT("[T]"),13,Dim);
            if(Hot && Click && !Menu) Sim.Action(17);
            Rect(966,14,1,20,Rule);
        }
        bool Seed=Hit(971,0,161,46);
        Text(988,24,FString::Printf(TEXT("Seed  %04d"),Sim.Seed),14,Seed ? White : Muted);
        Right(1115,24,TEXT("[N]"),13,Dim);
        if(Seed && Click && !Menu) Sim.Action(5);
        Rect(1137,14,1,20,Rule);
        Right(1243,24,Sim.Finished ? TEXT("Complete") : Sim.Playing ? TEXT("Running") : TEXT("Paused"),14,Muted);
        Right(1415,24,FString::Printf(TEXT("T+  %06.2f s"),Sim.Time),19,White,true);
        if(!Sim.Single) Rect(719,48,2,H-48,Night);
    }

    void Scenarios()
    {
        if(!Menu) return;
        Rect(181,48,292,228,Night);
        for(int i=0;i<6;++i)
        {
            double Y=48+i*38;
            bool Hot=Hit(181,Y,292,38);
            if(Hot) Rect(181,Y,292,38,Hex(0x313539));
            Text(195,Y+19,FString::FromInt(i+1),14,Dim);
            Text(222,Y+19,Cases[i],15,i==Sim.Case ? Amber : White);
            if(Hot && Click) Sim.Action(10+i);
        }
        if(Click) Menu=false;
    }

    void FlightDeck()
    {
        const auto& Lane=Sim.Lanes[1];
        const auto& S=Lane.Sample;
        const auto& R=Lane.Simulation->Result();
        const bool Done=Lane.Contact, Beams=Sim.ShowBeams || Sim.View==1;
        const double Top=69;
        const double Step=FMath::Clamp((H-252.)/(Beams ? 12. : 10.),18.,26.);
        const double Nav=Top+43+6*Step;
        const double Bottom=Nav+44+(Beams ? 6 : 4)*Step;
        Rect(22,Top,253,Bottom-Top,Panel);
        auto Row=[&](double Y,const TCHAR* Label,FString Number,const TCHAR* Unit=TEXT(""),Ink Color=White)
        {
            Text(37,Y,Label,14,Muted);
            Right(Unit[0] ? 220 : 260,Y,Number,16,Color);
            if(Unit[0]) Text(229,Y,Unit,13,Dim);
        };
        Text(37,Top+19,TEXT("Flight state"),16,White,true);
        Right(259,Top+19,TEXT("6-DOF"),12,Dim);
        Rect(37,Top+36,222,1,Rule);
        double Y=Top+38+Step*.5;
        Row(Y,TEXT("Pad clearance"),FString::Printf(TEXT("%.1f"),Done ? 0. : S.AglTrue),TEXT("m"));
        Row(Y+=Step,TEXT("Estimated AGL"),FString::Printf(TEXT("%.1f"),S.AglEst),TEXT("m"));
        Row(Y+=Step,TEXT("Descent rate"),FString::Printf(TEXT("%.2f"),Done ? R.VerticalSpeed : -S.Vel.Z),TEXT("m/s"));
        Row(Y+=Step,TEXT("Lateral speed"),FString::Printf(TEXT("%.2f"),Done ? R.HorizontalSpeed :
            FMath::Sqrt(S.Vel.X*S.Vel.X+S.Vel.Y*S.Vel.Y)),TEXT("m/s"));
        Row(Y+=Step,TEXT("Tilt"),FString::Printf(TEXT("%.1f"),Done ? R.Tilt : TiltAngle(S.Att)/DegToRad),TEXT("deg"));
        if(Done || !S.EngineOn) Row(Y+=Step,TEXT("Thrust"),Done ? TEXT("Ended") : TEXT("Cutoff"));
        else Row(Y+=Step,TEXT("Thrust"),FString::Printf(TEXT("%.0f"),S.Thrust),TEXT("N"));
        Rect(37,Nav+1,222,1,Rule);
        Text(37,Nav+20,TEXT("Navigation"),16,White,true);
        Right(259,Nav+20,TEXT("Adaptive"),13,Dim);
        Y=Nav+34+Step*.5;
        Row(Y,TEXT("Decision"),State(S),TEXT(""),S.State==Belief::SensorFault ? Amber : White);
        Row(Y+=Step,TEXT("Map"),Sim.Case==5 && Sim.Config.MapCompensation &&
            S.MapVote==Verdict::NoEvent ? TEXT("Correcting") : Vote(S.MapVote));
        Row(Y+=Step,TEXT("Beam timing"),S.Frozen ? TEXT("Frozen") : Vote(S.TimingVote));
        Row(Y+=Step,TEXT("Residual"),FString::Printf(TEXT("%+.1f"),S.Residual),TEXT("m"));
        if(Beams)
        {
            Row(Y+=Step,TEXT("Primary range"),FString::Printf(TEXT("%.1f"),S.Range1),TEXT("m"));
            Row(Y+=Step,TEXT("Forward range"),FString::Printf(TEXT("%.1f"),S.Range2),TEXT("m"));
        }
        if(Sim.ShowMap) Map(1,1114,Top+36,304,180);
        if(Done || !S.EngineOn) Outcome(1,415,Sim.GraphVisible() ? Top : H-142,610);
    }

    void Outcome(int Side,double X,double Y,double W)
    {
        const auto& Lane=Sim.Lanes[Side];
        const auto& R=Lane.Simulation->Result();
        Rect(X,Y,W,42,Panel);
        Text(X+15,Y+21,Lane.Contact ? (R.Safe ? TEXT("Safe touchdown") : TEXT("Hard impact")) :
             TEXT("Engine cutoff"),17,Lane.Contact ? (R.Safe ? Safe : Red) : Amber,true);
        Right(X+W-15,Y+21,Lane.Contact ?
            FString::Printf(TEXT("T+ %.2f s      %.2f m/s down      %.1f m miss"),R.Time,R.VerticalSpeed,R.Miss) :
            FString::Printf(TEXT("%.1f m above ground"),R.CutoffAgl),15);
    }

    void Instruments(int Side)
    {
        const auto& Lane=Sim.Lanes[Side];
        const FlightRow& S=Lane.Sample;
        const auto& R=Lane.Simulation->Result();
        const bool Done=Lane.Contact;
        const double X=Side*720+20, Top=Sim.Recording ? 75 : 66;
        const double Bottom=H-(Sim.Recording ? 110 : 96);
        const bool Maps=!Sim.Recording && Sim.ShowMap;
        const double HeaderWidth=Maps ? 458 : 680;
        Rect(X,Top,HeaderWidth,60,Panel);
        Text(X+14,Top+18,Side ? TEXT("B   Adaptive controller") : TEXT("A   Latch controller"),17,White,true);
        Right(X+HeaderWidth-14,Top+18,State(S),15,S.State==Belief::SensorFault ? Amber : White);
        FString Evidence=Side ? TEXT("Two beams and onboard map") : TEXT("Single beam");
        if (S.Call!=Verdict::NoEvent)
            Evidence=!Side ? TEXT("Range rejected, propagating inertial estimate") :
                S.Frozen ? TEXT("Frozen range detected") :
                FString::Printf(TEXT("Map   %s        Beam timing   %s"),Vote(S.MapVote),Vote(S.TimingVote));
        else if(Side && Sim.Case==5 && Sim.Config.MapCompensation) Evidence=TEXT("Two beams with terrain correction");
        Text(X+14,Top+42,Evidence,14,Muted);
        if(Maps) Map(Side,X+476,Top,204,116);
        if(Sim.GraphVisible())
        {
            if(Done || !S.EngineOn)
            {
                Rect(X,Top+62,HeaderWidth,35,Panel);
                Text(X+14,Top+79,Done ? (R.Safe ? TEXT("Safe touchdown") : TEXT("Hard impact")) :
                     TEXT("Engine cutoff"),15,Done ? (R.Safe ? Safe : Red) : Amber,true);
                Right(X+HeaderWidth-14,Top+79,Done ?
                    FString::Printf(TEXT("%.2f s     %.2f m/s down     %.1f m miss"),R.Time,R.VerticalSpeed,R.Miss) :
                    FString::Printf(TEXT("%.1f m above ground"),R.CutoffAgl),14);
            }
            else
            {
                Rect(X,Top+62,HeaderWidth,31,Panel);
                Text(X+14,Top+77,FString::Printf(TEXT("AGL est.  %.1f m      Down  %.2f m/s      Thrust  %.0f N"),
                        S.AglEst,-S.Vel.Z,S.Thrust),14,White);
            }
            return;
        }

        double Y=Bottom-92;
        if (Done || !S.EngineOn) Outcome(Side,X,Y-47,680);
        else if (Sim.ShowBeams || Sim.View==1)
        {
            Rect(X,Y-36,Side ? 352 : 175,32,Panel);
            Text(X+15,Y-20,FString::Printf(TEXT("Primary   %.1f m"),S.Range1),14,White);
            if (Side) Text(X+173,Y-20,FString::Printf(TEXT("Forward   %.1f m"),S.Range2),14,White);
        }
        Rect(X,Y,680,92,Panel);
        auto Value=[&](int i,const TCHAR* Label,FString Number){
            Text(X+15+i*134,Y+17,Label,13,Muted);
            Text(X+15+i*134,Y+41,Number,20,White);
        };
        Value(0,TEXT("Clearance (m)"),FString::Printf(TEXT("%.1f"),Done ? 0. : S.AglTrue));
        Value(1,TEXT("Est. AGL (m)"),FString::Printf(TEXT("%.1f"),S.AglEst));
        Value(2,TEXT("Descent (m/s)"),FString::Printf(TEXT("%.2f"),Done ? R.VerticalSpeed : -S.Vel.Z));
        Value(3,TEXT("Lateral (m/s)"),FString::Printf(TEXT("%.2f"),Done ? R.HorizontalSpeed :
            FMath::Sqrt(S.Vel.X*S.Vel.X+S.Vel.Y*S.Vel.Y)));
        Value(4,TEXT("Thrust (N)"),Done ? TEXT("Ended") : !S.EngineOn ? TEXT("Off") :
            FString::Printf(TEXT("%.0f"),S.Thrust));
        Rect(X+15,Y+60,650,1,Rule);
        const double Error=S.AglEst-(Done ? 0. : S.AglTrue);
        Text(X+15,Y+76,FString::Printf(TEXT("AGL error   %+.1f m"),Error),14,FMath::Abs(Error)>10 ? Amber : Muted);
        Text(X+208,Y+76,FMath::Abs(S.AglLow-S.AglHigh)>.01 ?
            FString::Printf(TEXT("Fly %.1f m    Cut %.1f m"),S.AglLow,S.AglHigh) :
            FString::Printf(TEXT("Residual   %+.1f m"),S.Residual),14,Muted);
        Right(X+665,Y+76,Lane.CutTime>=0 && Lane.CutTime<=Sim.Time ?
            FString::Printf(TEXT("Cut at %.1f m AGL"),R.CutoffAgl) : Done ? TEXT("Contact under thrust") :
            FString::Printf(TEXT("Tilt   %.1f deg"),TiltAngle(S.Att)/DegToRad),14,Muted);
    }

    void Story()
    {
        const bool Atlas = Sim.Case == 5;
        const bool Warp = Atlas ? Sim.Time >= 10 && Sim.Time < 46 : Sim.Time >= 8 && Sim.Time < 44;
        Rect(0,0,1440,64,Night);
        Text(26,32,TEXT("Lunar descent     /     6-DOF"),18,White,true);
        Text(720,32,Atlas ? TEXT("Atlas Crater, northwest rim") : TEXT("Terrain change or sensor fault?"),22,White,true,true);
        Text(1183,32,FString::Printf(TEXT("T+ %05.2f s      /      %s"),Sim.Time,
             Sim.Finished ? TEXT("END") : Warp ? TEXT("6x") : TEXT("1x")),18,White,true);
        if (!Sim.Single) Rect(719,64,2,H-64,Night);
        Rect(0,H-97,1440,97,Night);
        Rect(0,H-97,1440*FMath::Min(1.,Sim.Time/65.),3,White);
        FString Caption;
        const FDescentLane& A = Sim.Lanes[0];
        const FDescentLane& B = Sim.Lanes[1];
        if (Sim.Finished)
            Caption = TEXT("Touchdown limits   /   3 m/s vertical     +     1 m/s lateral     +     10 degrees tilt");
        else if (A.Contact)
            Caption = TEXT("The latch controller has reached the surface.");
        else if (!A.Sample.EngineOn)
            Caption = FString::Printf(TEXT("The latch controller cut thrust %.1f m above the surface."),A.Simulation->Result().CutoffAgl);
        else if (Atlas && Sim.Time < 6)
            Caption = TEXT("The ground falls about 66 m over this 505 m approach.");
        else if (Atlas && Sim.Time < 10)
            Caption = TEXT("Both altimeter beams intersect the same measured surface used for footpad contact.");
        else if (Atlas && Sim.Time < 46)
            Caption = TEXT("A coarser onboard map corrects for the slope before the altitude filter updates.");
        else if (Sim.Time > 43)
            Caption = TEXT("Watch the true height and the onboard estimate as the engines approach cutoff.");
        else if (Sim.Time > 15)
            Caption = TEXT("Both vehicles brake toward the same target. The controllers disagree on height.");
        else if (B.Sample.State == Belief::Terrain)
            Caption = TEXT("The map and the second beam agree. The adaptive controller accepts the drop.");
        else if (Sim.Time > 3)
            Caption = TEXT("The forward beam crosses the edge first. Watch the two range readings.");
        else
            Caption = TEXT("Two controllers fly over the same 40 m cliff. Can they tell why the range jumps?");
        Text(720,H-57,Caption,23,White,true,true);
        Text(720,H-23,Atlas ? TEXT("NASA LOLA + JAXA KAGUYA    /    SLDEM2015    /    github.com/Zsalh/lander-terrain-or-fault") :
             TEXT("C++ SIMULATION     /     SYNTHETIC TERRAIN     /     github.com/Zsalh/lander-terrain-or-fault"),14,Muted,true,true);
    }

    void Plots();

    void Controls()
    {
        const double Y=H-78;
        Rect(0,Y,1440,78,Night);
        Rect(0,Y,1440,1,Rule);
        const double Start=26, Width=1388;
        bool Hot=Hit(Start,Y,Width,31);
        if(Click && Hot && !Menu) Dragging=true;
        if(!Held) Dragging=false;
        if(Dragging)
        {
            Sim.Playing=false;
            Sim.Seek(FMath::Clamp((Mouse.X-Start)/Width,0.,1.)*Sim.Duration);
        }
        auto X=[&](double Time){return Start+Time*Width/Sim.Duration;};
        Rect(Start,Y+10,Width,2,Rule);
        Rect(Start,Y+10,X(Sim.Time)-Start,2,White);
        for(double T=0;T<=Sim.Duration;T+=5)
        {
            Rect(X(T),Y+7,1,8,Dim);
            if(FMath::Fmod(T,Sim.Duration>120 ? 20. : 10.)==0.)
                Text(X(T),Y+24,FString::Printf(TEXT("%.0f s"),T),12,Dim,false,true);
        }
        for(int i=Sim.Single ? 1 : 0;i<2;++i)
        {
            const auto& L=Sim.Lanes[i];
            if(L.AlertTime>=0 && L.AlertTime<=Sim.Time) Rect(X(L.AlertTime)-1,Y+5,2,12,Amber);
            if(L.CutTime>=0 && L.CutTime<=Sim.Time) Rect(X(L.CutTime)-1,Y+5,2,12,Red);
        }
        Rect(X(Sim.Time)-2,Y+3,4,16,White);
        if(Hot)
        {
            double Tip=FMath::Clamp(Mouse.X,42.,1398.);
            Rect(Tip-38,Y-26,76,26,Night);
            Text(Tip,Y-13,FString::Printf(TEXT("%.1f s"),(Mouse.X-Start)*Sim.Duration/Width),14,White,false,true);
        }
        auto Command=[&](double Left,double W,int Key,const TCHAR* Label,const TCHAR* Shortcut)
        {
            bool Hover=Hit(Left,Y+31,W,43);
            if(Hover) Rect(Left,Y+32,W,40,Hex(0x2C3034));
            Text(Left+12,Y+52,Label,15,White);
            Right(Left+W-12,Y+52,FString::Printf(TEXT("[%s]"),Shortcut),12,Hover ? White : Dim);
            if(Hover && Click && !Menu) Sim.Action(Key);
        };
        const TCHAR* Rates[]={TEXT("0.25x"),TEXT("1x"),TEXT("2x"),TEXT("4x")};
        Command(12,125,0,Sim.Finished ? TEXT("Replay") : Sim.Playing ? TEXT("Pause") : TEXT("Play"),TEXT("Space"));
        Command(147,97,1,TEXT("Reset"),TEXT("R"));
        Command(252,99,2,Rates[Sim.Speed],TEXT("Tab"));
        Rect(370,Y+40,1,23,Rule);
        Command(391,98,6,TEXT("Event"),TEXT("J"));
        Command(500,126,7,TEXT("Approach"),TEXT("F"));
        Rect(646,Y+40,1,23,Rule);
        Command(666,126,3,Views[Sim.View],TEXT("C"));
        Command(800,111,4,TEXT("Beams"),TEXT("B"));
        Command(921,92,16,TEXT("Map"),TEXT("M"));
        Command(1023,147,9,Sim.Single ? TEXT("Compare") : TEXT("Single view"),TEXT("V"));
        Rect(1189,Y+40,1,23,Rule);
        Command(1203,99,8,TEXT("Hide UI"),TEXT("H"));
        Command(1310,116,18,TEXT("Graph"),TEXT("G"));
    }
};

#include "AltitudePlot.inl"
}

void ADescentHUD::DrawHUD()
{
    Super::DrawHUD();
    auto* Sim=GetWorld() ? GetWorld()->GetAuthGameMode<ADescentMode>() : nullptr;
    if(!Sim || !Sim->Lanes[0].Simulation || !Canvas || Canvas->SizeX<=0) return;
    auto* PC=GetWorld()->GetFirstPlayerController();
    if(PlayerOwner!=PC) return;
    float MX=-1,MY=-1;
    PC->GetMousePosition(MX,MY);
    const double Scale=Canvas->SizeX/(Sim->Single ? 1440. : 720.);
    const bool Down=PC->IsInputKeyDown(EKeys::LeftMouseButton);
    bool Click=Down && !WasDown;
    WasDown=Down;
    // Keep the live readout on the current tick. After seeking, wait for
    // deliberate pointer movement before inspecting the rescaled graph.
    if(LastMouse.X>=0 && LastMouse!=FVector2D(MX,MY)) PlotHover=true;
    LastMouse=FVector2D(MX,MY);
    if(Down || Sim->Playing || !Sim->GraphVisible() || Scrubbing) PlotHover=false;
    if(Sim->Clean)
    {
        MenuOpen=Scrubbing=false;
        return;
    }
    if(!Sim->Recording && Sim->ShowMap && Sim->Ground.Grid && !Overview)
    {
        FVector2D Aim(Sim->Config.Guidance.TargetX,Sim->Config.Guidance.TargetY);
        Overview=Regional.Build(*Sim->Ground.Grid,Aim*.5);
        Detail=LocalSite.Build(*Sim->Ground.Grid,Aim);
        Orbital=LoadObject<UTexture2D>(nullptr,TEXT("/Game/Lunar/T_AtlasNAC.T_AtlasNAC"));
    }
    Display D{Canvas,*Sim,Scale,Canvas->SizeY/Scale,LastMouse/Scale,Click,Down,Click || PlotHover,
              MenuOpen,Scrubbing,Overview.Get(),Detail.Get(),Orbital.Get()};
    if(Sim->Recording) D.Story();
    else D.Header();
    if(!Sim->Single) { D.Instruments(0); D.Instruments(1); }
    else if(!Sim->Recording) D.FlightDeck();
    if(Sim->GraphVisible()) D.Plots();
    if(!Sim->Recording) { D.Controls(); D.Scenarios(); }
}
