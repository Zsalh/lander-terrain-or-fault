// Included after Display in Instruments.cpp. The plot reads the same log as
// the vehicle renderer. A look-ahead row for interpolation is never plotted.
namespace Altitude
{
const Ink Filter=Hex(0x78BDEB), Second=Hex(0x96CEAA), Grid=Hex(0x373C42);

double Value(const FlightRow& R,int Channel,bool Slant)
{
    switch(Channel)
    {
        case 0: return R.AglTrue;
        case 1: return Slant ? R.Range1 : R.Trace.Primary;
        case 2: return R.Trace.KalmanAgl;
        default: return Slant ? R.Range2 : R.Trace.Forward;
    }
}

const TCHAR* Title(const FlightRow& R)
{
    if(R.Trace.Cut) return TEXT("Engine cutoff");
    if(R.Trace.Changed)
        return R.State==Belief::Terrain ? TEXT("Terrain accepted") :
               R.State==Belief::SensorFault ? TEXT("Sensor fault") : TEXT("Decision reopened");
    return R.Trace.FreezeDetected ? TEXT("Frozen range") : TEXT("Jump confirmed");
}

Ink Mark(const FlightRow& R)
{
    if(R.Trace.Cut) return Red;
    if(!R.Trace.Changed || R.State==Belief::Unresolved) return Amber;
    return R.State==Belief::Terrain ? Second : Red;
}

FString Why(const FlightRow& R,int Side)
{
    const auto& D=R.Trace;
    if(D.Cut)
        return FString::Printf(TEXT("%d estimates at or below %.2f m. Cut input %.2f m, true clearance %.1f m."),
                               D.CutN,D.CutLimit,D.CutInput,R.AglTrue);
    if(D.Alert && !Side)
        return FString::Printf(TEXT("First jump at %.2f s. %d samples beyond %.1f m. Latch rejects range permanently."),
                               D.Onset,D.ConfirmN,D.Threshold);
    if(D.FreezeDetected && !D.Changed)
        return TEXT("Range rate no longer follows descent. Primary beam disabled.");
    if(D.Changed)
    {
        FString Votes=R.MapVote==Verdict::Terrain ? TEXT("Map matches. ") :
            R.MapVote==Verdict::Fault ? TEXT("Map mismatch. ") : TEXT("Map inconclusive. ");
        if(R.Frozen) Votes=TEXT("Range rate inconsistent with descent.");
        else if(R.TimingVote==Verdict::Terrain)
            Votes+=FString::Printf(TEXT("Forward beam led by %.1f s."),D.MatchedLead);
        else if(R.TimingVote==Verdict::Fault) Votes+=TEXT("No valid beam lead.");
        else Votes+=TEXT("Timing inconclusive.");
        return FString::Printf(TEXT("%s %d consecutive %s votes."),*Votes,D.Required,
            R.State==Belief::Unresolved ? TEXT("contradictory") :
            R.State==Belief::Terrain ? TEXT("terrain") : TEXT("fault"));
    }
    return FString::Printf(TEXT("Onset %.2f s. %d samples beyond %.1f m. Confirming deviation %+.1f m."),
        D.Onset,D.ConfirmN,D.Threshold,D.Excursion);
}

// The two panels use one time axis and one vertical scale, including
// negative estimates, the last physics contact and both sensor channels.
struct Series
{
    const FlightResult* Result=nullptr;
    int First=0, End=0;
    int Index(double T) const
    {
        const auto& Log=Result->Log;
        return FMath::Max(0,int(std::upper_bound(Log.begin(),Log.begin()+End,T+1.e-8,
            [](double Time,const FlightRow& R){return Time<R.Time;})-Log.begin())-1);
    }
};
}

void Display::Plots()
{
    using namespace Altitude;
    const int FirstSide=Sim.Single ? 1 : 0;
    const double Height=FMath::Clamp(H*.28,184.,232.);
    const double Top=H-78-Height;
    const double Y0=Top+36, Y1=Top+Height-72;
    const double Width=Sim.Single ? 952. : 720.;
    const double W=Width-82;
    const double EndTime=FMath::Max(Sim.Recent ? 6. : 10.,Sim.Time);
    const double BeginTime=Sim.Recent ? EndTime-6. : 0.;
    const double Duration=EndTime-BeginTime;
    const double Tick=Sim.Recent ? 1. : Duration<=16 ? 2. : Duration<=40 ? 5. : Duration<=80 ? 10. : 20.;
    auto Left=[&](int Side){return (Side-FirstSide)*Width+56.;};
    double Low=1.e12, High=-1.e12;
    Series Flights[2];
    double Cursor=Sim.Time;
    bool Inspect=false;
    for(int Side=FirstSide;Side<2;++Side)
    {
        Series& P=Flights[Side];
        P.Result=&Sim.Lanes[Side].Simulation->Result();
        const auto& Log=P.Result->Log;
        P.End=int(std::upper_bound(Log.begin(),Log.end(),Sim.Time,
            [](double Time,const FlightRow& R){return Time<R.Time;})-Log.begin());
        P.First=int(std::lower_bound(Log.begin(),Log.begin()+P.End,BeginTime,
            [](const FlightRow& R,double Time){return R.Time<Time;})-Log.begin());
        for(int i=P.First;i<P.End;++i)
        for(int c=0;c<3+Side;++c)
        {
            double A=Value(Log[i],c,Sim.RawRange);
            Low=FMath::Min(Low,A);
            High=FMath::Max(High,A);
        }
        if(Sim.Lanes[Side].Contact && P.Result->Time>=BeginTime)
        {
            Low=FMath::Min(Low,0.);
            High=FMath::Max(High,0.);
        }
        if(!Menu && InspectPlot && Hit(Left(Side),Y0-4,W,Y1-Y0+20))
        {
            Inspect=true;
            Cursor=FMath::Min(Sim.Time,BeginTime+(Mouse.X-Left(Side))*Duration/W);
            // Snap to nearby events before selecting the nearest onboard tick.
            double Nearest=6.*Duration/W, Pick=Log[P.Index(Cursor+.05)].Time;
            for(int i=P.First;i<P.End;++i)
            {
                double Distance=FMath::Abs(Log[i].Time-Cursor);
                if(Log[i].Trace.Event() && Distance<Nearest)
                {
                    Pick=Log[i].Time;
                    Nearest=Distance;
                }
            }
            if(Sim.Lanes[Side].Contact && FMath::Abs(Cursor-P.Result->Time)<Nearest) Pick=P.Result->Time;
            Cursor=FMath::Clamp(Pick,BeginTime,Sim.Time);
        }
    }
    if(High<Low) { Low=0; High=10; }
    double Step=1.;
    for(double Interval : {2.,5.,10.,20.,25.,50.,100.,150.,200.,250.,500.,1000.,2000.})
    {
        Step=Interval;
        if((High-Low)<=3.8*Step) break;
    }
    Low=FMath::FloorToDouble(Low/Step)*Step;
    High=FMath::Max(Low+2*Step,FMath::CeilToDouble(High/Step)*Step);
    auto Y=[&](double A){return Y1-(Y1-Y0)*(A-Low)/(High-Low);};
    const Ink Colors[]={White,Amber,Filter,Second};
    const TCHAR* Names[]={TEXT("True"),TEXT("Primary"),TEXT("Kalman"),TEXT("Forward")};
    Rect(0,Top,1440,Height,Hex(0x101317,.97f));
    Rect(0,Top,1440,1,Rule);
    Rect(Width,Top+10,1,Height-20,Rule);
    double SeekTo=(Inspect && Click) ? Cursor : -1.;
    int Request=0;
    for(int Side=FirstSide;Side<2;++Side)
    {
        const auto& P=Flights[Side];
        const auto& R=*P.Result;
        const auto& Log=R.Log;
        const double X0=Left(Side), X1=X0+W, Base=X0-38;
        auto X=[&](double T){return X0+W*(T-BeginTime)/Duration;};
        const int Index=P.Index(Cursor);
        const FlightRow& Sample=Log[Index];
        const bool Done=R.Landed && Cursor>=R.Time;
        const double SampleTime=Done ? R.Time : Sample.Time;
        Text(Base,Top+17,Sim.RawRange ? TEXT("Range / AGL (m)") : TEXT("Altitude (m)"),14,White,true);
        for(int c=0;c<3+Side;++c)
        {
            const double Start=Base+116+c*(Sim.Single ? 164. : 111.);
            double Reading=Done && c==0 ? 0. : Value(Sample,c,Sim.RawRange);
            Text(Start,Top+17,FString::Printf(TEXT("%s  %.1f"),Names[c],Reading),13,Colors[c],true);
        }
        Right(X1,Top+17,FString::Printf(TEXT("%s %.2f s"),Inspect ? TEXT("At") : TEXT("T+"),SampleTime),14,Inspect ? Amber : White);
        for(double A=Low;A<=High;A+=Step)
        {
            Rect(X0,Y(A),W,1,A==0 ? Dim : Grid);
            Right(X0-8,Y(A),FString::Printf(TEXT("%.0f"),A),12,Muted);
        }
        for(double T=FMath::CeilToDouble(BeginTime/Tick)*Tick;T<=EndTime;T+=Tick)
        {
            Rect(X(T),Y0,1,Y1-Y0,Grid);
            Text(X(T),Y1+13,FString::Printf(TEXT("%.0f s"),T),12,Muted,false,true);
        }
        // Layer solid truth, dashed posterior and discrete instrument
        // samples. Coincident curves share coordinates, without offsets.
        for(int c : {0,2,3,1})
        {
            if(c==3 && !Side) continue;
            for(int i=P.First;i<P.End;++i)
            {
                const double U=X(Log[i].Time), V=Y(Value(Log[i],c,Sim.RawRange));
                if(i>P.First)
                {
                    double U0=X(Log[i-1].Time), V0=Y(Value(Log[i-1],c,Sim.RawRange));
                    if(c==0 || c==1)
                        Line(U0,V0,U,V,c==0 ? 3.5 : 1.,Colors[c]);
                    else
                    {
                        // Screen-space dashes keep steep jumps visible at every zoom.
                        double Pitch=c==2 ? 12. : 8., Dash=c==2 ? 8. : 4.;
                        double Weight=c==2 ? 2.5 : 1.5;
                        if(FMath::Abs(V-V0)>4.)
                            Line(U0,V0,U,V,Weight,Colors[c]);
                        else for(double Start=X0+Pitch*FMath::FloorToDouble((U0-X0)/Pitch);Start<U;Start+=Pitch)
                        {
                            double L=FMath::Max(Start,U0), End=FMath::Min(Start+Dash,U);
                            if(L<End)
                                Line(L,V0+(V-V0)*(L-U0)/(U-U0),End,V0+(V-V0)*(End-U0)/(U-U0),Weight,Colors[c]);
                        }
                    }
                }
                if(c==1 && (i%FMath::Max(1,FMath::RoundToInt(48.*Duration/W))==0))
                    Rect(U-1,V-1,2,2,Amber);
            }
        }
        if(Sim.Lanes[Side].Contact && R.Time>=BeginTime)
        {
            const auto& Last=Log.back();
            if(Last.Time>=BeginTime) Line(X(Last.Time),Y(Last.AglTrue),X(R.Time),Y(0),2,White);
            Rect(X(R.Time)-2,Y(0)-2,4,4,White);
        }
        int Latest=-1, Previous=-1;
        for(int i=0;i<P.End;++i)
        {
            const auto& Row=Log[i];
            if(!Row.Trace.Event()) continue;
            if(i<=Index)
            {
                Previous=Latest;
                Latest=i;
            }
            if(i<P.First) continue;
            const Ink Color=Mark(Row);
            const double U=X(Row.Time);
            for(double V=Y0;V<Y1-3;V+=7) Rect(U-.7,V,1.4,4,Color);
            Rect(U-2.5,Y0-2,5,5,Color);
        }
        if(SampleTime>=BeginTime)
        {
            double U=X(SampleTime);
            if(Inspect) Rect(U-.5,Y0,1,Y1-Y0,Muted);
            for(int c=0;c<3+Side;++c)
            {
                if(Done && c!=0) continue;
                double V=Y(Done ? 0. : Value(Sample,c,Sim.RawRange));
                Rect(U-2,V-2,4,4,Colors[c]);
            }
        }

        // Keep the explanation tied to the event row, even if the evidence
        // changes later. The residual readout follows the inspected sample.
        const double Footer=Y1+37;
        Rect(Base,Footer-13,Width-36,1,Grid);
        if(Latest>=0)
        {
            const auto& E=Log[Latest];
            Text(Base,Footer,FString::Printf(TEXT("%.2f s    %s"),E.Time,Title(E)),14,Mark(E),true);
            Text(Base,Footer+21,Why(E,Side),14,White);
            if((E.Trace.Cut || E.Trace.FreezeDetected) && Previous>=0)
                Text(Base+209,Footer,FString::Printf(TEXT("%.2f s  %s"),Log[Previous].Time,Title(Log[Previous])),13,Muted);
            else if(E.Trace.Changed && Side)
                Text(Base+209,Footer,FString::Printf(TEXT("Jump onset  %.2f s"),E.Trace.Onset),13,Muted);
            else if(Side && Sample.State==Belief::Unresolved && Sample.Trace.Votes>0)
                Text(Base+209,Footer,FString::Printf(TEXT("%s votes   %d / %d"),Display::Vote(Sample.Call),
                    Sample.Trace.Votes,Sample.Trace.Required),13,Muted);
        }
        else
        {
            Text(Base,Footer,TEXT("Tracking"),14,White,true);
            FString Info=Side && Sim.Case==5 && Sim.Config.MapCompensation ?
                FString::Printf(TEXT("Map correction %+.1f m at the primary footprint. No confirmed jump."),Sample.Trace.MapAdjustment) :
                FString::Printf(TEXT("Waiting for %d deviations in a row beyond %.1f m from the residual baseline."),
                    Sample.Trace.ConfirmN,Sample.Trace.Threshold);
            Text(Base,Footer+21,Info,14,Muted);
        }
        Right(X1,Footer,FString::Printf(TEXT("Residual  %+.2f m"),Sample.Residual),13,Muted);
        auto StepButton=[&](double U,bool Forward)
        {
            bool Hot=Hit(U-4,Footer+9,72,23);
            Text(U,Footer+21,Forward ? TEXT("Next  ]") : TEXT("[  Prev"),13,Hot ? White : Muted,true);
            if(Hot && Click && !Menu) Request=Forward ? 22 : 21;
        };
        StepButton(X1-113,false);
        StepButton(X1-45,true);
        if(!Sim.Single) continue;

        // Single view has space for a selectable event history and the
        // unmodified slant ranges alongside the projected measurements.
        const double L=Width+24;
        Text(L,Top+18,TEXT("Decision history"),16,White,true);
        Right(1416,Top+18,TEXT("Select an event to pause"),13,Muted);
        Rect(L,Top+34,1416-L,1,Rule);
        int Lines=0;
        auto Entry=[&](double Time,const TCHAR* Label,Ink Color,FString DetailText)
        {
            double V=Top+52+Lines*23;
            bool Hot=Hit(L-4,V-11,1420-L,22);
            if(Hot) Rect(L-4,V-11,1420-L,22,Rule);
            Text(L,V,FString::Printf(TEXT("%.2f s"),Time),14,Muted);
            Text(L+79,V,Label,14,Color,true);
            Right(1416,V,DetailText,13,Muted);
            if(Hot && Click && !Menu) SeekTo=Time;
            ++Lines;
        };
        if(Sim.Lanes[Side].Contact)
            Entry(R.Time,R.Safe ? TEXT("Safe touchdown") : TEXT("Hard impact"),R.Safe ? Safe : Red,
                  FString::Printf(TEXT("%.2f m/s down"),R.VerticalSpeed));
        for(int i=P.End-1;i>=0 && Lines<(Height-103)/23.;--i)
        {
            const auto& E=Log[i];
            if(!E.Trace.Event()) continue;
            FString Extra=E.Trace.Cut ? FString::Printf(TEXT("%.1f m clearance"),E.AglTrue) :
                E.Trace.Changed ? FString::Printf(TEXT("%d votes"),E.Trace.Required) :
                E.Trace.FreezeDetected ? FString(TEXT("Beam disabled")) :
                FString::Printf(TEXT("%+.1f m deviation"),E.Trace.Excursion);
            Entry(E.Time,Title(E),Mark(E),Extra);
        }
        if(!Lines)
        {
            Text(L,Top+58,TEXT("No jump confirmed"),14,White);
            Text(L,Top+82,FString::Printf(TEXT("Threshold   %.1f m for %d consecutive samples"),
                Sample.Trace.Threshold,Sample.Trace.ConfirmN),14,Muted);
        }
        Rect(L,Footer-13,1416-L,1,Grid);
        Text(L,Footer,FString::Printf(TEXT("Slant ranges      Primary %.1f m       Forward %.1f m"),Sample.Range1,Sample.Range2),14,Muted);
        Text(L,Footer+21,FString::Printf(TEXT("Kalman datum   %.1f m        Control AGL   %.1f m"),Sample.Trace.Posterior,Sample.AglEst),14,Muted);
    }
    // Do not advance the log or invalidate references until both plots
    // have finished drawing the same instant.
    if(Request) Sim.Action(Request);
    else if(SeekTo>=0.) {Sim.Playing=false; Sim.Seek(SeekTo);}
}
