#include "DescentMode.h"
#include "Geometry.h"
#include "sensors/slantrange.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include <algorithm>

using namespace Lunar;

static void Airframe(MeshData& Body, MeshData& Nozzle, MeshData& Antenna, int Side, const VehicleParams& Vehicle)
{
    MeshData* Active=&Body;
    constexpr uint32 Gold = 0xCB8941, Pearl = 0xDEDAD0, Iron = 0x282B30, Silver = 0x989FA4;
    const FVector Z(0,0,1);
    FRandomStream Rng(73);
    auto Rod = [&](FVector A, FVector B, double R, uint32 Paint)
    {
        Active->Tube(A,B,R,R,Color(Paint),12);
    };
    auto Face = [&](FVector P, FVector U, FVector V, uint32 Paint)
    {
        Active->Triangle(P-U-V,P+U-V,P+U+V,Color(Paint));
        Active->Triangle(P-U-V,P+U+V,P-U+V,Color(Paint));
    };

    // Carbon engine skirt, heat shield and expansion bell with cooling bands.
    Active->Drum(-.49,-.39,.75,.89,Iron,16);
    Active->Drum(-.4,-.36,.92,.92,Silver,16);
    Active=&Nozzle;
    Active->Drum(-.58,-.45,.17,.32,Silver,32);
    for (int k=0;k<12;++k)
    {
        auto Radius = [](int n){return .14+.185*FMath::Pow(n/12.,1.42);};
        Active->Drum(-.58-(k+1)*.035,-.58-k*.035,Radius(k+1),Radius(k),k%3==0 ? 0x55514E : Iron,40);
    }
    Active->Drum(-1.013,-.99,.326,.326,Silver,48);
    Active->Drum(-1.014,-1.013,.307,.307,0x08090B,48);
    Active=&Body;
    // Stiffened octagonal bus with hand-wrinkled blanket facets.
    Active->Drum(-.36,.37,.84,.84,Iron,8);
    Active->Drum(.33,.41,.93,.93,Silver,8);
    Active->Drum(.41,.46,.90,.90,Iron,8);
    Active->Drum(.46,.89,.63,.59,Pearl,8);
    Active->Drum(.86,.94,.64,.64,Iron,8);
    Active->Drum(.94,.97,.59,.59,Silver,8);
    for (int i=0;i<8;++i)
    {
        double A = (i+.5)*UE_PI/4;
        FVector X(FMath::Cos(A),FMath::Sin(A),0), Y(-X.Y,X.X,0);
        auto Blanket = [&](int u, int v)
        {
            double wrinkle = .006*FMath::Sin(u*1.42+v*.71)+Rng.FRandRange(-.012,.012);
            const double Du=(u==0 || u==14) ? 0 : Rng.FRandRange(-.017,.017);
            const double Dv=(v==0 || v==14) ? 0 : Rng.FRandRange(-.017,.017);
            return (.851+wrinkle)*X + ((u-7)*.049+Du)*Y + ((v-7)*.048+Dv)*Z;
        };
        FVector Prev[15];
        for(int v=0; v<=14; ++v)
        {
            FVector Left = FVector::ZeroVector, Old = FVector::ZeroVector;
            for(int u=0; u<=14; ++u)
            {
                FVector P = Blanket(u,v);
                if (u && v)
                {
                    Active->Triangle(Old,Prev[u],P,Color(Gold)*Rng.FRandRange(.58,1.28));
                    Active->Triangle(Old,P,Left,Color(Gold)*Rng.FRandRange(.71,1.21));
                }
                if (v) Old = Prev[u];
                Prev[u] = P;
                Left = P;
            }
        }
        Rod(.858*X+.35*Y-.36*Z,.858*X+.35*Y+.35*Z,.019,Silver);
        for(double H : {-.34,.31}) Rod(.869*X-.36*Y+H*Z,.869*X+.36*Y+H*Z,.014,Iron);
        FVector Panel = .602*X+.665*Z;
        Face(Panel,.228*Y,.171*Z,Silver);
        if (i%2)
        {
            // Dark photovoltaic cells and fine bus bars.
            for(int j=-3;j<=3;++j)
                for(int k=-2;k<=2;++k)
                    Face(Panel+.006*X+.061*j*Y+.062*k*Z,.029*Y,.029*Z,
                         (k+j)%2 ? 0x172535 : 0x1F3144);
        }
        else
        {
            Face(Panel+.006*X,.216*Y,.158*Z,Pearl);
            Face(Panel+.009*X-.10*Y,.057*Y,.056*Z,Iron);
            Rod(Panel-.1*Y,Panel-.1*Y+.08*X,.045,0x172131);
            for(int k=-3;k<=3;++k)
                Rod(Panel+.015*X+.012*Y+.024*k*Z,Panel+.015*X+.17*Y+.024*k*Z,.006,Iron);
        }
        for (int j=-3;j<=3;++j)
            Rod(.86*X+.09*j*Y+.37*Z,.887*X+.09*j*Y+.37*Z,.009,Iron);
    }
    for (int i=0; i<4; ++i)
    {
        const Vec3 Pad = PadOffset(i,Vehicle);
        FVector X=FVector(Pad.X,Pad.Y,0).GetSafeNormal(), Y(-X.Y,X.X,0);
        // External tanks, plumbing, retention straps and attitude jets.
        FVector P=.85*Y;
        for(int k=0;k<16;++k)
        {
            const double A=k*UE_PI/16,B=(k+1)*UE_PI/16;
            Active->Tube(P+.32*FMath::Cos(B)*Z,P+.32*FMath::Cos(A)*Z,
                   .232*FMath::Sin(B),.232*FMath::Sin(A),Color(0xB2B1AA),28);
        }
        Rod(P-.024*Z,P+.024*Z,.239,Iron);
        Rod(P+.29*Z,P+.39*Z,.086,Gold);
        for (int Sign : {-1,1})
        {
            Active->Tube(P+.36*Z+Sign*.06*X,P+.36*Z+Sign*.185*X,.023,.057,Color(Iron),24);
            for (int j=0;j<16;++j)
            {
                auto Pipe=[&](int k){
                    double T = k*UE_PI/16.;
                    return P+.347*FMath::Cos(T)*Z+.255*FMath::Sin(T)*(Sign*.72*X+.72*Y);
                };
                Rod(Pipe(j),Pipe(j+1),.012,Silver);
            }
        }
    }
    Active=&Antenna;
    FVector Hub(-.31,.1,1.19), D=FVector(-.38,.66,.65).GetSafeNormal(), U,V;
    D.FindBestAxisVectors(U,V);
    V = D ^ U;
    Rod(Hub-.23*Z,Hub,.056,Iron);
    auto Dish=[&](int i,int j){
        double r=.365*i/9., t=2*UE_PI*j/48.;
        return Hub+r*(U*FMath::Cos(t)+V*FMath::Sin(t))+.72*r*r*D;
    };
    for(int j=0;j<48;++j)
    {
        for(int i=0;i<9;++i)
        {
            FVector A=Dish(i,j), B=Dish(i+1,j), C=Dish(i+1,j+1), E=Dish(i,j+1);
            Active->Triangle(A,B,C,Color(Pearl)); Active->Triangle(A,C,E,Color(Pearl));
            Active->Triangle(A,C,B,Color(Silver)); Active->Triangle(A,E,C,Color(Silver));
        }
        Rod(Dish(9,j),Dish(9,j+1),.006,Iron);
        if (j%16==0) Rod(Dish(8,j),Hub+.37*D,.005,Iron);
    }
    Rod(Hub+.32*D,Hub+.40*D,.032,Gold);
    Active=&Body;
    Rod({.37,-.23,.93},{.37,-.23,1.61},.009,Silver);
    Rod({.37,-.23,.93},{.37,-.23,1.05},.046,Iron);
    Rod({.37,-.23,1.6},{.37,-.23,1.65},.017,Side ? 0x618C99 : 0xA85D36);
}

// Concentric, additive exhaust sheets with a hot core and fading vacuum expansion.
static void Exhaust(MeshData& M)
{
    for(int shell=0; shell<12; ++shell)
    for(int j=0;j<=24;++j)
    for(int i=0;i<=40;++i)
    {
        double t=j/24., a=i*2*UE_PI/40.;
        double radius=(.083+.021*shell)*(1+3.6*FMath::Pow(t,.77));
        float power = FMath::Pow(1-t,4.6)/(1+shell*shell*.11) * (.95+.05*FMath::Sin(17*a));
        FVector radial(FMath::Cos(a),FMath::Sin(a),0);
        FLinearColor C=FMath::Lerp(FLinearColor(1,.85f,.57f),FLinearColor(.42f,.53f,.83f),float(FMath::Min(1.,t*4)));
        M.Point(radius*radial-FVector(0,0,1+t*4.2),radial,C*power);
        int k=M.V.Num()-1;
        if(i&&j) M.I.Append({k-42,k-41,k,k-42,k,k-1});
    }
}

void FDescentLane::Build(UWorld* World, int Side, const VehicleParams& Vehicle)
{
    Craft = Group(World);
    MeshData Body, Nozzle, Antenna;
    Airframe(Body,Nozzle,Antenna,Side,Vehicle);
    for(MeshData* Mesh : {&Body,&Nozzle,&Antenna})
        for(auto& Tint : Mesh->C) Tint*=.58f;
    Struts=Part(Craft,true);
    Fragments=Part(Craft,true);
    Bell=Part(Craft,true);
    Dish=Part(Craft,true);
    Nozzle.Put(Bell);
    Antenna.Put(Dish);
    Body.Put(Part(Craft, true));
    MeshData Jet;
    Exhaust(Jet);
    Plume = Part(Craft, false);
    Plume->SetMaterial(0,LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Lunar/M_Exhaust.M_Exhaust")));
    Jet.Put(Plume);
    Beams = Part(Craft, false);
    Dust = Part(Craft,false);
    Dust->SetMaterial(0,LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Lunar/M_Ejecta.M_Ejecta")));
    Camera = World->SpawnActor<ACameraActor>();
    auto* Lens = Camera->GetCameraComponent();
    auto& Post = Lens->PostProcessSettings;
    Post.bOverride_MotionBlurAmount = true;
    Post.MotionBlurAmount = .23f;
    Post.bOverride_MotionBlurMax = true;
    Post.MotionBlurMax = 1.6f;
    Post.bOverride_BloomIntensity = true;
    Post.BloomIntensity = .52f;
    Post.bOverride_VignetteIntensity = true;
    Post.VignetteIntensity = .32f;
    Post.bOverride_AutoExposureBias = true;
    Post.AutoExposureBias = -.17f;
    Lens->bConstrainAspectRatio = false;
    Lens->bOverrideAspectRatioAxisConstraint = true;
    Lens->SetAspectRatioAxisConstraint(EAspectRatioAxisConstraint::AspectRatio_MaintainXFOV);
}

static FVector V3(const Vec3& P) { return {P.X,P.Y,P.Z}; }
static FQuat Rotation(const Quat& Q) { return {Q.X,Q.Y,Q.Z,Q.W}; }

void FDescentLane::Update(double Time, const ADescentMode& Mode)
{
    int View = Mode.View;
    bool ShowBeams = Mode.ShowBeams || View == 1;
    double Orbit = Mode.Orbit;
    const auto& Config = Mode.Config;
    const FlightResult& R = Simulation->Result();
    auto Next = std::upper_bound(R.Log.begin(), R.Log.end(), Time,
        [](double T, const FlightRow& Row){ return T < Row.Time; });
    Sample = *(Next-1);
    const bool HasNext = Next != R.Log.end();
    Contact = R.Landed && Time >= R.Time;
    // Interpolate only the physical pose. Measurements and controller state
    // are sample-and-hold. The final segment ends at the exact RK4 contact.
    FVector Pos = V3(Sample.Pos);
    FQuat Att = Rotation(Sample.Att);
    double Thrust = Sample.Thrust;
    if (HasNext || R.Landed)
    {
        double End = HasNext ? Next->Time : R.Time;
        double Alpha = FMath::Clamp((Time-Sample.Time)/(End-Sample.Time), 0., 1.);
        // Hermite position and spherical Bezier rotation match the logged
        // velocity and body rate at both ends. No filtering of the physics.
        double Dt = End-Sample.Time;
        Pos = FMath::CubicInterp(Pos, Dt*V3(Sample.Vel),
            V3(HasNext ? Next->Pos : R.Touchdown.Pos), Dt*V3(HasNext ? Next->Vel : R.Touchdown.Vel), Alpha);
        FQuat To = Rotation(HasNext ? Next->Att : R.Touchdown.Att);
        FQuat B = Att*FQuat::MakeFromRotationVector(V3(Sample.BodyRate)*(Dt/3.));
        FQuat C = To*FQuat::MakeFromRotationVector(V3(HasNext ? Next->BodyRate : R.Touchdown.Rate)*(-Dt/3.));
        auto MixQ=[&](FQuat A,FQuat Z){return FQuat::Slerp(A,Z,Alpha);};
        FQuat Mid = MixQ(B,C);
        Att = MixQ(MixQ(MixQ(Att,B),Mid),MixQ(Mid,MixQ(C,To)));
        if (HasNext && Next->EngineOn && Sample.EngineOn)
            Thrust=FMath::Lerp(Thrust,Next->Thrust,FMath::SmoothStep(0.,1.,Alpha));
    }
    if(Contact)
    {
        double SampleIndex=FMath::Clamp((Time-R.Time)*ImpactReplay::Hz,0.,double(Replay.States.size()-1));
        int Index=FMath::Min(int(SampleIndex),int(Replay.States.size())-2);
        const auto& A=Replay.States[Index];
        const auto& B=Replay.States[Index+1];
        Pos=FMath::Lerp(V3(A.Pos),V3(B.Pos),SampleIndex-Index);
        Att=FQuat::Slerp(Rotation(A.Att),Rotation(B.Att),SampleIndex-Index);
    }
    Craft->SetActorLocationAndRotation(Pos*100, Att);
    Structure(Time,Mode);
    Plume->SetVisibility(!Contact && Sample.Thrust > 0);
    double Burn = Thrust / Config.Vehicle.MaxThrust * (1.32 + .024*FMath::Sin(Time*32)+.015*FMath::Sin(Time*51));
    Plume->SetRelativeScale3D({1,1,Burn});
    Plume->SetRelativeLocation({0,0,(Burn-1)*100});

    const FVector Mount = Pos+Att.RotateVector(FVector(0,0,-Config.Vehicle.LegOffset));
    const double H=Contact ? 0. : FMath::Max(0.,Mount.Z-TerrainHeight(Mode.Ground,Mount.X,Mount.Y));
    Beams->SetVisibility(ShowBeams && !Contact);
    if (ShowBeams && !Contact)
    {
        MeshData Rays;
        FVector Foot(0,0,-Config.Vehicle.LegOffset);
        auto Ray = [&](double Cant, uint32 RGB)
        {
            // Recast at the displayed pose so the moving footprint never
            // skips through a cliff. Instrument values stay sample-and-hold.
            double Angle=FMath::DegreesToRadians(Cant);
            FVector Body(-FMath::Sin(Angle),0,-FMath::Cos(Angle));
            FVector D=Att.RotateVector(Body);
            double Range=CastToGround(Mode.Ground,{Mount.X,Mount.Y,Mount.Z},{D.X,D.Y,D.Z},Config.MaxRange);
            FVector End=Foot+Range*Body;
            double Width = View == 1 ? FMath::Max(.02, H*.0019) : .013;
            Rays.Tube(Foot, End, Width, Width * 1.6, Color(RGB), 6);
        };
        Ray(Config.Beam1Cant, 0xFFAC45);
        if (Sample.Range2 != 0) Ray(Config.Beam1Cant-Config.Beam2Ahead, 0x50F8EE);
        if (View == 1 && H > 75)
        {
            double Size = .021*H*FMath::SmoothStep(75.,105.,H);
            Rays.Tube({0,0,-Size},{0,0,0},.12*Size,Size,Color(0xFFCE67),8);
            Rays.Tube({0,0,0},{0,0,Size},Size,.12*Size,Color(0xFFCE67),8);
        }
        Rays.Put(Beams);
    }

    FVector Focus = Pos, Offset;
    if(Contact)
    {
        // Keep touchdown in frame while the independent chassis moves against it.
        Focus=FMath::Lerp(V3(R.Touchdown.Pos),Pos,.64*FMath::SmoothStep(.05,1.8,Time-R.Time));
    }
    double Fov = 42;
    if (View == 1) // profile: frame the beam footprint and the cliff at once
    {
        const double Span = FMath::Max(16., H);
        Focus.Z -= Span*.65;
        Offset = {Span*.55, Span*2.44, Span*.35};
        Fov = 49;
    }
    else if (View == 2)
    {
        Offset = {-4, 1.5, 12};
        Fov = 47;
    }
    else
    {
        double Mix = FMath::SmoothStep(0., 70., H);
        // A slow moving dolly lets the foreground drift relative to the
        // vehicle. All motion is a function of time, including on replay.
        double T=Contact ? R.Time : Time;
        double Glide=FMath::SmoothStep(0.,54.,T);
        Offset = Mode.Single ? FVector(-10.5, 9.5, 1.27+Mix*3.7+.42*FMath::Sin(.19*T))
                             : FVector(-5.6, 10.2, .65+Mix*1.15);
        Orbit += Mode.Single ? .3*FMath::Sin(.096*T)+.24 : .18*FMath::Sin(.13*T);
        if (Mode.Single) Fov = 58.-9.*Glide;
        Focus.Z -= .55;
        // Pull back as the engine cuts high so the ground and the free
        // fall remain in frame. The camera never changes the flight state.
        if (!Sample.EngineOn && R.CutoffAgl > 6 && CutTime >= 0)
        {
            const double Pull = FMath::SmoothStep(0., 1.8, Time-CutTime);
            const double Span = H*FMath::SmoothStep(0.,16.,H);
            const double Close=1.-FMath::SmoothStep(1.,12.,H);
            Offset.Z+=Close*1.36;
            Offset*=1.+Close*.13;
            Offset *= 1 + Pull*Span*.24;
            Focus.Z -= Pull*Span*.48;
        }
    }
    if (Mode.Single && View == 1) Fov = 78;
    if (View != 1) Offset *= Mode.Zoom;
    Offset = Offset.RotateAngleAxis(FMath::RadiansToDegrees(Orbit), FVector::UpVector);
    // Keep the flight in the open portion of the viewport above the graph.
    if (Mode.GraphVisible())
    {
        Offset*=View==1 ? 1.32 : 1.14;
        const auto Up=(-Offset).Rotation().RotateVector(FVector::UpVector);
        Focus-=Up*Offset.Size()*FMath::Tan(FMath::DegreesToRadians(.5*Fov))*(Mode.Single ? .12 : .21);
    }
    const FVector Eye = Focus+Offset;
    const double Floor = TerrainHeight(Mode.Ground,Eye.X,Eye.Y);
    Offset.Z = FMath::Max(Offset.Z,Floor+.55-Focus.Z);
    Camera->SetActorLocationAndRotation((Focus+Offset)*100, (-Offset).Rotation());
    Camera->GetCameraComponent()->SetFieldOfView(Fov);
    Ejecta(Time,Mode);
}

// Local endpoints are resolved against the current chassis transform. After
// rupture the foot slides out and the unsupported upper strut falls around it.
void FDescentLane::Structure(double Time, const ADescentMode& Mode)
{
    const auto& R=Simulation->Result();
    const double Age=Contact ? Time-R.Time : -1.;
    const FTransform Body=Craft->GetActorTransform();
    auto Local=[&](FVector P){return Body.InverseTransformPosition(P*100.)*.01;};
    auto Height=[&](FVector P){return TerrainHeight(Mode.Ground,P.X,P.Y);};
    const auto& Vehicle=Mode.Config.Vehicle;
    const FVector Z(0,0,1), Pivot(-.31,.1,.96);
    const double ImpactSpeed=Contact ? R.VerticalSpeed : 0.;
    const double Shock=Contact ? FMath::Exp(-4.3*Age)*FMath::Sin(29.*Age) : 0.;
    const double Failure=Contact && Replay.HullTime>=0 ? Age-Replay.HullTime : -1.;
    double Ring=0.;
    if (Sample.EngineOn && !Contact)
        Ring=Sample.Thrust/Vehicle.MaxThrust*(.006*FMath::Sin(57*Time)+.003*FMath::Sin(89*Time));
    if (!Contact && CutTime>=0 && Time>=CutTime)
        Ring+=.026*FMath::Exp(-3.5*(Time-CutTime))*FMath::Sin(30*(Time-CutTime));
    const double Flex=Ring+.055*FMath::Min(3.,ImpactSpeed)*Shock;
    FQuat Sway(FVector(.82,.57,0).GetSafeNormal(),Flex);
    if(Failure<0) Dish->SetRelativeLocationAndRotation(100.*(Pivot-Sway.RotateVector(Pivot)),Sway);
    double Crush=0.;
    for (double T : Replay.BreakTime)
        if (Contact && T>=0 && Age>=T) Crush=FMath::Max(Crush,FMath::SmoothStep(T,T+.095,Age));
    const double Length=1.-.95*Crush;
    Bell->SetRelativeScale3D({1,1,Length});
    Bell->SetRelativeLocation({0,0,-45.*(1.-Length)});
    Fragments->SetVisibility(Failure>=0);
    if (Age==GearStamp) return;
    GearStamp=Age;
    MeshData M;
    constexpr uint32 Gold=0xCB8941, Pearl=0xDEDAD0, Iron=0x282B30, Silver=0x989FA4;
    auto Rod=[&](FVector A,FVector B,double Radius,uint32 Paint){
        M.Tube(A,B,Radius,Radius,Color(Paint),10);
    };
    for(int i=0;i<4;++i)
    {
        FVector Bottom=V3(PadOffset(i,Vehicle));
        FVector X=FVector(Bottom.X,Bottom.Y,0).GetSafeNormal(), Y(-X.Y,X.X,0);
        FVector Hip=.8*X+.31*Z, Up=Z;
        FVector Anchors[2]={.63*X-.51*Y-.34*Z,.63*X+.51*Y-.34*Z};
        const double Break=Replay.BreakTime[i];
        if(Contact && Break>=0 && Age>=Break)
        {
            const auto& Start=Replay.States[FMath::RoundToInt(Break*ImpactReplay::Hz)];
            const auto Q=Rotation(Start.Att);
            double T=Age-Break;
            FVector Base=V3(Start.Pos)+Q.RotateVector(Bottom);
            FVector Dir=Q.RotateVector(X).GetSafeNormal2D();
            FVector Side(-Dir.Y,Dir.X,0);
            double Slide=FMath::Min(1.6,.12*ImpactSpeed)*(1.-FMath::Exp(-2.6*T));
            Base+=Slide*Dir;
            Base.Z=Height(Base);
            FVector Hinge=V3(Start.Pos)+Q.RotateVector(Hip);
            FVector End=Base-1.13*Dir+(i%2 ? .96 : -.96)*Side;
            End.Z=Height(End)+.085;
            double Drop=FMath::Min(1.,T/(.22+.024*i));
            FVector Tip=FMath::Lerp(Hinge,End,Drop*(2.-Drop));
            Tip.Z+=.09*FMath::Abs(FMath::Sin(12*T))*FMath::Exp(-3.*T);
            Bottom=Local(Base);
            Hip=Local(Tip);
            Up=Body.InverseTransformVectorNoScale(Z);
            Y=Body.InverseTransformVectorNoScale(Side);
            for(int j=0;j<2;++j)
            {
                FVector Mount=V3(Start.Pos)+Q.RotateVector(Anchors[j]);
                FVector Loose=Base-.87*Dir+(j ? .56 : -.56)*Side;
                Loose.Z=Height(Loose)+.055;
                Anchors[j]=Local(FMath::Lerp(Mount,Loose,Drop));
            }
        }
        else if(Contact)
        {
            FVector P=Body.TransformPosition(Bottom*100.)*.01;
            P.Z=FMath::Max(P.Z,Height(P));
            Bottom=Local(P);
        }
        FVector Foot=Bottom+.07*Up;
        auto Leg=[&](double T){return FMath::Lerp(Hip,Foot,T);};
        Rod(Hip,Foot,.039,Silver);
        Rod(Hip,Leg(.52),.066,Pearl);
        for(double T : {.035,.09,.42,.48,.515,.69,.86})
            Rod(Leg(T),Leg(T+.024),T<.52?.071:.046,Iron);
        for(int k=0;k<10;++k) Rod(Leg(.55+k*.012),Leg(.556+k*.012),.053,Gold);
        for(int j=0;j<2;++j)
        {
            Rod(Anchors[j],Leg(.85),.025,Silver);
            Rod(Anchors[j],FMath::Lerp(Anchors[j],Leg(.85),.35),.032,Iron);
            Rod(Hip+(j?.095:-.095)*Y,Leg(.19),.019,Silver);
        }
        Rod(Hip-.115*Y,Hip+.115*Y,.071,Iron);
        M.Tube(Bottom,Foot+.025*Up,.235,.095,Color(0x8F7048),32);
        Rod(Bottom,Bottom+.023*Up,.24,Iron);
        Rod(Foot,Foot+.071*Up,.069,Silver);
    }
    for(auto& Tint : M.C) Tint*=.58f;
    M.Put(Struts);
    if(Failure<0) return;
    const auto& Hit=Replay.States[FMath::RoundToInt(Replay.HullTime*ImpactReplay::Hz)];
    const FQuat Strike=Rotation(Hit.Att);
    const FVector Hub(-.31,.1,1.19);
    MeshData Parts;
    FRandomStream Rng(491);
    for(int i=0;i<43;++i)
    {
        const double Angle=Rng.FRandRange(0.,6.283185);
        const FVector Dir(FMath::Cos(Angle),FMath::Sin(Angle),0);
        FVector P=V3(Hit.Pos)+(i ? .68*Dir : Strike.RotateVector(Hub));
        const double T=Failure;
        const double Vz=i ? Rng.FRandRange(.035,.19)*ImpactSpeed : .48;
        const double Speed=i ? Rng.FRandRange(.12,.52)*ImpactSpeed : 1.27;
        const FVector Travel=i ? Dir : FVector(.94,-.34,0);
        const double Size=i ? Rng.FRandRange(.015,.093) : .37;
        // A fragment stops at its first intersection with the local surface.
        const double Air=(Vz+FMath::Sqrt(Vz*Vz+3.24*FMath::Max(.0,P.Z-Height(P)-Size)))/1.62;
        double Flight=FMath::Min(T,Air);
        P+=Speed*Flight*Travel+Z*(Vz*Flight-.81*Flight*Flight);
        P.Z=FMath::Max(P.Z,Height(P)+Size);
        FQuat Spin(Dir,i ? Flight*Rng.FRandRange(-16,16) : Flight*4.6);
        if(!i)
        {
            const FQuat Q=Body.GetRotation().Inverse()*Spin*Strike;
            Dish->SetRelativeLocationAndRotation(100.*(Local(P)-Q.RotateVector(Hub)),Q);
            continue;
        }
        const double Settle=FMath::SmoothStep(Air,Air+.24,T);
        const FQuat Rest=FQuat::Slerp(Spin,FQuat(Dir^Z,-UE_PI*.5),Settle);
        P.Z=FMath::Lerp(P.Z,Height(P)+.012,Settle);
        FVector U=Body.InverseTransformVectorNoScale(Rest.RotateVector(Z))*Size;
        FVector V=Body.InverseTransformVectorNoScale(Rest.RotateVector(Dir^Z))*Size*.63;
        FVector C=Local(P);
        FLinearColor Tint=Color(i%4==0 ? Gold : i%2 ? Iron : Silver)*.62f;
        Parts.Triangle(C-U-V,C+U-V,C+U+V,Tint);
        Parts.Triangle(C-U-V,C+U+V,C+U-V,Tint);
        Parts.Triangle(C-U-V,C+U+V,C-U+V,Tint);
        Parts.Triangle(C-U-V,C-U+V,C+U+V,Tint);
    }
    Parts.Put(Fragments);
}
