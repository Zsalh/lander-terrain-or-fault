#include "DescentMode.h"
#include "Camera/CameraActor.h"
#include "Camera/PlayerCameraManager.h"
#include "ProceduralMeshComponent.h"
#include "Camera/CameraComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "Kismet/GameplayStatics.h"
#include "InputCoreTypes.h"
#include "UnrealClient.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "experiments/scenarios.h"
#include "experiments/runner.h"

ADescentMode::ADescentMode()
{
    PrimaryActorTick.bCanEverTick = true;
    DefaultPawnClass = nullptr;
    HUDClass = ADescentHUD::StaticClass();
}

void ADescentMode::BeginPlay()
{
    Super::BeginPlay();
    APlayerController* First = GetWorld()->GetFirstPlayerController();
    if (!First || !First->IsLocalController()) return;
    APlayerController* Second = UGameplayStatics::CreatePlayer(this, -1, true);
    if (!ensure(Second)) return;
    for (int i = 0; i < 2; ++i)
        Lanes[i].Build(GetWorld(), i, Config.Vehicle);
    for (int i = 0; i < 2; ++i)
    {
        APlayerController* PC = i ? Second : First;
        PC->bAutoManageActiveCameraTarget = false;
        PC->SetViewTarget(Lanes[i].Camera);
        PC->HiddenActors.Add(Lanes[1-i].Craft);
    }
    First->bShowMouseCursor = true;
    First->SetInputMode(FInputModeGameAndUI().SetHideCursorDuringCapture(false)
                        .SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock));
    FParse::Value(FCommandLine::Get(), TEXT("Scenario="), Case);
    FParse::Value(FCommandLine::Get(), TEXT("FlightSeed="), Seed);
    Case = FMath::Clamp(Case, 0, 5);
    Seed = FMath::Clamp(Seed, 1, 999999);
    auto Path = FPaths::ConvertRelativePathToFull(FPaths::ProjectDir() / TEXT("../data/atlas.f32"));
    Atlas = LoadAtlas(TCHAR_TO_UTF8(*Path));
    if (!Atlas)
        UE_LOG(LogTemp,Fatal,TEXT("Cannot load the verified SLDEM2015 grid at %s. Restore data/atlas.f32."), *Path);
    Atlas = RefineSite(Atlas);
    SetSingle(Case == 5);
    Config.MapCompensation = !FParse::Param(FCommandLine::Get(), TEXT("RawMap"));
    ShowBeams = !Single;
    ResetFlights();
    double Start = 0;
    FParse::Value(FCommandLine::Get(), TEXT("FlightTime="), Start);
    FParse::Value(FCommandLine::Get(), TEXT("FlightView="), View);
    View = FMath::Clamp(View, 0, 2);
    Seek(Start);
    Playing = FParse::Param(FCommandLine::Get(), TEXT("Fly")) && !Finished;
    Recording = FParse::Param(FCommandLine::Get(), TEXT("DescentRecord"));
}

void ADescentMode::SetSingle(bool Enabled)
{
    Single = Enabled;
    auto* PC = GetWorld()->GetFirstPlayerController();
    PC->HiddenActors.Reset();
    PC->HiddenActors.Add(Lanes[Single ? 0 : 1].Craft);
    PC->SetViewTarget(Lanes[Single ? 1 : 0].Camera);
    UGameplayStatics::SetForceDisableSplitscreen(this, Single);
}

void ADescentMode::ResetFlights()
{
    const bool Cliff = Case == 0 || Case == 3;
    Scenario S = Cliff ? CliffWorld(40, 5, Seed) :
                 Case == 1 ? FaultWorld(40, 5, Seed) :
                 Case == 2 ? FrozenWorld(5, Seed) : BaseScenario(Seed);
    S.MapMissesFeature = Case == 3;
    if (Case == 5) S.Ground = {TerrainType::Elevation,0,0,Atlas};
    S.MapHeightError = 5;
    S.MapPositionError = 20;
    S = ToFlight(S, Config);
    if (!Surface || Ground.Type != S.Ground.Type)
    {
        Ground = S.Ground;
        BuildMoon(GetWorld(), Ground, Config.Guidance, Surface);
    }
    for (int i = 0; i < 2; ++i)
    {
        S.TwoBeams = i == 1;
        S.BeamSpacing = i ? 25 : 0;
        const auto Cfg = ConfigFor(S, i ? InfoSet::E : InfoSet::A, i ? Policy::ThreeState : Policy::Latch);
        FDescentLane& Lane = Lanes[i];
        Lane.Simulation = MakeUnique<FlightSession>(S, Cfg, ControlConfig{}, Config);
        Lane.AlertTime = Lane.CutTime = -1;
        Lane.Replay.States.clear();
        Lane.GearStamp = -2;
    }
    Duration = Case == 3 || Case == 5 ? 100 : 60;
    Seek(0);
}

void ADescentMode::AdvanceLane(int Side)
{
    auto& Lane=Lanes[Side];
    Lane.Simulation->Advance();
    const auto& R=Lane.Simulation->Result();
    const auto& Row=R.Log.back();
    if (Lane.AlertTime<0 && Row.Trace.Alert) Lane.AlertTime=Row.Time;
    if (Row.Trace.Cut) Lane.CutTime=Row.Time;
    if (Row.Trace.Event())
        UE_LOG(LogTemp,Display,TEXT("Trace %c t=%.2f onset=%.2f alert=%d change=%d state=%d cut=%d map=%d timing=%d frozen=%d"),
            Side ? 'B' : 'A',Row.Time,Row.Trace.Onset,Row.Trace.Alert,Row.Trace.Changed,int(Row.State),
            Row.Trace.Cut,int(Row.MapVote),int(Row.TimingVote),Row.Frozen);
    if (R.Landed)
    {
        Lane.Replay.Build(R.Touchdown,Config.Vehicle,Ground);
        UE_LOG(LogTemp, Display, TEXT("Flight %s seed %d case %d contact %.2f s | %.3f m/s vertical | cut %.2f m | safe %d"),
            Side ? TEXT("Fusion") : TEXT("Latch"), Seed, Case, R.Time, R.VerticalSpeed, R.CutoffAgl, R.Safe);
    }
}

// Step to the nearest actual controller event across the visible flights.
// Only explicit forward navigation may compute a new segment in advance.
void ADescentMode::StepEvent(bool Forward)
{
    double Best=Forward ? 201. : 0.;
    for(int Side=Single ? 1 : 0;Side<2;++Side)
    {
        const auto& R=Lanes[Side].Simulation->Result();
        auto Consider=[&](double T)
        {
            if(Forward && T>Time+1.e-7) Best=FMath::Min(Best,T);
            if(!Forward && T<Time-1.e-7) Best=FMath::Max(Best,T);
        };
        for(const auto& Row:R.Log) if(Row.Trace.Event()) Consider(Row.Time);
        while(Forward && !R.Landed && R.Log.back().Time<Best)
        {
            AdvanceLane(Side);
            if(R.Log.back().Trace.Event()) Consider(R.Log.back().Time);
        }
        if(R.Landed) Consider(R.Time);
    }
    Playing=false;
    ShowGraph=true;
    if(Best<=200.) Seek(Best);
}

void ADescentMode::Seek(double Seconds)
{
    // Run only as far as the next interpolation endpoint. Rewinding reads
    // earlier rows without rewinding the random generators or changing the run.
    Time = FMath::Clamp(Seconds, 0., 200.);
    double Last = 0;
    for (int Side=0;Side<2;++Side)
    {
        const FlightResult& R = Lanes[Side].Simulation->Result();
        while (!R.Landed && (R.Log.empty() || R.Log.back().Time < Time))
            AdvanceLane(Side);
        Last = FMath::Max(Last, R.Landed ? R.Time + ImpactReplay::Seconds : 200.);
    }
    Time = FMath::Min(Time, Last);
    Finished = Time >= Last;
    if (Finished) Playing = false;
    while (Time > Duration - 1 && !Finished && Duration < 200) Duration += 10;
    if (Last < 200.) Duration = Last;
    Duration = FMath::Max(Duration, Time);
    for (FDescentLane& Lane : Lanes)
        Lane.Update(Time, *this);
}

void ADescentMode::Action(int Key)
{
    switch (Key)
    {
    case 0:
        if (Finished) Seek(0);
        Playing = !Playing;
        break;
    case 1: Seek(0); break;
    case 2: Speed = (Speed + 1) % 4; break;
    case 3: View = (View + 1) % 3; Orbit = OrbitSpeed = 0; Zoom = ZoomGoal = 1.; break;
    case 4: ShowBeams = !ShowBeams; break;
    case 5: Seed = Seed % 999999 + 1; ResetFlights(); break;
    case 6: Seek(3.5); break;
    case 7: Seek(43); break;
    case 8: Clean = !Clean; break;
    case 9: SetSingle(!Single); break;
    case 16: ShowMap = !ShowMap; break;
    case 18: ShowGraph = !ShowGraph; break;
    case 19: RawRange = !RawRange; break;
    case 20: Recent = !Recent; break;
    case 21: StepEvent(false); break;
    case 22: StepEvent(true); break;
    case 17:
        if (Case == 5)
        {
            Config.MapCompensation = !Config.MapCompensation;
            ResetFlights();
        }
        break;
    default:
        Case = Key - 10;
        SetSingle(Case == 5);
        ShowBeams = !Single;
        ResetFlights();
        break;
    }
}

void ADescentMode::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!Lanes[0].Simulation) return;
    if (Recording) { RecordFrame(); return; }
    APlayerController* PC = GetWorld()->GetFirstPlayerController();
    const FKey Keys[] = {EKeys::SpaceBar, EKeys::R, EKeys::Tab, EKeys::C, EKeys::B, EKeys::N,
                         EKeys::J, EKeys::F, EKeys::H, EKeys::V,
                         EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six,
                         EKeys::M, EKeys::T, EKeys::G, EKeys::L, EKeys::X, EKeys::LeftBracket, EKeys::RightBracket};
    for (int i = 0; i < UE_ARRAY_COUNT(Keys); ++i)
        if (PC->WasInputKeyJustPressed(Keys[i])) Action(i);
    if (PC->WasInputKeyJustPressed(EKeys::MouseScrollUp)) ZoomGoal = FMath::Max(.56,ZoomGoal*.88);
    if (PC->WasInputKeyJustPressed(EKeys::MouseScrollDown)) ZoomGoal = FMath::Min(4.,ZoomGoal/.88);
    Zoom += (ZoomGoal-Zoom)*(1.-FMath::Exp(-10.*DeltaSeconds));
    if (PC->WasInputKeyJustPressed(EKeys::Left)) Seek(Time - 2);
    if (PC->WasInputKeyJustPressed(EKeys::Right)) Seek(Time + 2);
    if (PC->WasInputKeyJustPressed(EKeys::Period)) { Playing = false; Seek(Time + 0.1); }
    double Input = PC->IsInputKeyDown(EKeys::D) - PC->IsInputKeyDown(EKeys::A);
    OrbitSpeed += (Input-OrbitSpeed)*(1.-FMath::Exp(-8.*DeltaSeconds));
    Orbit += DeltaSeconds * OrbitSpeed;
    const double Rates[] = {0.25, 1., 2., 4.};
    Seek(Time + (Playing ? DeltaSeconds * Rates[Speed] : 0));
    if (FParse::Param(FCommandLine::Get(), TEXT("DescentSmoke")))
    {
        static int Frame = 0;
        ++Frame;
        if (Case==0 && Seed==1)
        {
            if (Frame==10)
            {
                Seek(0);
                Action(22);
                if (!Lanes[0].Sample.Trace.Changed || Playing)
                    UE_LOG(LogTemp,Fatal,TEXT("Next missed the latch decision"));
            }
            if (Frame==11 || Frame==12) Action(22);
            if (Frame==13)
            {
                if (!Lanes[1].Sample.Trace.Changed || Lanes[1].Sample.State!=Belief::Terrain)
                    UE_LOG(LogTemp,Fatal,TEXT("Next missed terrain acceptance"));
                Action(21);
                if (!Lanes[1].Sample.Trace.Alert)
                    UE_LOG(LogTemp,Fatal,TEXT("Previous missed jump confirmation"));
            }
            if (Frame==14) { Action(22); Action(20); Action(19); }
            if (Frame==24) FScreenshotRequest::RequestScreenshot(TEXT("trace_raw.png"), false, false);
            if (Frame==25) { Action(19); Action(20); Seek(0); }
        }
        if (Frame == 50) FScreenshotRequest::RequestScreenshot(TEXT("handoff.png"), false, false);
        if (Frame == 51) Action(16);
        if (Frame == 56) FScreenshotRequest::RequestScreenshot(TEXT("map_hidden.png"), false, false);
        if (Frame == 57) Action(16);
        if (Frame == 60) { View = 1; Seek(5.2); }
        if (Frame == 80) FScreenshotRequest::RequestScreenshot(TEXT("profile.png"), false, false);
        if (Frame == 90) { View = 0; Seek(18.); }
        if (Frame == 101) Seek(7.5);
        if (Frame == 110) FScreenshotRequest::RequestScreenshot(TEXT("decision.png"), false, false);
        if (Frame == 111 && Case == 5) { SetSingle(false); Seek(14); }
        if (Frame == 114 && Case == 5)
            FScreenshotRequest::RequestScreenshot(TEXT("tracking.png"), false, false);
        if (Frame == 115 && Case == 5) { SetSingle(true); Clean = true; Orbit = 1.22; Seek(23); }
        if (Frame == 129 && Case == 5) FScreenshotRequest::RequestScreenshot(TEXT("panorama.png"), false, false);
        if (Frame == 130) { Clean = false; Orbit = 0; Seek(51); }
        if (Frame == 140) FScreenshotRequest::RequestScreenshot(TEXT("approach.png"), false, false);
        if (Frame == 141) { Clean = true; Seek(53.35); }
        if (Frame == 153)
        {
            if (Case==5 && Seed==1 && Config.MapCompensation &&
                (!Lanes[1].Dust->IsVisible() || !Lanes[1].Dust->GetProcMeshSection(0)))
                UE_LOG(LogTemp,Fatal,TEXT("No ejecta at final approach"));
            FScreenshotRequest::RequestScreenshot(TEXT("dust.png"), false, false);
        }
        if (Frame == 154) { Clean = false; Seek(200); }
        if (Case==0 && Seed==1)
        {
            if (Frame==155) Seek(Lanes[0].Simulation->Result().Time+.45);
            if (Frame==159)
            {
                if (!Lanes[0].Dust->IsVisible() || !Lanes[0].Fragments->IsVisible() ||
                    Lanes[1].Fragments->IsVisible() || Lanes[1].Replay.HullTime>=0)
                    UE_LOG(LogTemp,Fatal,TEXT("Impact response failed"));
                FScreenshotRequest::RequestScreenshot(TEXT("strike.png"),false,false);
            }
            if (Frame==160) Seek(3.);
            if (Frame==161 && Lanes[0].Fragments->IsVisible())
                UE_LOG(LogTemp,Fatal,TEXT("Fragments persisted after rewind"));
            if (Frame==162) Seek(200);
        }
        if (Frame == 170)
        {
            if (Case==5 && Seed==1 && Config.MapCompensation && Lanes[1].Dust->IsVisible())
                UE_LOG(LogTemp,Fatal,TEXT("Ejecta did not dissipate"));
            FScreenshotRequest::RequestScreenshot(TEXT("contact.png"), false, false);
        }
        if (Frame == 171 && Case == 5) SetSingle(false);
        if (Frame == 178 && Case == 5) FScreenshotRequest::RequestScreenshot(TEXT("compare.png"), false, false);
        if (Frame == 180)
        {
            const bool OK = Lanes[0].Contact && Lanes[1].Contact &&
                (Case != 0 || (Lanes[0].Simulation->Result().CutoffAgl > 20 &&
                 !Lanes[0].Simulation->Result().Safe && Lanes[1].Simulation->Result().Safe));
            if (OK) UE_LOG(LogTemp, Display, TEXT("Descent smoke passed"));
            FPlatformMisc::RequestExit(false);
        }
    }
}

// Deterministic recording clock, independent of the machine's render rate.
// Use real time at the cliff and through contact. Compress the long braking leg.
void ADescentMode::RecordFrame()
{
    if (++CaptureIndex < 0) return;
    const bool Film = FParse::Param(FCommandLine::Get(), TEXT("DescentFilm"));
    const bool Compare = FParse::Param(FCommandLine::Get(), TEXT("DescentCompare"));
    const int Frames = Compare ? 1350 : 60*(Film ? 18 : 35);
    if (CaptureIndex >= Frames)
    {
        if (Finished || (Film && Lanes[1].Contact)) UE_LOG(LogTemp, Display, TEXT("Descent recording complete"));
        FPlatformMisc::RequestExit(false);
        return;
    }
    const double T = CaptureIndex / (Compare ? 30. : 60.);
    if (Compare)
    {
        Clean=true;
        ShowBeams=T<15.;
        const double Clock=T<3 ? T : T<11 ? 3+.25*(T-3) : T<15 ? 5+T-11 :
            T<21 ? 9+6*(T-15) : T<27 ? 45+T-21 : T<31 ? 51+.5*(T-27) :
            T<34 ? 53+T-31 : T<38 ? 56+.4*(T-34) : 57.6+T-38;
        Orbit=.24*FMath::Sin(T*.21);
        Zoom=.90+.10*FMath::SmoothStep(21.,26.,T);
        Seek(Clock);
        // Flush once after the final sample so readers never race a frame append.
        static FString Data;
        if(CaptureIndex==0) Data.Reset();
        for(int Side=0;Side<2;++Side)
        {
            const auto& Lane=Lanes[Side];
            const auto& R=Lane.Simulation->Result();
            const auto& S=Lane.Sample;
            Data+=FString::Printf(TEXT("%d,%d,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d,%d,%.5f\n"),
                CaptureIndex,Side,Time,Lane.Contact ? R.Time : S.Time,
                Lane.Contact ? 0. : S.AglTrue,S.Trace.Primary,S.Trace.Forward,S.Trace.KalmanAgl,
                Lane.Contact ? R.VerticalSpeed : -S.Vel.Z,S.EngineOn,int(S.State),Lane.Contact,S.AglEst);
        }
        if(CaptureIndex==Frames-1 && !FFileHelper::SaveStringToFile(Data,
            *(FPaths::ProjectSavedDir()/TEXT("Comparison.csv")),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
            UE_LOG(LogTemp,Fatal,TEXT("Cannot write comparison telemetry"));
        int FirstCapture=0;
        FParse::Value(FCommandLine::Get(),TEXT("FirstCapture="),FirstCapture);
        if(CaptureIndex>=FirstCapture)
            FScreenshotRequest::RequestScreenshot(FString::Printf(TEXT("pair-%04d.png"),CaptureIndex),false,false);
        return;
    }
    const double StartWarp = Case == 5 ? 10. : 8.;
    double Clock = T < StartWarp ? T : T < StartWarp+6 ? StartWarp+6*(T-StartWarp) : T+30;
    if (Film)
    {
        // Three real-time shots. Notify temporal AA of each editorial cut.
        Clean = true;
        Clock = T<4 ? T : T<8 ? T+19 : T+38;
        Orbit = T<4 ? .28-.09*T : T<8 ? 1.37-.22*(T-4) : .65-.084*(T-8);
        Zoom = T<4 ? 1.08-.091*T : T<8 ? .93+.08*(T-4) : 1.-.033*(T-8);
        if (CaptureIndex==0 || CaptureIndex==240 || CaptureIndex==480)
            GetWorld()->GetFirstPlayerController()->PlayerCameraManager->SetGameCameraCutThisFrame();
    }
    else if (Case == 5)
    {
        if (Single && T >= 16.) SetSingle(false);
        View = T >= 6 && T < 10 ? 1 : 0;
        Orbit = View == 1 ? 0 : T < 6 ? -.12*T : T < 16 ? 1.34-.19*(T-10) : -.24*FMath::Sin(.34*(T-16));
        Zoom = T < 6 ? 1.14-.053*T : 1.;
    }
    else
    {
        View = T > 3 && T < 6.4 ? 1 : 0;
        Orbit = View == 1 ? 0 : .32 * FMath::Sin(.26*T);
    }
    Seek(Clock);
    const FString Name = FString::Printf(TEXT("%s-%04d.png"),Film ? TEXT("film") : TEXT("descent"),CaptureIndex);
    FScreenshotRequest::RequestScreenshot(Name,false,false);
}
