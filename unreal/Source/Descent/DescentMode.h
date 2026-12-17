#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "experiments/flight.h"
#include "truth/contact.h"
#include "DescentMode.generated.h"

class ACameraActor;
class UProceduralMeshComponent;
class UTexture2D;

struct FDescentLane
{
    TUniquePtr<FlightSession> Simulation;
    AActor* Craft = nullptr;
    ACameraActor* Camera = nullptr;
    UProceduralMeshComponent* Plume = nullptr;
    UProceduralMeshComponent* Beams = nullptr;
    UProceduralMeshComponent* Dust = nullptr;
    UProceduralMeshComponent* Struts = nullptr;
    UProceduralMeshComponent* Dish = nullptr;
    UProceduralMeshComponent* Bell = nullptr;
    UProceduralMeshComponent* Fragments = nullptr;
    ImpactReplay Replay;
    double GearStamp = -2;
    FlightRow Sample{};
    bool Contact = false;
    double AlertTime = -1;
    double CutTime = -1;

    void Build(UWorld* World, int Side, const VehicleParams& Vehicle);
    void Update(double Time, const class ADescentMode& Mode);
    void Ejecta(double Time, const class ADescentMode& Mode);
    void Structure(double Time, const class ADescentMode& Mode);
};

void BuildMoon(UWorld* World, const Terrain& Ground, const GuidanceConfig& Guidance, AActor*& Surface);
std::shared_ptr<const HeightGrid> RefineSite(std::shared_ptr<const HeightGrid> Source);

UCLASS()
class ADescentMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    ADescentMode();
    void BeginPlay() override;
    void Tick(float DeltaSeconds) override;
    void ResetFlights();
    void Seek(double Seconds);
    void StepEvent(bool Forward);
    void Action(int Key);
    void SetSingle(bool Enabled);
    FDescentLane Lanes[2];
    FlightConfig Config;
    Terrain Ground{};
    AActor* Surface = nullptr;
    double Time = 0;
    double Duration = 60;
    double Orbit = 0;
    int Case = 5;
    bool Single = false;
    double Zoom = 1.;
    double ZoomGoal = 1.;
    double OrbitSpeed = 0.;
    std::shared_ptr<const HeightGrid> Atlas;
    int Speed = 1;
    int View = 0;
    int Seed = 1;
    bool Playing = false;
    bool ShowBeams = true;
    bool ShowMap = true;
    bool ShowGraph = true;
    bool RawRange = false;
    bool Recent = false;
    bool GraphVisible() const { return ShowGraph && !Recording && !Clean; }
    bool Clean = false;
    bool Finished = false;
    bool Recording = false;
private:
    int CaptureIndex = -50;
    void AdvanceLane(int Side);
    void RecordFrame();
};

UCLASS()
class ADescentHUD : public AHUD
{
    GENERATED_BODY()
public:
    void DrawHUD() override;
private:
    bool WasDown = false;
    FVector2D LastMouse{-1,-1};
    bool PlotHover = false;
    bool MenuOpen = false;
    bool Scrubbing = false;
    UPROPERTY(Transient)
    TObjectPtr<UTexture2D> Overview;
    UPROPERTY(Transient)
    TObjectPtr<UTexture2D> Detail;
    UPROPERTY(Transient)
    TObjectPtr<UTexture2D> Orbital;
};
