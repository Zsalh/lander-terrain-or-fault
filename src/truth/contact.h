#pragma once
#include "terrain.h"
#include "vehicle.h"
#include <array>

// A replay starts at the scored state and has no path back into guidance.
struct ImpactReplay
{
    static constexpr int Hz = 480;
    static constexpr int Seconds = 5;
    std::vector<VehicleState> States;
    std::array<double,4> BreakTime{};
    double HullTime = -1;
    void Build(const VehicleState& initial, const VehicleParams& vehicle, const Terrain& ground);
};
