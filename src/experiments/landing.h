// landing.h
// closed loop: the descent law flies the lander on the onboard estimates, and the truth moves under the thrust it picks.
// Same sensors, same noise order and same events as RunSim; only the vertical motion now depends on the controller.
// Vertical only: the lander keeps its ground speed, so impact speed means vertical speed.

#pragma once
#include <string>
#include <vector>
#include "onboard.h"
#include "../control/descent_control.h"

const double SafeSpeed = 3.0; // touchdown faster than this is a crash (m/s)

struct LandingRow
{
    double Time;
    double HTrue;
    double VTrue; // up is positive
    double GroundHeight;
    double AglEst;
    double VEst;
    double Thrust; // commanded, as an upward acceleration (m/s^2)
    int EngineOn;
    Belief State;
};

struct LandingResult
{
    bool Landed = false; // reached the ground before the time ran out
    double ImpactSpeed = 0.0; // vertical speed at touchdown (m/s)
    double CutoffAgl = -1.0; // true height above the ground when the engine shut off (m)
    double Time = 0.0; // touchdown time (s)
    bool Safe = false; // landed at or under SafeSpeed
    std::vector<LandingRow> Log;
};

// tMax: hovering this long without touching down counts as running out of fuel
LandingResult RunLanding(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl,
                         double tMax = 200.0, bool keepLog = false);

bool WriteLandingLog(const LandingResult& r, const std::string& path);
