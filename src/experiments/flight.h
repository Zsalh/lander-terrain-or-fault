// flight.h
// 6-DOF closed loop: the lander as a rigid body over the terrain, flown by guidance and attitude control
// on the onboard estimates. The onboard side is the same filter, discriminator and decision machine as the
// 1-D runs: the slant ranges are turned into apparent heights with the attitude before they reach it.
//
// Rates: the physics and the attitude loop run at 100 Hz, sensors, onboard and guidance at 10 Hz.
// Attitude comes from a star tracker and gyros, which are far better than anything else here, so it is known.

#pragma once
#include <string>
#include <vector>
#include "onboard.h"
#include "../control/attitude_control.h"
#include "../control/descent_control.h"
#include "../control/guidance.h"
#include "../truth/vehicle.h"

struct FlightConfig
{
    VehicleParams Vehicle;
    GuidanceConfig Guidance;
    AttitudeConfig Attitude;
    double GroundSpeed = 30.0; // downrange speed at the handoff (m/s)
    double HandoffTilt = 25.0; // the earlier descent hands over already tilted back to brake (deg)
    double Beam1Cant = 25.0; // beam 1 is canted back from body -z by this much, so it points straight down while braking (deg)
    double Beam2Ahead = 2.9; // beam 2 points this much further forward: about 25 m ahead of beam 1 from 500 m up (deg)
    double VelocitySigma = 0.05; // Doppler velocimeter noise on each horizontal axis (m/s)
    double CgOffsetSigma = 0.01; // center of mass off the engine axis, per body axis (m)
    int Substeps = 10; // physics steps per onboard step
    double MaxRange = 3000.0; // beyond this the beams see nothing (m)

    // a touchdown counts as safe only if all three hold
    double SafeVertical = 3.0; // m/s
    double SafeHorizontal = 1.0; // m/s
    double SafeTilt = 10.0; // deg
};

struct FlightRow
{
    double Time;
    Vec3 Pos; // center of mass
    Vec3 Vel;
    Quat Att;
    double Thrust; // main engine (N)
    int EngineOn;
    Vec3 Hit1; // where each beam meets the ground
    Vec3 Hit2;
    double AglTrue; // footpads above the ground under them
    double AglEst;
    double AglLow;
    double AglHigh;
    Belief State;
    Verdict Call;
};

struct FlightResult
{
    bool Landed = false;
    bool Safe = false;
    double VerticalSpeed = 0.0; // at touchdown (m/s)
    double HorizontalSpeed = 0.0;
    double Tilt = 0.0; // deg
    double Miss = 0.0; // footpads to the target (m)
    double Time = 0.0;
    double CutoffAgl = -1.0; // true footpad height when the engine shut off (m)
    double FuelUsed = 0.0; // kg
    std::vector<FlightRow> Log;
};

// same world, events at the same times, but at the 6-DOF handoff ground speed
Scenario ToFlight(Scenario s, const FlightConfig& fc);

FlightResult RunFlight(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl, const FlightConfig& fc,
                       double tMax = 200.0, bool keepLog = false);

// every onboard step: truth, attitude, thrust, beam hits and the call, for plots and the 3D replay
bool WriteFlightLog(const FlightResult& r, const Scenario& s, const std::string& path);
