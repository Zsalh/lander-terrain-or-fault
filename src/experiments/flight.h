// Physics and attitude control run at 100 Hz. Navigation and guidance run at 10 Hz.
// Attitude is assumed known when projecting each slant range onto the vertical.

#pragma once
#include <memory>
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
    bool MapCompensation = false; // map-equipped flights may remove mapped relief before filtering

    // a touchdown counts as safe only if all three hold
    double SafeVertical = 3.0; // m/s
    double SafeHorizontal = 1.0; // m/s
    double SafeTilt = 10.0; // deg
};

// Read-only telemetry captured at the onboard tick. The state machine
// resets its vote counters on commitment, so retain the required run length.
struct FlightTrace
{
    double Primary = 0, Forward = 0; // measured slant projected vertically, before map correction
    double Posterior = 0, KalmanAgl = 0; // filter datum and height above its accepted surface
    double MapAdjustment = 0; // primary footprint minus estimated vehicle ground elevation
    bool Alert = false, Changed = false, Cut = false;
    bool FreezeDetected = false;
    double MatchedLead = -1; // seconds, read only for a terrain timing vote
    double Onset = 0, Excursion = 0, Threshold = 0;
    int ConfirmN = 0, Votes = 0, Required = 0;
    double CutInput = 0, CutLimit = 0;
    int CutN = 0;
    bool Event() const { return Alert || Changed || FreezeDetected || Cut; }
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
    double Range1; // measured slant range, including noise and any fault (m)
    double Range2; // zero when absent
    double Residual; // beam 1 apparent height minus the prediction (m)
    Verdict MapVote = Verdict::NoEvent;
    Verdict TimingVote = Verdict::NoEvent;
    bool Frozen = false;
    Belief State;
    Verdict Call;
    Vec3 BodyRate{}; // for continuous attitude interpolation in the renderer
    FlightTrace Trace;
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
    VehicleState Touchdown; // exact terminal physics step, valid when Landed
    std::vector<FlightRow> Log;
};

// same world, events at the same times, but at the 6-DOF handoff ground speed
Scenario ToFlight(Scenario s, const FlightConfig& fc);

FlightResult RunFlight(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl, const FlightConfig& fc,
                       double tMax = 200.0, bool keepLog = false);

// One Advance runs an onboard cycle and its physics substeps, stopping at contact.
// The log is owned by the session. References to individual rows may expire on Advance.
class FlightSession
{
public:
    FlightSession(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl,
                  const FlightConfig& fc, bool keepLog = true);
    ~FlightSession();
    void Advance();
    const FlightResult& Result() const;
private:
    struct Impl;
    std::unique_ptr<Impl> data;
    friend FlightResult RunFlight(const Scenario&, const OnboardConfig&, const ControlConfig&,
                                  const FlightConfig&, double, bool);
};

// every onboard step: truth, attitude, thrust, beam hits and the call, for plots and the 3D replay
bool WriteFlightLog(const FlightResult& r, const Scenario& s, const std::string& path);
