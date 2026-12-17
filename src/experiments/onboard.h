// The onboard estimator receives measurements only. Truth stays in the simulator.

#pragma once
#include <vector>
#include "sim.h"
#include "../estimator/kalman.h"
#include "../diagnosis/discriminator.h"
#include "../decision/decision.h"

struct Measurement
{
    double Time;
    double X; // along-track position from navigation; map registration error stands in for any error in it
    double AImu; // accelerometer reading over the last step (m/s^2)
    double Z1;
    double Z2;

    // 6-DOF only: the beam footprints' current ground speed and spacing, which change as the lander brakes and tilts.
    // Negative means fixed, and the values in the discriminator config are used.
    double GroundSpeed = -1.0;
    double BeamSpacing = -1.0;
};

struct OnboardConfig
{
    DiscriminatorConfig Disc;
    Policy Rule;
    double AccelNoise = 0.05; // assumed process noise (m/s^2)
    double HandoffSpeed; // vertical speed from the previous phase (m/s)
    double HandoffSigma; // its uncertainty (m/s)
    double HandoffBias; // accelerometer bias from the previous phase (m/s^2)
    double HandoffBiasSigma; // its uncertainty (m/s^2)
    double GateK = 5.0; // innovation gate in standard deviations

    // Offset correction, secondary beam fallback and conservative altitude bounds.
    bool Safeguards = true;
    double MarginK = 3.0; // standard deviations subtracted from inertial height for braking
};

struct OnboardRow
{
    double Time;
    double HEst;
    double VEst;
    double Residual; // z1 minus the filter's height before this step's update
    Verdict Call;
    Belief State;
    int Events; // jumps found on beam 1 so far
    double AglEst; // nominal clearance (m)
    double AglLow; // clearance for braking (m)
    double AglHigh; // clearance for cutoff (m)
};

struct OnboardState
{
    OnboardConfig Cfg;
    TerrainMap Map;
    AltitudeFilter Filter;
    Discriminator Disc;
    DecisionMachine Machine;
    bool UseMap;

    // Ground elevation relative to handoff. Only accepted terrain moves this reference.
    double GroundRef = 0.0;
    double GroundBefore = 0.0; // saved for rollback if the decision is reopened
    int Accepted = -2; // index of the beam 1 jump GroundRef was last moved for (-2 none, -1 a forced call before any jump)

    double Offset = 0.0; // offset taken out of the range while a jump isn't accepted as ground (m)
    int OffsetFor = -2; // index of the beam 1 jump the offset was measured for (same codes as Accepted)
    bool BeamDead = false; // frozen primary excluded from fusion
};

std::vector<Measurement> SensorsOnly(const std::vector<LogRow>& rows);

OnboardState MakeOnboard(const OnboardConfig& cfg, const TerrainMap& map);

// one step. forced is only for the upper-bound check: a verdict handed in instead of the discriminator's.
OnboardRow OnboardStep(OnboardState& ob, const Measurement& m, const Verdict* forced = nullptr);

std::vector<OnboardRow> RunOnboard(const std::vector<Measurement>& meas, const OnboardConfig& cfg,
                                   const TerrainMap& map, const std::vector<Verdict>* forced = nullptr);
