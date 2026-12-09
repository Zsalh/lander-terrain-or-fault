// onboard.h
// everything the lander runs. It only ever gets Measurements, never the truth columns of a LogRow.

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
    double AccelNoise = 0.05; // what the filter assumes for accelerometer noise and anything else it doesn't model (m/s^2)
    double HandoffSpeed; // vertical speed from the previous phase (m/s)
    double HandoffSigma; // its uncertainty (m/s)
    double HandoffBias; // accelerometer bias from the previous phase (m/s^2)
    double HandoffBiasSigma; // its uncertainty (m/s^2)
    double GateK = 5.0; // a range reading this many sigmas off the filter is never fed in, even while the beam is trusted

    // what to do once beam 1 is questioned: keep using it shifted back unless it froze, fall back on beam 2 once it is
    // called broken, fly on the low edge of the IMU guess, and only cut the engine when every height guess agrees.
    // The comparison rules fly without these, as they were built.
    bool Safeguards = true;
    double MarginK = 3.0; // sigmas of filter height spread taken off the IMU guess when flying on it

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
    double AglEst; // what the lander thinks its height above the ground is
    double AglLow; // the lower of the two guesses (range vs IMU minus ground) while they can't be told apart; AglEst otherwise
    double AglHigh; // the higher of the two; the engine only cuts on this one while the call is open or the range is rejected
};

// what the lander carries from one step to the next
struct OnboardState
{
    OnboardConfig Cfg;
    TerrainMap Map;
    AltitudeFilter Filter;
    Discriminator Disc;
    DecisionMachine Machine;
    bool UseMap;

    // ground height under the beam the lander has accepted, measured from the ground it started over.
    // It moves only when a jump is accepted as terrain, so a broken sensor can't drag it along.
    double GroundRef = 0.0;
    double GroundBefore = 0.0; // GroundRef before the last jump was accepted, to go back to if the call is dropped
    int Accepted = -2; // index of the beam 1 jump GroundRef was last moved for (-2 none, -1 a forced call before any jump)

    // beam 1 after it is questioned
    double Offset = 0.0; // offset taken out of the range while a jump isn't accepted as ground (m)
    int OffsetFor = -2; // index of the beam 1 jump the offset was measured for (same codes as Accepted)
    bool BeamDead = false; // the frozen test caught it: it no longer follows the ground, shifted or not
};

std::vector<Measurement> SensorsOnly(const std::vector<LogRow>& rows);

OnboardState MakeOnboard(const OnboardConfig& cfg, const TerrainMap& map);

// one step. forced is only for the upper-bound check: a verdict handed in instead of the discriminator's.
OnboardRow OnboardStep(OnboardState& ob, const Measurement& m, const Verdict* forced = nullptr);

std::vector<OnboardRow> RunOnboard(const std::vector<Measurement>& meas, const OnboardConfig& cfg,
                                   const TerrainMap& map, const std::vector<Verdict>* forced = nullptr);
