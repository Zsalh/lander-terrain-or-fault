// discriminator.h

#pragma once
#include <vector>
#include "../sensors/terrainmap.h"

// what the lander gets to use
// A = IMU + one beam, B = A + a window of past readings, C = B + imperfect map, D = B + second beam,
// E = C and D together (only calls it when the map and the beams agree)
enum class InfoSet
{
    A,
    B,
    C,
    D,
    E
};

enum class Verdict
{
    NoEvent, // nothing has jumped yet
    CantTell,
    Terrain,
    Fault
};

struct DiscriminatorConfig
{
    InfoSet Set;
    double Dt;
    double SigmaRange; // range noise from the sensor spec (m)
    double GroundSpeed; // the lander knows its own ground speed (m/s)
    double BeamSpacing = 0.0; // sets D and E only (m)

    double DetectK = 5.0; // a jump has to clear this many sigmas
    int WarmupN = 30; // let the filter settle before looking for jumps
    int BaselineN = 20; // samples averaged for the "before" level
    int MinBaselineN = 5; // shortest "before" window; with less history than this the first reading is the reference
    int GuardN = 3; // gap between the baseline window and the newest sample
    int ConfirmN = 3; // samples in a row past the threshold to call it a jump
    int JumpN = 5; // samples after the onset used to measure the jump size
    int SlopeN = 10; // samples used to fit the range rate (frozen test)
    double MaxSlope = 0.1; // steepest ground we expect (rise per m)
    int TimingTolN = 2; // how many steps two onsets can differ by and still count as the same moment
    double ExplainK = 4.0; // sigmas of slack when checking an explanation (3 let about 1 run in 100 through on noise alone)
};

struct JumpEvent
{
    int Onset; // index of the first sample past the threshold
    double Baseline; // residual level before the jump
    double Spread; // residual noise before the jump
    double Jump = 0.0; // size of the jump
    bool JumpKnown = false;
};

// watches one beam's residual and records every jump it finds
struct JumpDetector
{
    std::vector<double> Residuals;
    std::vector<JumpEvent> Events;
    int Above = 0; // samples in a row past the threshold
    int ArmedAt = -1; // first index where a new jump can be called
};

void DetectorStep(JumpDetector& det, const DiscriminatorConfig& cfg, double residual);

struct Discriminator
{
    DiscriminatorConfig Cfg;
    TerrainMap Map; // sets C and E only
    JumpDetector Beam1;
    JumpDetector Beam2;
    std::vector<double> Ranges; // raw beam 1 readings
    std::vector<double> Positions; // along-track position at each sample

    // beam geometry at each sample: a jump is judged on the geometry when it happened, which in 6-DOF can be
    // far from the geometry now. Lead = steps between beam 2 and beam 1 crossing the same ground.
    std::vector<int> Leads;
    std::vector<double> Speeds; // ground speed of the beam footprint (m/s)

    bool Frozen = false; // the latest verdict came from the frozen test: the beam has stopped following the ground
};

Discriminator MakeDiscriminator(const DiscriminatorConfig& cfg, const TerrainMap& map);

// one step: takes the new readings and the filter's height and speed, returns the call on the latest beam 1 jump
Verdict DiscriminatorStep(Discriminator& d, double x, double z1, double z2, double hEst, double vEst);

// pieces of the test, kept separate so they can be checked on their own
bool FrozenEvidence(const Discriminator& d, double vEst);
Verdict MapTest(const Discriminator& d);
Verdict TimingTest(const Discriminator& d);
