// onboard.cpp

#include "onboard.h"
#include <algorithm>
#include <cmath>
using namespace std;

vector<Measurement> SensorsOnly(const vector<LogRow>& rows)
{
    vector<Measurement> meas;
    for (const LogRow& r : rows)
    {
        Measurement m;
        m.Time = r.Time;
        m.X = r.X;
        m.AImu = r.AImu;
        m.Z1 = r.Z;
        m.Z2 = r.Z2;
        meas.push_back(m);
    }
    return meas;
}

OnboardState MakeOnboard(const OnboardConfig& cfg, const TerrainMap& map)
{
    OnboardState ob;
    ob.Cfg = cfg;
    ob.Map = map;
    ob.Filter = MakeFilter(cfg.AccelNoise, cfg.Disc.SigmaRange);
    ob.Disc = MakeDiscriminator(cfg.Disc, map);
    ob.Machine = MakeMachine(cfg.Rule);
    ob.UseMap = (cfg.Disc.Set == InfoSet::C || cfg.Disc.Set == InfoSet::E);
    return ob;
}

// average residual from a jump's onset to now: where the reading sits after the jump
static double LevelSince(const JumpDetector& det, int from)
{
    double sum = 0.0;
    int n = 0;
    for (int i = from; i < (int)det.Residuals.size(); i++)
    {
        sum += det.Residuals[i];
        n++;
    }
    return sum / n;
}

// one range reading into the filter, unless it is too far off to be the same ground
static void FuseIfClose(AltitudeFilter& f, double hMeas, double gateK)
{
    if (fabs(hMeas - f.H) <= gateK * InnovationSigma(f))
    {
        FilterUpdate(f, hMeas);
    }
}

OnboardRow OnboardStep(OnboardState& ob, const Measurement& m, const Verdict* forced)
{
    const OnboardConfig& cfg = ob.Cfg;

    // move the filter on the accelerometer; the very first step starts it on the range instead
    bool first = !ob.Filter.Started;
    if (first)
    {
        FilterStart(ob.Filter, m.Z1 + ob.GroundRef, cfg.HandoffSpeed, cfg.HandoffSigma, cfg.HandoffBias, cfg.HandoffBiasSigma);
    } else
    {
        FilterPredict(ob.Filter, cfg.Disc.Dt, m.AImu);
    }
    double hPred = ob.Filter.H;

    // current beam geometry, when it changes from step to step. A hovering lander has no ground speed,
    // so it is held at 1 m/s: the timing test's lead (spacing / speed) stays finite.
    if (m.GroundSpeed >= 0.0)
    {
        ob.Disc.Cfg.GroundSpeed = max(m.GroundSpeed, 1.0);
    }
    if (m.BeamSpacing >= 0.0)
    {
        ob.Disc.Cfg.BeamSpacing = m.BeamSpacing;
    }

    // the jump tests run on the prediction, before this step's range can pull the filter toward itself
    Verdict v = DiscriminatorStep(ob.Disc, m.X, m.Z1, m.Z2, hPred, ob.Filter.V);
    if (forced != nullptr)
    {
        v = *forced;
    } else if (ob.Disc.Frozen)
    {
        ob.BeamDead = true;
    }

    DecisionStep(ob.Machine, v);
    Belief state = ob.Machine.State;

    int events = (int)ob.Disc.Beam1.Events.size();
    int latest = events - 1;

    // is the range reading in question yet (forced verdicts can come before the detector fires)
    bool questioned = (forced != nullptr) ? (v != Verdict::NoEvent) : (events > 0);

    // where the reading sits since the latest jump (a forced call can come before any jump is found)
    double level = (latest >= 0) ? LevelSince(ob.Disc.Beam1, ob.Disc.Beam1.Events.back().Onset) : m.Z1 - hPred;

    // accepted ground: move it when the latest jump is taken as terrain, put it back if that call is dropped.
    // With the filter on the range, z - h sits at minus the ground height, so the new ground is minus the new level.
    bool accepting = (state == Belief::Terrain) && (v == Verdict::Terrain || cfg.Rule == Policy::AlwaysAccept);
    if (accepting && latest != ob.Accepted)
    {
        ob.GroundBefore = ob.GroundRef;
        ob.GroundRef = -level;
        ob.Accepted = latest;
        ob.BeamDead = false;
    } else if (state != Belief::Terrain && ob.Accepted != -2 && ob.Accepted == latest)
    {
        ob.GroundRef = ob.GroundBefore;
        ob.Accepted = -2;
    }

    // the same jump taken off the range as an offset, for as long as it isn't accepted as ground.
    // A cliff and an offset fault move the reading by the same constant, so either way the shifted range
    // still tracks the lander's height above the starting ground. Only the height above the ground is in question.
    // It is taken once: an offset is one constant, and a beam that keeps jumping (frozen, drifting) runs off
    // the filter and the gate drops it, instead of a fresh offset dragging the filter along with it.
    bool holding = questioned && state != Belief::Terrain;
    if (holding && ob.OffsetFor == -2)
    {
        ob.Offset = level + ob.GroundRef;
        ob.OffsetFor = latest;
    } else if (state == Belief::Terrain && ob.OffsetFor != -2)
    {
        ob.Offset = 0.0;
        ob.OffsetFor = -2;
    }

    // feed the range in only while the beam is trusted
    if (!first)
    {
        bool trusted = !questioned || state == Belief::Terrain;
        if (trusted)
        {
            FuseIfClose(ob.Filter, m.Z1 + ob.GroundRef, cfg.GateK);
        } else if (cfg.Safeguards)
        {
            // rejected or still in question: with the offset taken out, the beam keeps the height and speed honest
            if (!ob.BeamDead)
            {
                FuseIfClose(ob.Filter, m.Z1 + ob.GroundRef - ob.Offset, cfg.GateK);
            }
            // beam 2 called beam 1 broken by not seeing the jump, so it is over the same ground.
            // A fault shared by both beams sits far off the filter and the gate keeps it out.
            bool twoBeams = (ob.Cfg.Disc.Set == InfoSet::D || ob.Cfg.Disc.Set == InfoSet::E);
            if (state == Belief::SensorFault && twoBeams)
            {
                FuseIfClose(ob.Filter, m.Z2 + ob.GroundRef, cfg.GateK);
            }
        }
    }

    OnboardRow r;
    r.Time = m.Time;
    r.HEst = ob.Filter.H;
    r.VEst = ob.Filter.V;
    r.Residual = m.Z1 - hPred;
    r.Call = v;
    r.State = state;
    r.Events = events;

    // ground height to use without the range: the map if there is one, otherwise the accepted ground
    double groundRef = ob.UseMap ? MapHeight(ob.Map, m.X) : ob.GroundRef;

    double withRange = m.Z1;
    double withoutRange = ob.Filter.H - groundRef;

    if (!questioned)
    {
        r.AglEst = withRange;
    } else if (state == Belief::Terrain)
    {
        r.AglEst = withRange;
    } else if (state == Belief::SensorFault)
    {
        r.AglEst = withoutRange;
    } else
    {
        // unresolved: keep both guesses, fly on the midpoint
        r.AglEst = 0.5 * (withRange + withoutRange);
    }

    // the guess without the range is only as good as the filter. Flying on the low edge of its spread
    // keeps a long coast on the IMU from arriving fast.
    double withoutLow = withoutRange;
    if (cfg.Safeguards)
    {
        withoutLow = withoutRange - cfg.MarginK * sqrt(ob.Filter.P[0][0]);
    }

    r.AglLow = r.AglEst;
    r.AglHigh = r.AglEst;
    if (questioned && state == Belief::Unresolved)
    {
        r.AglLow = min(withRange, withoutLow);
        r.AglHigh = max(withRange, withoutRange);
    } else if (questioned && state == Belief::SensorFault && cfg.Safeguards)
    {
        // fly on the call, but cutting the engine can't be undone: it waits until the rejected range agrees too
        r.AglLow = withoutLow;
        r.AglHigh = max(withRange, withoutRange);
    }

    return r;
}

vector<OnboardRow> RunOnboard(const vector<Measurement>& meas, const OnboardConfig& cfg,
                              const TerrainMap& map, const vector<Verdict>* forced)
{
    vector<OnboardRow> out;
    OnboardState ob = MakeOnboard(cfg, map);

    for (size_t i = 0; i < meas.size(); i++)
    {
        const Verdict* f = (forced != nullptr) ? &(*forced)[i] : nullptr;
        out.push_back(OnboardStep(ob, meas[i], f));
    }

    return out;
}
