#include "discriminator.h"
#include <algorithm>
#include <cmath>
using namespace std;

// the jump test on sample j: is it past the threshold from the level before it?
// the "before" window is BaselineN long once there is enough history, and never shorter than MinBaselineN
static void TestSample(JumpDetector& det, const DiscriminatorConfig& cfg, int j)
{
    if (j < 1)
    {
        return;
    }

    // baseline window ends GuardN samples back so the jump itself doesn't leak into it
    int hi = j - cfg.GuardN;
    int lo = max(0, hi - cfg.BaselineN);

    double mean = 0.0;
    if (hi - lo >= cfg.MinBaselineN)
    {
        for (int i = lo; i < hi; i++)
        {
            mean += det.Residuals[i];
        }
        mean /= (hi - lo);
    } else
    {
        // too little history for a window: the filter started on the first reading, so that reading is the reference
        mean = det.Residuals[0];
    }

    // threshold comes from the sensor's noise spec, not the window's own spread:
    // a frozen sensor makes the residual ramp, and a ramp inflates the window's spread enough to hide itself
    double spread = cfg.SigmaRange;

    if (fabs(det.Residuals[j] - mean) > cfg.DetectK * spread)
    {
        det.Above++;
    } else
    {
        det.Above = 0;
    }

    if (det.Above == cfg.ConfirmN)
    {
        JumpEvent e;
        e.Onset = j - cfg.ConfirmN + 1;
        e.Baseline = mean;
        e.Spread = spread;
        det.Events.push_back(e);

        // don't look for the next jump until the baseline window is entirely after this one
        det.Above = 0;
        det.ArmedAt = e.Onset + cfg.ConfirmN + cfg.GuardN + cfg.BaselineN;
    }
}

void DetectorStep(JumpDetector& det, const DiscriminatorConfig& cfg, double residual)
{
    det.Residuals.push_back(residual);
    int k = (int)det.Residuals.size() - 1;

    if (det.ArmedAt < 0)
    {
        det.ArmedAt = cfg.WarmupN;
    }

    // warm-up just ended: look back over it for a jump that happened before the detector was on.
    // Only the filter's speed and bias need the warm-up; the residual has a reference from the first sample,
    // because the filter starts on that reading. Without the look-back, a jump inside the warm-up gets dated
    // late and measured short, because the first "before" window straddles it.
    if (k == cfg.WarmupN && det.Events.empty())
    {
        det.ArmedAt = 1;
        for (int j = det.ArmedAt; j < k; j++)
        {
            if (j >= det.ArmedAt)
            {
                TestSample(det, cfg, j);
            }
        }
    }

    // finish measuring any jump that now has enough samples after it
    for (JumpEvent& e : det.Events)
    {
        if (!e.JumpKnown && k >= e.Onset + cfg.JumpN - 1)
        {
            double sum = 0.0;
            for (int i = e.Onset; i < e.Onset + cfg.JumpN; i++)
            {
                sum += det.Residuals[i];
            }
            e.Jump = sum / cfg.JumpN - e.Baseline;
            e.JumpKnown = true;
        }
    }

    if (k < det.ArmedAt)
    {
        return;
    }

    TestSample(det, cfg, k);
}

Discriminator MakeDiscriminator(const DiscriminatorConfig& cfg, const TerrainMap& map)
{
    Discriminator d;
    d.Cfg = cfg;
    d.Map = map;
    return d;
}

// a stuck sensor stops following the descent: the range rate stops matching the filter's speed
// ground can only explain the gap if it slopes, and we don't expect slopes steeper than MaxSlope
bool FrozenEvidence(const Discriminator& d, double vEst)
{
    const DiscriminatorConfig& c = d.Cfg;
    const JumpEvent& e = d.Beam1.Events.back();
    int k = (int)d.Ranges.size() - 1;
    int n = c.SlopeN;

    // only fit samples that are all after the onset
    if (k < e.Onset + n - 1)
    {
        return false;
    }

    // least-squares slope of the range over the last n samples
    double tMean = 0.0;
    double zMean = 0.0;
    for (int i = 0; i < n; i++)
    {
        tMean += i * c.Dt;
        zMean += d.Ranges[k - n + 1 + i];
    }
    tMean /= n;
    zMean /= n;

    double num = 0.0;
    double den = 0.0;
    for (int i = 0; i < n; i++)
    {
        double dt = i * c.Dt - tMean;
        num += dt * (d.Ranges[k - n + 1 + i] - zMean);
        den += dt * dt;
    }
    double rangeRate = num / den;

    // z = h - T, so the range rate minus the filter's speed is minus the ground's rate under the beam
    double mismatch = rangeRate - vEst;
    double slopeSigma = c.SigmaRange / sqrt(den);
    double limit = c.MaxSlope * c.GroundSpeed + c.ExplainK * slopeSigma;

    return fabs(mismatch) > limit;
}

// does the map explain the jump? the map can be off by HeightError in size and PositionError in place
Verdict MapTest(const Discriminator& d)
{
    const DiscriminatorConfig& c = d.Cfg;
    const JumpEvent& e = d.Beam1.Events.back();

    if (!e.JumpKnown)
    {
        return Verdict::CantTell;
    }

    // look far enough either side of the onset to cover the position error and the detection delay
    double xOnset = d.Positions[e.Onset];
    double w = d.Map.PositionError + d.Speeds[e.Onset] * c.Dt * (c.JumpN + c.ConfirmN);

    // a drop in the ground makes the range jump up, so the predicted jump is ground before minus ground after
    double mapJump = MapHeight(d.Map, xOnset - w) - MapHeight(d.Map, xOnset + w);

    double jumpSigma = e.Spread * sqrt(1.0 / c.JumpN + 1.0 / c.BaselineN);
    double slack = d.Map.HeightError + c.ExplainK * jumpSigma;

    if (fabs(e.Jump - mapJump) > slack)
    {
        return Verdict::Fault; // no ground the map allows can make this jump
    } else if (fabs(mapJump) > slack)
    {
        return Verdict::Terrain; // the map has a real feature here and it matches
    }

    return Verdict::CantTell; // small enough to be ground the map missed
}

// beam 2 looks BeamSpacing ahead, so real ground reaches it first, by BeamSpacing / GroundSpeed
// a fault on beam 1 alone never shows on beam 2, and a shared fault hits both at the same moment
Verdict TimingTest(const Discriminator& d, double* matchedLeadSeconds)
{
    const DiscriminatorConfig& c = d.Cfg;
    int o1 = d.Beam1.Events.back().Onset;
    int k = (int)d.Ranges.size() - 1;
    int lead = d.Leads[o1];
    int tol = c.TimingTolN;

    bool found = false;
    int o2 = 0;
    for (const JumpEvent& e : d.Beam2.Events)
    {
        if (e.Onset >= o1 - lead - tol && e.Onset <= o1 + tol)
        {
            found = true;
            o2 = e.Onset;
        }
    }

    if (!found)
    {
        if (k >= o1 + tol)
        {
            return Verdict::Fault; // ground would have shown up on beam 2 by now
        }
        return Verdict::CantTell;
    }

    if (matchedLeadSeconds) *matchedLeadSeconds = (o1 - o2) * c.Dt;
    // with the beams too close together, staggered and simultaneous look the same
    if (lead <= tol)
    {
        return Verdict::CantTell;
    }

    if (abs(o2 - (o1 - lead)) <= tol)
    {
        return Verdict::Terrain;
    } else if (abs(o2 - o1) <= tol)
    {
        return Verdict::Fault;
    }

    return Verdict::CantTell;
}

Verdict DiscriminatorStep(Discriminator& d, double x, double z1, double z2, double hEst, double vEst)
{
    d.Ranges.push_back(z1);
    d.Positions.push_back(x);
    d.Speeds.push_back(d.Cfg.GroundSpeed);
    d.Leads.push_back((d.Cfg.GroundSpeed > 0.0) ? (int)round(d.Cfg.BeamSpacing / d.Cfg.GroundSpeed / d.Cfg.Dt) : 0);
    d.Frozen = false;

    // residual: how far the range is from what flat ground at height hEst would give
    DetectorStep(d.Beam1, d.Cfg, z1 - hEst);
    if (d.Cfg.Set == InfoSet::D || d.Cfg.Set == InfoSet::E)
    {
        DetectorStep(d.Beam2, d.Cfg, z2 - hEst);
    }

    if (d.Beam1.Events.empty())
    {
        return Verdict::NoEvent;
    }

    // set A has no history after the jump, so it can never tell
    if (d.Cfg.Set == InfoSet::A)
    {
        return Verdict::CantTell;
    }

    if (FrozenEvidence(d, vEst))
    {
        d.Frozen = true;
        return Verdict::Fault;
    }

    if (d.Cfg.Set == InfoSet::C)
    {
        return MapTest(d);
    } else if (d.Cfg.Set == InfoSet::D)
    {
        return TimingTest(d);
    } else if (d.Cfg.Set == InfoSet::E)
    {
        // two independent checks: if they disagree, one of them has been fooled (a bad map, say), so don't call it
        Verdict fromMap = MapTest(d);
        Verdict fromBeams = TimingTest(d);

        if (fromMap == fromBeams)
        {
            return fromMap;
        } else if (fromMap == Verdict::CantTell)
        {
            return fromBeams;
        } else if (fromBeams == Verdict::CantTell)
        {
            return fromMap;
        }
        return Verdict::CantTell;
    }

    return Verdict::CantTell;
}
