// scorer.cpp

#include "scorer.h"
#include <algorithm>
#include <cmath>
using namespace std;

vector<EventTruth> TrueEvents(const Scenario& s)
{
    vector<EventTruth> events;

    // a step reaches beam 1 when the lander is over its edge
    if (s.Ground.Type == TerrainType::Step && s.Path.Vx > 0)
    {
        events.push_back({Cause::Terrain, s.Ground.X0 / s.Path.Vx});
    }
    if (s.PlantedFault.Type != FaultType::None)
    {
        events.push_back({Cause::Fault, s.PlantedFault.TStart});
    }

    sort(events.begin(), events.end(), [](const EventTruth& a, const EventTruth& b) { return a.Time < b.Time; });
    return events;
}

Label LabelCase(const Scenario& s, const OnboardConfig& cfg, const TerrainMap& map)
{
    vector<EventTruth> events = TrueEvents(s);
    if (events.empty())
    {
        return Label::NoEvent;
    }

    // set E: separable if either the map or the beams can separate it on their own
    if (cfg.Disc.Set == InfoSet::E)
    {
        OnboardConfig asC = cfg;
        OnboardConfig asD = cfg;
        asC.Disc.Set = InfoSet::C;
        asD.Disc.Set = InfoSet::D;
        Label byMap = LabelCase(s, asC, map);
        Label byBeams = LabelCase(s, asD, map);

        if (byMap == Label::Distinguishable || byBeams == Label::Distinguishable)
        {
            return Label::Distinguishable;
        } else if (byMap == Label::Ambiguous && byBeams == Label::Ambiguous)
        {
            return Label::Ambiguous;
        }
        return Label::Marginal;
    }

    const DiscriminatorConfig& c = cfg.Disc;
    const EventTruth& e = events[0];
    double sig = s.SigmaRange;
    bool frozen = (e.What == Cause::Fault && s.PlantedFault.Type == FaultType::Frozen);

    // a jump buried in the noise can't be separated from no event at all
    double d = 0.0;
    if (!frozen)
    {
        d = (e.What == Cause::Terrain) ? fabs(s.Ground.Size) : fabs(s.PlantedFault.Size);
        if (d < c.DetectK * sig)
        {
            return Label::Ambiguous;
        } else if (d < (c.DetectK + 3.0) * sig)
        {
            return Label::Marginal;
        }
    }

    // frozen: separable once the descent rate is faster than any slope we allow could explain
    int n = c.SlopeN;
    double den = c.Dt * c.Dt * n * (n * n - 1) / 12.0;
    double slopeSigma = sig / sqrt(den);
    double rateLimit = c.MaxSlope * s.Path.Vx;
    Label frozenLabel = Label::Marginal;
    if (s.Path.Vz <= rateLimit)
    {
        frozenLabel = Label::Ambiguous;
    } else if (s.Path.Vz >= rateLimit + 6.0 * slopeSigma)
    {
        frozenLabel = Label::Distinguishable;
    }

    if (c.Set == InfoSet::A)
    {
        return Label::Ambiguous;
    }

    if (c.Set == InfoSet::B)
    {
        return frozen ? frozenLabel : Label::Ambiguous;
    }

    if (c.Set == InfoSet::C)
    {
        if (frozen)
        {
            return (frozenLabel == Label::Ambiguous) ? Label::Marginal : frozenLabel; // the map might still catch it
        }

        // terrain: is the mapped feature bigger than the map's own error?
        // fault: the map is flat here, is the jump bigger than ground the map could have missed?
        double size = (e.What == Cause::Terrain) ? fabs(map.Mapped.Size) : d;
        double jumpSigma = sig * sqrt(1.0 / c.JumpN + 1.0 / c.BaselineN);
        if (size <= map.HeightError)
        {
            return Label::Ambiguous;
        } else if (size >= map.HeightError + 6.0 * jumpSigma)
        {
            return Label::Distinguishable;
        }
        return Label::Marginal;
    }

    // set D
    if (frozen)
    {
        return (frozenLabel == Label::Ambiguous) ? Label::Marginal : frozenLabel;
    }
    if (e.What == Cause::Fault && !s.SharedFault)
    {
        return Label::Distinguishable; // beam 2 never moves
    }

    // ground vs a fault on both beams: only the stagger between the beams separates them
    int lead = (int)round(s.BeamSpacing / s.Path.Vx / s.Dt);
    if (lead == 0)
    {
        return Label::Ambiguous;
    } else if (lead >= c.TimingTolN + 2)
    {
        return Label::Distinguishable;
    }
    return Label::Marginal;
}

static Belief BeliefFor(Cause c)
{
    return (c == Cause::Terrain) ? Belief::Terrain : Belief::SensorFault;
}

RunScore ScoreRun(const Scenario& s, const OnboardConfig& cfg, const TerrainMap& map,
                  const vector<LogRow>& truth, const vector<OnboardRow>& onboard,
                  double liveT, double recoverT)
{
    RunScore score;
    score.Truth = LabelCase(s, cfg, map);
    vector<EventTruth> events = TrueEvents(s);

    // no event planted: only false alarms and the navigation error count
    if (events.empty())
    {
        double sum = 0.0;
        int count = 0;
        for (size_t i = 0; i < truth.size(); i++)
        {
            if (onboard[i].Events > 0)
            {
                score.FalseAlarm = true;
            }
            if (truth[i].Time >= 3.0)
            {
                sum += fabs(onboard[i].AglEst - (truth[i].HTrue - truth[i].GroundHeight));
                count++;
            }
        }
        score.NavCost = (count > 0) ? sum / count : 0.0;
        return score;
    }

    double t1 = events[0].Time;
    Belief right = BeliefFor(events[0].What);
    Belief wrong = (right == Belief::Terrain) ? Belief::SensorFault : Belief::Terrain;

    // a second event only matters for recovery if it is the other kind
    double t2 = 1e9;
    if (events.size() > 1 && events[1].What != events[0].What)
    {
        score.HasSecond = true;
        t2 = events[1].Time;
    }

    bool firstCallSeen = false;
    double sum = 0.0;
    double sum2 = 0.0;
    int count = 0;
    int count2 = 0;
    Belief atSecond = Belief::Unresolved;
    bool atSecondSet = false;

    for (size_t i = 0; i < truth.size(); i++)
    {
        double t = truth[i].Time;
        const OnboardRow& o = onboard[i];

        // small slack so a jump confirmed in the same step as the event isn't called early
        if (o.Events > 0 && t < t1 - 1e-9)
        {
            score.FalseAlarm = true;
        }
        if (o.Events > 0 && t >= t1)
        {
            score.Detected = true;
        }

        if (t >= t1 && t < t2)
        {
            if (o.State != Belief::Unresolved)
            {
                score.Committed = true;
                if (score.Truth == Label::Ambiguous)
                {
                    score.Unsupported = true;
                }
                if (!firstCallSeen)
                {
                    firstCallSeen = true;
                    score.Right = (o.State == right);
                }
            }
            if (o.State == wrong)
            {
                score.Wrong = true;
            }
            if (o.State == right && score.DecideTime < 0)
            {
                score.DecideTime = t - t1;
            }
        }

        double err = fabs(o.AglEst - (truth[i].HTrue - truth[i].GroundHeight));
        if (t >= t1)
        {
            sum += err;
            count++;
        }

        if (score.HasSecond && t >= t2)
        {
            sum2 += err;
            count2++;

            if (!atSecondSet)
            {
                atSecond = o.State;
                atSecondSet = true;
            }

            // recovery: still holding the call from the first event?
            if (atSecond == right && o.State != right && score.RecoverTime < 0)
            {
                score.RecoverTime = t - t2;
            }
        }
    }

    score.NavCost = (count > 0) ? sum / count : 0.0;
    score.NavCostAfterSecond = (count2 > 0) ? sum2 / count2 : 0.0;
    score.MissedOrLate = (score.Truth == Label::Distinguishable) && (score.DecideTime < 0 || score.DecideTime > liveT);

    if (score.HasSecond && atSecond == right)
    {
        score.Stuck = (score.RecoverTime < 0 || score.RecoverTime > recoverT);
    }

    return score;
}
