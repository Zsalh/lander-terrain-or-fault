// runner.cpp

#include "runner.h"
#include <algorithm>
#include <fstream>
using namespace std;

OnboardConfig ConfigFor(const Scenario& s, InfoSet set, Policy rule)
{
    // only things the lander would know: its sensor specs, time step, ground speed and beam layout
    OnboardConfig cfg;
    cfg.Disc.Set = set;
    cfg.Disc.Dt = s.Dt;
    cfg.Disc.SigmaRange = s.SigmaRange;
    cfg.Disc.GroundSpeed = s.Path.Vx;
    cfg.Disc.BeamSpacing = s.BeamSpacing;
    cfg.Rule = rule;
    Handoff h = HandoffFor(s);
    cfg.HandoffSpeed = h.Speed;
    cfg.HandoffSigma = s.HandoffSpeedSigma;
    cfg.HandoffBias = h.Bias;
    cfg.HandoffBiasSigma = s.HandoffBiasSigma;

    // the comparison rules fly as they were built: a rejected beam is dropped and the engine cuts on what they believe
    cfg.Safeguards = !(rule == Policy::Latch || rule == Policy::AlwaysAccept);
    return cfg;
}

RunScore RunCase(const Scenario& s, const OnboardConfig& cfg, bool oracle)
{
    vector<LogRow> truth = RunSim(s);
    TerrainMap map = BuildMap(s);

    vector<OnboardRow> onboard;
    if (oracle)
    {
        vector<EventTruth> events = TrueEvents(s);
        vector<Verdict> forced;
        for (const LogRow& r : truth)
        {
            Verdict v = Verdict::NoEvent;
            for (const EventTruth& e : events)
            {
                if (r.Time >= e.Time)
                {
                    v = (e.What == Cause::Terrain) ? Verdict::Terrain : Verdict::Fault;
                }
            }
            forced.push_back(v);
        }
        onboard = RunOnboard(SensorsOnly(truth), cfg, map, &forced);
    } else
    {
        onboard = RunOnboard(SensorsOnly(truth), cfg, map);
    }

    return ScoreRun(s, cfg, map, truth, onboard, LiveT, RecoverT);
}

void AddScore(Summary& sum, const RunScore& r)
{
    sum.Runs++;
    if (r.Truth == Label::Ambiguous)
    {
        sum.Ambiguous++;
    } else if (r.Truth == Label::Marginal)
    {
        sum.Marginal++;
    } else if (r.Truth == Label::Distinguishable)
    {
        sum.Distinguishable++;
    }

    sum.Detected += r.Detected ? 1 : 0;
    sum.FalseAlarms += r.FalseAlarm ? 1 : 0;
    sum.Committed += r.Committed ? 1 : 0;
    sum.Right += r.Right ? 1 : 0;
    sum.Wrong += r.Wrong ? 1 : 0;
    sum.Unsupported += r.Unsupported ? 1 : 0;
    sum.MissedOrLate += r.MissedOrLate ? 1 : 0;
    sum.Second += r.HasSecond ? 1 : 0;
    sum.Stuck += r.Stuck ? 1 : 0;

    if (r.DecideTime >= 0)
    {
        sum.DecideTimes.push_back(r.DecideTime);
    }
    sum.NavCostSum += r.NavCost;
    sum.NavCost2Sum += r.NavCostAfterSecond;
}

double Median(vector<double> v)
{
    if (v.empty())
    {
        return -1.0;
    }
    sort(v.begin(), v.end());
    size_t mid = v.size() / 2;
    if (v.size() % 2 == 0)
    {
        return 0.5 * (v[mid - 1] + v[mid]);
    }
    return v[mid];
}

void WriteSummaryHeader(ostream& out, const string& tagNames)
{
    out << tagNames << ",runs,ambiguous,marginal,distinguishable,detected,false_alarms,committed,right,wrong,"
        << "unsupported,missed_or_late,second,stuck,median_decide_s,nav_cost_m,nav_cost_after_second_m\n";
}

void WriteSummaryLine(ostream& out, const string& tags, const Summary& sum)
{
    double n = (sum.Runs > 0) ? sum.Runs : 1;
    out << tags << "," << sum.Runs << "," << sum.Ambiguous << "," << sum.Marginal << "," << sum.Distinguishable << ","
        << sum.Detected << "," << sum.FalseAlarms << "," << sum.Committed << "," << sum.Right << "," << sum.Wrong << ","
        << sum.Unsupported << "," << sum.MissedOrLate << "," << sum.Second << "," << sum.Stuck << ","
        << Median(sum.DecideTimes) << "," << sum.NavCostSum / n << "," << sum.NavCost2Sum / n << "\n";
}

static int StateCode(Belief b)
{
    if (b == Belief::Terrain)
    {
        return 1;
    } else if (b == Belief::SensorFault)
    {
        return 2;
    }
    return 0;
}

static int VerdictCode(Verdict v)
{
    if (v == Verdict::CantTell)
    {
        return 1;
    } else if (v == Verdict::Terrain)
    {
        return 2;
    } else if (v == Verdict::Fault)
    {
        return 3;
    }
    return 0;
}

bool WriteRunLog(const vector<LogRow>& truth, const vector<OnboardRow>& onboard, const string& path)
{
    ofstream out(path);
    if (!out)
    {
        return false;
    }

    // state: 0 unresolved, 1 terrain, 2 sensor fault. verdict: 0 no event, 1 can't tell, 2 terrain, 3 fault
    out << "t,h_true,x,terrain,fault_active,a_imu,z,z2,h_est,v_est,residual,verdict,state,agl_true,agl_est\n";
    for (size_t i = 0; i < truth.size(); i++)
    {
        const LogRow& r = truth[i];
        const OnboardRow& o = onboard[i];
        out << r.Time << "," << r.HTrue << "," << r.X << "," << r.GroundHeight << "," << r.FaultActive << ","
            << r.AImu << "," << r.Z << "," << r.Z2 << "," << o.HEst << "," << o.VEst << "," << o.Residual << ","
            << VerdictCode(o.Call) << "," << StateCode(o.State) << "," << r.HTrue - r.GroundHeight << ","
            << o.AglEst << "\n";
    }
    return true;
}
