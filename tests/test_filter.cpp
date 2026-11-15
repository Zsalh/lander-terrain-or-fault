// test_filter.cpp
// the filter on its own, flat ground, no events:
// with the range coming in it has to beat the range noise and pick up the descent rate;
// with the range cut off it coasts on the accelerometer, and the drift has to stay inside what its own covariance says

#include <cmath>
#include <iostream>
#include "../src/experiments/scenarios.h"
#include "../src/estimator/kalman.h"
using namespace std;

int main()
{
    int fails = 0;
    double sumSq = 0.0;
    int count = 0;
    double worstV = 0.0;
    int outside = 0;
    int coastSteps = 0;
    double worstDrift = 0.0;

    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario s = BaseScenario(seed);
        vector<LogRow> rows = RunSim(s);
        AltitudeFilter f = MakeFilter(0.05, s.SigmaRange);

        for (const LogRow& r : rows)
        {
            if (!f.Started)
            {
                Handoff h = HandoffFor(s);
                FilterStart(f, r.Z, h.Speed, s.HandoffSpeedSigma, h.Bias, s.HandoffBiasSigma);
                continue;
            }
            FilterPredict(f, s.Dt, r.AImu);

            // range in for the first 10 s, then the filter is on its own
            if (r.Time <= 10.0)
            {
                FilterUpdate(f, r.Z);
            }

            double eh = f.H - r.HTrue;
            if (r.Time >= 3.0 && r.Time <= 10.0)
            {
                sumSq += eh * eh;
                count++;
                worstV = max(worstV, fabs(f.V - (-s.Path.Vz)));
            } else if (r.Time > 10.0)
            {
                coastSteps++;
                worstDrift = max(worstDrift, fabs(eh));
                if (fabs(eh) > 4.0 * sqrt(f.P[0][0]))
                {
                    outside++;
                }
            }
        }
    }

    double rms = sqrt(sumSq / count);
    cout << "with the range: height error rms " << rms << " m, worst speed error " << worstV << " m/s" << endl;
    cout << "coasting 10 s on the accelerometer: worst height drift " << worstDrift << " m, " << outside << " of "
         << coastSteps << " steps outside 4 sigma" << endl;

    // range noise is 1 m, so the filter has to beat that
    if (rms > 0.6 * BaseScenario(1).SigmaRange)
    {
        cout << "FAIL: filter is not smoothing the range noise" << endl;
        fails++;
    }
    if (worstV > 0.3)
    {
        cout << "FAIL: speed estimate is off by more than 0.3 m/s" << endl;
        fails++;
    }

    // the covariance has to cover the drift, or the gate and the fallback would be trusting a number they shouldn't
    if (outside > coastSteps / 100)
    {
        cout << "FAIL: coasting drift is outside the filter's own uncertainty too often" << endl;
        fails++;
    }

    cout << (fails == 0 ? "filter: PASS" : "filter: FAIL") << endl;
    return fails == 0 ? 0 : 1;
}
