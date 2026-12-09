// test_onboard.cpp
// what the onboard side does with the range once a jump is in question:
// unresolved, the shifted range has to keep the speed honest and the two height guesses have to bracket the truth;
// called a fault, an offset beam has to keep aiding and a frozen one has to be dropped

#include <cmath>
#include <iostream>
#include <string>
#include "../src/experiments/runner.h"
#include "../src/experiments/scenarios.h"
using namespace std;

int fails = 0;

void Check(bool ok, const string& what)
{
    if (ok)
    {
        cout << "  ok    " << what << endl;
    } else
    {
        cout << "  FAIL  " << what << endl;
        fails++;
    }
}

Scenario WithMap(Scenario s)
{
    s.MapHeightError = 5;
    s.MapPositionError = 20;
    return s;
}

int main()
{
    // set B can never call a 40 m cliff, so it stays unresolved from the event to the end
    double worstSpeed = 0.0;
    int outside = 0;
    int steps = 0;
    for (unsigned seed = 1; seed <= 20; seed++)
    {
        Scenario s = CliffWorld(40, 5, seed);
        vector<LogRow> truth = RunSim(s);
        vector<OnboardRow> onboard = RunOnboard(SensorsOnly(truth), ConfigFor(s, InfoSet::B, Policy::ThreeState), BuildMap(s));
        for (size_t i = 0; i < truth.size(); i++)
        {
            if (truth[i].Time < 6.0)
            {
                continue;
            }
            const OnboardRow& o = onboard[i];
            double agl = truth[i].HTrue - truth[i].GroundHeight;
            worstSpeed = max(worstSpeed, fabs(o.VEst + s.Path.Vz));
            steps++;

            // the bracket comes from noisy readings, so allow 4 sigma of range noise on each side
            double slack = 4.0 * s.SigmaRange;
            if (agl < o.AglLow - slack || agl > o.AglHigh + slack)
            {
                outside++;
            }
        }
    }
    cout << "unresolved cliff, set B: worst speed error " << worstSpeed << " m/s, " << outside << " of " << steps
         << " steps outside the height bracket" << endl;
    Check(worstSpeed < 0.3, "the range keeps aiding the speed while the call is open");
    Check(outside == 0, "the low and high height guesses bracket the true height");

    // a bias called a fault: the beam is shifted back and keeps the height estimate on the truth
    double worstBias = 0.0;
    for (unsigned seed = 1; seed <= 20; seed++)
    {
        Scenario s = WithMap(FaultWorld(40, 5, seed));
        vector<LogRow> truth = RunSim(s);
        vector<OnboardRow> onboard = RunOnboard(SensorsOnly(truth), ConfigFor(s, InfoSet::C, Policy::ThreeState), BuildMap(s));
        worstBias = max(worstBias, fabs(onboard.back().HEst - truth.back().HTrue));
    }
    cout << "bias called a fault, set C: worst height error at the end " << worstBias << " m" << endl;
    // the offset is measured from the ConfirmN readings that confirm the jump: sigma_r / sqrt(3), so 4 sigma is about 2.3 m
    double offsetBound = 4.0 * BaseScenario(1).SigmaRange / sqrt(3.0);
    Check(worstBias < offsetBound, "an offset beam keeps aiding once it is shifted back");

    // a frozen beam: dropped, so the filter coasts instead of following the stuck reading
    double worstFrozen = 0.0;
    for (unsigned seed = 1; seed <= 20; seed++)
    {
        Scenario s = FrozenWorld(5, seed);
        vector<LogRow> truth = RunSim(s);
        vector<OnboardRow> onboard = RunOnboard(SensorsOnly(truth), ConfigFor(s, InfoSet::B, Policy::ThreeState), BuildMap(s));
        worstFrozen = max(worstFrozen, fabs(onboard.back().HEst - truth.back().HTrue));
    }
    cout << "frozen beam, set B: worst height error after 15 s on the IMU " << worstFrozen << " m" << endl;
    // coasting from 5 s to 20 s on the handed-over speed: 4 sigma of it over 15 s
    double coastBound = 4.0 * BaseScenario(1).HandoffSpeedSigma * 15.0;
    Check(worstFrozen < coastBound, "a frozen beam is dropped and the filter coasts on the IMU");

    // the same frozen beam with no call ever made: the gate alone has to keep it out
    double worstNever = 0.0;
    for (unsigned seed = 1; seed <= 20; seed++)
    {
        Scenario s = FrozenWorld(5, seed);
        vector<LogRow> truth = RunSim(s);
        vector<OnboardRow> onboard = RunOnboard(SensorsOnly(truth), ConfigFor(s, InfoSet::A, Policy::NeverDecide), BuildMap(s));
        worstNever = max(worstNever, fabs(onboard.back().HEst - truth.back().HTrue));
    }
    cout << "frozen beam, never decide: worst height error at the end " << worstNever << " m" << endl;
    Check(worstNever < coastBound, "the innovation gate keeps a frozen beam out even with no call");

    cout << (fails == 0 ? "onboard: PASS" : "onboard: FAIL") << endl;
    return fails == 0 ? 0 : 1;
}
