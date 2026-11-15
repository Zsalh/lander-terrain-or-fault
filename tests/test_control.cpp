// test_control.cpp
// the descent law on its own, then the closed loop: a clean descent has to land softly every time,
// and the latch rule on a cliff has to reproduce HAKUTO-R (engine off well above the real ground)

#include <cmath>
#include <iostream>
#include "../src/experiments/landing.h"
#include "../src/experiments/runner.h"
#include "../src/experiments/scenarios.h"
using namespace std;

int main()
{
    int fails = 0;
    ControlConfig cfg;

    // profile: full speed high up, touchdown speed on the final leg, never speeding up on the way down
    if (fabs(SpeedProfile(cfg, 600.0) + cfg.MaxDescent) > 1e-9)
    {
        cout << "FAIL: profile is not at full speed at 600 m" << endl;
        fails++;
    }
    if (fabs(SpeedProfile(cfg, 5.0) + cfg.TouchdownSpeed) > 1e-9)
    {
        cout << "FAIL: profile is not at touchdown speed on the final leg" << endl;
        fails++;
    }
    for (double h = 0.0; h < 600.0; h += 1.0)
    {
        if (SpeedProfile(cfg, h + 1.0) > SpeedProfile(cfg, h) + 1e-12)
        {
            cout << "FAIL: profile asks for a faster descent lower down at " << h << " m" << endl;
            fails++;
            break;
        }
    }

    // command: on the profile it holds against gravity, far off it stays inside the engine limits
    Controller c = MakeController(cfg);
    double hold = ControlStep(c, 0.1, 600.0, 600.0, -cfg.MaxDescent);
    if (fabs(hold - cfg.Gravity) > 1e-9)
    {
        cout << "FAIL: on the profile the thrust should equal gravity, got " << hold << endl;
        fails++;
    }
    double high = ControlStep(c, 0.1, 600.0, 600.0, -80.0);
    double low = ControlStep(c, 0.1, 600.0, 600.0, 40.0);
    if (high > cfg.MaxThrust + 1e-9 || low < -1e-9)
    {
        cout << "FAIL: thrust left the engine limits (" << low << ", " << high << ")" << endl;
        fails++;
    }

    // closed loop, no event, map + three-state: every run lands under the safe speed
    double worst = 0.0;
    int safe = 0;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario s = BaseScenario(seed);
        s.MapHeightError = 5;
        s.MapPositionError = 20;
        LandingResult r = RunLanding(s, ConfigFor(s, InfoSet::C, Policy::ThreeState), cfg);
        safe += r.Safe ? 1 : 0;
        worst = max(worst, r.ImpactSpeed);
    }
    cout << "clean descent: " << safe << " of 50 safe, worst touchdown " << worst << " m/s" << endl;
    if (safe != 50)
    {
        cout << "FAIL: a clean descent did not land safely" << endl;
        fails++;
    }

    // HAKUTO-R: 40 m cliff, latch rule. The engine should shut off near 40 m above the real ground.
    // After rejecting the range the latch flies on the IMU alone, so the cut height wanders a few meters around 40.
    int latchCrash = 0;
    double lowestCut = 1e9;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario s = CliffWorld(40, 5, seed);
        LandingResult r = RunLanding(s, ConfigFor(s, InfoSet::A, Policy::Latch), cfg);
        latchCrash += r.Safe ? 0 : 1;
        lowestCut = min(lowestCut, r.CutoffAgl);
    }
    cout << "latch on a 40 m cliff: " << latchCrash << " of 50 crashed, engine cut at least " << lowestCut
         << " m above the ground" << endl;
    if (latchCrash != 50 || lowestCut < 30.0)
    {
        cout << "FAIL: the latch rule did not reproduce the HAKUTO-R failure" << endl;
        fails++;
    }

    // fallback: cliff left off the map, map + second beam. The call stays unresolved, so only the
    // fallback decides the landing. Bracketing should land every run; flying the midpoint should not.
    int bracketSafe = 0;
    int midpointSafe = 0;
    ControlConfig midpoint = cfg;
    midpoint.Bracket = false;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario s = CliffWorld(40, 5, seed);
        s.MapHeightError = 5;
        s.MapPositionError = 20;
        s.TwoBeams = true;
        s.BeamSpacing = 25;
        s.MapMissesFeature = true;
        OnboardConfig oc = ConfigFor(s, InfoSet::E, Policy::ThreeState);
        bracketSafe += RunLanding(s, oc, cfg).Safe ? 1 : 0;
        midpointSafe += RunLanding(s, oc, midpoint).Safe ? 1 : 0;
    }
    cout << "unmapped cliff, set E: bracket fallback " << bracketSafe << " of 50 safe, midpoint " << midpointSafe
         << " of 50 safe" << endl;
    if (bracketSafe != 50 || midpointSafe == 50)
    {
        cout << "FAIL: the bracket fallback is not what keeps the unresolved landing safe" << endl;
        fails++;
    }

    // two cases with no right call to make: the map alone calls an unmapped cliff a fault (a wrong call it can't avoid,
    // the readings and the map look exactly like a bias), and a frozen sensor with no call ever made.
    // With the range rejected the engine waits for both height guesses, so both have to land.
    int mapOnlySafe = 0;
    int frozenSafe = 0;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario s = CliffWorld(40, 5, seed);
        s.MapHeightError = 5;
        s.MapPositionError = 20;
        s.MapMissesFeature = true;
        mapOnlySafe += RunLanding(s, ConfigFor(s, InfoSet::C, Policy::ThreeState), cfg).Safe ? 1 : 0;

        Scenario f = FrozenWorld(5, seed);
        frozenSafe += RunLanding(f, ConfigFor(f, InfoSet::A, Policy::NeverDecide), cfg).Safe ? 1 : 0;
    }
    cout << "unmapped cliff, map alone: " << mapOnlySafe << " of 50 safe; frozen sensor, never decide: " << frozenSafe
         << " of 50 safe" << endl;
    if (mapOnlySafe != 50 || frozenSafe != 50)
    {
        cout << "FAIL: a rejected or questioned range still let the engine cut early" << endl;
        fails++;
    }

    cout << (fails == 0 ? "control: PASS" : "control: FAIL") << endl;
    return fails == 0 ? 0 : 1;
}
