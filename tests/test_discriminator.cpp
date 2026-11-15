// test_discriminator.cpp
// runs simulated cases through the onboard side and checks the last verdict for each information set

#include <iostream>
#include <string>
#include "../src/experiments/runner.h"
#include "../src/experiments/scenarios.h"
using namespace std;

int fails = 0;

string Name(Verdict v)
{
    if (v == Verdict::CantTell)
    {
        return "CAN'T TELL";
    } else if (v == Verdict::Terrain)
    {
        return "TERRAIN";
    } else if (v == Verdict::Fault)
    {
        return "FAULT";
    }
    return "NO EVENT";
}

// same case over 20 noise draws; every one has to end on the expected verdict
void Expect(const string& what, Scenario s, InfoSet set, Verdict want)
{
    int bad = 0;
    Verdict got = Verdict::NoEvent;

    for (unsigned seed = 1; seed <= 20; seed++)
    {
        s.Seed = seed;
        vector<LogRow> truth = RunSim(s);
        vector<OnboardRow> onboard = RunOnboard(SensorsOnly(truth), ConfigFor(s, set, Policy::ThreeState), BuildMap(s));
        got = onboard.back().Call;
        if (got != want)
        {
            bad++;
        }
    }

    if (bad == 0)
    {
        cout << "  ok    " << what << " -> " << Name(want) << endl;
    } else
    {
        cout << "  FAIL  " << what << ": expected " << Name(want) << ", " << bad << " of 20 runs ended on something else (last: " << Name(got) << ")" << endl;
        fails++;
    }
}

Scenario WithMap(Scenario s)
{
    s.MapHeightError = 5;
    s.MapPositionError = 20;
    return s;
}

Scenario WithBeam2(Scenario s, double spacing, bool shared)
{
    s.TwoBeams = true;
    s.BeamSpacing = spacing;
    s.SharedFault = shared;
    return s;
}

int main()
{
    Scenario nominal = BaseScenario(1);
    Scenario cliff = CliffWorld(40, 5, 1);
    Scenario bias = FaultWorld(40, 5, 1);
    Scenario frozen = FrozenWorld(5, 1);

    cout << "no event" << endl;
    Expect("nominal run, set D", WithBeam2(nominal, 25, false), InfoSet::D, Verdict::NoEvent);

    cout << "set A (one beam, no history)" << endl;
    Expect("cliff", cliff, InfoSet::A, Verdict::CantTell);
    Expect("bias", bias, InfoSet::A, Verdict::CantTell);

    cout << "set B (history)" << endl;
    Expect("cliff", cliff, InfoSet::B, Verdict::CantTell);
    Expect("bias", bias, InfoSet::B, Verdict::CantTell);
    Expect("frozen", frozen, InfoSet::B, Verdict::Fault);

    cout << "set C (imperfect map)" << endl;
    Expect("cliff", WithMap(cliff), InfoSet::C, Verdict::Terrain);
    Expect("bias", WithMap(bias), InfoSet::C, Verdict::Fault);
    Scenario small = WithMap(FaultWorld(4 + 5, 5, 1));
    small.MapHeightError = 20;
    Expect("bias smaller than the map error", small, InfoSet::C, Verdict::CantTell);

    cout << "set D (second beam)" << endl;
    Expect("cliff, beam 2 25 m ahead", WithBeam2(cliff, 25, false), InfoSet::D, Verdict::Terrain);
    Expect("bias on beam 1 only", WithBeam2(bias, 25, false), InfoSet::D, Verdict::Fault);
    Expect("bias on both beams, 25 m apart", WithBeam2(bias, 25, true), InfoSet::D, Verdict::Fault);
    Expect("bias on both beams, side by side", WithBeam2(bias, 0, true), InfoSet::D, Verdict::CantTell);
    Expect("cliff, side by side", WithBeam2(cliff, 0, false), InfoSet::D, Verdict::CantTell);

    cout << "set E (map + second beam) and a map that left the cliff out" << endl;
    Scenario unmapped = WithMap(cliff);
    unmapped.MapMissesFeature = true;
    Expect("unmapped cliff fools the map alone", unmapped, InfoSet::C, Verdict::Fault);
    Expect("unmapped cliff, map and beams disagree", WithBeam2(unmapped, 25, false), InfoSet::E, Verdict::CantTell);
    Expect("cliff, map and beams agree", WithBeam2(WithMap(cliff), 25, false), InfoSet::E, Verdict::Terrain);
    Expect("bias, map and beams agree", WithBeam2(WithMap(bias), 25, false), InfoSet::E, Verdict::Fault);

    // the cliff or bias lands inside the 3 s warm-up, before the detector is on: the look-back has to find it
    cout << "events during the warm-up (t = 2 s)" << endl;
    Scenario earlyCliff = CliffWorld(40, 2, 1);
    Scenario earlyBias = FaultWorld(40, 2, 1);
    Expect("early cliff, map", WithMap(earlyCliff), InfoSet::C, Verdict::Terrain);
    Expect("early cliff, beam 2 25 m ahead", WithBeam2(earlyCliff, 25, false), InfoSet::D, Verdict::Terrain);
    Expect("early cliff, map and beams agree", WithBeam2(WithMap(earlyCliff), 25, false), InfoSet::E, Verdict::Terrain);
    Expect("early bias, map and beams agree", WithBeam2(WithMap(earlyBias), 25, false), InfoSet::E, Verdict::Fault);

    // right after the start there is no window to compare against; the first reading is the reference.
    // Beam 2 looks 0.5 s ahead, so it needs the cliff to reach it after its own first reading: 0.6 s, not 0.3 s.
    cout << "events right after the start" << endl;
    Expect("cliff at 0.3 s, map", WithMap(CliffWorld(40, 0.3, 1)), InfoSet::C, Verdict::Terrain);
    Expect("bias at 0.3 s, map and beams agree", WithBeam2(WithMap(FaultWorld(40, 0.3, 1)), 25, false), InfoSet::E, Verdict::Fault);
    Expect("cliff at 0.6 s, map and beams agree", WithBeam2(WithMap(CliffWorld(40, 0.6, 1)), 25, false), InfoSet::E, Verdict::Terrain);
    Expect("cliff at 0.3 s, beam 2 started past it", WithBeam2(WithMap(CliffWorld(40, 0.3, 1)), 25, false), InfoSet::E, Verdict::CantTell);

    cout << (fails == 0 ? "discriminator: PASS" : "discriminator: FAIL") << endl;
    return fails == 0 ? 0 : 1;
}
