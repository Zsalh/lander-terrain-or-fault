// study.cpp
// runs every experiment and writes one summary CSV per experiment into out/

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include "landing.h"
#include "runner.h"
#include "scenarios.h"
using namespace std;

const int Seeds = 200; // Monte Carlo runs per setup
const double MapH = 5.0; // default imperfect map: 5 m height error, 20 m position error
const double MapX = 20.0;
const double Spacing = 25.0; // default beam 2 spacing (m), 0.5 s ahead at 50 m/s

enum class World
{
    Nominal,
    Cliff,
    Bias,
    Frozen
};

string WorldName(World w)
{
    if (w == World::Cliff)
    {
        return "cliff";
    } else if (w == World::Bias)
    {
        return "bias";
    } else if (w == World::Frozen)
    {
        return "frozen";
    }
    return "nominal";
}

Scenario MakeWorld(World w, double d, unsigned seed)
{
    if (w == World::Cliff)
    {
        return CliffWorld(d, 5, seed);
    } else if (w == World::Bias)
    {
        return FaultWorld(d, 5, seed);
    } else if (w == World::Frozen)
    {
        return FrozenWorld(5, seed);
    }
    return BaseScenario(seed);
}

// a setup = what the lander has, what rule it decides with, and the extras that go with it
struct Setup
{
    string Name;
    InfoSet Set;
    Policy Rule;
    bool Oracle = false;
    bool TwoBeams = false;
    bool Shared = false;
};

void ApplySetup(Scenario& s, const Setup& u)
{
    s.MapHeightError = MapH;
    s.MapPositionError = MapX;
    if (u.TwoBeams)
    {
        s.TwoBeams = true;
        s.BeamSpacing = Spacing;
        s.SharedFault = u.Shared;
    }
}

// runs one setup over every seed; edit lets a sweep change the scenario before each run
template <typename Edit>
Summary RunMany(World w, double d, const Setup& u, Edit edit)
{
    Summary sum;
    for (unsigned seed = 1; seed <= Seeds; seed++)
    {
        Scenario s = MakeWorld(w, d, seed);
        ApplySetup(s, u);
        edit(s);
        OnboardConfig cfg = ConfigFor(s, u.Set, u.Rule);
        AddScore(sum, RunCase(s, cfg, u.Oracle));
    }
    return sum;
}

Summary RunMany(World w, double d, const Setup& u)
{
    return RunMany(w, d, u, [](Scenario&) {});
}

string Pct(int part, int whole)
{
    if (whole == 0)
    {
        return "  -  ";
    }
    ostringstream s;
    s << fixed << setprecision(0) << setw(4) << 100.0 * part / whole << "%";
    return s.str();
}

// one decimal without changing how cout prints everything after it
string Fixed1(double v)
{
    ostringstream s;
    s << fixed << setprecision(1) << v;
    return s.str();
}

// E1: every information set and decision rule on the same matched pairs
void InfoSets()
{
    vector<Setup> setups = {
        {"A latch (HAKUTO-R)", InfoSet::A, Policy::Latch},
        {"A always accept", InfoSet::A, Policy::AlwaysAccept},
        {"A never decide", InfoSet::A, Policy::NeverDecide},
        {"A three-state", InfoSet::A, Policy::ThreeState},
        {"B three-state", InfoSet::B, Policy::ThreeState},
        {"C three-state", InfoSet::C, Policy::ThreeState},
        {"D three-state", InfoSet::D, Policy::ThreeState, false, true, false},
        {"D shared fault", InfoSet::D, Policy::ThreeState, false, true, true},
        {"E three-state", InfoSet::E, Policy::ThreeState, false, true, false},
        {"oracle (sees truth)", InfoSet::A, Policy::ThreeState, true}};
    World worlds[] = {World::Cliff, World::Bias, World::Frozen, World::Nominal};

    ofstream csv("out/e1_infosets.csv");
    WriteSummaryHeader(csv, "world,setup");

    cout << "\nE1  information sets, 40 m event at t = 5 s, " << Seeds << " runs each\n";
    cout << left << setw(8) << "world" << setw(22) << "setup" << " right  wrong  unsup  missed  t_dec  nav_err\n";

    for (World w : worlds)
    {
        for (const Setup& u : setups)
        {
            Summary sum = RunMany(w, 40, u);
            WriteSummaryLine(csv, WorldName(w) + "," + u.Name, sum);

            if (w == World::Nominal)
            {
                continue;
            }
            cout << left << setw(8) << WorldName(w) << setw(22) << u.Name << Pct(sum.Right, sum.Runs) << "  "
                 << Pct(sum.Wrong, sum.Runs) << "  " << (u.Oracle ? "  n/a" : Pct(sum.Unsupported, sum.Runs)) << "  "
                 << Pct(sum.MissedOrLate, sum.Distinguishable) << "  " << setw(5) << Median(sum.DecideTimes) << "  "
                 << Fixed1(sum.NavCostSum / sum.Runs) << " m\n";
        }
    }

    // false alarms on runs with nothing planted
    Summary quiet = RunMany(World::Nominal, 0, {"", InfoSet::D, Policy::ThreeState, false, true, false});
    cout << "nominal runs with a false jump: " << quiet.FalseAlarms << " of " << quiet.Runs << "\n";
}

// E2: how much range noise before the 40 m jump can't be read any more
void NoiseSweep()
{
    ofstream csv("out/e2_noise.csv");
    WriteSummaryHeader(csv, "setup,world,sigma_range");
    vector<Setup> setups = {{"C", InfoSet::C, Policy::ThreeState}, {"D", InfoSet::D, Policy::ThreeState, false, true, false}};
    double sigmas[] = {0.5, 1, 2, 3, 4, 5, 6, 8};

    cout << "\nE2  range noise sweep, 40 m event: right calls\n";
    cout << left << setw(8) << "sigma";
    for (const Setup& u : setups)
    {
        cout << setw(10) << (u.Name + " cliff") << setw(10) << (u.Name + " bias");
    }
    cout << "\n";

    for (double sig : sigmas)
    {
        cout << left << setw(8) << sig;
        for (const Setup& u : setups)
        {
            for (World w : {World::Cliff, World::Bias})
            {
                Summary sum = RunMany(w, 40, u, [sig](Scenario& s) { s.SigmaRange = sig; });
                ostringstream tags;
                tags << u.Name << "," << WorldName(w) << "," << sig;
                WriteSummaryLine(csv, tags.str(), sum);
                cout << setw(10) << Pct(sum.Right, sum.Runs);
            }
        }
        cout << "\n";
    }
}

// E3: map height error against jump size (set C) -- the boundary map
void MapSweep()
{
    ofstream csv("out/e3_map_height.csv");
    WriteSummaryHeader(csv, "world,d,map_height_error");
    Setup u = {"C", InfoSet::C, Policy::ThreeState};
    double sizes[] = {10, 20, 30, 40, 60, 80};
    double errors[] = {0, 5, 10, 15, 20, 30, 40, 60};

    for (World w : {World::Cliff, World::Bias})
    {
        cout << "\nE3  set C, " << WorldName(w) << ": right calls (unsupported) by jump size (rows) and map height error (columns)\n";
        cout << left << setw(6) << "d";
        for (double e : errors)
        {
            cout << setw(12) << e;
        }
        cout << "\n";

        for (double d : sizes)
        {
            cout << left << setw(6) << d;
            for (double e : errors)
            {
                Summary sum = RunMany(w, d, u, [e](Scenario& s) { s.MapHeightError = e; });
                ostringstream tags;
                tags << WorldName(w) << "," << d << "," << e;
                WriteSummaryLine(csv, tags.str(), sum);
                cout << Pct(sum.Right, sum.Runs) << "(" << sum.Unsupported << ")" << setw(4) << " ";
            }
            cout << "\n";
        }
    }
}

// E4: frozen sensor against descent rate (set B) -- slow descents look like sloped ground
void FrozenSweep()
{
    ofstream csv("out/e4_frozen_vz.csv");
    WriteSummaryHeader(csv, "vz");
    Setup u = {"B", InfoSet::B, Policy::ThreeState};
    double rates[] = {1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 15, 20};

    cout << "\nE4  set B, frozen sensor vs descent rate (slopes up to 0.1 allowed, so up to 5 m/s is explainable)\n";
    cout << left << setw(8) << "vz" << setw(10) << "label" << setw(8) << "right" << setw(8) << "unsup" << "t_dec\n";
    for (double vz : rates)
    {
        Summary sum = RunMany(World::Frozen, 0, u, [vz](Scenario& s) { s.Path.Vz = vz; });
        ostringstream tags;
        tags << vz;
        WriteSummaryLine(csv, tags.str(), sum);
        string label = (sum.Distinguishable == sum.Runs) ? "separable" : (sum.Ambiguous == sum.Runs) ? "ambiguous" : "marginal";
        cout << left << setw(8) << vz << setw(10) << label << setw(8) << Pct(sum.Right, sum.Runs)
             << setw(8) << Pct(sum.Unsupported, sum.Runs) << Median(sum.DecideTimes) << "\n";
    }
}

// E5: beam spacing (set D) with independent and shared faults
void SpacingSweep()
{
    ofstream csv("out/e5_spacing.csv");
    WriteSummaryHeader(csv, "case,spacing_m");
    double spacings[] = {0, 2.5, 5, 10, 15, 20, 25, 40, 80};

    struct Case
    {
        string Name;
        World W;
        bool Shared;
    };
    vector<Case> cases = {{"cliff", World::Cliff, false}, {"bias independent", World::Bias, false}, {"bias shared", World::Bias, true}};

    cout << "\nE5  set D, beam 2 spacing: right calls (unsupported) and median decide time\n";
    cout << left << setw(10) << "spacing";
    for (const Case& c : cases)
    {
        cout << setw(22) << c.Name;
    }
    cout << "\n";

    for (double L : spacings)
    {
        cout << left << setw(10) << L;
        for (const Case& c : cases)
        {
            Setup u = {"D", InfoSet::D, Policy::ThreeState, false, true, c.Shared};
            Summary sum = RunMany(c.W, 40, u, [L](Scenario& s) { s.BeamSpacing = L; });
            ostringstream tags;
            tags << c.Name << "," << L;
            WriteSummaryLine(csv, tags.str(), sum);

            ostringstream cell;
            cell << Pct(sum.Right, sum.Runs) << " (" << sum.Unsupported << ") " << Median(sum.DecideTimes) << "s";
            cout << setw(22) << cell.str();
        }
        cout << "\n";
    }
}

// E6: recovery -- a cliff at 5 s, then the sensor freezes at 12 s
void RecoverySweep()
{
    ofstream csv("out/e6_recovery.csv");
    WriteSummaryHeader(csv, "setup");
    vector<Setup> setups = {
        {"B three-state", InfoSet::B, Policy::ThreeState},
        {"C three-state", InfoSet::C, Policy::ThreeState},
        {"C no revisit", InfoSet::C, Policy::NoRevisit},
        {"D three-state", InfoSet::D, Policy::ThreeState, false, true, false},
        {"D no revisit", InfoSet::D, Policy::NoRevisit, false, true, false},
        {"A always accept", InfoSet::A, Policy::AlwaysAccept},
        {"A latch (HAKUTO-R)", InfoSet::A, Policy::Latch}};

    cout << "\nE6  cliff at 5 s then frozen sensor at 12 s\n";
    cout << left << setw(22) << "setup" << setw(10) << "stuck" << setw(14) << "nav_err all" << "nav_err after freeze\n";
    for (const Setup& u : setups)
    {
        Summary sum;
        for (unsigned seed = 1; seed <= Seeds; seed++)
        {
            Scenario s = CliffThenFrozen(40, 5, 12, seed);
            ApplySetup(s, u);
            AddScore(sum, RunCase(s, ConfigFor(s, u.Set, u.Rule)));
        }
        WriteSummaryLine(csv, u.Name, sum);
        cout << left << setw(22) << u.Name << setw(10) << Pct(sum.Stuck, sum.Runs) << setw(14)
             << Fixed1(sum.NavCostSum / sum.Runs) << Fixed1(sum.NavCost2Sum / sum.Runs) << " m\n";
    }
}

// E7: map position error (set C)
void PositionSweep()
{
    ofstream csv("out/e7_map_position.csv");
    WriteSummaryHeader(csv, "world,map_position_error");
    Setup u = {"C", InfoSet::C, Policy::ThreeState};
    double errors[] = {0, 10, 20, 50, 100, 200};

    cout << "\nE7  set C, map position error, 40 m event: right calls and median decide time\n";
    for (double e : errors)
    {
        cout << left << setw(8) << e;
        for (World w : {World::Cliff, World::Bias})
        {
            Summary sum = RunMany(w, 40, u, [e](Scenario& s) { s.MapPositionError = e; });
            ostringstream tags;
            tags << WorldName(w) << "," << e;
            WriteSummaryLine(csv, tags.str(), sum);
            cout << WorldName(w) << " " << Pct(sum.Right, sum.Runs) << " " << Median(sum.DecideTimes) << "s   ";
        }
        cout << "\n";
    }
}

// E8: stress test -- the map is worse than the lander is told
// everything above assumed the real map errors stay inside the bounds the lander uses, which makes set C
// look perfect partly by construction. Here the real errors are scaled past those bounds, or the cliff
// is left off the map entirely. Set E (map + second beam) is the check on whether a second source catches it.
void StressSweep()
{
    ofstream csv("out/e8_stress.csv");
    WriteSummaryHeader(csv, "test,setup,world,param");
    vector<Setup> setups = {
        {"C", InfoSet::C, Policy::ThreeState},
        {"D", InfoSet::D, Policy::ThreeState, false, true, false},
        {"E", InfoSet::E, Policy::ThreeState, false, true, false}};

    auto Row = [&](const string& test, const Setup& u, World w, double param, const Summary& sum)
    {
        ostringstream tags;
        tags << test << "," << u.Name << "," << WorldName(w) << "," << param;
        WriteSummaryLine(csv, tags.str(), sum);

        ostringstream cell;
        cell << Pct(sum.Right, sum.Runs) << "/" << Pct(sum.Wrong, sum.Runs) << "/" << Pct(sum.Runs - sum.Committed, sum.Runs);
        return cell.str();
    };

    cout << "\nE8  stress test, 40 m cliff, map bounds the lander is told: 5 m height, 20 m position\n";
    cout << "    cells are right / wrong / no call\n";

    cout << "\n    real height error vs the bound\n" << left << setw(10) << "x bound";
    for (const Setup& u : setups)
    {
        cout << setw(22) << ("set " + u.Name);
    }
    cout << "\n";
    for (double k : {1.0, 1.5, 2.0, 3.0, 4.0})
    {
        cout << left << setw(10) << k;
        for (const Setup& u : setups)
        {
            Summary sum = RunMany(World::Cliff, 40, u, [k](Scenario& s) { s.MapHeightScale = k; });
            cout << setw(22) << Row("height_scale", u, World::Cliff, k, sum);
        }
        cout << "\n";
    }

    cout << "\n    real position error vs the bound\n" << left << setw(10) << "x bound";
    for (const Setup& u : setups)
    {
        cout << setw(22) << ("set " + u.Name);
    }
    cout << "\n";
    for (double k : {1.0, 2.0, 3.0, 4.0, 6.0})
    {
        cout << left << setw(10) << k;
        for (const Setup& u : setups)
        {
            Summary sum = RunMany(World::Cliff, 40, u, [k](Scenario& s) { s.MapPositionScale = k; });
            cout << setw(22) << Row("position_scale", u, World::Cliff, k, sum);
        }
        cout << "\n";
    }

    cout << "\n    cliff missing from the map\n" << left << setw(10) << "d (m)";
    for (const Setup& u : setups)
    {
        cout << setw(22) << ("set " + u.Name);
    }
    cout << "\n";
    for (double d : {10.0, 20.0, 40.0, 80.0})
    {
        cout << left << setw(10) << d;
        for (const Setup& u : setups)
        {
            Summary sum = RunMany(World::Cliff, d, u, [](Scenario& s) { s.MapMissesFeature = true; });
            cout << setw(22) << Row("unmapped", u, World::Cliff, d, sum);
        }
        cout << "\n";
    }

    // the fault side doesn't get worse with a bad map (its truth is flat), but check E doesn't cost anything there
    cout << "\n    40 m bias, honest map\n" << left << setw(10) << "";
    for (const Setup& u : setups)
    {
        Summary sum = RunMany(World::Bias, 40, u);
        cout << setw(22) << Row("bias_honest", u, World::Bias, 0, sum);
    }
    cout << "\n";
}

// E9: closed loop -- the descent law lands the lander on each rule's height-above-ground estimate.
// Everything above graded the calls; this grades what the calls do to the touchdown.
struct LandingSummary
{
    int Runs = 0;
    int Landed = 0;
    int Safe = 0;
    std::vector<double> Impacts;
    std::vector<double> Cutoffs;
    std::vector<double> Times;
};

// edit lets a sweep change the scenario before each run, same as RunMany
template <typename Edit>
LandingSummary LandMany(World w, double d, const Setup& u, bool bracket, bool unmapped, Edit edit)
{
    LandingSummary sum;
    ControlConfig ctl;
    ctl.Bracket = bracket;
    for (unsigned seed = 1; seed <= Seeds; seed++)
    {
        Scenario s = MakeWorld(w, d, seed);
        ApplySetup(s, u);
        s.MapMissesFeature = unmapped;
        edit(s);
        LandingResult r = RunLanding(s, ConfigFor(s, u.Set, u.Rule), ctl);
        sum.Runs++;
        sum.Landed += r.Landed ? 1 : 0;
        sum.Safe += r.Safe ? 1 : 0;
        if (r.Landed)
        {
            sum.Impacts.push_back(r.ImpactSpeed);
            sum.Cutoffs.push_back(r.CutoffAgl);
            sum.Times.push_back(r.Time);
        }
    }
    return sum;
}

LandingSummary LandMany(World w, double d, const Setup& u, bool bracket = true, bool unmapped = false)
{
    return LandMany(w, d, u, bracket, unmapped, [](Scenario&) {});
}

void LandingSweep()
{
    ofstream csv("out/e9_landing.csv");
    csv << "world,setup,fallback,runs,landed,safe,median_impact_mps,max_impact_mps,median_cutoff_agl_m,median_touchdown_s\n";
    vector<Setup> setups = {
        {"A latch (HAKUTO-R)", InfoSet::A, Policy::Latch},
        {"A always accept", InfoSet::A, Policy::AlwaysAccept},
        {"A never decide", InfoSet::A, Policy::NeverDecide},
        {"B three-state", InfoSet::B, Policy::ThreeState},
        {"C three-state", InfoSet::C, Policy::ThreeState},
        {"D three-state", InfoSet::D, Policy::ThreeState, false, true, false},
        {"E three-state", InfoSet::E, Policy::ThreeState, false, true, false}};
    World worlds[] = {World::Nominal, World::Cliff, World::Bias, World::Frozen};

    auto Line = [&](const string& world, const string& setup, bool bracket, const LandingSummary& sum)
    {
        string fallback = bracket ? "bracket" : "midpoint";
        double maxImpact = sum.Impacts.empty() ? -1.0 : *max_element(sum.Impacts.begin(), sum.Impacts.end());
        csv << world << "," << setup << "," << fallback << "," << sum.Runs << "," << sum.Landed << "," << sum.Safe << ","
            << Median(sum.Impacts) << "," << maxImpact << "," << Median(sum.Cutoffs) << "," << Median(sum.Times) << "\n";
        cout << left << setw(10) << world << setw(22) << setup << setw(10) << fallback << Pct(sum.Safe, sum.Runs) << "   "
             << setw(8) << Fixed1(Median(sum.Impacts)) << setw(8) << Fixed1(maxImpact) << setw(10)
             << Fixed1(Median(sum.Cutoffs)) << Fixed1(Median(sum.Times)) << " s\n";
    };

    cout << "\nE9  closed-loop landing, 40 m event at t = 5 s, " << Seeds << " runs each, safe = touchdown at or under "
         << SafeSpeed << " m/s\n";
    cout << "    fallback = what the lander flies on while the terrain-or-fault call is unresolved\n";
    cout << left << setw(10) << "world" << setw(22) << "setup" << setw(10) << "fallback"
         << " safe   impact  worst   cut at    touchdown\n";
    for (World w : worlds)
    {
        for (const Setup& u : setups)
        {
            Line(WorldName(w), u.Name, true, LandMany(w, 40, u));
        }
    }

    // the cases that sit unresolved: the midpoint fallback against the bracket fallback
    cout << "\n    unresolved cases, midpoint vs bracket fallback\n";
    for (World w : {World::Cliff, World::Bias})
    {
        for (const Setup& u : {setups[2], setups[3]})
        {
            for (bool bracket : {false, true})
            {
                Line(WorldName(w), u.Name, bracket, LandMany(w, 40, u, bracket));
            }
        }
    }

    // the E8 case where the map leaves the cliff out: C makes the wrong call, E abstains
    for (const Setup& u : {setups[4], setups[6]})
    {
        for (bool bracket : {false, true})
        {
            Line("unmapped", u.Name, bracket, LandMany(World::Cliff, 40, u, bracket, true));
        }
    }
}

// E10: how good the accelerometer calibration has to be. From the event to touchdown (40 to 90 s) these runs have
// nothing but the IMU for height and speed, so the bias left over from the earlier descent's calibration decides them.
void ImuSweep()
{
    ofstream csv("out/e10_imu.csv");
    csv << "world,setup,handoff_bias_mps2,runs,landed,safe,median_impact_mps,max_impact_mps,median_touchdown_s\n";

    struct ImuCase
    {
        World W;
        Setup U;
    };
    vector<ImuCase> cases = {
        {World::Frozen, {"B three-state", InfoSet::B, Policy::ThreeState}},
        {World::Cliff, {"B three-state", InfoSet::B, Policy::ThreeState}},
        {World::Frozen, {"C three-state", InfoSet::C, Policy::ThreeState}},
        {World::Bias, {"A latch (HAKUTO-R)", InfoSet::A, Policy::Latch}},
        {World::Frozen, {"E three-state", InfoSet::E, Policy::ThreeState, false, true, false}}};
    double biases[] = {0.0003, 0.001, 0.003, 0.01}; // 0.03, 0.1, 0.3 and 1 mg; 1 mg is no calibration at all
    string labels[] = {"0.03 mg", "0.1 mg", "0.3 mg", "1 mg"};

    cout << "\nE10 IMU calibration, 40 m event at t = 5 s: safe landings by the bias error handed over\n";
    cout << "    B and C coast on the IMU from the event to touchdown; E falls back on beam 2\n";
    cout << left << setw(10) << "world" << setw(22) << "setup";
    for (const string& l : labels)
    {
        cout << setw(10) << l;
    }
    cout << "\n";

    for (const ImuCase& c : cases)
    {
        cout << left << setw(10) << WorldName(c.W) << setw(22) << c.U.Name;
        for (int i = 0; i < 4; i++)
        {
            double b = biases[i];
            LandingSummary sum = LandMany(c.W, 40, c.U, true, false, [b](Scenario& s) { s.HandoffBiasSigma = b; });
            double maxImpact = sum.Impacts.empty() ? -1.0 : *max_element(sum.Impacts.begin(), sum.Impacts.end());
            csv << WorldName(c.W) << "," << c.U.Name << "," << b << "," << sum.Runs << "," << sum.Landed << "," << sum.Safe
                << "," << Median(sum.Impacts) << "," << maxImpact << "," << Median(sum.Times) << "\n";
            cout << setw(10) << Pct(sum.Safe, sum.Runs);
        }
        cout << "\n";
    }
}

// E11: events right after the filter starts. The first range reading is the reference, so only an event
// before it can't be seen. Cells are right calls (open loop) / safe landings (closed loop).
void EarlySweep()
{
    ofstream csv("out/e11_early.csv");
    csv << "world,setup,t_event,runs,right,wrong,safe\n";

    struct EarlyCase
    {
        World W;
        Setup U;
    };
    vector<EarlyCase> cases = {
        {World::Cliff, {"C three-state", InfoSet::C, Policy::ThreeState}},
        {World::Cliff, {"D three-state", InfoSet::D, Policy::ThreeState, false, true, false}},
        {World::Cliff, {"E three-state", InfoSet::E, Policy::ThreeState, false, true, false}},
        {World::Bias, {"E three-state", InfoSet::E, Policy::ThreeState, false, true, false}}};
    double times[] = {0.1, 0.3, 0.5, 1.0, 2.0, 3.0};

    cout << "\nE11 events right after the start, 40 m: right calls / safe landings by event time\n";
    cout << left << setw(10) << "world" << setw(22) << "setup";
    for (double t : times)
    {
        cout << setw(14) << (Fixed1(t) + " s");
    }
    cout << "\n";

    for (const EarlyCase& c : cases)
    {
        cout << left << setw(10) << WorldName(c.W) << setw(22) << c.U.Name;
        for (double t : times)
        {
            auto at = [t](Scenario& s)
            {
                if (s.Ground.Type == TerrainType::Step)
                {
                    s.Ground.X0 = TrackPosition(s.Path, t);
                } else
                {
                    s.PlantedFault.TStart = t;
                }
            };
            Summary calls = RunMany(c.W, 40, c.U, at);
            LandingSummary land = LandMany(c.W, 40, c.U, true, false, at);
            csv << WorldName(c.W) << "," << c.U.Name << "," << t << "," << calls.Runs << "," << calls.Right << ","
                << calls.Wrong << "," << land.Safe << "\n";
            cout << setw(14) << (Pct(calls.Right, calls.Runs) + "/" + Pct(land.Safe, land.Runs));
        }
        cout << "\n";
    }
}

// a few single runs logged step by step for the time-series plots
void ExampleLogs()
{
    struct Example
    {
        string File;
        World W;
        Setup U;
    };
    vector<Example> examples = {
        {"out/run_cliff_latch.csv", World::Cliff, {"", InfoSet::A, Policy::Latch}},
        {"out/run_cliff_A.csv", World::Cliff, {"", InfoSet::A, Policy::ThreeState}},
        {"out/run_cliff_C.csv", World::Cliff, {"", InfoSet::C, Policy::ThreeState}},
        {"out/run_bias_C.csv", World::Bias, {"", InfoSet::C, Policy::ThreeState}},
        {"out/run_frozen_B.csv", World::Frozen, {"", InfoSet::B, Policy::ThreeState}}};

    for (const Example& ex : examples)
    {
        Scenario s = MakeWorld(ex.W, 40, 1);
        ApplySetup(s, ex.U);
        vector<LogRow> truth = RunSim(s);
        vector<OnboardRow> onboard = RunOnboard(SensorsOnly(truth), ConfigFor(s, ex.U.Set, ex.U.Rule), BuildMap(s));
        WriteRunLog(truth, onboard, ex.File);
    }

    // closed-loop landings on the 40 m cliff: the HAKUTO-R rule against the map
    vector<Example> landings = {
        {"out/land_cliff_latch.csv", World::Cliff, {"", InfoSet::A, Policy::Latch}},
        {"out/land_cliff_C.csv", World::Cliff, {"", InfoSet::C, Policy::ThreeState}}};
    for (const Example& ex : landings)
    {
        Scenario s = MakeWorld(ex.W, 40, 1);
        ApplySetup(s, ex.U);
        LandingResult r = RunLanding(s, ConfigFor(s, ex.U.Set, ex.U.Rule), ControlConfig{}, 200.0, true);
        WriteLandingLog(r, ex.File);
    }

    // cliff left off the map, set E stays unresolved: the midpoint fallback against the bracket fallback
    Setup e = {"", InfoSet::E, Policy::ThreeState, false, true, false};
    for (bool bracket : {false, true})
    {
        Scenario s = MakeWorld(World::Cliff, 40, 1);
        ApplySetup(s, e);
        s.MapMissesFeature = true;
        ControlConfig ctl;
        ctl.Bracket = bracket;
        LandingResult r = RunLanding(s, ConfigFor(s, e.Set, e.Rule), ctl, 200.0, true);
        WriteLandingLog(r, bracket ? "out/land_unmapped_E_bracket.csv" : "out/land_unmapped_E_midpoint.csv");
    }
}

int main()
{
    {
        ofstream probe("out/.probe");
        if (!probe)
        {
            cout << "could not write to out/ (does the folder exist?)" << endl;
            return 1;
        }
    }
    remove("out/.probe");

    InfoSets();
    NoiseSweep();
    MapSweep();
    FrozenSweep();
    SpacingSweep();
    RecoverySweep();
    PositionSweep();
    StressSweep();
    LandingSweep();
    ImuSweep();
    EarlySweep();
    ExampleLogs();

    cout << "\nsummaries written to out/e1_*.csv through out/e11_*.csv" << endl;
    return 0;
}
