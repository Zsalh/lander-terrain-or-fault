// test_6dof.cpp
// the 6-DOF pieces on their own against answers worked out by hand (rotations, free fall, torque-free
// tumbling, mass flow, beam geometry, the attitude loop), then the closed loop: a clean flight lands softly
// on target, the latch rule still crashes on a cliff, and the proposed setups land through it

#include <cmath>
#include <iostream>
#include <string>
#include "../src/experiments/flight.h"
#include "../src/experiments/runner.h"
#include "../src/experiments/scenarios.h"
#include "../src/sensors/slantrange.h"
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

bool Near(double a, double b, double tol)
{
    return fabs(a - b) <= tol;
}

int main()
{
    cout << "rotations" << endl;
    Vec3 y = Rotate(AxisAngle({0.0, 0.0, 1.0}, 90.0 * DegToRad), {1.0, 0.0, 0.0});
    Check(Near(y.X, 0.0, 1e-12) && Near(y.Y, 1.0, 1e-12) && Near(y.Z, 0.0, 1e-12), "90 deg about z takes x to y");

    // rebuild an attitude from its own axes and check it rotates a vector the same way
    Quat q = AxisAngle({0.3, -0.5, 0.8}, 1.1);
    Quat back = FromAxes(Rotate(q, {1.0, 0.0, 0.0}), Rotate(q, {0.0, 1.0, 0.0}), Rotate(q, {0.0, 0.0, 1.0}));
    Vec3 a = Rotate(q, {0.2, 0.7, -0.4});
    Vec3 b = Rotate(back, {0.2, 0.7, -0.4});
    Check(Norm(a - b) < 1e-12, "attitude rebuilt from its axes matches");
    Check(Norm(RotateBack(q, Rotate(q, {1.0, 2.0, 3.0})) - Vec3{1.0, 2.0, 3.0}) < 1e-12, "rotate there and back");

    cout << "rigid body" << endl;
    VehicleParams p;

    // free fall: no thrust, no torque. RK4 is exact for a constant acceleration.
    VehicleState s;
    s.Pos = {0.0, 0.0, 500.0};
    s.Vel = {30.0, 0.0, -20.0};
    for (int i = 0; i < 1000; i++)
    {
        s = StepVehicle(s, p, 0.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.62, 0.01);
    }
    double zWant = 500.0 - 20.0 * 10.0 - 0.5 * 1.62 * 100.0;
    Check(Near(s.Pos.Z, zWant, 1e-6) && Near(s.Pos.X, 300.0, 1e-6), "free fall matches z0 + v t - g t^2 / 2");

    // torque-free tumbling about three different axes: angular momentum and rotational energy stay put
    VehicleParams odd = p;
    odd.Inertia[0] = 900.0;
    odd.Inertia[1] = 700.0;
    odd.Inertia[2] = 500.0;
    VehicleState spin;
    spin.Rate = {0.1, 0.5, 0.05};
    auto Momentum = [&](const VehicleState& w)
    {
        Vec3 h = {odd.Inertia[0] * w.Rate.X, odd.Inertia[1] * w.Rate.Y, odd.Inertia[2] * w.Rate.Z};
        return Rotate(w.Att, h); // inertial frame
    };
    auto Energy = [&](const VehicleState& w)
    {
        return 0.5 * (odd.Inertia[0] * w.Rate.X * w.Rate.X + odd.Inertia[1] * w.Rate.Y * w.Rate.Y +
                      odd.Inertia[2] * w.Rate.Z * w.Rate.Z);
    };
    Vec3 h0 = Momentum(spin);
    double e0 = Energy(spin);
    for (int i = 0; i < 2000; i++)
    {
        spin = StepVehicle(spin, odd, 0.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0.0, 0.01);
    }
    Check(Norm(Momentum(spin) - h0) / Norm(h0) < 1e-6, "tumbling: angular momentum conserved in the inertial frame");
    Check(fabs(Energy(spin) - e0) / e0 < 1e-6, "tumbling: rotational energy conserved");

    // constant torque about body z from rest: rate = torque / I * t
    VehicleState turn;
    for (int i = 0; i < 500; i++)
    {
        turn = StepVehicle(turn, p, 0.0, {0.0, 0.0, 70.0}, {0.0, 0.0, 0.0}, 0.0, 0.01);
    }
    Check(Near(turn.Rate.Z, 70.0 / p.Inertia[2] * 5.0, 1e-9), "constant torque spins up at torque / I");

    // the engine burns propellant at thrust / (Isp g0)
    VehicleState burn;
    for (int i = 0; i < 1000; i++)
    {
        burn = StepVehicle(burn, p, 2000.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 1.62, 0.01);
    }
    Check(Near(1000.0 - burn.Mass, 2000.0 * 10.0 / (p.Isp * 9.80665), 1e-6), "mass flow matches thrust / (Isp g0)");

    cout << "beams" << endl;
    Terrain flat = {TerrainType::Flat, 0.0, 0.0};
    double r = CastToGround(flat, {0.0, 0.0, 100.0}, {sin(30.0 * DegToRad), 0.0, -cos(30.0 * DegToRad)}, 3000.0);
    Check(Near(r, 100.0 / cos(30.0 * DegToRad), 1e-6), "flat ground: range = height / cos(angle)");

    // ground stepping up 20 m at x = 50: a 45 deg beam from 100 m comes down on the raised part at x = 80
    Terrain ledge = {TerrainType::Step, 50.0, 20.0};
    r = CastToGround(ledge, {0.0, 0.0, 100.0}, {1.0, 0.0, -1.0}, 3000.0);
    Check(Near(r, 80.0 * sqrt(2.0), 1e-6), "beam lands on raised ground past the edge");

    // a nearly level beam runs into the face of a 30 m step instead
    Terrain wall = {TerrainType::Step, 20.0, 30.0};
    Vec3 level = {sin(80.0 * DegToRad), 0.0, -cos(80.0 * DegToRad)};
    r = CastToGround(wall, {0.0, 0.0, 10.0}, level, 3000.0);
    Check(Near(r, 20.0 / sin(80.0 * DegToRad), 1e-6), "beam hits the cliff face");

    cout << "attitude loop" << endl;
    // start 20 deg off upright, no engine: the loop has to settle on upright within 10 s
    AttitudeConfig ac;
    VehicleState att;
    att.Att = AxisAngle({1.0, 1.0, 0.0}, 20.0 * DegToRad);
    Quat upright = PointThrust({0.0, 0.0, 1.0});
    double worstOver = 0.0;
    for (int i = 0; i < 1000; i++)
    {
        Vec3 torque = AttitudeTorque(ac, p, att.Att, att.Rate, upright);
        att = StepVehicle(att, p, 0.0, torque, {0.0, 0.0, 0.0}, 0.0, 0.01);
        if (i > 300)
        {
            worstOver = max(worstOver, TiltAngle(att.Att) / DegToRad);
        }
    }
    cout << "  20 deg step: " << TiltAngle(att.Att) / DegToRad << " deg left after 10 s, worst after 3 s " << worstOver
         << " deg" << endl;
    Check(TiltAngle(att.Att) / DegToRad < 0.1, "attitude loop settles on the target");
    Check(worstOver < 5.0, "attitude loop doesn't swing far past it");

    cout << "closed loop" << endl;
    FlightConfig fc;
    ControlConfig ctl;

    // clean flights with the map: every one lands safely near the target
    int cleanSafe = 0;
    double worstMiss = 0.0;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario sc = BaseScenario(seed);
        sc.MapHeightError = 5;
        sc.MapPositionError = 20;
        sc = ToFlight(sc, fc);
        FlightResult res = RunFlight(sc, ConfigFor(sc, InfoSet::C, Policy::ThreeState), ctl, fc);
        cleanSafe += res.Safe ? 1 : 0;
        worstMiss = max(worstMiss, res.Miss);
    }
    cout << "  clean flight: " << cleanSafe << " of 50 safe, worst miss " << worstMiss << " m" << endl;
    Check(cleanSafe == 50, "clean flights land safely");
    Check(worstMiss < 40.0, "clean flights land near the target");

    // HAKUTO-R in 6-DOF: the latch rule rejects the range at the cliff and cuts the engine far above the ground
    int latchCrash = 0;
    double lowestCut = 1e9;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario sc = ToFlight(CliffWorld(40, 5, seed), fc);
        FlightResult res = RunFlight(sc, ConfigFor(sc, InfoSet::A, Policy::Latch), ctl, fc);
        latchCrash += res.Safe ? 0 : 1;
        lowestCut = min(lowestCut, res.CutoffAgl);
    }
    cout << "  latch on a 40 m cliff: " << latchCrash << " of 50 crashed, engine cut at least " << lowestCut << " m up" << endl;
    // after rejecting the range it flies on the IMU alone, so the cut height wanders around 40 m
    Check(latchCrash == 50 && lowestCut > 20.0, "the latch rule still reproduces the HAKUTO-R failure");

    // the proposed setups through the same cliff, and through one the map left out.
    // Beam 2 alone (set D) also checks that a jump is judged on the beam geometry when it happened:
    // twenty seconds later the lander has slowed and the beams are much closer together.
    int mapSafe = 0;
    int beamSafe = 0;
    int bothSafe = 0;
    int unmappedSafe = 0;
    for (unsigned seed = 1; seed <= 50; seed++)
    {
        Scenario sc = CliffWorld(40, 5, seed);
        sc.MapHeightError = 5;
        sc.MapPositionError = 20;
        Scenario withMap = ToFlight(sc, fc);
        mapSafe += RunFlight(withMap, ConfigFor(withMap, InfoSet::C, Policy::ThreeState), ctl, fc).Safe ? 1 : 0;

        sc.TwoBeams = true;
        sc.BeamSpacing = 25;
        Scenario both = ToFlight(sc, fc);
        beamSafe += RunFlight(both, ConfigFor(both, InfoSet::D, Policy::ThreeState), ctl, fc).Safe ? 1 : 0;
        bothSafe += RunFlight(both, ConfigFor(both, InfoSet::E, Policy::ThreeState), ctl, fc).Safe ? 1 : 0;

        sc.MapMissesFeature = true;
        Scenario unmapped = ToFlight(sc, fc);
        unmappedSafe += RunFlight(unmapped, ConfigFor(unmapped, InfoSet::E, Policy::ThreeState), ctl, fc).Safe ? 1 : 0;
    }
    cout << "  40 m cliff: map " << mapSafe << ", beam 2 " << beamSafe << ", map + beam 2 " << bothSafe
         << ", cliff left off the map " << unmappedSafe << " of 50 safe" << endl;
    Check(mapSafe == 50 && beamSafe == 50 && bothSafe == 50 && unmappedSafe == 50, "the proposed setups land through the cliff");

    cout << (fails == 0 ? "6dof: PASS" : "6dof: FAIL") << endl;
    return fails == 0 ? 0 : 1;
}
