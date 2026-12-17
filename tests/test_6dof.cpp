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

    // The game advances in onboard ticks. A partial flight must not already
    // know its outcome, and advancing after contact must hold the last state.
    Scenario live = ToFlight(CliffWorld(40, 5, 1), fc);
    live.TwoBeams = true;
    live.BeamSpacing = 25;
    live.MapHeightError = 5;
    live.MapPositionError = 20;
    auto config = ConfigFor(live, InfoSet::E, Policy::ThreeState);
    FlightSession session(live, config, ctl, fc);
    const FlightResult& streamed = session.Result();
    for (int i = 0; i < 31; ++i) session.Advance();
    Check(!streamed.Landed && streamed.Log.size() == 31 && Near(streamed.Log.back().Time, 3.0, 1e-10),
          "partial flight has exactly the requested sensor cycles");
    Check(streamed.Log.front().Range1 > 500 && streamed.Log.front().Range2 > 500,
          "live telemetry includes both measured ranges");
    for (int i = 0; i < 2000 && !streamed.Landed; ++i) session.Advance();
    FlightResult batch = RunFlight(live, config, ctl, fc, 200.0, true);
    // Timing can be inconclusive even on a mapped cliff, depending on
    // footprint speed and the noise realization. Report each test separately.
    const FlightRow& first = streamed.Log.front();
    const FlightRow& last = streamed.Log.back();
    Check(Near(first.Trace.Primary,first.Range1,1e-8) &&
          Near(first.Trace.Forward,first.Range2*cos(fc.Beam2Ahead*DegToRad),1e-8),
          "displayed beam heights use measured range and attitude");
    bool separate = false, confirmed = false, committed = false;
    for (const auto& row : streamed.Log)
    {
        const auto& tr = row.Trace;
        separate |= abs(tr.KalmanAgl-row.AglEst) > .01;
        if (tr.Alert) confirmed |= tr.Onset < row.Time && abs(tr.Excursion)>tr.Threshold;
        if (tr.Changed && row.State==Belief::Terrain)
            committed |= confirmed && tr.Votes==3 && tr.Required==3 && row.Call==Verdict::Terrain;
    }
    Check(separate && committed, "Kalman trace is independent of control AGL and records confirmed votes");
    Scenario rejected = ToFlight(CliffWorld(40,5,1),fc);
    auto latched = RunFlight(rejected,ConfigFor(rejected,InfoSet::A,Policy::Latch),ctl,fc,200.,true);
    int changes=0, cuts=0;
    for (const auto& row : latched.Log)
    {
        const auto& tr=row.Trace;
        if (tr.Changed && tr.Alert && row.State==Belief::SensorFault && tr.Required==1) ++changes;
        if (tr.Cut && !row.EngineOn && tr.CutInput<=tr.CutLimit && tr.CutN==ctl.CutoffN &&
            row.AglTrue==latched.CutoffAgl) ++cuts;
    }
    Check(changes==1 && cuts==1,"latch and engine cutoff are distinct one-shot events");
    Scenario stuck = ToFlight(FrozenWorld(5,1),fc);
    stuck.TwoBeams = true;
    stuck.BeamSpacing = 25;
    auto frozen = RunFlight(stuck,ConfigFor(stuck,InfoSet::E,Policy::ThreeState),ctl,fc,200.,true);
    int alerts=0, freezes=0;
    for (const auto& row : frozen.Log)
    {
        alerts += row.Trace.Alert;
        freezes += row.Trace.FreezeDetected;
    }
    Check(alerts==1 && freezes==1,"a frozen range marks first confirmation and beam disable once each");
    Check(first.MapVote == Verdict::NoEvent && first.TimingVote == Verdict::NoEvent &&
          last.MapVote == Verdict::Terrain && last.Call == Verdict::Terrain &&
          (last.TimingVote == Verdict::Terrain || last.TimingVote == Verdict::CantTell),
          "telemetry distinguishes map evidence from inconclusive or confirming timing");
    session.Advance();
    Check(streamed.Landed && streamed.Safe && streamed.Time == batch.Time &&
          streamed.FuelUsed == batch.FuelUsed && streamed.Log.size() == batch.Log.size(),
          "live flight stops at the batch result");
    Vec3 foot = FootPosition(streamed.Touchdown, fc.Vehicle);
    Check(foot.Z <= TerrainHeight(live.Ground, foot.X) && streamed.Time > streamed.Log.back().Time &&
          streamed.Time <= streamed.Log.back().Time + live.Dt + 1e-10 &&
          Near(-streamed.Touchdown.Vel.Z, streamed.VerticalSpeed, 1e-10),
          "terminal pose and velocity are from the contact substep");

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

    // The latch rejects a valid reading at the cliff.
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
    Check(latchCrash == 50 && lowestCut > 20.0, "the latch cuts thrust prematurely over the cliff");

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
