#include "flight.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include "../sensors/imu3.h"
#include "../sensors/noise.h"
#include "../sensors/range.h"
#include "../sensors/slantrange.h"
using namespace std;

Scenario ToFlight(Scenario s, const FlightConfig& fc)
{
    // a cliff is placed where the lander reaches it at its event time; keep that time at the new speed
    if ((s.Ground.Type == TerrainType::Step || s.Ground.Type == TerrainType::Slope) && s.Path.Vx > 0.0)
    {
        double tEvent = s.Ground.X0 / s.Path.Vx;
        s.Ground.X0 = fc.GroundSpeed * tEvent;
    }
    s.Path.Vx = fc.GroundSpeed;
    return s;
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

// All state that survives a 10 Hz onboard update. A session can advance at
// render time or run to completion in the original batch experiments.
struct FlightSession::Impl
{
    Scenario s;
    ControlConfig ctlIn;
    FlightConfig fc;
    bool keepLog;
    FlightResult res;
    Noise noise, velocityNoise;
    RangeBeam beam, beam2;
    double thrustScale, startMass;
    Vec3 cgOffset, handedBias, beam1Body, beam2Body, footBody;
    Imu3 imu;
    OnboardState ob;
    Terrain navSurface{TerrainType::Flat,0,0};
    Controller con;
    VehicleState v;
    Vec3 posEst;
    double lastAhead1 = 0.0;
    double lastVEst;
    Vec3 forceSum;
    int forceCount = 0;
    int index = 0;

    Impl(const Scenario& scenario, const OnboardConfig& cfgIn, const ControlConfig& control,
         const FlightConfig& flight, bool log);
    void Advance();
};

FlightSession::Impl::Impl(const Scenario& scenario, const OnboardConfig& cfgIn, const ControlConfig& control,
                          const FlightConfig& flight, bool log)
    : s(scenario), ctlIn(control), fc(flight), keepLog(log), noise(s.Seed), velocityNoise(s.Seed + 600000),
      beam{s.PlantedFault}, beam2{Fault{FaultType::None, 0, 0}}, lastVEst(-s.Path.Vz)
{
    const VehicleParams& p = fc.Vehicle;
    // Independent generators preserve the batch study's exact draw order.
    Noise engineNoise(s.Seed + 200000);
    Noise biasNoise(s.Seed + 300000);
    Noise handoffNoise(s.Seed + 500000);
    Noise cgNoise(s.Seed + 700000);

    thrustScale = 1.0 + engineNoise.Uniform(0.02);
    cgOffset = {cgNoise.Gaussian(fc.CgOffsetSigma), cgNoise.Gaussian(fc.CgOffsetSigma), 0.0};

    // accelerometer bias on each axis, and the calibrated value the earlier descent hands over
    imu.Bias = {biasNoise.Gaussian(s.AccelBiasSigma), biasNoise.Gaussian(s.AccelBiasSigma), biasNoise.Gaussian(s.AccelBiasSigma)};
    handedBias = imu.Bias + Vec3{handoffNoise.Gaussian(s.HandoffBiasSigma), handoffNoise.Gaussian(s.HandoffBiasSigma),
                                      handoffNoise.Gaussian(s.HandoffBiasSigma)};

    if (s.SharedFault)
    {
        beam2.BeamFault = s.PlantedFault;
    }

    // the handed-over bias is taken out before the readings reach the filter, so its bias state starts at zero
    // and only has to find what the calibration left
    OnboardConfig cfg = cfgIn;
    cfg.HandoffBias = 0.0;
    TerrainMap onboardMap = BuildMap(s);
    if (fc.MapCompensation && onboardMap.Mapped.Type == TerrainType::Elevation &&
        (cfg.Disc.Set == InfoSet::C || cfg.Disc.Set == InfoSet::E))
    {
        navSurface = onboardMap.Mapped;
        // The detector now sees departures from the mapped surface. Its
        // nominal reference is level, or it would apply this map twice.
        onboardMap.Mapped = {TerrainType::Flat,0,0};
    }
    ob = MakeOnboard(cfg, onboardMap);
    con = MakeController(ctlIn);

    // beam directions in body axes: canted back from body -z, beam 2 a little further forward
    double c1 = fc.Beam1Cant * DegToRad;
    double c2 = (fc.Beam1Cant - fc.Beam2Ahead) * DegToRad;
    beam1Body = {-sin(c1), 0.0, -cos(c1)};
    beam2Body = {-sin(c2), 0.0, -cos(c2)};
    footBody = {0.0, 0.0, -p.LegOffset};

    // handoff: footpads H0 above the ground at x = 0, at the handoff velocity, tilted back to brake
    v.Att = AxisAngle({0.0, 1.0, 0.0}, -fc.HandoffTilt * DegToRad);
    v.Pos = Vec3{0.0, 0.0, s.Path.H0 + TerrainHeight(s.Ground, 0.0)} - Rotate(v.Att, footBody);
    v.Vel = {s.Path.Vx, 0.0, -s.Path.Vz};
    startMass = v.Mass;

    // horizontal navigation: dead reckoning on the velocimeter from the handoff fix
    posEst = v.Pos;
}

static double MinClearance(const Terrain& ground, const VehicleState& v, const VehicleParams& p)
{
    double low = 1e30;
    for (int i = 0; i < 4; ++i)
    {
        const Vec3 pad = v.Pos + Rotate(v.Att, PadOffset(i, p));
        low = min(low, pad.Z - TerrainHeight(ground, pad.X, pad.Y));
    }
    return low;
}

void FlightSession::Impl::Advance()
{
    const VehicleParams& p = fc.Vehicle;
    const GuidanceConfig& g = fc.Guidance;
    const double dtPhysics = s.Dt / fc.Substeps;
    const int i = index++;
    double t = i * s.Dt;

    // where the beams point and what they hit
    Vec3 foot = FootPosition(v, p);
    Vec3 d1 = Rotate(v.Att, beam1Body);
    Vec3 d2 = Rotate(v.Att, beam2Body);
    double r1 = CastToGround(s.Ground, foot, d1, fc.MaxRange);
    double r2 = CastToGround(s.Ground, foot, d2, fc.MaxRange);

    // same draw order every step: accelerometer (3 axes), range, then beam 2 only when it exists
    Vec3 nImu = {noise.Gaussian(s.SigmaAccel), noise.Gaussian(s.SigmaAccel), noise.Gaussian(s.SigmaAccel)};
    double nRange = noise.Gaussian(s.SigmaRange);
    double z1 = MeasureRange(beam, t, r1, 0.0, nRange);
    double z2 = 0.0;
    if (s.TwoBeams)
    {
        double nRange2 = noise.Gaussian(s.SigmaRange);
        z2 = MeasureRange(beam2, t, r2, 0.0, nRange2);
    }

    // accelerometer: average specific force over the last step, into the inertial frame with the handed-over
    // bias taken out and gravity added back. Its vertical part is what the filter has always used.
    Vec3 force = (forceCount > 0) ? (1.0 / forceCount) * forceSum : Vec3{0.0, 0.0, 0.0};
    Vec3 measured = MeasureSpecificForce(imu, force, nImu);
    Vec3 accel = Rotate(v.Att, measured - handedBias) + Vec3{0.0, 0.0, -ctlIn.Gravity};

    // velocimeter, and the position it gives
    Vec3 velEst = {v.Vel.X + velocityNoise.Gaussian(fc.VelocitySigma), v.Vel.Y + velocityNoise.Gaussian(fc.VelocitySigma), 0.0};
    if (i > 0)
    {
        posEst = posEst + s.Dt * velEst;
    }

    // slant range to apparent height with the known attitude, and where each footprint is
    double down1 = max(-d1.Z, 0.05);
    double down2 = max(-d2.Z, 0.05);
    double app1 = z1 * down1;
    double app2 = z2 * down2;
    double ahead1 = d1.X / down1; // footprint distance ahead per meter of height
    double ahead2 = d2.X / down2;
    Vec3 footEst = posEst + Rotate(v.Att, footBody);

    // how fast beam 1's footprint moves over the ground: the lander's own motion, plus the sweep from
    // pitching (the gyros give the beam's swing rate). While the lander rotates, this is not its ground speed.
    double aheadRate = (i > 0) ? (ahead1 - lastAhead1) / s.Dt : 0.0;
    double footSpeed = velEst.X + lastVEst * ahead1 + app1 * aheadRate;
    lastAhead1 = ahead1;

    Measurement m;
    m.Time = t;
    m.X = footEst.X + app1 * ahead1;
    m.AImu = accel.Z;
    m.Z1 = app1;
    m.Z2 = app2;
    m.GroundSpeed = max(footSpeed, 0.0);
    m.BeamSpacing = max(app1 * (ahead2 - ahead1), 0.0);
    // Project noisy ranges onto the imperfect navigation map using only
    // dead-reckoned horizontal position and measured attitude. Work in a
    // fixed datum through the filter, then recover local AGL for control.
    double mappedUnder = 0.;
    if (navSurface.Grid)
    {
        auto height = [&](Vec3 point){return TerrainHeight(navSurface, point.X, point.Y);};
        mappedUnder = height(footEst);
        m.Z1 += height(footEst + z1*d1);
        if (s.TwoBeams) m.Z2 += height(footEst + z2*d2);
    }
    const auto priorState = ob.Machine.State;
    const auto priorEvents = ob.Disc.Beam1.Events.size();
    const bool wasDead = ob.BeamDead;
    OnboardRow o = OnboardStep(ob, m);
    o.AglEst -= mappedUnder;
    o.AglLow -= mappedUnder;
    o.AglHigh -= mappedUnder;
    lastVEst = o.VEst;

    // vertical: the descent law, as in the 1-D runs. Horizontal: brake to the target. One thrust vector.
    double maxAccel = p.MaxThrust / v.Mass;
    con.Cfg.MaxThrust = maxAccel;
    double fly = ctlIn.Bracket ? o.AglLow : o.AglEst;
    double cut = ctlIn.Bracket ? o.AglHigh : o.AglEst;
    const bool wasOn = con.EngineOn;
    double aVertical = ControlStep(con, s.Dt, fly, cut, o.VEst);
    Vec3 velNav = {velEst.X, velEst.Y, o.VEst};
    Vec3 aCmd = ThrustCommand(g, aVertical, posEst, velNav, fly, maxAccel);
    Quat target = PointThrust((Norm(aCmd) > 0.0) ? aCmd : Vec3{0.0, 0.0, 1.0});

    const bool dem = s.Ground.Type == TerrainType::Elevation;
    const double clearance = dem ? MinClearance(s.Ground, v, p) :
        foot.Z - TerrainHeight(s.Ground, foot.X, foot.Y);
    if (!con.EngineOn && res.CutoffAgl < 0)
    {
        res.CutoffAgl = clearance;
    }

    if (keepLog)
    {
        FlightRow row;
        row.Time = t;
        row.Pos = v.Pos;
        row.Vel = v.Vel;
        row.Att = v.Att;
        row.BodyRate = v.Rate;
        row.Thrust = con.EngineOn ? min(p.MaxThrust, max(0.0, v.Mass * Dot(aCmd, Rotate(v.Att, {0.0, 0.0, 1.0})))) : 0.0;
        row.EngineOn = con.EngineOn ? 1 : 0;
        row.Hit1 = foot + r1 * d1;
        row.Hit2 = foot + r2 * d2;
        row.AglTrue = clearance;
        row.AglEst = o.AglEst;
        row.AglLow = o.AglLow;
        row.AglHigh = o.AglHigh;
        row.Range1 = z1;
        row.Range2 = z2;
        row.Residual = o.Residual;
        row.Frozen = ob.Disc.Frozen;
        if (!row.Frozen && o.Events > 0)
        {
            // Read-only evidence for the live display. The discriminator
            // short-circuits both checks when it detects a frozen beam.
            const InfoSet set = ob.Disc.Cfg.Set;
            if (set == InfoSet::C || set == InfoSet::E) row.MapVote = MapTest(ob.Disc);
            if (set == InfoSet::D || set == InfoSet::E)
                row.TimingVote = TimingTest(ob.Disc,&row.Trace.MatchedLead);
        }
        row.State = o.State;
        row.Call = o.Call;
        auto& trace = row.Trace;
        trace.Primary = app1;
        trace.Forward = app2;
        trace.Posterior = o.HEst;
        trace.KalmanAgl = o.HEst - ob.GroundRef - mappedUnder;
        trace.MapAdjustment = m.Z1 - app1 - mappedUnder;
        const auto& detector = ob.Disc.Beam1;
        const auto& machine = ob.Machine;
        // Retriggers on a persistent ramp do not undo a decision.
        trace.Alert = !priorEvents && !detector.Events.empty();
        trace.FreezeDetected = !wasDead && ob.BeamDead;
        trace.Changed = priorState != o.State;
        trace.ConfirmN = ob.Disc.Cfg.ConfirmN;
        trace.Threshold = ob.Disc.Cfg.DetectK * ob.Disc.Cfg.SigmaRange;
        if (!detector.Events.empty())
        {
            const auto& event = detector.Events.back();
            trace.Onset = event.Onset * s.Dt;
            // The detector can find an earlier onset at the end of warm-up.
            trace.Excursion = detector.Residuals[event.Onset + trace.ConfirmN - 1] - event.Baseline;
        }
        bool revisiting = priorState != Belief::Unresolved;
        trace.Required = machine.Rule == Policy::Latch ? 1 :
            (revisiting ? machine.RevisitN : machine.CommitN);
        trace.Votes = trace.Changed ? trace.Required : (revisiting ? machine.Against : machine.Agree);
        trace.Cut = wasOn && !con.EngineOn;
        trace.CutInput = cut;
        trace.CutLimit = con.Cfg.CutoffAgl;
        trace.CutN = con.Cfg.CutoffN;
        res.Log.push_back(row);
    }

    // physics and the attitude loop, ten steps per onboard step
    forceSum = {0.0, 0.0, 0.0};
    forceCount = 0;
    for (int j = 0; j < fc.Substeps; j++)
    {
        // the engine throttles to the part of the command along where it actually points
        double thrust = 0.0;
        if (con.EngineOn && v.Mass > p.DryMass)
        {
            Vec3 up = Rotate(v.Att, {0.0, 0.0, 1.0});
            thrust = min(p.MaxThrust, max(0.0, v.Mass * Dot(aCmd, up))) * thrustScale;
        }
        Vec3 torque = AttitudeTorque(fc.Attitude, p, v.Att, v.Rate, target);
        VehicleState next = StepVehicle(v, p, thrust, torque, cgOffset, ctlIn.Gravity, dtPhysics);
        forceSum = forceSum + Vec3{0.0, 0.0, thrust / v.Mass};
        forceCount++;

        Vec3 footNext = FootPosition(next, p);
        if (dem ? MinClearance(s.Ground, next, p) <= 0. :
                  footNext.Z <= TerrainHeight(s.Ground, footNext.X, footNext.Y))
        {
            double contactStep = dtPhysics;
            if (dem)
            {
                // Resolve first pad contact within the final physics interval.
                double lo = 0.;
                for (int k = 0; k < 20; ++k)
                {
                    double mid = .5*(lo + contactStep);
                    VehicleState probe = StepVehicle(v, p, thrust, torque, cgOffset, ctlIn.Gravity, mid);
                    if (MinClearance(s.Ground, probe, p) > 0.)
                        lo = mid;
                    else
                    {
                        contactStep = mid;
                        next = probe;
                    }
                }
                footNext = FootPosition(next, p);
            }
            res.Landed = true;
            res.VerticalSpeed = max(0.0, -next.Vel.Z);
            res.HorizontalSpeed = Norm({next.Vel.X, next.Vel.Y, 0.0});
            res.Tilt = TiltAngle(next.Att) / DegToRad;
            res.Miss = Norm({footNext.X - g.TargetX, footNext.Y - g.TargetY, 0.0});
            res.Time = t + (j + 1) * dtPhysics;
            if (dem) res.Time = t + j * dtPhysics + contactStep;
            res.FuelUsed = startMass - next.Mass;
            if (res.CutoffAgl < 0)
            {
                res.CutoffAgl = 0.0; // hit the ground with the engine still on
            }
            res.Safe = res.VerticalSpeed <= fc.SafeVertical && res.HorizontalSpeed <= fc.SafeHorizontal &&
                       res.Tilt <= fc.SafeTilt;
            res.Touchdown = next;
            return;
        }
        v = next;
    }
    res.FuelUsed = startMass - v.Mass;
}

FlightSession::FlightSession(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl,
                             const FlightConfig& fc, bool keepLog)
    : data(make_unique<Impl>(s, cfg, ctl, fc, keepLog)) {}

FlightSession::~FlightSession() = default;

void FlightSession::Advance()
{
    if (!data->res.Landed)
    {
        data->Advance();
    }
}

const FlightResult& FlightSession::Result() const
{
    return data->res;
}

FlightResult RunFlight(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl, const FlightConfig& fc,
                       double tMax, bool keepLog)
{
    FlightSession session(s, cfg, ctl, fc, keepLog);
    int n = (int)round(tMax / s.Dt);
    for (int i = 0; i <= n && !session.Result().Landed; i++)
    {
        session.Advance();
    }
    return std::move(session.data->res);
}

bool WriteFlightLog(const FlightResult& r, const Scenario& s, const string& path)
{
    ofstream out(path);
    if (!out)
    {
        return false;
    }

    // state: 0 unresolved, 1 terrain, 2 sensor fault. verdict: 0 no event, 1 can't tell, 2 terrain, 3 fault.
    // ground_x0 / ground_step describe the terrain: flat at 0, stepping to ground_step at x >= ground_x0.
    out << "t,x,y,z,vx,vy,vz,qw,qx,qy,qz,thrust_n,engine_on,hit1_x,hit1_y,hit1_z,hit2_x,hit2_y,hit2_z,"
        << "agl_true,agl_est,agl_low,agl_high,state,verdict,ground_x0,ground_step\n";
    double step = (s.Ground.Type == TerrainType::Step) ? s.Ground.Size : 0.0;
    for (const FlightRow& w : r.Log)
    {
        out << w.Time << "," << w.Pos.X << "," << w.Pos.Y << "," << w.Pos.Z << "," << w.Vel.X << "," << w.Vel.Y << ","
            << w.Vel.Z << "," << w.Att.W << "," << w.Att.X << "," << w.Att.Y << "," << w.Att.Z << "," << w.Thrust << ","
            << w.EngineOn << "," << w.Hit1.X << "," << w.Hit1.Y << "," << w.Hit1.Z << "," << w.Hit2.X << ","
            << w.Hit2.Y << "," << w.Hit2.Z << "," << w.AglTrue << "," << w.AglEst << "," << w.AglLow << ","
            << w.AglHigh << "," << StateCode(w.State) << "," << VerdictCode(w.Call) << "," << s.Ground.X0 << ","
            << step << "\n";
    }
    return true;
}
