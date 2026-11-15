// landing.cpp

#include "landing.h"
#include <cmath>
#include <fstream>
#include "../sensors/noise.h"
#include "../sensors/range.h"
using namespace std;

LandingResult RunLanding(const Scenario& s, const OnboardConfig& cfg, const ControlConfig& ctl,
                         double tMax, bool keepLog)
{
    LandingResult res;
    Noise noise(s.Seed);

    // the engine doesn't give exactly what it's told: one fixed scale error per run, up to 2%.
    // its own generator so it never changes the sensor noise
    Noise engineNoise(s.Seed + 200000);
    double thrustScale = 1.0 + engineNoise.Uniform(0.02);

    RangeBeam beam{s.PlantedFault};
    RangeBeam beam2{Fault{FaultType::None, 0, 0}};
    if (s.SharedFault)
    {
        beam2.BeamFault = s.PlantedFault;
    }

    OnboardState ob = MakeOnboard(cfg, BuildMap(s));
    Controller con = MakeController(ctl);
    Imu imu = RunImu(s);

    double h = s.Path.H0;
    double v = -s.Path.Vz; // up is positive
    double aLast = 0.0; // true acceleration over the last step, what the accelerometer reads (scale error included)

    int n = (int)round(tMax / s.Dt);
    for (int i = 0; i <= n; i++)
    {
        double t = i * s.Dt;
        double x = TrackPosition(s.Path, t);
        double ground = TerrainHeight(s.Ground, x);

        // same draw order as RunSim: IMU, range, then beam 2 only when it exists
        double nImu = noise.Gaussian(s.SigmaAccel);
        double nRange = noise.Gaussian(s.SigmaRange);

        Measurement m;
        m.Time = t;
        m.X = x;
        m.AImu = MeasureAccel(imu, aLast, nImu);
        m.Z1 = MeasureRange(beam, t, h, ground, nRange);
        m.Z2 = 0.0;
        if (s.TwoBeams)
        {
            double nRange2 = noise.Gaussian(s.SigmaRange);
            m.Z2 = MeasureRange(beam2, t, h, TerrainHeight(s.Ground, x + s.BeamSpacing), nRange2);
        }

        OnboardRow o = OnboardStep(ob, m);
        double fly = ctl.Bracket ? o.AglLow : o.AglEst;
        double cut = ctl.Bracket ? o.AglHigh : o.AglEst;
        double thrust = ControlStep(con, s.Dt, fly, cut, o.VEst);

        if (!con.EngineOn && res.CutoffAgl < 0)
        {
            res.CutoffAgl = h - ground;
        }

        if (keepLog)
        {
            res.Log.push_back({t, h, v, ground, o.AglEst, o.VEst, thrust, con.EngineOn ? 1 : 0, o.State});
        }

        // move the truth over the step with the thrust held constant (zero-order hold)
        double a = thrust * thrustScale - ctl.Gravity;
        aLast = a;

        double hNext = h + v * s.Dt + 0.5 * a * s.Dt * s.Dt;
        double vNext = v + a * s.Dt;
        double groundNext = TerrainHeight(s.Ground, TrackPosition(s.Path, t + s.Dt));

        if (hNext <= groundNext)
        {
            // touched down partway through the step: speed at the ground from v^2 = v0^2 + 2 a dh
            double drop = h - groundNext;
            res.Landed = true;
            res.ImpactSpeed = sqrt(max(0.0, v * v - 2.0 * a * drop));
            res.Time = t + s.Dt;
            res.Safe = (res.ImpactSpeed <= SafeSpeed);
            if (res.CutoffAgl < 0)
            {
                res.CutoffAgl = 0.0; // hit the ground with the engine still on
            }
            return res;
        }

        h = hNext;
        v = vNext;
    }

    return res;
}

bool WriteLandingLog(const LandingResult& r, const string& path)
{
    ofstream out(path);
    if (!out)
    {
        return false;
    }

    // state: 0 unresolved, 1 terrain, 2 sensor fault
    out << "t,h_true,v_true,terrain,agl_true,agl_est,v_est,thrust,engine_on,state\n";
    for (const LandingRow& w : r.Log)
    {
        int state = (w.State == Belief::Terrain) ? 1 : (w.State == Belief::SensorFault) ? 2 : 0;
        out << w.Time << "," << w.HTrue << "," << w.VTrue << "," << w.GroundHeight << "," << w.HTrue - w.GroundHeight
            << "," << w.AglEst << "," << w.VEst << "," << w.Thrust << "," << w.EngineOn << "," << state << "\n";
    }
    return true;
}
