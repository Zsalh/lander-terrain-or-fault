// sim.cpp

#include "sim.h"
#include <cmath>
#include <fstream>
#include "../sensors/noise.h"
#include "../sensors/range.h"
using namespace std;

Imu RunImu(const Scenario& s)
{
    Noise biasNoise(s.Seed + 300000);
    return Imu{biasNoise.Gaussian(s.AccelBiasSigma)};
}

Handoff HandoffFor(const Scenario& s)
{
    Noise handoffNoise(s.Seed + 400000);
    Handoff h;
    h.Speed = -s.Path.Vz + handoffNoise.Gaussian(s.HandoffSpeedSigma);
    h.Bias = RunImu(s).Bias + handoffNoise.Gaussian(s.HandoffBiasSigma);
    return h;
}

vector<LogRow> RunSim(const Scenario& s)
{
    vector<LogRow> rows;
    Noise noise(s.Seed);
    Imu imu = RunImu(s);

    // made once, before the loop, so a frozen beam remembers it froze
    RangeBeam beam{s.PlantedFault};
    RangeBeam beam2{Fault{FaultType::None, 0, 0}};
    if (s.SharedFault)
    {
        beam2.BeamFault = s.PlantedFault;
    }

    // count steps with an int, adding Dt over and over drifts
    int n = (int)round(s.TEnd / s.Dt);

    for (int i = 0; i <= n; i++)
    {
        LogRow r;
        r.Time = i * s.Dt;
        r.HTrue = TrueHeight(s.Path, r.Time);
        r.X = TrackPosition(s.Path, r.Time);
        r.GroundHeight = TerrainHeight(s.Ground, r.X);
        r.FaultActive = (s.PlantedFault.Type != FaultType::None && r.Time >= s.PlantedFault.TStart) ? 1 : 0;

        // IMU draw first, then range, then beam 2 (only when it exists so one-beam runs keep the same numbers)
        double nImu = noise.Gaussian(s.SigmaAccel);
        double nRange = noise.Gaussian(s.SigmaRange);

        // open loop: the descent is at constant speed, so the true acceleration is zero
        r.AImu = MeasureAccel(imu, 0.0, nImu);
        r.Z = MeasureRange(beam, r.Time, r.HTrue, r.GroundHeight, nRange);

        if (s.TwoBeams)
        {
            double nRange2 = noise.Gaussian(s.SigmaRange);
            r.GroundHeight2 = TerrainHeight(s.Ground, r.X + s.BeamSpacing);
            r.Z2 = MeasureRange(beam2, r.Time, r.HTrue, r.GroundHeight2, nRange2);
        }

        rows.push_back(r);
    }

    return rows;
}

bool WriteCsv(const vector<LogRow>& rows, const string& path)
{
    ofstream out(path);
    if (!out)
    {
        return false;
    }

    out << "t,h_true,x,terrain,fault_active,a_imu,z\n";
    for (const LogRow& r : rows)
    {
        out << r.Time << "," << r.HTrue << "," << r.X << "," << r.GroundHeight << ","
            << r.FaultActive << "," << r.AImu << "," << r.Z << "\n";
    }

    return true;
}

TerrainMap BuildMap(const Scenario& s)
{
    // its own generator so building a map never changes the sensor noise
    Noise mapNoise(s.Seed + 100000);

    // the errors are drawn at their real size, then the map is labeled with the bounds the lander believes
    TerrainMap map = MakeMap(s.Ground, s.MapHeightError * s.MapHeightScale, s.MapPositionError * s.MapPositionScale, mapNoise);
    map.HeightError = s.MapHeightError;
    map.PositionError = s.MapPositionError;

    if (s.MapMissesFeature)
    {
        map.Mapped = {TerrainType::Flat, 0, 0};
    }

    return map;
}
