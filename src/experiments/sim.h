// sim.h

#pragma once
#include <string>
#include <vector>
#include "../truth/descent.h"
#include "../truth/terrain.h"
#include "../truth/fault.h"
#include "../sensors/imu.h"
#include "../sensors/terrainmap.h"

struct Scenario
{
    Descent Path;
    Terrain Ground;
    Fault PlantedFault; // always on beam 1
    double SigmaAccel; // accelerometer noise per step (m/s^2)
    double AccelBiasSigma; // accelerometer bias spread; each run draws its own bias from it (m/s^2)
    double HandoffSpeedSigma; // error in the vertical speed the previous phase hands over (m/s)
    double HandoffBiasSigma; // error in the accelerometer bias the previous phase hands over (m/s^2)
    double SigmaRange; // range noise (m)
    unsigned Seed;
    double Dt; // time step (s)
    double TEnd; // last time (s)

    bool TwoBeams = false; // turns on beam 2
    double BeamSpacing = 0.0; // how far ahead along the track beam 2 looks (m), 0 = side by side
    bool SharedFault = false; // the planted fault hits beam 2 at the same moment
    double MapHeightError = 0.0; // map error bounds the lander is told about, only used when a map is built
    double MapPositionError = 0.0;

    // stress test: how big the real map errors are compared to the bounds above (1 = the bounds are honest)
    double MapHeightScale = 1.0;
    double MapPositionScale = 1.0;
    bool MapMissesFeature = false; // the map leaves the terrain feature out entirely
};

// one time step; only AImu, Z and Z2 are measurements, everything else is truth
struct LogRow
{
    double Time;
    double HTrue;
    double X;
    double GroundHeight;
    int FaultActive;
    double AImu; // accelerometer reading over the last step (m/s^2)
    double Z;
    double GroundHeight2 = 0.0; // ground under beam 2
    double Z2 = 0.0;
};

// the accelerometer this run flies with (its own generator, so the sensor noise doesn't change)
Imu RunImu(const Scenario& s);

// what the earlier, range-aided part of the descent hands over: its speed and accelerometer bias estimates, with their errors
struct Handoff
{
    double Speed; // vertical speed (m/s)
    double Bias; // accelerometer bias (m/s^2)
};

Handoff HandoffFor(const Scenario& s);

std::vector<LogRow> RunSim(const Scenario& s);
bool WriteCsv(const std::vector<LogRow>& rows, const std::string& path);
TerrainMap BuildMap(const Scenario& s);
