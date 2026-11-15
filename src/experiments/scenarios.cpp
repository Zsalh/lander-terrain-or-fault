// scenarios.cpp

#include "scenarios.h"

Scenario BaseScenario(unsigned seed)
{
    Scenario s;
    s.Path = {600, 20, 50};
    s.Ground = {TerrainType::Flat, 0, 0};
    s.PlantedFault = {FaultType::None, 0, 0};
    s.SigmaAccel = 0.02; // per 10 Hz sample, well above a tactical-grade IMU
    s.AccelBiasSigma = 0.01; // about 1 mg before any in-flight calibration
    // the descent before this one had the range and a velocimeter for minutes, so it hands over a calibrated state
    s.HandoffSpeedSigma = 0.1;
    s.HandoffBiasSigma = 0.001; // about 0.1 mg left after calibration
    s.SigmaRange = 1.0;
    s.Seed = seed;
    s.Dt = 0.1;
    s.TEnd = 20;
    return s;
}

Scenario CliffWorld(double d, double tEvent, unsigned seed)
{
    Scenario s = BaseScenario(seed);
    s.Ground = {TerrainType::Step, TrackPosition(s.Path, tEvent), -d};
    return s;
}

Scenario FaultWorld(double d, double tEvent, unsigned seed)
{
    Scenario s = BaseScenario(seed);
    s.PlantedFault = {FaultType::Bias, tEvent, d};
    return s;
}

Scenario FrozenWorld(double tEvent, unsigned seed)
{
    Scenario s = BaseScenario(seed);
    s.PlantedFault = {FaultType::Frozen, tEvent, 0};
    return s;
}

Scenario CliffThenFrozen(double d, double tCliff, double tFreeze, unsigned seed)
{
    Scenario s = CliffWorld(d, tCliff, seed);
    s.PlantedFault = {FaultType::Frozen, tFreeze, 0};
    return s;
}
