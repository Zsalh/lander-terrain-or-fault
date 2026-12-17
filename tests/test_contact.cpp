#include "../src/truth/contact.h"
#include <cmath>
#include <iostream>

int main()
{
    const Terrain flat{TerrainType::Flat,0,0};
    VehicleState s;
    s.Mass = 965;
    s.Pos.Z = 1.5;
    s.Vel.Z = -.81;
    ImpactReplay replay;
    replay.Build(s,{},flat);
    const auto& soft = replay.States;
    if (soft[0].Pos.Z != s.Pos.Z || soft[90].Pos.Z > 1.46 ||
        soft.back().Pos.Z < soft[90].Pos.Z || Norm(soft.back().Vel) > .001 ||
        replay.HullTime >= 0) return 1;
    for (auto t : replay.BreakTime) if (t >= 0) return 2;

    s.Vel.Z = -10.775;
    replay.Build(s,{},flat);
    if (replay.HullTime <= 0 || replay.HullTime > .3) return 3;
    for (auto t : replay.BreakTime) if (t < 0 || t > replay.HullTime) return 4;
    for (const auto& frame : replay.States)
        if (!std::isfinite(frame.Pos.Z) || frame.Pos.Z < .3 || Norm(frame.Vel)>11.) return 5;
    if (TiltAngle(replay.States.back().Att) < 60*DegToRad) return 6;

    // A cached hard impact must have no influence on the next soft landing.
    s.Vel.Z = -.81;
    replay.Build(s,{},flat);
    if (replay.HullTime >= 0 || TiltAngle(replay.States.back().Att) > .001) return 7;
    std::cout << "contact: PASS\n";
}
