// guidance.cpp

#include "guidance.h"
#include <algorithm>
#include <cmath>
using namespace std;

Vec3 ThrustCommand(const GuidanceConfig& g, double aVertical, const Vec3& pos, const Vec3& vel, double agl,
                   double maxAccel)
{
    // engine off: nothing to point
    if (aVertical <= 0.0)
    {
        return {0.0, 0.0, 0.0};
    }

    // horizontal speed profile: v^2 = 2 a d brings the lander to rest right over the target
    Vec3 toTarget = {g.TargetX - pos.X, g.TargetY - pos.Y, 0.0};
    double dist = Norm(toTarget);
    double speed = min(g.MaxSpeed, sqrt(2.0 * g.Brake * dist));
    Vec3 want = speed * Unit(toTarget);

    // close to the ground, stop chasing the target and null the drift: touchdown speed matters more than the miss
    if (agl < 3.0 * g.FinalAgl)
    {
        want = {0.0, 0.0, 0.0};
    }
    Vec3 velH = {vel.X, vel.Y, 0.0};
    Vec3 aH = g.Kv * (want - velH);

    // tilt allowed at this height: FinalTilt near the ground, opening up to MaxTilt higher up
    double blend = min(1.0, max(0.0, (agl - g.FinalAgl) / (2.0 * g.FinalAgl)));
    double tilt = (g.FinalTilt + blend * (g.MaxTilt - g.FinalTilt)) * DegToRad;
    double limit = aVertical * tan(tilt);

    // the engine can't give more than maxAccel in total: the vertical part comes first
    limit = min(limit, sqrt(max(0.0, maxAccel * maxAccel - aVertical * aVertical)));
    double h = Norm(aH);
    if (h > limit)
    {
        aH = (limit / h) * aH;
    }

    return {aH.X, aH.Y, aVertical};
}
