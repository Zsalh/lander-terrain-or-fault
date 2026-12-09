// slantrange.cpp

#include "slantrange.h"
#include <algorithm>
using namespace std;

// height of a point on the beam above the ground under it
static double Clearance(const Terrain& g, const Vec3& origin, const Vec3& d, double s)
{
    Vec3 p = origin + s * d;
    return p.Z - TerrainHeight(g, p.X);
}

double CastToGround(const Terrain& g, const Vec3& origin, const Vec3& dir, double maxRange)
{
    Vec3 d = Unit(dir);
    double above = Clearance(g, origin, d, 0.0);
    if (above <= 0.0)
    {
        return 0.0;
    }

    // a beam pointing up or level never comes down to the ground
    if (d.Z >= -1e-6)
    {
        return maxRange;
    }

    // march along the beam in steps that can't skip past flat ground, then bisect the crossing.
    // A step up in the ground makes the clearance jump negative: the bisection then finds the cliff face.
    double s = 0.0;
    while (s < maxRange)
    {
        double step = max(0.25, 0.5 * above / -d.Z);
        double next = min(s + step, maxRange);
        double nextAbove = Clearance(g, origin, d, next);
        if (nextAbove <= 0.0)
        {
            double lo = s;
            double hi = next;
            for (int i = 0; i < 40; i++)
            {
                double mid = 0.5 * (lo + hi);
                if (Clearance(g, origin, d, mid) > 0.0)
                {
                    lo = mid;
                } else
                {
                    hi = mid;
                }
            }
            return 0.5 * (lo + hi);
        }
        s = next;
        above = nextAbove;
    }
    return maxRange;
}
