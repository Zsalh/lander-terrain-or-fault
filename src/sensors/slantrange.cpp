#include "slantrange.h"
#include <algorithm>
#include <cmath>
#include <vector>
using namespace std;

// height of a point on the beam above the ground under it
static double Clearance(const Terrain& g, const Vec3& origin, const Vec3& d, double s)
{
    Vec3 p = origin + s * d;
    return p.Z - TerrainHeight(g, p.X, p.Y);
}

// In grid coordinates the boundaries of every triangle are integer
// values of u, v and u-v. Clearance is linear between crossings, so the
// first nonpositive endpoint brackets the nearest hit even on a thin ridge.
static double GridRange(const Terrain& g, const Vec3& origin, const Vec3& d,
                        double limit, double above)
{
    const HeightGrid& grid = *g.Grid;
    vector<double> cuts{limit};
    auto crossings = [&](double start, double rate, double lo, double hi)
    {
        if (rate == 0.) return;
        double begin = start + rate*lo, end = start + rate*hi;
        for (double k = floor(min(begin,end))+1; k < max(begin,end); ++k)
            cuts.push_back((k-start)/rate);
    };
    auto faces = [&](const HeightGrid& h, double lo, double hi) {
        double u = (origin.X-g.X0-h.CenterX)/h.Dx, v = origin.Y/h.Dy;
        double du = d.X/h.Dx, dv = d.Y/h.Dy;
        crossings(u,du,lo,hi);
        crossings(v,dv,lo,hi);
        crossings(u-v,du-dv,lo,hi);
    };
    faces(grid,0.,limit);
    if (grid.Inset)
    {
        const auto& h = *grid.Inset;
        double lo=0, hi=limit;
        auto clip = [&](double start, double rate, double a, double b) {
            if (rate==0.) return a<=start && start<=b;
            double t1=(a-start)/rate, t2=(b-start)/rate;
            lo=max(lo,min(t1,t2));
            hi=min(hi,max(t1,t2));
            return lo<hi;
        };
        if (clip(origin.X-g.X0,d.X,h.X(0),h.X(h.Width-1)) &&
            clip(origin.Y,d.Y,h.Y(0),h.Y(h.Height-1)))
        {
            cuts.push_back(lo);
            cuts.push_back(hi);
            faces(h,lo,hi);
        }
    }
    sort(cuts.begin(), cuts.end());
    double last = 0.;
    for (double s : cuts)
    {
        const double next = Clearance(g, origin, d, s);
        if (next <= 0.) return last + (s-last)*above/(above-next);
        last = s;
        above = next;
    }
    return limit;
}

double CastToGround(const Terrain& g, const Vec3& origin, const Vec3& dir, double maxRange)
{
    Vec3 d = Unit(dir);
    double above = Clearance(g, origin, d, 0.0);
    if (above <= 0.0)
    {
        return 0.0;
    }

    if (g.Type == TerrainType::Elevation)
        return GridRange(g, origin, d, maxRange, above);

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
