#include "contact.h"
#include <algorithm>
#include <cmath>

void ImpactReplay::Build(const VehicleState& initial, const VehicleParams& p, const Terrain& ground)
{
    VehicleState s = initial;
    constexpr double dt = 1.0 / Hz;
    BreakTime.fill(-1);
    HullTime = -1;
    States.clear();
    States.reserve(Seconds * Hz + 1);
    States.push_back(s);

    // Nominal spring travel followed by asymmetric crush stops. These are
    // illustrative mechanical parameters, independent of the landing score.
    const double stroke[] = {.22, .48, .54, .24};
    std::array<Vec3,24> hull;
    for (int i=0; i<8; ++i)
    {
        double a = i * Pi / 4;
        auto ring = [a](double r, double z){return Vec3{r*cos(a),r*sin(a),z};};
        hull[i] = ring(.88,-.47);
        hull[i+8] = ring(i%2 ? 1.08 : .94,.14);
        hull[i+16] = ring(.64,.97);
    }

    for (int step=1; step<=Seconds*Hz; ++step)
    {
        Vec3 force{0,0,-1.62*s.Mass}, torque;
        auto support = [&](Vec3 local, int leg)
        {
            const Vec3 arm = Rotate(s.Att,local);
            const Vec3 point = s.Pos + arm;
            const double depth = TerrainHeight(ground,point.X,point.Y) - point.Z;
            if (depth < 0) return;
            const Vec3 velocity = s.Vel + Rotate(s.Att,Cross(s.Rate,local));
            const double closing = std::max(0.,-velocity.Z);
            double load;
            if (leg >= 0)
            {
                if (depth > stroke[leg])
                {
                    BreakTime[leg] = (step-1)*dt;
                    return;
                }
                load = std::max(0., 18500*depth - 2250*velocity.Z);
                if (depth > .20) load = 3800 + 1750*closing;
            }
            else
            {
                if (HullTime < 0) HullTime = (step-1)*dt;
                load = std::max(0.,1850000*depth - 38100*velocity.Z);
            }
            // Regularize Coulomb friction near rest to avoid stick-slip chatter.
            const Vec3 slip{velocity.X,velocity.Y,0};
            const Vec3 reaction = Vec3{0,0,load} - ((leg<0 ? .62 : .23)*load/std::max(.22,Norm(slip)))*slip;
            force = force + reaction;
            if (leg < 0) torque = torque - ((HullTime + .16 < step*dt ? .39 : .22)*load/std::max(.45,Norm(s.Rate)))*s.Rate;
            torque = torque + RotateBack(s.Att,Cross(arm,reaction));
        };

        for (int i=0; i<4; ++i)
            if (BreakTime[i]<0) support(PadOffset(i,p),i);
        for (Vec3 vertex : hull) support(vertex,-1);
        const auto& j = p.Inertia;
        const Vec3 omega = s.Rate;
        const Vec3 net = torque - Cross(omega,{j[0]*omega.X,j[1]*omega.Y,j[2]*omega.Z});
        s.Rate = omega + dt*Vec3{net.X/j[0],net.Y/j[1],net.Z/j[2]};
        s.Vel = s.Vel + (dt/s.Mass)*force;
        s.Pos = s.Pos + dt*s.Vel;
        s.Att = Normalize(s.Att * AxisAngle(Unit(s.Rate),dt*Norm(s.Rate)));
        States.push_back(s);
    }
}
