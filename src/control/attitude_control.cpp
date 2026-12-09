// attitude_control.cpp

#include "attitude_control.h"
#include <algorithm>
#include <cmath>
using namespace std;

Quat PointThrust(const Vec3& thrustDir)
{
    Vec3 z = Unit(thrustDir);
    if (Norm(z) < 0.5)
    {
        z = {0.0, 0.0, 1.0};
    }

    // body x: downrange with its component along z taken out
    Vec3 ref = {1.0, 0.0, 0.0};
    Vec3 x = Unit(ref - Dot(ref, z) * z);
    if (Norm(x) < 0.5)
    {
        ref = {0.0, 1.0, 0.0};
        x = Unit(ref - Dot(ref, z) * z);
    }
    Vec3 y = Cross(z, x);
    return FromAxes(x, y, z);
}

Vec3 AttitudeTorque(const AttitudeConfig& cfg, const VehicleParams& p, const Quat& att, const Vec3& rate,
                    const Quat& target)
{
    // error rotation from where we want to be to where we are, in body axes; take the short way round
    Quat err = Conjugate(target) * att;
    if (err.W < 0.0)
    {
        err = {-err.W, -err.X, -err.Y, -err.Z};
    }
    Vec3 angle = {2.0 * err.X, 2.0 * err.Y, 2.0 * err.Z}; // small-angle rotation vector (rad)

    double kp = cfg.Bandwidth * cfg.Bandwidth;
    double kd = 2.0 * cfg.Damping * cfg.Bandwidth;
    double e[3] = {angle.X, angle.Y, angle.Z};
    double w[3] = {rate.X, rate.Y, rate.Z};
    double t[3];
    for (int i = 0; i < 3; i++)
    {
        t[i] = p.Inertia[i] * (-kp * e[i] - kd * w[i]);
        t[i] = min(max(t[i], -p.MaxTorque), p.MaxTorque);
    }
    return {t[0], t[1], t[2]};
}
