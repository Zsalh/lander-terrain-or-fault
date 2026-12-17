#include "vehicle.h"
#include <algorithm>
#include <cmath>
using namespace std;

const double G0 = 9.80665; // standard gravity, for the engine's mass flow (m/s^2)

struct Rates
{
    Vec3 DPos;
    Vec3 DVel;
    Quat DAtt;
    Vec3 DRate;
    double DMass;
};

static Rates Derivative(const VehicleState& s, const VehicleParams& p, double thrust, const Vec3& torque,
                        const Vec3& cgOffset, double gravity)
{
    // no propellant left, no thrust
    double f = (s.Mass > p.DryMass) ? thrust : 0.0;

    Rates d;
    d.DPos = s.Vel;
    d.DVel = (f / s.Mass) * Rotate(s.Att, {0.0, 0.0, 1.0}) + Vec3{0.0, 0.0, -gravity};

    // q dot = 1/2 q (0, w)
    Quat w = {0.0, s.Rate.X, s.Rate.Y, s.Rate.Z};
    Quat dq = s.Att * w;
    d.DAtt = {0.5 * dq.W, 0.5 * dq.X, 0.5 * dq.Y, 0.5 * dq.Z};

    // engine thrust along body z acting off the center of mass: r x F with F = (0, 0, f)
    Vec3 engineTorque = {cgOffset.Y * f, -cgOffset.X * f, 0.0};
    Vec3 total = torque + engineTorque;

    // Euler's equations: I w dot = torque - w x (I w)
    Vec3 iw = {p.Inertia[0] * s.Rate.X, p.Inertia[1] * s.Rate.Y, p.Inertia[2] * s.Rate.Z};
    Vec3 net = total - Cross(s.Rate, iw);
    d.DRate = {net.X / p.Inertia[0], net.Y / p.Inertia[1], net.Z / p.Inertia[2]};

    d.DMass = -f / (p.Isp * G0);
    return d;
}

static VehicleState Advance(const VehicleState& s, const Rates& d, double h)
{
    VehicleState n = s;
    n.Pos = s.Pos + h * d.DPos;
    n.Vel = s.Vel + h * d.DVel;
    n.Att = {s.Att.W + h * d.DAtt.W, s.Att.X + h * d.DAtt.X, s.Att.Y + h * d.DAtt.Y, s.Att.Z + h * d.DAtt.Z};
    n.Rate = s.Rate + h * d.DRate;
    n.Mass = s.Mass + h * d.DMass;
    return n;
}

VehicleState StepVehicle(const VehicleState& s, const VehicleParams& p, double thrust, const Vec3& torque,
                         const Vec3& cgOffset, double gravity, double dt)
{
    Rates k1 = Derivative(s, p, thrust, torque, cgOffset, gravity);
    Rates k2 = Derivative(Advance(s, k1, 0.5 * dt), p, thrust, torque, cgOffset, gravity);
    Rates k3 = Derivative(Advance(s, k2, 0.5 * dt), p, thrust, torque, cgOffset, gravity);
    Rates k4 = Derivative(Advance(s, k3, dt), p, thrust, torque, cgOffset, gravity);

    // weighted average of the four slopes
    Rates avg;
    avg.DPos = (1.0 / 6.0) * (k1.DPos + 2.0 * k2.DPos + 2.0 * k3.DPos + k4.DPos);
    avg.DVel = (1.0 / 6.0) * (k1.DVel + 2.0 * k2.DVel + 2.0 * k3.DVel + k4.DVel);
    avg.DAtt = {(k1.DAtt.W + 2.0 * k2.DAtt.W + 2.0 * k3.DAtt.W + k4.DAtt.W) / 6.0,
                (k1.DAtt.X + 2.0 * k2.DAtt.X + 2.0 * k3.DAtt.X + k4.DAtt.X) / 6.0,
                (k1.DAtt.Y + 2.0 * k2.DAtt.Y + 2.0 * k3.DAtt.Y + k4.DAtt.Y) / 6.0,
                (k1.DAtt.Z + 2.0 * k2.DAtt.Z + 2.0 * k3.DAtt.Z + k4.DAtt.Z) / 6.0};
    avg.DRate = (1.0 / 6.0) * (k1.DRate + 2.0 * k2.DRate + 2.0 * k3.DRate + k4.DRate);
    avg.DMass = (k1.DMass + 2.0 * k2.DMass + 2.0 * k3.DMass + k4.DMass) / 6.0;

    VehicleState n = Advance(s, avg, dt);
    n.Att = Normalize(n.Att);
    n.Mass = max(n.Mass, p.DryMass);
    return n;
}

Vec3 FootPosition(const VehicleState& s, const VehicleParams& p)
{
    return s.Pos + Rotate(s.Att, {0.0, 0.0, -p.LegOffset});
}

Vec3 PadOffset(int index, const VehicleParams& p)
{
    double angle = (.25 + .5 * index) * Pi;
    return {p.FootRadius * cos(angle), p.FootRadius * sin(angle), -p.LegOffset};
}

double TiltAngle(const Quat& att)
{
    Vec3 up = Rotate(att, {0.0, 0.0, 1.0});
    return acos(min(1.0, max(-1.0, up.Z)));
}
