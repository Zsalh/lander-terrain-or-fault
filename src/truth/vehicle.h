// vehicle.h
// the lander as a rigid body: position and velocity of the center of mass, attitude, body rates and mass.
// One main engine along body z, attitude thrusters that give a torque about each body axis, lunar gravity.

#pragma once
#include "../math/vec3.h"

struct VehicleParams
{
    double DryMass = 700.0; // kg
    double Inertia[3] = {900.0, 900.0, 700.0}; // principal moments about body x, y, z (kg m^2)
    double MaxThrust = 3000.0; // main engine (N), about 1.85x lunar weight at the handoff mass
    double Isp = 310.0; // main engine specific impulse (s)
    double MaxTorque = 300.0; // attitude thrusters, per axis (N m)
    double LegOffset = 1.5; // center of mass to the footpads along body -z (m); the range beams are mounted there
};

struct VehicleState
{
    Vec3 Pos; // center of mass (m)
    Vec3 Vel; // center of mass (m/s)
    Quat Att; // body to inertial
    Vec3 Rate; // body angular rate (rad/s)
    double Mass = 1000.0; // kg
};

// one step of dt with the engine thrust (N) and thruster torque (N m, body frame) held constant (RK4).
// cgOffset is where the center of mass sits off the engine axis (body x, y in m): the engine then
// pushes a small torque the attitude loop has to hold against.
VehicleState StepVehicle(const VehicleState& s, const VehicleParams& p, double thrust, const Vec3& torque,
                         const Vec3& cgOffset, double gravity, double dt);

// footpad level on the body axis, in the inertial frame
Vec3 FootPosition(const VehicleState& s, const VehicleParams& p);

// angle between body z and straight up (rad)
double TiltAngle(const Quat& att);
