// attitude_control.h
// points the main engine where guidance wants the thrust. Runs every physics step (100 Hz),
// ten times faster than guidance, so the attitude settles between guidance updates.

#pragma once
#include "../math/vec3.h"
#include "../truth/vehicle.h"

struct AttitudeConfig
{
    double Bandwidth = 1.5; // natural frequency of the attitude loop (rad/s)
    double Damping = 0.8; // damping ratio
};

// the attitude that puts body z (the thrust axis) along thrustDir, with body x kept toward +x downrange
Quat PointThrust(const Vec3& thrustDir);

// PD on the attitude error, scaled by each axis's inertia so every axis responds the same way,
// clipped to what the attitude thrusters can give. Returns body-frame torque (N m).
Vec3 AttitudeTorque(const AttitudeConfig& cfg, const VehicleParams& p, const Quat& att, const Vec3& rate,
                    const Quat& target);
