// imu3.h
// three-axis accelerometer for the 6-DOF model. It reads specific force in the body frame:
// everything pushing on the lander except gravity (here the main engine), plus a fixed bias per axis.

#pragma once
#include "../math/vec3.h"

struct Imu3
{
    Vec3 Bias; // m/s^2, per body axis
};

Vec3 MeasureSpecificForce(const Imu3& imu, const Vec3& specificForce, const Vec3& noise);
