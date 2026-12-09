// imu3.cpp

#include "imu3.h"

Vec3 MeasureSpecificForce(const Imu3& imu, const Vec3& specificForce, const Vec3& noise)
{
    return specificForce + imu.Bias + noise;
}
