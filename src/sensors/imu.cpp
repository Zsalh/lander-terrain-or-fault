// imu.cpp

#include "imu.h"

double MeasureAccel(const Imu& imu, double a, double noise)
{
    return a + imu.Bias + noise;
}
