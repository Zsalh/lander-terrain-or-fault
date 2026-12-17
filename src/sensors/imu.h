#pragma once

// Gravity-compensated vertical acceleration with a constant bias per flight.
struct Imu
{
    double Bias; // accelerometer bias for this run (m/s^2)
};

double MeasureAccel(const Imu& imu, double a, double noise);
