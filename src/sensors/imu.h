// imu.h

#pragma once

// vertical accelerometer with gravity already taken out: it reads the lander's acceleration plus a fixed bias.
// Height and speed only come from adding these readings up over time, so the bias makes them drift.
struct Imu
{
    double Bias; // accelerometer bias for this run (m/s^2)
};

double MeasureAccel(const Imu& imu, double a, double noise);
