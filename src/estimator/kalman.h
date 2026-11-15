// kalman.h

#pragma once

// range-aided inertial height filter
// state is [height, vertical speed, accelerometer bias], vertical speed is negative going down.
// The accelerometer moves the state every step. The range corrects it only while the beam is trusted;
// with the range out, height and speed drift on whatever bias error is left, which is the cost of not trusting it.
// Height is measured from the ground the lander started over (the first range reading sets it).
struct AltitudeFilter
{
    double H = 0.0; // estimated height (m)
    double V = 0.0; // estimated vertical speed (m/s)
    double B = 0.0; // estimated accelerometer bias (m/s^2)
    double P[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}; // covariance
    double AccelSigma; // accelerometer noise per step, plus anything else the model leaves out (m/s^2)
    double BiasWalk = 1e-4; // how fast the bias is allowed to wander (m/s^2 per root second)
    double RangeSigma; // range noise (m)
    bool Started = false;
};

AltitudeFilter MakeFilter(double accelSigma, double rangeSigma);

// first reading: height from the range, speed and bias handed over from the previous phase
void FilterStart(AltitudeFilter& f, double h0, double v0, double speedSigma, double b0, double biasSigma);

// aImu = accelerometer reading over the last step (m/s^2, up is positive)
void FilterPredict(AltitudeFilter& f, double dt, double aImu);

// hMeas = height the range says the lander is at (range plus the ground height under it)
void FilterUpdate(AltitudeFilter& f, double hMeas);

// spread of hMeas - H expected right now, before the update (m)
double InnovationSigma(const AltitudeFilter& f);
