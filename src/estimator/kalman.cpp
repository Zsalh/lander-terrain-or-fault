// kalman.cpp

#include "kalman.h"
#include <cmath>
using namespace std;

AltitudeFilter MakeFilter(double accelSigma, double rangeSigma)
{
    AltitudeFilter f;
    f.AccelSigma = accelSigma;
    f.RangeSigma = rangeSigma;
    return f;
}

void FilterStart(AltitudeFilter& f, double h0, double v0, double speedSigma, double b0, double biasSigma)
{
    f.H = h0;
    f.V = v0;
    f.B = b0;
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            f.P[i][j] = 0.0;
        }
    }
    f.P[0][0] = f.RangeSigma * f.RangeSigma;
    f.P[1][1] = speedSigma * speedSigma;
    f.P[2][2] = biasSigma * biasSigma;
    f.Started = true;
}

void FilterPredict(AltitudeFilter& f, double dt, double aImu)
{
    // the real acceleration is the reading minus the bias, held over the step
    double a = aImu - f.B;
    f.H = f.H + f.V * dt + 0.5 * a * dt * dt;
    f.V = f.V + a * dt;

    // P = F P F' + Q, where F also carries the bias into height and speed
    double F[3][3] = {{1.0, dt, -0.5 * dt * dt}, {0.0, 1.0, -dt}, {0.0, 0.0, 1.0}};

    double FP[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            for (int k = 0; k < 3; k++)
            {
                FP[i][j] += F[i][k] * f.P[k][j];
            }
        }
    }

    // accelerometer noise enters the same way a held acceleration does: half dt^2 into height, dt into speed
    double g[3] = {0.5 * dt * dt, dt, 0.0};
    double q = f.AccelSigma * f.AccelSigma;

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            double sum = 0.0;
            for (int k = 0; k < 3; k++)
            {
                sum += FP[i][k] * F[j][k];
            }
            f.P[i][j] = sum + g[i] * g[j] * q;
        }
    }
    f.P[2][2] += f.BiasWalk * f.BiasWalk * dt;
}

void FilterUpdate(AltitudeFilter& f, double hMeas)
{
    // only height is measured
    double y = hMeas - f.H; // innovation
    double S = f.P[0][0] + f.RangeSigma * f.RangeSigma;
    double K[3] = {f.P[0][0] / S, f.P[1][0] / S, f.P[2][0] / S};

    f.H = f.H + K[0] * y;
    f.V = f.V + K[1] * y;
    f.B = f.B + K[2] * y;

    // P = (I - K H) P, using the old first row
    double row0[3] = {f.P[0][0], f.P[0][1], f.P[0][2]};
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            f.P[i][j] -= K[i] * row0[j];
        }
    }
}

double InnovationSigma(const AltitudeFilter& f)
{
    return sqrt(f.P[0][0] + f.RangeSigma * f.RangeSigma);
}
