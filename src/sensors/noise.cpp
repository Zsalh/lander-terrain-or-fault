// noise.cpp

#include "noise.h"
using namespace std;

Noise::Noise(unsigned seed) : Gen(seed)
{
}

double Noise::Gaussian(double sigma)
{
    // a zero sigma must not use up a number, otherwise every draw after it shifts
    if (sigma == 0.0)
    {
        return 0.0;
    }

    normal_distribution<double> dist(0.0, sigma);
    return dist(Gen);
}

double Noise::Uniform(double halfWidth)
{
    if (halfWidth == 0.0)
    {
        return 0.0;
    }

    uniform_real_distribution<double> dist(-halfWidth, halfWidth);
    return dist(Gen);
}
