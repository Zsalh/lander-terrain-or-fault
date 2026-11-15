// noise.h

#pragma once
#include <random>

class Noise
{
public:
    Noise(unsigned seed);
    double Gaussian(double sigma); // one draw from N(0, sigma)
    double Uniform(double halfWidth); // one draw from [-halfWidth, halfWidth]
private:
    std::mt19937 Gen;
};
