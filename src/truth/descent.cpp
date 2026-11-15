// descent.cpp

#include "descent.h"

// height of the lander at time t
double TrueHeight(const Descent& d, double t)
{
    return d.H0 - (d.Vz * t);
}

// horizontal distance traveled along the track from the starting point at time t
double TrackPosition(const Descent& d, double t)
{
    return d.Vx * t;
}
