#include "descent.h"

double TrueHeight(const Descent& d, double t)
{
    return d.H0 - (d.Vz * t);
}

double TrackPosition(const Descent& d, double t)
{
    return d.Vx * t;
}
