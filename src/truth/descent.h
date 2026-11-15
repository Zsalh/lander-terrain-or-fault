// descent.h

#pragma once

struct Descent
{
    double H0; // starting height (m)
    double Vz; // descent rate (m/s), positive = going down
    double Vx; // ground speed along the track (m/s)
};

double TrueHeight(const Descent& d, double t);
double TrackPosition(const Descent& d, double t);
