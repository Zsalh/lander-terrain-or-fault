// range.h

#pragma once
#include "../truth/fault.h"

struct RangeBeam
{
    Fault BeamFault;
    bool Frozen = false; // has the reading locked up yet
    double FrozenValue = 0.0; // the value it locked up on
};

double MeasureRange(RangeBeam& beam, double t, double h, double T, double noise);
