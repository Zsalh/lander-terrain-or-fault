// range.cpp

#include "range.h"

double MeasureRange(RangeBeam& beam, double t, double h, double T, double noise)
{
    double z = h - T + noise; // z = h - T + b + n, with b added below

    bool on = beam.BeamFault.Type != FaultType::None && t >= beam.BeamFault.TStart;

    if (on && beam.BeamFault.Type == FaultType::Bias)
    {
        z += beam.BeamFault.Size;
    }

    if (on && beam.BeamFault.Type == FaultType::Frozen)
    {
        // the first faulty reading is the one it gets stuck on
        if (!beam.Frozen)
        {
            beam.Frozen = true;
            beam.FrozenValue = z;
        }
        return beam.FrozenValue;
    }

    return z;
}
