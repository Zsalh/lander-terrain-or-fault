// fault.h

#pragma once

enum class FaultType
{
    None,
    Bias,
    Frozen
};

struct Fault
{
    FaultType Type;
    double TStart; // time the fault starts (s)
    double Size; // bias = offset added to the reading (m), frozen = not used
};
