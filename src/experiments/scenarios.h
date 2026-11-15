// scenarios.h

#pragma once
#include "sim.h"

Scenario BaseScenario(unsigned seed);
Scenario CliffWorld(double d, double tEvent, unsigned seed); // ground drops by d when the lander reaches it at tEvent
Scenario FaultWorld(double d, double tEvent, unsigned seed); // range picks up a bias of d at tEvent
Scenario FrozenWorld(double tEvent, unsigned seed); // range locks up at tEvent
Scenario CliffThenFrozen(double d, double tCliff, double tFreeze, unsigned seed); // two events, for the recovery check
