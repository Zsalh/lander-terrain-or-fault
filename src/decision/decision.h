// decision.h

#pragma once
#include "../diagnosis/discriminator.h"

enum class Belief
{
    Unresolved,
    Terrain,
    SensorFault
};

// ThreeState is the proposed machine. The rest are what it gets compared against:
// Latch = reject the beam on the first jump and never look back (the HAKUTO-R rule)
// NoRevisit = ThreeState that never leaves a call once it makes it
// AlwaysAccept = treat every jump as ground
// NeverDecide = stays Unresolved no matter what
enum class Policy
{
    ThreeState,
    Latch,
    NoRevisit,
    AlwaysAccept,
    NeverDecide
};

struct DecisionMachine
{
    Policy Rule;
    Belief State = Belief::Unresolved;
    int CommitN = 3; // verdicts in a row needed to commit
    int RevisitN = 3; // contradicting verdicts in a row needed to drop a call
    Verdict Candidate = Verdict::NoEvent;
    int Agree = 0;
    int Against = 0;
};

DecisionMachine MakeMachine(Policy rule);
void DecisionStep(DecisionMachine& m, Verdict v);
