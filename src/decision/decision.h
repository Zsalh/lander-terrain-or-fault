#pragma once
#include "../diagnosis/discriminator.h"

enum class Belief
{
    Unresolved,
    Terrain,
    SensorFault
};

enum class Policy
{
    ThreeState,
    Latch, // Reject the beam permanently after the first confirmed jump.
    NoRevisit, // Keep the first committed three-state verdict.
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
