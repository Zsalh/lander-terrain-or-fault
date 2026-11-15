// decision.cpp

#include "decision.h"

DecisionMachine MakeMachine(Policy rule)
{
    DecisionMachine m;
    m.Rule = rule;
    return m;
}

static Belief BeliefFor(Verdict v)
{
    if (v == Verdict::Terrain)
    {
        return Belief::Terrain;
    }
    return Belief::SensorFault;
}

void DecisionStep(DecisionMachine& m, Verdict v)
{
    if (m.Rule == Policy::NeverDecide)
    {
        return;
    }

    // the simple rules react to the first jump and then never change
    if (m.Rule == Policy::Latch || m.Rule == Policy::AlwaysAccept)
    {
        if (m.State == Belief::Unresolved && v != Verdict::NoEvent)
        {
            m.State = (m.Rule == Policy::Latch) ? Belief::SensorFault : Belief::Terrain;
        }
        return;
    }

    bool decisive = (v == Verdict::Terrain || v == Verdict::Fault);

    if (m.State == Belief::Unresolved)
    {
        // commit only after CommitN of the same verdict in a row
        if (decisive && v == m.Candidate)
        {
            m.Agree++;
        } else if (decisive)
        {
            m.Candidate = v;
            m.Agree = 1;
        } else
        {
            m.Candidate = Verdict::NoEvent;
            m.Agree = 0;
        }

        if (m.Agree >= m.CommitN)
        {
            m.State = BeliefFor(v);
            m.Agree = 0;
            m.Against = 0;
        }
        return;
    }

    if (m.Rule == Policy::NoRevisit)
    {
        return;
    }

    // committed: a run of verdicts for the other answer sends it back to Unresolved
    // CantTell doesn't count against a call, it just means nothing new
    if (decisive && BeliefFor(v) != m.State)
    {
        m.Against++;
    } else
    {
        m.Against = 0;
    }

    if (m.Against >= m.RevisitN)
    {
        m.State = Belief::Unresolved;
        m.Against = 0;
        m.Candidate = Verdict::NoEvent;
        m.Agree = 0;
    }
}
