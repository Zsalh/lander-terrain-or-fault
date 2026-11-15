// test_decision.cpp
// feeds the decision machine hand-made verdict sequences and checks every transition

#include <iostream>
#include <string>
#include <vector>
#include "../src/decision/decision.h"
using namespace std;

int fails = 0;

string Name(Belief b)
{
    if (b == Belief::Terrain)
    {
        return "TERRAIN";
    } else if (b == Belief::SensorFault)
    {
        return "SENSOR FAULT";
    }
    return "UNRESOLVED";
}

// runs the verdicts through a fresh machine and checks where it ends up
void Expect(const string& what, Policy rule, const vector<Verdict>& verdicts, Belief want)
{
    DecisionMachine m = MakeMachine(rule);
    for (Verdict v : verdicts)
    {
        DecisionStep(m, v);
    }

    if (m.State == want)
    {
        cout << "  ok    " << what << " -> " << Name(m.State) << endl;
    } else
    {
        cout << "  FAIL  " << what << ": expected " << Name(want) << ", got " << Name(m.State) << endl;
        fails++;
    }
}

int main()
{
    Verdict N = Verdict::NoEvent;
    Verdict C = Verdict::CantTell;
    Verdict T = Verdict::Terrain;
    Verdict F = Verdict::Fault;

    cout << "three-state machine" << endl;
    Expect("starts unresolved", Policy::ThreeState, {}, Belief::Unresolved);
    Expect("can't tell never commits", Policy::ThreeState, {N, N, C, C, C, C, C, C}, Belief::Unresolved);
    Expect("two terrain verdicts are not enough", Policy::ThreeState, {C, T, T}, Belief::Unresolved);
    Expect("three in a row commits", Policy::ThreeState, {C, T, T, T}, Belief::Terrain);
    Expect("a can't tell breaks the streak", Policy::ThreeState, {T, T, C, T}, Belief::Unresolved);
    Expect("mixed verdicts don't commit", Policy::ThreeState, {T, F, T, F, T, F}, Belief::Unresolved);
    Expect("fault commits too", Policy::ThreeState, {F, F, F}, Belief::SensorFault);
    Expect("can't tell after a call keeps it", Policy::ThreeState, {T, T, T, C, C, C, C}, Belief::Terrain);
    Expect("two contradictions keep the call", Policy::ThreeState, {T, T, T, F, F}, Belief::Terrain);
    Expect("three contradictions drop it (recovery)", Policy::ThreeState, {T, T, T, F, F, F}, Belief::Unresolved);
    Expect("then it can commit the other way", Policy::ThreeState, {T, T, T, F, F, F, F, F, F}, Belief::SensorFault);

    cout << "comparison rules" << endl;
    Expect("no revisit holds a contradicted call", Policy::NoRevisit, {T, T, T, F, F, F, F, F, F}, Belief::Terrain);
    Expect("latch waits for a jump", Policy::Latch, {N, N, N}, Belief::Unresolved);
    Expect("latch rejects on the first jump", Policy::Latch, {N, C}, Belief::SensorFault);
    Expect("latch never comes back", Policy::Latch, {N, C, T, T, T, T}, Belief::SensorFault);
    Expect("always accept trusts the jump", Policy::AlwaysAccept, {N, C, F, F, F}, Belief::Terrain);
    Expect("never decide never decides", Policy::NeverDecide, {T, T, T, T, F, F, F}, Belief::Unresolved);

    cout << (fails == 0 ? "decision: PASS" : "decision: FAIL") << endl;
    return fails == 0 ? 0 : 1;
}
