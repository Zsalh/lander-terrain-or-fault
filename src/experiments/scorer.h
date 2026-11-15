// scorer.h
// the scorer is the only part allowed to read the truth. It grades what the onboard side decided.

#pragma once
#include <vector>
#include "onboard.h"

enum class Cause
{
    None,
    Terrain,
    Fault
};

// can the information set separate this case from its matched twin?
// Marginal = too close to the line to grade either way, left out of the safety and liveness counts
enum class Label
{
    NoEvent,
    Ambiguous,
    Marginal,
    Distinguishable
};

struct EventTruth
{
    Cause What;
    double Time;
};

std::vector<EventTruth> TrueEvents(const Scenario& s);
Label LabelCase(const Scenario& s, const OnboardConfig& cfg, const TerrainMap& map);

struct RunScore
{
    Label Truth;
    bool Detected = false; // the onboard side found a jump after the event
    bool FalseAlarm = false; // found a jump before any event happened
    bool Committed = false; // made a call about the first event
    bool Right = false; // the first call matched the cause
    bool Wrong = false; // held the wrong call at some point
    bool Unsupported = false; // made a call on an ambiguous case (safety)
    bool MissedOrLate = false; // distinguishable, but no right call within the liveness time
    double DecideTime = -1.0; // first right call minus event time (s)
    bool HasSecond = false; // a second event of the opposite kind happened
    bool Stuck = false; // still holding the old call after the recovery time (recovery)
    double RecoverTime = -1.0;
    double NavCost = 0.0; // mean |AGL error| from the first event to the end (m)
    double NavCostAfterSecond = 0.0;
};

RunScore ScoreRun(const Scenario& s, const OnboardConfig& cfg, const TerrainMap& map,
                  const std::vector<LogRow>& truth, const std::vector<OnboardRow>& onboard,
                  double liveT, double recoverT);
