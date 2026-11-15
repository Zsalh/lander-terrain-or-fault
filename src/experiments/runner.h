// runner.h

#pragma once
#include <ostream>
#include <string>
#include <vector>
#include "scorer.h"

const double LiveT = 3.0; // a separable case has to be called within this long (s)
const double RecoverT = 3.0; // a contradicted call has to be dropped within this long (s)

OnboardConfig ConfigFor(const Scenario& s, InfoSet set, Policy rule);

// oracle = upper-bound check, the verdicts come straight from the truth instead of the discriminator
RunScore RunCase(const Scenario& s, const OnboardConfig& cfg, bool oracle = false);

struct Summary
{
    int Runs = 0;
    int Ambiguous = 0;
    int Marginal = 0;
    int Distinguishable = 0;
    int Detected = 0;
    int FalseAlarms = 0;
    int Committed = 0;
    int Right = 0;
    int Wrong = 0;
    int Unsupported = 0;
    int MissedOrLate = 0;
    int Second = 0;
    int Stuck = 0;
    std::vector<double> DecideTimes;
    double NavCostSum = 0.0;
    double NavCost2Sum = 0.0;
};

void AddScore(Summary& sum, const RunScore& r);
double Median(std::vector<double> v);
void WriteSummaryHeader(std::ostream& out, const std::string& tagNames);
void WriteSummaryLine(std::ostream& out, const std::string& tags, const Summary& sum);

// one run, every step, truth and onboard side by side (for plots and for checking by hand)
bool WriteRunLog(const std::vector<LogRow>& truth, const std::vector<OnboardRow>& onboard, const std::string& path);
