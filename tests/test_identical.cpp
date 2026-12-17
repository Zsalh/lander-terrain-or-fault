#include <cmath>
#include <iostream>
#include "../src/experiments/scenarios.h"
using namespace std;

// only compare what the lander sees (AImu and Z), the truth columns are supposed to differ
bool SameReadings(const vector<LogRow>& a, const vector<LogRow>& b)
{
    if (a.size() != b.size())
    {
        return false;
    }

    for (size_t i = 0; i < a.size(); i++)
    {
        // 1e-9 instead of ==, the two worlds add the same numbers in a different order
        if (fabs(a[i].AImu - b[i].AImu) > 1e-9 || fabs(a[i].Z - b[i].Z) > 1e-9)
        {
            return false;
        }
    }

    return true;
}

int main()
{
    double sizes[] = {10, 40, 100};
    int pairs = 0;
    int bad = 0;

    for (unsigned seed = 1; seed <= 20; seed++)
    {
        for (double d : sizes)
        {
            pairs++;
            if (!SameReadings(RunSim(CliffWorld(d, 5, seed)), RunSim(FaultWorld(d, 5, seed))))
            {
                bad++;
            }
        }
    }

    if (bad == 0)
    {
        cout << "identical readings: PASS (" << pairs << " matched pairs)" << endl;
    } else
    {
        cout << "identical readings: FAIL (" << bad << " of " << pairs << " pairs differ)" << endl;
    }

    // Negative control with unequal jump magnitudes.
    bool caught = !SameReadings(RunSim(CliffWorld(40, 5, 1)), RunSim(FaultWorld(41, 5, 1)));
    if (caught)
    {
        cout << "negative control: PASS (40 m vs 41 m detected)" << endl;
    } else
    {
        cout << "negative control: FAIL (40 m vs 41 m looked identical)" << endl;
    }

    return (bad == 0 && caught) ? 0 : 1;
}
