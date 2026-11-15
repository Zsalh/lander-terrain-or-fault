// main.cpp
// writes one matched pair (cliff world and fault world) so the logs can be compared by hand

#include <iostream>
#include "scenarios.h"
using namespace std;

int main()
{
    vector<LogRow> cliff = RunSim(CliffWorld(40, 5, 1));
    vector<LogRow> fault = RunSim(FaultWorld(40, 5, 1));

    if (!WriteCsv(cliff, "out/cliff.csv") || !WriteCsv(fault, "out/fault.csv"))
    {
        cout << "could not write to out/ (does the folder exist?)" << endl;
        return 1;
    }

    cout << "wrote out/cliff.csv (" << cliff.size() << " rows)" << endl;
    cout << "wrote out/fault.csv (" << fault.size() << " rows)" << endl;
    return 0;
}
