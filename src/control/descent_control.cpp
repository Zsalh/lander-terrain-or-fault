// descent_control.cpp

#include "descent_control.h"
#include <algorithm>
#include <cmath>
using namespace std;

Controller MakeController(const ControlConfig& cfg)
{
    Controller c;
    c.Cfg = cfg;
    return c;
}

double SpeedProfile(const ControlConfig& cfg, double agl)
{
    // v^2 = 2 a h is the speed that slows to the touchdown speed exactly at the final-leg height under a constant brake a
    double approach = cfg.TouchdownSpeed + sqrt(2.0 * cfg.Brake * max(agl - cfg.TerminalAgl, 0.0));
    return -min(cfg.MaxDescent, approach);
}

double ControlStep(Controller& c, double dt, double aglFly, double aglCut, double vEst)
{
    const ControlConfig& cfg = c.Cfg;
    if (!c.EngineOn)
    {
        return 0.0;
    }

    // touchdown: a few estimates in a row under the cutoff height, so one noisy reading can't shut it off
    if (aglCut <= cfg.CutoffAgl)
    {
        c.Below++;
    } else
    {
        c.Below = 0;
    }
    if (c.Below >= cfg.CutoffN)
    {
        c.EngineOn = false;
        return 0.0;
    }

    // PI on the vertical speed error, with gravity fed forward so a zero error holds the speed
    double err = SpeedProfile(cfg, aglFly) - vEst;
    double cmd = cfg.Gravity + cfg.Kp * err + cfg.Ki * c.Integral;

    // anti-windup: only build up the integral while the engine isn't pinned at a limit
    if (cmd > 0.0 && cmd < cfg.MaxThrust)
    {
        c.Integral += err * dt;
    }

    return min(max(cmd, 0.0), cfg.MaxThrust);
}
