#pragma once

struct ControlConfig
{
    double Gravity = 1.62; // lunar gravity (m/s^2)
    double MaxDescent = 20.0; // fastest descent the profile allows (m/s)
    double TouchdownSpeed = 1.0; // descent speed the profile aims for at the ground (m/s)
    double Brake = 0.8; // deceleration the profile plans for on the way down (m/s^2)
    double TerminalAgl = 10.0; // below this height, come straight down at the touchdown speed (m)
    double Kp = 1.5; // speed loop proportional gain (1/s)
    double Ki = 0.1; // speed loop integral gain (1/s^2)
    double MaxThrust = 3.0; // engine limit as an acceleration (m/s^2), about 1.85x lunar weight
    double CutoffAgl = 0.5; // engine off below this estimated height (m)
    int CutoffN = 5; // estimates in a row below CutoffAgl before cutting the engine (0.5 s at 10 Hz)

    // Brake for the nearer surface and check cutoff against the farther one.
    bool Bracket = true;
};

struct Controller
{
    ControlConfig Cfg;
    double Integral = 0.0; // integrated speed error (m)
    int Below = 0; // estimates in a row below the cutoff height
    bool EngineOn = true;
};

Controller MakeController(const ControlConfig& cfg);

// commanded vertical speed for a height above ground (m/s, negative going down):
// full speed high up, then a constant-deceleration approach, then a slow constant-speed final leg
double SpeedProfile(const ControlConfig& cfg, double agl);

// Upward thrust acceleration (m/s^2), held until the next controller tick.
double ControlStep(Controller& c, double dt, double aglFly, double aglCut, double vEst);
