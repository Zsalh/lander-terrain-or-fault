// guidance.h
// horizontal guidance to the landing target. The vertical channel stays with the descent law
// (descent_control.h); this adds the horizontal acceleration and turns the pair into one thrust vector.

#pragma once
#include "../math/vec3.h"

struct GuidanceConfig
{
    // landing target downrange (m). Placed so the profile asks for Brake right from the handoff: the speed
    // loop needs Brake / Kv = 1.6 m/s of error, so the profile starts at 28.4 m/s, which is 28.4^2 / (2 Brake) out.
    double TargetX = 505.0;
    double TargetY = 0.0; // landing target crossrange (m)
    double Brake = 0.8; // horizontal deceleration the profile plans for (m/s^2)
    double MaxSpeed = 40.0; // fastest horizontal speed the profile asks for (m/s)
    double Kv = 0.5; // horizontal speed loop gain (1/s)
    double MaxTilt = 30.0; // steepest thrust tilt from vertical while braking (deg)
    double FinalTilt = 5.0; // steepest tilt on the way to the ground (deg)
    double FinalAgl = 20.0; // below this the tilt limit is FinalTilt; it opens up to MaxTilt by 3x this height (m)
};

// commanded thrust acceleration, inertial (m/s^2).
// aVertical is the descent law's command; pos and vel are the navigation estimates; agl is the height
// guidance flies on. The horizontal part follows a braking profile to the target, limited by the tilt
// allowed at this height, and gives way to the vertical part if the engine can't do both.
Vec3 ThrustCommand(const GuidanceConfig& g, double aVertical, const Vec3& pos, const Vec3& vel, double agl,
                   double maxAccel);
