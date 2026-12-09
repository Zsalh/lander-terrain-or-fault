// slantrange.h
// what a range beam pointing in any direction sees: the distance along the beam to the first ground it hits.
// The terrain is a function of downrange x only, so a step is a straight cliff edge across the track.

#pragma once
#include "../math/vec3.h"
#include "../truth/terrain.h"

// distance from origin along dir (any length) to the ground, or maxRange if the beam never reaches it
double CastToGround(const Terrain& g, const Vec3& origin, const Vec3& dir, double maxRange);
