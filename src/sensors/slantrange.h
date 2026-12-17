#pragma once
#include "../math/vec3.h"
#include "../truth/terrain.h"

// distance from origin along dir (any length) to the ground, or maxRange if the beam never reaches it
double CastToGround(const Terrain& g, const Vec3& origin, const Vec3& dir, double maxRange);
