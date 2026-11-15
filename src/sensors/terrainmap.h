// terrainmap.h

#pragma once
#include "../truth/terrain.h"
#include "noise.h"

struct TerrainMap
{
    Terrain Mapped; // what the map says the ground looks like
    double HeightError; // features can be off in size by up to this much, and unmapped ones can be this big (m)
    double PositionError; // features can be shifted along the track by up to this much (m)
};

TerrainMap MakeMap(const Terrain& truth, double heightError, double positionError, Noise& noise);
double MapHeight(const TerrainMap& map, double x);
