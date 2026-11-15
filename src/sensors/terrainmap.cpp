// terrainmap.cpp

#include "terrainmap.h"

TerrainMap MakeMap(const Terrain& truth, double heightError, double positionError, Noise& noise)
{
    TerrainMap map;
    map.Mapped = truth;
    map.HeightError = heightError;
    map.PositionError = positionError;

    // flat ground stays flat on the map, the height error bound covers anything unmapped
    if (truth.Type == TerrainType::Flat)
    {
        return map;
    }

    map.Mapped.X0 = truth.X0 + noise.Uniform(positionError);

    if (truth.Type == TerrainType::Step)
    {
        map.Mapped.Size = truth.Size + noise.Uniform(heightError);
    }

    return map;
}

double MapHeight(const TerrainMap& map, double x)
{
    return TerrainHeight(map.Mapped, x);
}
