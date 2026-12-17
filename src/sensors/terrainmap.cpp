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

    if (truth.Type == TerrainType::Elevation)
    {
        // An independent, lower-resolution centerline map for the 1-D
        // discriminator. Never hand the onboard code the truth grid.
        const auto& grid = *truth.Grid;
        auto coarse = std::make_shared<HeightGrid>();
        coarse->Width = (grid.Width-1)/4+1;
        coarse->Height = (grid.Height-1)/4+1;
        coarse->Dx = 4*grid.Dx;
        coarse->Dy = 4*grid.Dy;
        for (int j = 0; j < coarse->Height; ++j)
            for (int i = 0; i < coarse->Width; ++i)
                coarse->Z.push_back(grid.At(4*i, 4*j));
        map.Mapped.Grid = coarse;
        map.Mapped.Size = noise.Uniform(heightError);
    }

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
