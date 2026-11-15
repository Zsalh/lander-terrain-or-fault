// terrain.cpp

#include "terrain.h"

double TerrainHeight(const Terrain& g, double x)
{
    if (g.Type == TerrainType::Flat)
    {
        return 0; // if the ground is flat then it's 0
    } else if (g.Type == TerrainType::Step) // ground is a cliff or ledge
    {
        if (g.X0 <= x) // has the cliff's edge (X0) been reached or passed by the lander (x)?
        {
            return g.Size; // yes: new height
        }
        return 0;
    } else if (g.Type == TerrainType::Slope) // ground is a slope
    {
        if (x >= g.X0)
        {
            return g.Size * (x - g.X0); // how much the ground has risen by
        }
    }
    return 0;
}
