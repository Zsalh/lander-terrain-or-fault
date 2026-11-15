// terrain.h

#pragma once

enum class TerrainType
{
    Flat,
    Step,
    Slope
};

struct Terrain
{
    TerrainType Type;
    double X0; // where the feature starts, meters along the track
    double Size; // step = height change (m), slope = rise per m
};

double TerrainHeight(const Terrain& g, double x);
