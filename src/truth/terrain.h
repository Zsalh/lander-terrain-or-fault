#pragma once
#include <memory>
#include <string>
#include <vector>

// Pixel centers are vertices. Columns run east, rows south, heights up.
struct HeightGrid
{
    int Width, Height;
    double Dx, Dy;
    std::vector<float> Z;
    // Optional aligned refinement for the interactive surface. Child
    // boundaries coincide with parent edges, including the cell diagonal.
    double CenterX = 0;
    std::shared_ptr<const HeightGrid> Inset = nullptr;
    double X(int i) const { return CenterX + (i - Width/2) * Dx; }
    double Y(int j) const { return (j - Height/2) * Dy; }
    double At(int i, int j) const { return Z[j*Width + i]; }
    bool Contains(double x, double y) const
    {
        return x >= X(0) && x <= X(Width-1) && y >= Y(0) && y <= Y(Height-1);
    }
    double Sample(double x, double y) const;
};

// Returns null on a missing, corrupt or incompatible file.
std::shared_ptr<const HeightGrid> LoadAtlas(const std::string& path);

enum class TerrainType
{
    Flat,
    Step,
    Slope,
    Elevation
};

struct Terrain
{
    TerrainType Type;
    double X0; // where the feature starts, meters along the track
    double Size; // step = height change (m), slope = rise per m
    std::shared_ptr<const HeightGrid> Grid = nullptr;
};

double TerrainHeight(const Terrain& g, double x, double y = 0.0);
