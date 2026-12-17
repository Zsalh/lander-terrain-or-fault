#include "terrain.h"
#include <algorithm>
#include <cstdint>
#include <fstream>

std::shared_ptr<const HeightGrid> LoadAtlas(const std::string& path)
{
    // SLDEM2015 512 ppd, zero-based center (21967, 6266), latitude
    // 47.7607421875 N. Local equirectangular scale at the handoff.
    auto g = std::make_shared<HeightGrid>();
    g->Width = 1281;
    g->Height = 769;
    g->Dx = 39.812901668234424;
    g->Dy = 59.225293797166955;
    g->Z.resize(g->Width*g->Height);
    std::ifstream in(path, std::ios::binary);
    char* bytes = reinterpret_cast<char*>(g->Z.data());
    const auto count = g->Z.size() * sizeof(float);
    if (!in.read(bytes, count) || in.peek() != std::ifstream::traits_type::eof()) return {};
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < count; ++i)
        hash = (hash ^ static_cast<unsigned char>(bytes[i])) * 16777619u;
    if (hash != 0x77324c95u || g->Z.front() > 4 || g->Z.front() < -7) return {};
    const double datum = g->At(g->Width/2, g->Height/2);
    for (float& h : g->Z) h = static_cast<float>((h - datum) * 1000.0);
    return g;
}

double HeightGrid::Sample(double x, double y) const
{
    if (Inset && Inset->Contains(x,y)) return Inset->Sample(x,y);
    double u = std::clamp((x-CenterX) / Dx + Width/2, 0., Width-1.);
    double v = std::clamp(y / Dy + Height/2, 0., Height-1.);
    int i = std::min(int(u), Width-2), j = std::min(int(v), Height-2);
    u -= i;
    v -= j;
    // NW to SE diagonal, identical to the indices emitted in Moon.cpp.
    const double nw = At(i,j), se = At(i+1,j+1);
    return u >= v ? (1-u)*nw + (u-v)*At(i+1,j) + v*se
                  : (1-v)*nw + (v-u)*At(i,j+1) + u*se;
}

double TerrainHeight(const Terrain& g, double x, double y)
{
    if (g.Type == TerrainType::Elevation)
        return g.Grid->Sample(x-g.X0, y) + g.Size;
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
