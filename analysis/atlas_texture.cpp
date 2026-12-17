// Convert a strip of the LROC PDS float product to an Unreal import file.
// See data/README.md for the exact range and coordinates. No resampling.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>

int main()
{
    constexpr int size = 4096, stride = 55299, first = 7556;
    std::ifstream in("build/NAC.rows", std::ios::binary | std::ios::ate);
    if (in.tellg() != std::streamoff(4LL*stride*size)) return 1;
    std::ofstream out("build/T_AtlasNAC.tga", std::ios::binary);
    const uint8_t header[18] = {0,0,2,0,0,0,0,0,0,0,0,0,0,16,0,16,24,32};
    out.write(reinterpret_cast<const char*>(header),18);
    for (int j=0; j<size; ++j)
    {
        float samples[size];
        in.seekg(4LL*(j*stride+first));
        if (!in.read(reinterpret_cast<char*>(samples), sizeof samples)) return 2;
        for (float v : samples)
        {
            if (!std::isfinite(v) || v < -1 || v > 1) return 3;
            // Log exposure retains local contrast within deep terrain shadows.
            auto dn = std::lround(255*std::log1p(300*std::clamp(v,0.f,.32f))/std::log(97.));
            for (int k=0; k<3; ++k) out.put(static_cast<char>(dn));
        }
    }
    out.close();
    return out ? 0 : 4;
}
