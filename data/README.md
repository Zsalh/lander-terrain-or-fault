# Atlas Crater flight

The simulation flies east for 505 m along a selected part of the northwest rim of Atlas Crater. The ground drops about 65.6 m between handoff and the target. Both vehicles use this terrain. Press **6** in [Unreal](../unreal/README.md) to load the scenario, **Space** to fly, **V** to compare and **T** to restart with the adaptive vehicle's terrain correction toggled.

[NASA located the HAKUTO-R M1 impact near Atlas](https://www.nasa.gov/missions/lro/nasas-lro-views-impact-site-of-hakuto-r-mission-1-moon-lander/). [ispace describes the rim crossing and altitude discrepancy](https://www.ispace-inc.com/2023/05/26/ispace-announces-results-of-the-hakuto-r-mission-1-lunar-landing/). The course here was chosen for a downhill approach ending on gentler ground. The exact crossing, vehicle and mission trajectory have not been reconstructed.

## Elevation source

[NASA GSFC SLDEM2015](https://pgda.gsfc.nasa.gov/products/54) combines LRO Lunar Orbiter Laser Altimeter data with JAXA SELENE (Kaguya) Terrain Camera stereo topography. See [Barker et al., Icarus 273, 346–355 (2016)](https://doi.org/10.1016/j.icarus.2015.07.039) and the [PDS tile label](https://pds-geosciences.wustl.edu/lro/lro-l-lola-3-rdr-v1/lrolol_1xxx/data/sldem2015/tiles/float_img/sldem2015_512_30n_60n_000_045_float.lbl).

| Property | Value |
|---|---|
| Source | [SLDEM2015_512_30N_60N_000_045_FLOAT](https://pds-geosciences.wustl.edu/lro/lro-l-lola-3-rdr-v1/lrolol_1xxx/data/sldem2015/tiles/float_img/sldem2015_512_30n_60n_000_045_float.img), 23,040 columns × 15,360 rows |
| Crop | Zero-based columns 21327–22607 and rows 5882–6650 inclusive |
| File | `atlas.f32`, 1281 × 769 unmodified samples, row-major, little-endian IEEE float32, no header |
| Units | Kilometers above the 1737.4 km reference radius |
| Pixel centers | Latitude 60 − (row + 0.5)/512, east longitude (column + 0.5)/512, degrees |
| Local origin | Column 21967, row 6266, 47.7607421875° N, 42.9052734375° E |
| SHA-256 | `ceaa8e00ce29bd367c438ab45dba8edb8a7c2feb65a4e2abec21516864884fe7` |

The file ships with the project. To reproduce it from the repository root, run `python analysis/fetch_atlas.py`. It fetches a 70.9 MB strip via HTTP Range, checks the crop's SHA-256 and writes the file only after a match. With a local copy of the full PDS image, use `python analysis/fetch_atlas.py --strip path/to/tile.img --first-row 0`.

## Orbital photography

The central 6.85 × 6.96 km of the Atlas scene uses the [Atlas Crater low-Sun controlled mosaic](https://data.lroc.im-ldi.com/lroc/view_rdr/NAC_ROI_ATLASCTRLOA) from the LRO Narrow Angle Cameras. Credit NASA/GSFC/Arizona State University. See [Klem et al., Controlled LROC Narrow Angle Camera High Resolution Mosaics, LPSC 2014, #2885](https://www.hou.usra.edu/meetings/lpsc2014/pdf/2885.pdf). The [PDS image](https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/DATA/BDR/NAC_ROI/ATLASCTRLOA/NAC_ROI_ATLASCTRLOA_E469N0444.IMG) is product NAC_ROI_ATLASCTRLOA_E469N0444 v1.3, 1.7 m per pixel, equirectangular projection centered at 46.9° N, 44.4° E.

The 4096 × 4096 texture uses zero-based rows 12636–16731 and columns 7556–11651. The first record of the source is a label. The sample and line offsets in that label put the local origin at texture coordinates (2048.66825, 2048.98714) measured from the upper left corner. Longitude scale includes cos(46.9°)/cos(47.7607421875°). The terrain material applies local contrast from the image, suppressing broad photographic lighting with a coarser mip. Additional scaled samples add unregistered surface grain. The simulated sun direction is illustrative. Some local shadows remain in the source. The photograph supplies no additional measured heights.

The imported texture ships in `unreal/Content/Lunar`. To regenerate it, set `UE_ROOT` to the Unreal installation folder, build the project module, then fetch and verify the image strip. Run these commands from the repository root.

```powershell
New-Item -ItemType Directory -Force build | Out-Null
./unreal/Play.ps1 -BuildOnly
curl.exe -fLsS --range 2795253852-3701272667 --max-filesize 906018816 https://pds.lroc.im-ldi.com/data/LRO-L-LROC-5-RDR-V1.0/LROLRC_2001/DATA/BDR/NAC_ROI/ATLASCTRLOA/NAC_ROI_ATLASCTRLOA_E469N0444.IMG -o build/NAC.rows
if ((Get-FileHash build/NAC.rows).Hash -ne '7CED27F71D1AC1F185496298BD2096E1D064F11A3E3FD21AD77AAC28C7C45A31') { throw 'Unexpected LROC row strip' }
g++ -std=c++17 -O2 analysis/atlas_texture.cpp -o build/nac.exe
./build/nac.exe
& "$env:UE_ROOT/Engine/Binaries/Win64/UnrealEditor-Cmd.exe" (Resolve-Path unreal/Descent.uproject).Path -run=pythonscript "-script=$((Resolve-Path unreal/Materials.py).Path)" -unattended -nosound -nullrhi -nop4
```

## One surface, two levels of information

- [Terrain](../src/truth/terrain.cpp) subtracts the center elevation and converts to meters. Local coordinates increase east, south and up. An equirectangular approximation at handoff gives 39.81 m per column and 59.23 m per row across a 51 × 45.5 km patch. The model neglects lunar curvature. Queries beyond the patch clamp to its edges. The course stays well inside.
- [Unreal](../unreal/Source/Descent/Moon.cpp) uses the same northwest-to-southeast cell diagonal as the C++ height function, without vertical exaggeration. The interactive Atlas scenario replaces four cells around touchdown with a 769 × 769 inset sampled on the original triangles. It adds deterministic synthetic bowls and rims outside a 7.2 m wide flight corridor. The C++ ray caster, pad contact tests and rendering all query the inset. The onboard map and offline study retain the original elevation data. Scattered boulders are visual details outside the corridor. They are excluded from contact and range calculations.
- [Altimeter](../src/sensors/slantrange.cpp) rays start at the pad-plane center. Each ray visits the grid and diagonal crossings in order to find the first intersection. Measurement noise and any sensor faults are applied separately.
- [Flight physics](../src/experiments/flight.cpp) tests all four rotating pad centers against this surface at 100 Hz. It refines the first contact within the physics step by bisection. True clearance uses the lowest pad. The study scores first contact. The subsequent five seconds of motion in Unreal are a separate, illustrative replay.
- [Onboard map](../src/sensors/terrainmap.cpp) uses every fourth row and column (about 159 × 237 m), with random along-track registration error up to 20 m and vertical datum error up to 5 m. This map comes from the same data and does not model an independent mapping survey.
- With `FlightConfig::MapCompensation` enabled, the navigation code uses projected noisy ranges, known attitude and estimated horizontal position to look up the elevation under each beam. It converts the readings to a common datum before the filter and fault checks, then subtracts mapped elevation at the estimated vehicle center for guidance. This keeps a slope from appearing as an unexplained sensor jump. The option defaults off in the research API. Unreal enables it for the adaptive Atlas flight. The latch vehicle receives no map.

The grid spacing and [typical vertical accuracy of 3–4 m](https://pgda.gsfc.nasa.gov/products/54) limit physical interpretation. Agreement between internal models measures numerical consistency. These data cannot resolve individual rocks, pad-scale slopes or landing stability.

## Reproduce the checks

From the project root in PowerShell with g++ installed, run

```powershell
./build.ps1
./build/test_atlas.exe --sweep
./unreal/Play.ps1 -Smoke
```

[The Atlas test](../tests/test_atlas.cpp) exercises the mesh diagonal, nearest ridge intersection, inset boundaries, range limit, georegistration, separate map, ray endpoints and first pad contact. The Unreal smoke run reads back procedural mesh geometry and checks 1,966,072 outer and 1,179,648 inset triangle centroids against the terrain function.

For seeds 1–200 using GCC 13.2 on this one approach with sensor noise and map errors, no injected sensor failure, and the existing 6-DOF touchdown limits, the results were

| Configuration | Safe at first contact | Maximum downward speed |
|---|---:|---:|
| Single-beam latch | 0/200 | 15.07 m/s |
| Adaptive, original filter inputs | 55/200 | 13.05 m/s |
| Adaptive, mapped relief removed before filtering | 200/200 | 2.07 m/s |

The score requires vertical speed ≤ 3 m/s, lateral speed ≤ 1 m/s and tilt ≤ 10°. Adding a second beam changes the noise sequence. Standard library random distributions can vary across compilers. The Unreal build uses MSVC. These runs vary the noise and map offsets on one development route. They leave other terrain, headings and failures on sloped approaches for independent validation.
