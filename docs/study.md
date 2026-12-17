# Reproducing the descent study

I use the same [C++ flight loop](../src/experiments/flight.cpp) in the offline study and the [Unreal simulator](../unreal/README.md). The study runs without a graphics engine. It needs a C++17 compiler and CMake 3.16 or newer. Python 3 and Matplotlib are only required for the plots.

### Build and test

From the repository root with GCC or Clang and a single-configuration CMake generator, run

```sh
cmake -S . -B build/cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build/cmake --parallel
ctest --test-dir build/cmake --output-on-failure
```

On Windows with MinGW g++, `./build.ps1` builds and tests the same programs. The executables are in `build/` instead of `build/cmake/`.

### Repeat the 2,000-seed comparison

```sh
mkdir -p out/validation
./build/cmake/study --first 1001 --seeds 2000 --out out/validation
python analysis/plots.py out/validation
```

In PowerShell, create the directory with `New-Item -ItemType Directory -Force out/validation` and use `./build/study.exe` after the MinGW build. To run the original 200 development seeds, use `./build.ps1 study` or run the CMake-built `study` without arguments after creating `out/`.

The [published table](flight-results.csv) is the CSV output from experiment E13, `e13_flight.csv`, using GCC 13.2 and seeds 1001–3000. I used seeds 1–200 during development. Changing the random seed tests different noise and parameter draws within the same model. It leaves the vehicle design and terrain geometry fixed.

### Read the results

| Question | Output |
|---|---|
| Can one beam distinguish a cliff from an offset? | [Matched-pair test](../tests/test_identical.cpp) |
| What do history, a map and another beam add? | E1–E7, including [beam spacing](../out/figures/fig4_spacing.png) |
| How sensitive is the decision to map error? | E8, [map error sweep](../out/figures/fig7_stress.png) |
| Can the lander descend safely without resolving the cause? | E9–E12, [fallback strategies](../out/figures/fig9_fallback.png) |
| Does the result hold with rotation and lateral braking? | E13, [flight paths and speeds](../out/figures/fig13_flight.png) |
| What happens over measured lunar relief? | Separate [Atlas Crater test](../data/README.md#reproduce-the-checks) |

**A** uses an IMU and one beam. **B** adds a range history for detecting freezes. **C** adds a map to B. **D** adds a forward beam to B. **E** uses both. The latch baseline uses A. Comparing it with E changes both the available measurements and the decision policy. The other rows separate their effects.

In E13 I start 600 m above the upper surface with 30 m/s of lateral speed. The synthetic cliff lies 150 m downrange. The bias and freeze begin at 5 s on flat ground. The scorer checks the velocity and tilt limits at first contact. An unmapped cliff uses the same physical step with the feature removed from the onboard map. Median time and fuel comparisons use the two E rows for mapped and unmapped cliffs.

### Interpreting the figures

The [final approach chart](../out/figures/final_approach.png) uses the seed 1 example logs written by `study`, independently of the Monte Carlo seed range. It shows the 10 Hz samples up to contact and clips negative estimates below the ground line. The [flight solver](../src/experiments/flight.cpp) scores the actual contact between samples at the physics rate of 100 Hz.

A second beam consumes additional noise draws. Different standard libraries also produce different random sequences. The GCC chart and the MSVC Unreal screenshots illustrate separate realizations. Both the 40 m step and the [Atlas route](../data/README.md) are simulation cases. Neither reconstructs a specific spacecraft’s flight software or trajectory.
