# Terrain change or sensor fault?

In 2023 the HAKUTO-R lunar lander flew over a crater rim, saw its altimeter reading jump, decided the sensor had failed, and stopped trusting it. It ran out of propellant about 5 km above the surface.

This is a C++ simulation of that decision. When a range reading jumps, did the ground change or did the sensor break? With one beam the two give identical readings (z = h - T + b + n: a change in ground height T looks exactly like a change in sensor bias b). The project studies which extra information separates them, and lands the lander on the answer.

- **Discriminator.** A jump detector on the Kalman filter innovation, plus three tests: frozen sensor (range rate vs filter speed), onboard map within its error bounds, and a second beam looking ahead along the track.
- **Decision machine.** Terrain / SensorFault / Unresolved, with revisiting. Compared against the HAKUTO-R rule (reject on the first jump, never look back).
- **Closed loop.** A descent controller flies on each rule's estimate, and every rule is scored on touchdown speed.
- **6-DOF flight.** The same onboard software flying a rigid-body lander: quaternion attitude, attitude thrusters, propellant burn, body-fixed slant beams, and guidance that brakes from 30 m/s to a landing target. Safe means vertical speed, horizontal speed and tilt are all within limits.

## Results

40 m event, 200 Monte Carlo runs each. A landing is safe at 3 m/s or less.

| Case | Rule | Safe landings |
|---|---|---|
| cliff | HAKUTO-R rule | 0% (engine cut ~40 m up, 11.5 m/s impact) |
| cliff | map / second beam / both | 100% |
| sensor bias | HAKUTO-R rule | 75% |
| sensor bias | map / second beam / both | 100% |
| frozen sensor | history / map / second beam | 100% |
| cliff missing from the map | map + second beam | 100% (no wrong call) |
| cliff, 6-DOF | HAKUTO-R rule | 0% (engine cut ~39 m up, 12.9 m/s impact) |
| cliff, 6-DOF | map / second beam / both | 100% (median miss under 4 m) |

![6-DOF flight over a 40 m cliff](out/figures/fig13_flight.png)

Background and related work: [docs/related_work.md](docs/related_work.md).

## Build

```
cmake -S . -B build/cmake
cmake --build build/cmake
ctest --test-dir build/cmake --output-on-failure
./build/cmake/study
python analysis/plots.py
```

On Windows with g++: `.\build.ps1 study`.

The study takes `--seeds N`, `--first N` and `--out DIR`, e.g. a check on seeds outside the ones the controllers were tuned on: `study --seeds 2000 --first 1001 --out out/fresh`, then `python analysis/plots.py out/fresh`.
