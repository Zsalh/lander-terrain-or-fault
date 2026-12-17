# Terrain change or sensor fault?

I built this C++ lunar lander simulator to answer one question. **If the altimeter suddenly reads 40 m higher, how can the lander tell a cliff from a faulty sensor?**

![Simulated lander braking above Atlas Crater and touching down in Unreal Engine](docs/atlas-descent.webp)

*Atlas Crater, northwest rim. Three moments from a simulated descent at 2.5x speed.*

[Fly in Unreal](unreal/README.md) · [Reproduce the study](docs/study.md) · [Lunar data and imagery](data/README.md)

## Why one beam falls short

[HAKUTO-R Mission 1](https://www.ispace-inc.com/2023/05/26/ispace-announces-results-of-the-hakuto-r-mission-1-lunar-landing/) rejected valid altitude readings after crossing a crater rim. By the time the lander thought it was on the surface, it was still about 5 km up.

The [first test](tests/test_identical.cpp) flies the same descent twice. In one run, the ground drops 40 m. In the other, the altimeter starts reading 40 m too high over flat ground. The readings match, right down to the simulated noise.

## Two ways to handle the jump

The **latch controller** stops using the altimeter after the first confirmed jump. From then on, it relies on its inertial estimate.

The **adaptive controller** checks whether the reading has frozen, whether the map shows a drop and whether a forward beam saw the edge first.

If the clues disagree, the lander brakes as though the ground is closer. It keeps the engine running until both estimates put the surface within reach.

![The latch cuts thrust 38 m above the ground. Descent speed climbs above 11 m/s while the adaptive flight stays below 1 m/s.](out/figures/final_approach.png)

*One simulated 40 m cliff crossing with a simplified latch baseline. [Compare the Kalman estimates](docs/altitude_cliff.png) or [inspect both landings](docs/altitude_contact.png).*

## What changed at touchdown

Each case ran 2,000 times with random seeds held out from tuning. A safe touchdown required speeds at or below 3 m/s vertically and 1 m/s horizontally, with no more than 10 degrees of tilt.

| Safe landings | Single-beam latch | Adaptive with map and two beams |
|---|---:|---:|
| 40 m cliff | 0 / 2,000 | 2,000 / 2,000 |
| +40 m sensor bias | 1,644 / 2,000 | 2,000 / 2,000 |
| Frozen altimeter | 1,945 / 2,000 | 2,000 / 2,000 |

**What if the map misses the cliff?** The adaptive controller still landed safely in all 2,000 runs. Braking early bought time, but median fuel use rose from **36 to 57 kg** and median descent time from **52 to 94 seconds**.

[Full results](docs/flight-results.csv) · [Atlas terrain trials](data/README.md#reproduce-the-checks) · [Mission context and research](docs/related_work.md)

## Try it

On Windows with Unreal Engine 5.8 and Visual Studio C++ tools, run [Play.cmd](unreal/Play.cmd). Press **1** for the cliff, then **]** to step through each decision. Press **Space** to fly or **6** for Atlas. The [C++ study](docs/study.md) runs without Unreal.
