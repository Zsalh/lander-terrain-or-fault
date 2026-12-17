# Terrain change or sensor fault?

A lunar lander’s altimeter suddenly reads **40 m higher**. Did the ground drop away, or did the sensor fail? I built a C++ simulator to put that decision in the flight loop.

![Simulated lander braking above Atlas Crater and touching down in Unreal Engine](docs/atlas-descent.webp)

*Atlas Crater, northwest rim. Three excerpts from my six-degree-of-freedom simulation at 2.5× speed.*

[Fly in Unreal](unreal/README.md) · [Reproduce the study](docs/study.md) · [Lunar data and imagery](data/README.md)

## Why one beam falls short

[HAKUTO-R Mission 1](https://www.ispace-inc.com/2023/05/26/ispace-announces-results-of-the-hakuto-r-mission-1-lunar-landing/) rejected valid altitude readings after crossing a crater rim. I wondered whether a better filter could have spotted the mistake.

I [ran the same descent twice](tests/test_identical.cpp), once over a 40 m cliff and once over flat ground with a +40 m sensor bias. The single beam gave me the same readings both times.

## How I handle the jump

My latch controller permanently rejects the beam after the first confirmed jump. My adaptive controller checks for a frozen signal, compares the jump with a terrain map and looks for an earlier crossing on a forward beam.

When the evidence conflicts, I keep both heights in play. I brake for the closer surface and wait for both estimates to agree before cutting thrust.

![The latch cuts thrust 38 m above the ground. Descent speed climbs above 11 m/s while the adaptive flight stays below 1 m/s.](out/figures/final_approach.png)

*One simulated 40 m cliff crossing with a simplified latch baseline. [Compare the Kalman estimates](docs/altitude_cliff.png) or [inspect both landings](docs/altitude_contact.png).*

## What changed at touchdown

I ran 2,000 trials per case with seeds held out from tuning. I counted a landing as safe within 3 m/s vertically, 1 m/s horizontally and 10° of tilt.

| Safe landings | Single-beam latch | Adaptive with map and two beams |
|---|---:|---:|
| 40 m cliff | 0 / 2,000 | 2,000 / 2,000 |
| +40 m sensor bias | 1,644 / 2,000 | 2,000 / 2,000 |
| Frozen altimeter | 1,945 / 2,000 | 2,000 / 2,000 |

Then I removed the cliff from the map. My controller could leave the cause unresolved and still land safely in all 2,000 runs. That caution came at a cost. Median propellant use rose from **36 to 57 kg** and median descent time from **52 to 94 seconds**.

[Full results](docs/flight-results.csv) · [Atlas terrain trials](data/README.md#reproduce-the-checks) · [Mission context and research](docs/related_work.md)

## Try it

On Windows with Unreal Engine 5.8 and Visual Studio C++ tools, run [Play.cmd](unreal/Play.cmd). Press **1** for the cliff, then **]** to step through each decision. Press **Space** to fly or **6** for Atlas. The [C++ study](docs/study.md) runs without Unreal.
