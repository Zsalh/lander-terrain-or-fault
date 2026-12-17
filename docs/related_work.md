# Flight history and related research

## What happened on HAKUTO-R

In its [Mission 1 findings](https://www.ispace-inc.com/2023/05/26/ispace-announces-results-of-the-hakuto-r-mission-1-lunar-landing/), ispace reported that crossing a crater rim produced a large discrepancy between measured and predicted altitude. The software rejected valid range data. When the estimate reached zero, the vehicle was still about 5 km up. It continued descending slowly until it ran out of propellant.

The [latch baseline](../src/decision/decision.cpp) isolates the decision to discard altitude readings. In the simulation, this can shut the engine off well above the ground. The real mission ran out of propellant while descending slowly.

The [Atlas Crater route](../data/README.md) uses measured lunar relief near the [impact site imaged by LRO](https://www.nasa.gov/missions/lro/nasas-lro-views-impact-site-of-hakuto-r-mission-1-moon-lander/). The 505 m approach ends on a gentler slope. A separate synthetic cliff makes it possible to vary the drop independently of the sensor bias.

## Detecting a jump and explaining it

The [detector](../src/diagnosis/discriminator.cpp) compares each measurement with the filter prediction before updating the filter. It flags a jump when that difference departs from its recent baseline by over five noise standard deviations for three samples in a row.

For a vertical beam, `range = vehicle height − terrain height + sensor bias + noise`. Lowering the terrain by 40 m and adding a 40 m bias have the same effect. The [paired test](../tests/test_identical.cpp) checks three jump sizes over 20 seeds, with a tolerance of 10⁻⁹ for floating-point arithmetic. Changing just one of the jumps by 1 m breaks the match.

[Adams et al. (2025)](https://ntrs.nasa.gov/citations/20240014100) model slant ranges over mapped terrain. Their PITFAL algorithm checks whether apparent altitudes from multiple beams are statistically consistent. This study asks what a lander can do with one or two beams when the cause is still uncertain.

| Evidence | Question | Where it can fail |
|---|---|---|
| Range history | Does range rate follow the estimated descent rate? | Slow descent can hide a frozen reading. |
| Terrain map | Could the mapped relief explain the jump within registration and height errors? | The map may omit a real cliff. |
| Forward beam | Did the second footprint encounter the same feature at the expected time? | Close footprints can cross within one sampling interval. |

When the map and timing checks disagree, the [decision logic](../src/decision/decision.h) can stay unresolved. The [fallback experiment](../out/figures/fig9_fallback.png) compares two descent strategies over the same unmapped cliff. One uses the midpoint of the two altitude estimates. The other brakes for the nearer surface and waits for the higher estimate to reach the cutoff threshold. The [closed-loop tests](../tests/test_control.cpp) score the landing itself.

## Other relevant missions

- [Schiaparelli](https://spaceflightnow.com/2017/05/24/probe-into-crash-of-esa-mars-lander-recommends-more-checks-on-exomars-descent-craft/) illustrates how an inertial error can corrupt an altitude estimate.
- [Mars Polar Lander](https://www.cs.washington.edu/homes/leveson/accidents/mpiat_summary.pdf) motivated a separate check before irreversible engine cutoff. Premature shutdown is a proposed failure scenario.
- [IM-2](https://spaceflightnow.com/2025/05/14/intuitive-machines-ceo-points-to-issues-that-prevented-upright-touchdown-during-im-2-moon-landing/) raised the question of how much independent information a second altimeter can provide.
- [Chandrayaan-2](https://www.npr.org/2019/11/26/782890646/2-months-after-failed-moon-landing-india-acknowledges-its-craft-crashed) illustrates why the closed-loop study includes thrust uncertainty.

## Further reading

- A. S. Willsky (1976), [A survey of design methods for failure detection in dynamic systems](https://doi.org/10.1016/0005-1098%2876%2990041-8), *Automatica* 12(6), 601–611.
- C. Hajiyev (2012), *Fault tolerant integrated radar/inertial altimeter based on nonlinear robust adaptive Kalman filter*, Aerospace Science and Technology 17(1), 40–49.
- F. Amzajerdian et al. (2013), [Lidar sensors for autonomous landing and hazard avoidance](https://doi.org/10.2514/6.2013-5312).
- M. A. Sturza (1988), *Navigation system integrity monitoring using redundant measurements*, Navigation 35(4), 69–87.
