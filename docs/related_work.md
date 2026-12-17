# Flight history and related research

## Why HAKUTO-R mattered to my design

In its [Mission 1 findings](https://www.ispace-inc.com/2023/05/26/ispace-announces-results-of-the-hakuto-r-mission-1-lunar-landing/), ispace reported that crossing a crater rim produced a large discrepancy between measured and predicted altitude. The software rejected valid range data. When the estimate reached zero, the vehicle was still about 5 km up. It continued descending slowly until it ran out of propellant.

I isolated one decision in my [latch baseline](../src/decision/decision.cpp). After the first confirmed jump, it ignores the primary beam for the rest of the descent. My simulated lander can cut thrust early. The real mission exhausted its propellant. The link between them is the loss of valid altitude information.

The [Atlas Crater route](../data/README.md) uses measured lunar relief near the [impact site imaged by LRO](https://www.nasa.gov/missions/lro/nasas-lro-views-impact-site-of-hakuto-r-mission-1-moon-lander/). I picked a 505 m approach with a gentler slope near the target. The synthetic 40 m cliff lets me vary the height change independently of the sensor fault.

## Detecting a jump and explaining it

A large difference between a measurement and its prediction can flag a problem. I use three consecutive departures greater than five times the specified range noise from a local residual baseline. The [detector](../src/diagnosis/discriminator.cpp) tests each reading before the filter can update on it.

For a vertical beam, `range = vehicle height − terrain height + sensor bias + noise`. Lowering the terrain by 40 m and adding a 40 m bias have the same effect. I [checked the paired measurements](../tests/test_identical.cpp) at three jump sizes over 20 seeds, with a tolerance of 10⁻⁹ for floating-point arithmetic. Changing just one of the jumps by 1 m breaks the match.

[Adams et al. (2025)](https://ntrs.nasa.gov/citations/20240014100) model slant ranges over mapped terrain. Their PITFAL algorithm checks whether apparent altitudes from multiple beams are statistically consistent. I focused on the action a lander can take with one or two beams when the cause is still uncertain.

| Evidence | What I check | Where it can fail |
|---|---|---|
| Range history | Does range rate follow the estimated descent rate? | Slow descent can hide a frozen reading. |
| Terrain map | Could the mapped relief explain the jump within registration and height errors? | The map may omit a real cliff. |
| Forward beam | Did the second footprint encounter the same feature at the expected time? | Close footprints can cross within one sampling interval. |

When the map and timing checks disagree, my [decision logic](../src/decision/decision.h) can stay unresolved. I tested that choice by [comparing two descent strategies](../out/figures/fig9_fallback.png) on the same unmapped cliff. One uses the midpoint of the two altitude estimates. The other brakes for the nearer surface and waits for the higher estimate to reach the cutoff threshold. The [closed-loop tests](../tests/test_control.cpp) score the landing itself.

## Other flight cases I considered

- [Schiaparelli](https://spaceflightnow.com/2017/05/24/probe-into-crash-of-esa-mars-lander-recommends-more-checks-on-exomars-descent-craft/) illustrates how an inertial error can corrupt an altitude estimate.
- [Mars Polar Lander](https://www.cs.washington.edu/homes/leveson/accidents/mpiat_summary.pdf) motivated a separate check before irreversible engine cutoff. Premature shutdown is a proposed failure scenario.
- [IM-2](https://spaceflightnow.com/2025/05/14/intuitive-machines-ceo-points-to-issues-that-prevented-upright-touchdown-during-im-2-moon-landing/) raised the question of how much independent information a second altimeter can provide.
- [Chandrayaan-2](https://www.npr.org/2019/11/26/782890646/2-months-after-failed-moon-landing-india-acknowledges-its-craft-crashed) is one reason I included thrust uncertainty in the closed-loop study.

## Further reading

- A. S. Willsky (1976), [A survey of design methods for failure detection in dynamic systems](https://doi.org/10.1016/0005-1098%2876%2990041-8), *Automatica* 12(6), 601–611.
- C. Hajiyev (2012), *Fault tolerant integrated radar/inertial altimeter based on nonlinear robust adaptive Kalman filter*, Aerospace Science and Technology 17(1), 40–49.
- F. Amzajerdian et al. (2013), [Lidar sensors for autonomous landing and hazard avoidance](https://doi.org/10.2514/6.2013-5312).
- M. A. Sturza (1988), *Navigation system integrity monitoring using redundant measurements*, Navigation 35(4), 69–87.
