# Related work

Literature check for the terrain-or-sensor-fault problem: what has failed in flight, what methods exist, and where this project sits. Checked November 2026.

## Flight failures this project is built around

| Mission | What happened | Link to this project |
|---|---|---|
| ispace HAKUTO-R M1 (Apr 2023) | Passing over a crater rim, the range sensor read a large altitude jump. Onboard software treated it as a sensor fault because it differed too much from the estimate, then discarded later range data. The lander believed it was at 0 m while it was about 5 km up, ran out of propellant, and fell. ispace said the cause was simulations that didn't model the terrain on the final route, made worse by a late landing-site change. | The core case. The `Latch` policy in `src/decision` is this rule. E9 reproduces the result: a cliff with the latch rule gives 0% safe landings. |
| ESA Schiaparelli (Oct 2016) | The IMU saturated for about 1 s after parachute deployment. Navigation integrated the bad rate data, computed a negative altitude at about 3.7 km, and released the parachute and fired the thrusters early. The inquiry board cited inadequate FDIR (fault detection, isolation and recovery) and handling of saturation. The radar altimeter worked correctly. | The mirror image: the estimator trusted a corrupted inertial sensor over a good altimeter. Motivates the IMU drift model and the rule that an irreversible action (engine cut) needs agreement. |
| NASA Mars Polar Lander (Dec 1999) | Leg deployment caused a transient on the touchdown sensors. Software kept that false touchdown and shut the engines down about 40 m up. | A premature engine cut from a sensor that was trusted too early. Same failure as the latch rule's 40 m engine cut in E9. |
| Intuitive Machines IM-2 Athena (Mar 2025) | Laser altimeter data were noisy during final descent. South-pole lighting and terrain made things worse. Landed on its side. IM said it would add dissimilar, redundant altimeters. No final root-cause report found. | Supports the redundancy argument (set D/E: a second, independent source). |
| ISRO Chandrayaan-2 Vikram (Sep 2019) | Engine thrust dispersion exceeded design assumptions, guidance commanded full thrust, and a control rate limit couldn't recover. Hard landing. Full report not public. | Not a sensor-discrimination failure. It is why the closed-loop runs include a ±2% engine scale error. |

Sources:
- ispace final results release (May 26, 2023): https://ispace-inc.com/news-en/?p=4691 and https://ispace-inc.com/wp-content/uploads/2023/05/EN_ispace_release_20230506_Final-Results.pdf
- Schiaparelli inquiry summary: https://spaceflightnow.com/2017/05/24/probe-into-crash-of-esa-mars-lander-recommends-more-checks-on-exomars-descent-craft/
- Mars Program Independent Assessment Team (Young report) summary: https://www.cs.washington.edu/homes/leveson/accidents/mpiat_summary.pdf
- IM-2: https://spaceflightnow.com/2025/05/14/intuitive-machines-ceo-points-to-issues-that-prevented-upright-touchdown-during-im-2-moon-landing/ and https://spacepolicyonline.com/news/im-2s-imperfect-landing-due-to-altimeter-interference-south-pole-lighting-conditions/
- Chandrayaan-2: https://www.npr.org/2019/11/26/782890646/2-months-after-failed-moon-landing-india-acknowledges-its-craft-crashed

## Methods

**Innovation-based fault detection.** Statistical tests on Kalman filter innovations (measurement minus prediction) are the standard way to catch abrupt sensor failures. Willsky's survey covers failure-sensitive filters, innovation tests, and generalized likelihood ratio (GLR) jump detection.
- Willsky, A. S., "A survey of design methods for failure detection in dynamic systems," *Automatica* 12(6), 601-611, 1976. doi:10.1016/0005-1098(76)90041-8
- Used here: the jump detector in `src/diagnosis` runs on the innovation of the range-aided filter. It uses a fixed threshold from the sensor spec (5σ) and needs 3 samples in a row.

**Fault-tolerant radar/inertial altimetry (aircraft).** Robust adaptive Kalman filters reduce the weight on the altimeter when the normalized innovation looks abnormal. Patents compare radar altitude against a second altitude source and a terrain database.
- Hajiyev, C., "Fault tolerant integrated radar/inertial altimeter based on nonlinear robust adaptive Kalman filter," *Aerospace Science and Technology* 17(1), 40-49, 2012.
- US11482122B2, "Methods and systems for monitoring a fault condition of a radar altitude device."
- Gap: these treat any large innovation as a fault to down-weight. They don't ask whether the ground changed, which is the question HAKUTO-R got wrong.

**Multi-beam slant-range fault detection for lunar landing (closest prior work).** Adams, Ward, Smith, Pedrotty and Mendeck (NASA JSC / Draper, AIAA SciTech 2025) model each NDL beam's range against an onboard DEM (digital elevation map). Their PITFAL check converts each of 4 beams to an apparent altitude, removes the beam mean, and runs a χ² test (99%) on each beam. A flagged beam keeps being used, with its noise variance inflated until it passes. It needs at least 3 beams. In their simulation it flags beams crossing a crater or ridge, in a 1000-run Monte Carlo in the SPLICE closed-loop simulation.
- Adams, D. W., Ward, K. C., Smith, K. W., Pedrotty, S. M., Mendeck, G. F., "Topographic Slant Range Modeling and Fault Detection for Precision Planetary Landing," AIAA SciTech 2025. https://ntrs.nasa.gov/citations/20240014100
- Overlap with this project: map-predicted range plus a cross-beam consistency check. That covers the same ground as set E here (map plus a second beam).
- Differences:
  1. PITFAL decides whether a beam is consistent, not why. A beam over a real crater and a faulted beam are both just "inconsistent," and the response is the same either way (inflate the noise). This project makes the cause the output (Terrain / SensorFault / Unresolved) because the right action is opposite in the two cases: keep using the range after a cliff, stop using it after a fault.
  2. PITFAL needs 3 or more beams and an accurate DEM (LOLA, 0.3-0.5 m RMS). Here the minimum information is studied: one beam with no map is shown to be unresolvable (`tests/test_identical.cpp`). The added information (history, a map with stated error bounds, a second beam) is then studied as separate sets A-E.
  3. The stress test (E8) asks what happens when the map's stated error is dishonest or a feature is missing. PITFAL sets its altitude variance to the DEM's variance and doesn't report this case.
  4. A shared fault (both beams biased together) is separated here by timing. A consensus check across beams can't see it, because all beams move together.

**NDL (Navigation Doppler Lidar).** A three-beam FMCW lidar measuring line-of-sight range and velocity. It flew on Blue Origin New Shepard and was delivered to Intuitive Machines and Astrobotic.
- Amzajerdian, F., et al., "Lidar sensors for Autonomous Landing and Hazard Avoidance," AIAA SPACE 2013. doi:10.2514/6.2013-5312
- https://ntrs.nasa.gov/citations/20110012163
- Used here: the second beam (sets D and E) looks BeamSpacing ahead along the track.

**Terrain relative navigation (TRN).** Inertial navigation alone can't meet precision landing requirements, so it is supplemented with position fixes against mapped landmarks.
- Johnson, A. E., Montgomery, J. F., "Overview of Terrain Relative Navigation Approaches for Precise Lunar Landing," IEEE Aerospace Conference, 2008. https://ntrs.nasa.gov/citations/20090018401
- Used here: the map in set C is the one-dimensional version of this prior, with height error E_h and registration error E_x.

**Redundant-measurement integrity monitoring.** Parity-space and consensus checks across redundant sensors are the basis PITFAL builds on.
- Sturza, M. A., "Navigation System Integrity Monitoring Using Redundant Measurements," *Navigation* 35(4), 69-87, 1988.
- Zanetti, R., et al., "Fault Detection and Isolation Strategy for Redundant Inertial Measurement Units," AAS/AIAA Spaceflight Mechanics Meeting, 2014.

## What this project adds

1. **Identifiability first.** One beam with no map gives byte-identical readings for a cliff and a bias fault. No detector, however good, can separate them. Every later result is about which added information breaks that tie, and by how much.
2. **The cause as the output, with abstention.** Three states (Terrain / SensorFault / Unresolved) with revisiting, compared against the HAKUTO-R latch rule. When independent checks disagree, the system abstains instead of guessing.
3. **Map error bounds stress-tested.** It shows how a map-only check fails when the map's stated error is wrong, and that cross-checking against a second beam turns those wrong calls into abstentions.
4. **Handling the range while it is in question or rejected.**
   - A cliff and an offset fault move the reading by the same constant. So while the call is open, the jump is taken off once and the beam keeps aiding height and speed. Only the height above the ground stays in question.
   - A frozen beam is dropped, and beam 2 takes over once beam 1 is called broken. A beam that keeps jumping runs out of the filter's gate on its own.
   - Flying on the IMU guess uses the low edge of its spread (3σ). An engine cut can't be undone, so it waits until every height guess agrees. Contact ends the descent if they never do.
   - This makes the unavoidable wrong call (map alone with an unmapped cliff) land safely. E10 shows the only case still tied to IMU calibration: one beam that froze, with nothing else left.
5. **Closed loop.** Every call is scored on touchdown speed, not just on whether the classification was right.
