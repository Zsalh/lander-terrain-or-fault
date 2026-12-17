# Lunar Descent

Both six-degree-of-freedom flights share a clock. On the left, the latch controller discards the altimeter after the first confirmed jump. On the right, the adaptive controller compares the map and the forward beam. Unreal runs the C++ flight loop directly. The terrain and imagery ship with the project.

![Atlas Crater approach with telemetry and landing map](../docs/atlas.png)

## Start on Windows

Install Unreal Engine 5.8 and Visual Studio 2022 with the C++ game development tools and a Windows SDK. Double-click **Play.cmd**. The launcher builds the editor module and starts the game in a window. The first launch may take longer while Unreal compiles shaders. The project generates the scene when play begins, so the editor map itself is empty.

The launcher checks the registry and typical installation folders. Set `UE_ROOT` to the folder containing `Engine` or supply it explicitly. From this folder in PowerShell you can run

```powershell
.\Play.ps1 -Engine "$env:ProgramFiles\Epic Games\UE_5.8"
.\Play.ps1 -NoBuild -Scenario 3 -Seed 1001 -Time 4 -View 1 -Fly
```

Close any running instance before rebuilding. The command-line scenario numbers are zero-based in the order shown in the game. Views 0, 1 and 2 select chase, profile and overhead. Omit `-Fly` to start paused.

## Fly Atlas Crater

The default flight starts paused, looking at the adaptive vehicle. Press **Space** to start.
Use the wheel to zoom and **A/D** to orbit. Press **V** to compare flights without restarting.
Press **C** for the profile with geometric rays, then **C** again for the overhead view.
Press **H** to hide the instruments. The timeline runs across the top of the lower toolbar.
Click the scenario name at the top left to change runs. Brackets identify keyboard shortcuts.

### Reading the landing map

The north-up map at the upper right shows the horizontal position of the pad-plane center
in white and the guidance target in amber. The solid line traces the flight up to the
displayed time. The dashed line connects the current position to the target. The range is
horizontal distance, independent of altitude. The scale bar gives the spacing of the square grid.

The map zooms as altitude above the target decreases. The Atlas overview combines shaded
relief and 10 m contours from the simulation grid with LROC imagery. The close view shows
1 m contours and the simulated crater inset. Synthetic scenarios show the flat surface or
cliff used in those flights. These displays use truth data for analysis and provide no
measurements to either controller. In comparison mode each map follows its own vehicle.

![Flight instruments and landing map near touchdown](../docs/atlas_approach.png)

**T** restarts Atlas with the terrain correction toggled. `./Play.ps1 -RawMap` starts with it off.
Compare the estimate and actual pad clearance during the first 10 seconds. The uncorrected filter
can mistake the slope for a sensor fault. The corrected filter accounts for mapped elevation at each
estimated beam footprint. See [source, coordinates, model assumptions and measurements](../data/README.md).

![Atlas comparison at contact](../docs/atlas_contact.png)

## Inspect the altitude traces

Press **1** to compare the two controllers over the cliff. Press **]** to pause at each
successive event. In the Windows seed 1 run, the latch rejects the primary beam at
4.60 s. The adaptive controller confirms a jump at 4.70 s and accepts terrain at
4.90 s. The two flights draw different noise samples. The graph shows each flight's
own times and evidence.

![Cliff decision traces](../docs/altitude_cliff.png)

Both plots use the same axes. White shows true clearance. Amber shows the primary
beam and green shows the forward beam when present. These are noisy ranges projected
vertically using attitude. A tilted beam can cross the rim before the pads do.
Press **L** to see the original slant ranges, particularly useful for a frozen sensor.
The dashed blue trace is the Kalman height after the onboard update, expressed above
the controller's accepted ground reference with any mapped elevation beneath the vehicle
removed. Guidance can use a different clearance while the diagnosis remains uncertain.

Vertical markers show the first confirmed jump, changes of decision, a frozen beam
being disabled and engine cutoff. The explanation uses evidence recorded at that event.
The residual follows the inspected sample. It is the primary height input, including
any mapped elevation at the beam footprint, minus the filter prediction before the update.
The jump detector checks consecutive departures from its residual baseline.
Cutoff is a separate decision based on consecutive low clearance estimates.

Click either plot to pause both flights at the selected time. While paused, move the
pointer along a trace to inspect 10 Hz samples without moving the spacecraft. **T+**
marks the live sample and **At** marks a preview. **V** opens the adaptive view with
a clickable decision history. The plots stop at contact and hold the final instrument
values. **H**, recording and cinematic mode all hide the live plots.

## Try the cliff

From the paused opening view press **1**, **C**, **J**, then **Space**. The forward beam crosses the edge before the primary beam. The dots on the profile view mark the spacecraft at long range. The colored rays end at the true geometric intersections, while the range readouts include sensor noise and any planted fault. A tilted beam can see the lower surface before the footpads pass the edge.

Press **C** twice to return to chase, then **F** to jump to 43 seconds. Watch the difference between true height above ground (AGL) and the estimate each controller uses. The latch rule can report a negative estimate after it cuts thrust. Playback continues for five seconds after the last contact. The result banner uses the scored vertical speed, time and horizontal miss at the exact physics step of contact.

![Full descent and cutoff clearance for the 40 m cliff](../docs/altitude_contact.png)

| Input | Action |
|---|---|
| Space, R | Play or pause, return to handoff |
| 1 through 5 | Cliff, positive bias, frozen range, unmapped cliff, nominal |
| 6, T | Atlas Crater, toggle mapped relief correction and restart Atlas |
| V | Switch between adaptive and comparison cameras |
| M | Show or hide the landing map in either view |
| G | Show or hide the live altitude plots |
| X | Switch between the full descent so far and the last six seconds |
| L | Switch sensor traces between projected heights and raw slant ranges |
| [ or ] | Pause at the previous or next event across the visible flights, including contact |
| Click a plot | Pause at a sample or nearby event |
| N | Run the same case with the next seed |
| Tab | Cycle 1×, 2×, 4× and 0.25× |
| Left or right arrow | Seek by two seconds |
| Period | Pause and advance one 0.1 s onboard interval |
| J, F | Seek to 3.5 s or 43 s |
| C, A or D | Cycle cameras, orbit left or right |
| B, H | Toggle beam graphics and ranges, toggle the HUD |
| Click or drag the timeline | Pause and seek. Amber ticks show first alerts and red ticks show engine cutoff. |

## Capture and verification

```powershell
.\Play.ps1 -Smoke
.\Play.ps1 -Cinematic
.\Play.ps1 -Record -Scenario 5
.\Play.ps1 -Record
.\Play.ps1 -Comparison
```

The default smoke run checks the outer and inset triangle centroids against the C++ height function, verifies that dust appears and clears, and captures stills in `Saved/Screenshots/WindowsEditor`. Use `-Smoke -Scenario 0` for the synthetic cliff. Seed 1 also checks forward and backward event navigation and captures the six-second raw range plot.

Recording requires FFmpeg with libx264 on PATH. The render clock is independent of the interactive frame rate. Each mode replaces its own output and numbered frames under `Saved`. Allow about 3 GB of scratch space per recording.

The square comparison uses Python 3 with NumPy and Pillow (`python -m pip install numpy pillow`). It renders the seed 1 cliff crossing at 1440 × 1440 and 30 fps. [Comparison.py](Comparison.py) draws each graph from the onboard samples captured alongside the Unreal frames. The clock shows playback speed. The charts zoom in on the jump and final approach, and stop at each vehicle’s first contact. Captions and an instrumental track are included in `Saved/LunarComparison.mp4`.

The other recording modes are silent and run at 1440 × 810 and 60 fps.

- `-Cinematic` renders `Saved/AtlasApproach.mp4`, 18 seconds without instruments. It shows the adaptive vehicle at flight times 0–4 s, 23–27 s and 46–56 s. Each shot plays in real time.
- `-Record -Scenario 5` renders `Saved/AtlasDescent.mp4`, a captioned 35-second controller comparison. The middle 36 simulated seconds play at 6×. Plain `-Record` renders the synthetic cliff to `Saved/LunarDescent.mp4`.

![Engine-driven dust on final approach](../docs/atlas_dust.png)

## What the pictures mean

- [FlightSession](../src/experiments/flight.cpp) advances an onboard cycle at 10 Hz with ten 100 Hz physics substeps. The study uses the same class. Unreal interpolates position and attitude, holding sensor samples and decisions until the next cycle. Seeking backward reuses computed samples. Changing the scenario or seed creates fresh sessions.
- The comparison uses the E13 configurations. Adding beam 2 consumes extra noise draws. The same seed reproduces a case within a build, but the lanes do not have identical measurement noise. C++ standard library random distributions can also differ across MSVC and GCC.
- The state badge reports the onboard decision. The residual is the primary beam's apparent height minus predicted height. When the controller brackets altitude, the lower and upper estimates replace the residual in the readout. A safe touchdown requires vertical speed at most 3 m/s, horizontal speed at most 1 m/s and tilt at most 10 degrees.
- In the five synthetic scenarios, the C++ flat or stepped surface determines ray intersections and contact at the footpad reference point. The cliff is 40 m high at x = 150 m and the target is at x = 505 m. Distant hills and rocks are decorative in these cases. The latch rule is a simplified baseline inspired by HAKUTO-R.
- When a vehicle makes contact the HUD shows zero true clearance and holds the last 10 Hz onboard estimate. The comparison uses the last estimate available at contact, up to 0.1 s old.
- [Atlas imagery and terrain](../data/README.md) combine a 4096 × 4096 LROC crop with the SLDEM2015 surface. Synthetic craters in the landing inset affect both ray and pad intersections. Rock clusters and fine texturing are visual only. The first pad center to reach the mesh ends the scored flight.
- [Contact replay](../src/truth/contact.cpp) starts from the final pose, velocity, mass and body rates. A fixed 480 Hz model applies lunar gravity, four spring-damper loads, finite strut travel and hull contact with friction. The struts have different assumed failure strokes to represent uneven collapse. Loose hardware, antenna flex and impact dust are visual approximations. The replay illustrates a possible structural response and does not predict damage or change the touchdown score.
- [Ejecta](Source/Descent/Ejecta.cpp) uses the last 1.25 s of logged poses and commands. The plume axis intersects the same terrain as the altimeter. Optical density increases with thrust and proximity. Dust fans travel on low ballistic arcs under 1.62 m/s² gravity. This visual approximation adds no forces or sensor obscuration.
- [Vehicle rendering](Source/Descent/VehicleView.cpp) uses cubic position interpolation with velocity and spherical Bézier attitude interpolation with body rates. The display recasts beam graphics at the interpolated pose while sensor readouts retain their 10 Hz cadence. Camera motion and dust follow simulation time through pause and rewind. Wheel zoom and orbit controls ease in real time.
- The included Unreal materials were built with [Materials.py](Materials.py) via the editor Python commandlet. The surface materials use [LROC imagery](../data/README.md#orbital-photography).
