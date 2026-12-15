# Appendix — Code documentation

[Back to the lab report](README.md)

## Controllers

| C source | Use in the experiments |
| --- | --- |
| [epuck_braitenberg](webots/controllers/epuck_braitenberg/epuck_braitenberg.c) | Starting point for obstacle avoidance |
| [epuck_braitenberg_follow_wall](webots/controllers/epuck_braitenberg_follow_wall/epuck_braitenberg_follow_wall.c) | Straight-wall trials and final right-wall matrix |
| [epuck_braitenberg_and_light](webots/controllers/epuck_braitenberg_and_light/epuck_braitenberg_and_light.c) | First test of light attraction |
| [epuck_wall_and_light](webots/controllers/epuck_wall_and_light/epuck_wall_and_light.c) | Wall following in the [two-lamp world](webots/worlds/wall_and_light.wbt) |
| [epuck_collective_follow](webots/controllers/epuck_collective_follow/epuck_collective_follow.c) | Local heading exchange and spacing control for pairs and groups |

## Wall following

### Running the trials

With `WEBOTS_HOME` set to the Webots installation, build from the repository root.

```bash
make -C webots/controllers/epuck_braitenberg_follow_wall
```

Open the [square](webots/worlds/wall_follow_final.wbt) or [stepped arena](webots/worlds/wall_follow_stepped.wbt) in Webots and press **Run**. The square starts beside the wall. The stepped arena starts at the centre facing +X. To repeat another row below, reset the world and set the e-puck’s `translation` to `X Y 0` and `rotation` to `0 0 1 angle`, converting the angle to radians.

We used a 16 ms physics step and recorded one row per controller cycle (64 ms). The [logger](webots/controllers/epuck_braitenberg_follow_wall/support/wall_follow_log.c) saves the requested wheel speeds **before** clipping to ±6.28 rad/s. The `--log` argument sets the CSV path. A repeat run gets a numbered suffix.

### Acquisition and laps

| Run | Start X, Y (m) | Start yaw (°) | Window (s) | First within 7 cm (s) | Complete laps | Min. estimated body clearance (mm) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| [Square, parallel](webots/data/wall_follow/acquisition/square-near.csv) | −0.312, −0.44 | 0 | 300 | 0.06 | 3 | 12.65 |
| [Square, too close](webots/data/wall_follow/acquisition/square-close.csv) | −0.312, −0.45 | 0 | 300 | 0.06 | 3 | 12.64 |
| [Square, too far](webots/data/wall_follow/acquisition/square-far.csv) | −0.312, −0.43 | 0 | 300 | 0.06 | 3 | 12.63 |
| [Square, centre](webots/data/wall_follow/acquisition/square-centre.csv) | 0, 0 | 0 | 370 | 10.94 | 3 | 12.46 |
| [Stepped, east](webots/data/wall_follow/acquisition/stepped-east.csv) | 0, 0 | 0 | 610 | 18.30 | 3 | 1.03 |
| [Stepped, north](webots/data/wall_follow/acquisition/stepped-north.csv) | 0, 0 | 90 | 610 | 18.82 | 3 | ≈0 |
| [Stepped, west](webots/data/wall_follow/acquisition/stepped-west.csv) | 0, 0 | 180 | 610 | 18.30 | 3 | 2.61 |
| [Stepped, south](webots/data/wall_follow/acquisition/stepped-south.csv) | 0, 0 | −90 | 610 | 8.38 | 4 | 0.21 |
| [Stepped, diagonal](webots/data/wall_follow/acquisition/stepped-diagonal.csv) | 0.20, −0.18 | 40.1 | 610 | 13.38 | 3 | ≈0 |

We timed the first approach using the robot centre. The three near-wall starts already met the 7 cm criterion at the first sample. To check whether the robot then followed the whole boundary, we counted laps between successive forward crossings of a fixed line.

- **Square.** We used X = −0.10 m on the bottom straight (Y < −0.35 m).
- **Stepped arena.** We used Y = 0 at X > 0.64 m. A lap also had to pass all ten wall segments. For each segment we looked for a sample within 10 cm of its midpoint along the wall and 3–10 cm inward from it.

For clearance we subtracted the 37 mm body radius from the shortest distance to a wall box. The two estimates marked ≈0 were −0.07 mm (north) and −0.04 mm (diagonal). We cannot tell from these poses alone whether the robot touched the wall.

We repeated the [square centre start](webots/data/wall_follow/acquisition/square-centre.csv) with [`supervisor FALSE`](webots/data/wall_follow/acquisition/square-no-supervisor.csv). The pose columns became `nan`. The logged sensor readings and wheel commands matched sample for sample.

### How the matrix changed

The [straight-wall trials](webots/data/wall_follow/) and the final controller share the same C file. The [trial arguments](webots/controllers/epuck_braitenberg_follow_wall/support/wall_follow_trial.c) select the weights used in the main loop.

| Arguments before `--log` | What the robot does |
| --- | --- |
| `--calibrate` | Averages 16 stationary `ps2` readings and uses the result as its distance target. |
| `--target 159.72` | Uses the same target even when started too close or too far away. |
| `--target 159.72 --heading-trial -0.01` | [Calibrates the diagonal sensors](webots/controllers/epuck_braitenberg_follow_wall/support/wall_follow_calibration.c) at 0° and ±5°, then starts 1 cm closer to the wall. This setup uses Supervisor. Change the offset to `0.01` for the far start. |
| None | Uses the final matrix from Section 2.4, with 66 subtracted from each reading. |

The first [corner matrix](webots/data/wall_follow/final/) still used the straight-wall targets. Its left-wheel bias was `2 + 0.003925 × 159.72 + 0.017562 × 16.13 + 0.018 × 132`. The last term compensates for two front sensors reading 66 each. The right wheel used the opposite corrections.

This explains the circle in the [centre-start replay](webots/data/wall_follow/acquisition/previous-centre.csv). With all readings at 66, the front terms cancel, but the side and diagonal terms still give about 2.65 and 1.35 rad/s. With a wheel separation of 52 mm and no slip, the turning radius is

$$
R = \frac{52}{2} \left|\frac{2.65+1.35}{1.35-2.65}\right| = 80\ \mathrm{mm}.
$$

The 19 cm in Section 2.4 is the farthest the robot got from its starting point. The radius above is measured from the centre of the turn.

Once we used the same reference on every sensor, we still had to tune the right turn around a projecting corner. As `ps1` loses sight of the wall, `ps2` and `ps3` pull the robot back towards it. At [0.0030](webots/data/wall_follow/tuning/sharp-side-0.0030.csv) on `ps2` the robot sometimes left the perimeter. At [0.0045](webots/data/wall_follow/tuning/sharp-side-0.0045.csv) it ran very close to the wall after turning. We kept 0.0037 for the lap tests.

### Checking one setting at a time

For the stepped tests, we reset the robot to the centre facing east and logged 610 s for each run. Each row changes one setting relative to the first run.

| Setting changed | Full laps | Samples above the wheel limit | Minimum estimated clearance |
| --- | ---: | ---: | ---: |
| [Reference replay](webots/data/wall_follow/comparisons/stepped-base.csv) | 3 | 35 | 1.0 mm |
| [Right diagonal magnitude 0.017562 instead of 0.025](webots/data/wall_follow/comparisons/stepped-diagonal.csv) | 2 | 510 | ≈0 mm |
| [Both `ps6` weights set to zero](webots/data/wall_follow/comparisons/stepped-no-ps6.csv) | 3 | 33 | 0.5 mm |
| [Dark matte walls](webots/data/wall_follow/comparisons/stepped-dark.csv) | 0 | 107 | ≈0 mm |

We counted a sample as above the limit when either wheel request exceeded 6.28 rad/s in magnitude, before clipping. There were 9,531 samples in each stepped log. Removing `ps6` cost us only half a millimetre of estimated clearance on this start. We would need more starts to tell whether this effect is consistent.

To repeat the gain tests, change the magnitudes of the `ps1` and `ps3` rows or zero the `ps6` row in a copy of the controller, preserving all other settings. For the material run, replace each wall's brushed-aluminium appearance with `PBRAppearance { baseColor 0.05 0.05 0.05 roughness 1 metalness 0 }`, keeping the wall boxes and weights unchanged. This changes the simulated finish as a whole.

For the baseline test we reset the square robot to the centre facing +X and ran both controllers for 40 s. We compared the first 120 samples (through 7.68 s), while both paths were still in open space.

| Common sensor baseline | Mean left command (rad/s) | Mean right command (rad/s) | Lateral position at 7.68 s | First within 7 cm of a wall |
| --- | ---: | ---: | ---: | ---: |
| [66](webots/data/wall_follow/comparisons/square-base.csv) | 1.975 | 2.025 | +1.68 cm | 10.94 s |
| [67](webots/data/wall_follow/comparisons/square-baseline67.csv) | 1.997 | 2.003 | −0.13 cm | 10.88 s |

With 67 the robot drifted less, but reached the wall just one sample earlier. We only tested 67 for 40 s, so all lap counts refer to 66.

### Additional plots

#### Heading correction on the first straight

<p align="center">
  <img src="img/wall_follow_heading_straight_section.svg" alt="The distance-only trials repeatedly overshoot the ps2 setpoint, while the heading-corrected trials settle near it" width="650">
</p>

*Figure A1. We started 1 cm too close and 1 cm too far from the wall. We calculated the RMS of `ps2 − 159.72` over 5–15 s, leaving out the initial correction and the first corner.*

#### Clearance through a stepped-arena corner

<p align="center">
  <img src="img/wall_follow_corner_clearance.svg" alt="Estimated body clearance drops from about 23 mm to near zero at 368.576 seconds before recovering to about 21 mm" width="650">
</p>

*Figure A2. On the [north start](webots/data/wall_follow/acquisition/stepped-north.csv), the smallest gap occurred as the robot rounded the lower step at 368.6 s. By 376 s it had recovered about 21 mm of clearance.*

#### First corner experiment

<p align="center">
  <img src="img/wall_follow_trajectory.svg" alt="Square arena and close-up comparing the heading-only trace with the first corner-capable matrix" width="530">
</p>

*Figure A3. First corner-capable controller from the close start. The heading-only trace ends after 20 s. The blue trace covers the first 90 s.*

| Front weight magnitude | Centre-to-front-wall distance when heading first reached 15° | Peak absolute requested wheel speed over the run | Peak sum of front readings from 15 to 23 s |
| ---: | ---: | ---: | ---: |
| [0.004](webots/data/wall_follow/tuning/front-0.004.csv) | 5.0 cm | 10.1 rad/s | 480 raw units |
| [0.018](webots/data/wall_follow/tuning/front-0.018.csv) | 6.1 cm | 6.2 rad/s | 253 raw units |

The distance is `0.50 − x_m` at the first sample where `yaw` reaches 15°. The speed column uses the larger absolute request from either wheel before motor clipping.

#### Regenerating the figures

Run these commands from the repository root.

```bash
python3 plot_wall_trajectory.py
python3 plot_wall_acquisition.py
python3 plot_wall_clearance.py
python3 plot_wall_follow.py --split-offsets --duration 15 \
  webots/data/wall_follow/too-close.csv \
  webots/data/wall_follow/too-far.csv \
  webots/data/wall_follow/too-close-heading.csv \
  webots/data/wall_follow/too-far-heading.csv \
  -o img/wall_follow_heading_straight_section.svg
```

## Collective following

```bash
make -C webots/controllers/epuck_collective_follow
```

Open the [offset pair](webots/worlds/collective_follow_omni_pair.wbt) or [Mixed A](webots/worlds/collective_follow_omni.wbt) to run the final controller. Each e-puck carries a lamp and compass in its turret. We recorded the [pose logs](webots/data/collective_follow/) with a separate Supervisor. The linked worlds run the robots without that recorder.

For the first light tests we offset one robot by 20 cm forwards and 4.5 cm sideways. Compare the [lamps-off](webots/data/collective_follow/omni_offset_off.csv) and [lamps-on](webots/data/collective_follow/omni_offset_on.csv) runs. We also started two robots [face to face](webots/data/collective_follow/omni_face_on.csv), 28 cm apart, to see whether they could pass each other.

### Short-range repulsion trials

We tried four ways of adding repulsion from all eight proximity sensors. The offset pair followed for about 22.6 s in each case, so that start told us little about which rule to keep. The face-to-face start exposed the problem.

| Rule | Mixed A, pair-seconds below 8 cm | Face-to-face separation after 24 s |
| --- | ---: | ---: |
| Light and passing rule | 36.7 | 55.8 cm |
| Repulsion and braking | 20.9 | 7.4 cm |
| Earlier braking with reverse | 17.3 | 7.4 cm |
| Repulsion only outside a pass with at least 65 mm ahead | 47.5 | 7.4 cm |
| Steering only with at least 110 mm ahead | 33.5 | 7.4 cm |

Earlier braking gave the lowest total in Mixed A, yet the two robots ended the head-on trial about one chassis diameter apart. We kept the original passing rule. The four variants are archived under `omni_repulsion_*`.

### Heading alignment

Every 64 ms, each robot broadcasts one `double`, its compass heading. In [`read_neighbors()`](webots/controllers/epuck_collective_follow/epuck_collective_follow.c), the controller reads every packet in the queue. The [Webots receiver](https://cyberbotics.com/doc/reference/receiver) supplies the direction and signal strength. No packet contains an ID or a position.

For a neighbour with heading $\theta_j$, we use the difference $e_j=\theta_j-\theta$. The controller averages the sine and cosine separately. This handles the wrap at ±180° correctly. For example, headings of 179° and −179° are only 2° apart.

- **Steering.** $H=\operatorname{mean}_j(\sin e_j)$ is positive for a net turn to the left.
- **Speed.** $A=(1+\operatorname{mean}_j(\cos e_j))/2$ limits the mean wheel command to $0.35+2.2A$ rad/s before spacing corrections. A single neighbour facing the opposite way gives a cap of 0.35 rad/s. A parallel neighbour gives 2.55 rad/s.

For signal strength $S_j$, the estimated distance in metres is $d_j=1/\sqrt{S_j}$. We project the spacing error

$$
g_j=d_j-0.16-4\max(0,0.12-d_j)
$$

onto the robot’s forward and left axes using the receiver direction. We average these components over the packets to get $P_x$ and $P_y$. For a single neighbour directly ahead at 20 cm, $5P_x$ adds 0.20 rad/s to the mean wheel command. At 10 cm it subtracts 0.70 rad/s. The controller limits the increase to 0.30 rad/s and reapplies the forward range limit.

The steering term is $0.25L+3.8H+7P_y$, where $L$ is the sum of the eight brightness readings after normalisation and weighting by the sine of each sensor angle. With no packets we use $0.9L$ alone. In both cases we add the front proximity correction, then subtract the turn from the left wheel and add it to the right.

A blocked path overrides these commands. If the forward range drops below 45 mm or both front proximity readings exceed 400, the robot turns right for 19 steps, then drives under range and proximity control for 29 steps (1.86 s).

#### Checking the 24 s trials

We used [measure_group_travel.py](webots/tools/measure_group_travel.py) to check the saved poses. For example, these files cover the three stages of Mixed A.

```bash
python3 webots/tools/measure_group_travel.py \
  webots/data/collective_follow/omni_cross_on.csv \
  webots/data/collective_follow/omni_heading_only_mixed_a.csv \
  webots/data/collective_follow/omni_alignment_mixed_a.csv
```

`Close s` is the longest stretch with a group span of at most 45 cm. For `Shared s`, every pair of headings must also agree within 20° and each robot must have moved at least 6 mm since eight samples earlier (0.512 s). Each pair below 8 cm contributes 0.064 pair-seconds per sample. Two close pairs for one second therefore count as two pair-seconds.

| Mixed A | Longest compact stretch (s) | Longest shared motion (s) | Pair-seconds below 8 cm |
| --- | ---: | ---: | ---: |
| Light and avoidance | 24.00 | 0 | 36.67 |
| With heading steering | 24.00 | 0 | 42.88 |
| With speed and spacing corrections | 24.00 | 20.10 | 11.46 |

All three groups stayed compact throughout the run. Only the last one travelled together. After fixing the gains, we tried three more layouts. The longest shared stretches were [20.86 s](webots/data/collective_follow/omni_validation_seed_71.csv), [18.75 s](webots/data/collective_follow/omni_validation_seed_83.csv) and [15.10 s](webots/data/collective_follow/omni_validation_seed_97.csv) for seeds 71, 83 and 97 respectively.

#### Supplementary pair results

We counted one robot as following another when the robot ahead was 9–17 cm away and within 20° of the follower’s forward axis. Their headings had to differ by less than 20° and both had to meet the same movement criterion as above.

| Five-robot start | Longest following pair, light only | Longest following pair, final controller |
| --- | ---: | ---: |
| Mixed A | 1.86 s | 20.74 s |
| Mixed B | <1 s | 18.56 s |
| Mixed C | <1 s | 20.10 s |
| Mixed D | <1 s | 4.48 s |

Mixed D shows why we kept this measure separate. All five moved together for 11.65 s, although no single pair stayed in line for more than 4.48 s.

### Long-run cohesion

The [360 s logs](webots/data/collective_follow/long_runs_360s/) contain 5,625 poses per robot sampled at 64 ms by a separate Supervisor. We reran the same seven initial layouts and verified that each run reproduced every sample in its [archived 180 s log](webots/data/collective_follow/long_runs/). To reproduce the last column, run the script above with `webots/data/collective_follow/long_runs_360s/*.csv` and read `Shared s`.

| Log | Trial world | Longest uninterrupted moving-together interval |
| --- | --- | ---: |
| `mixed_a.csv` | [Mixed A](webots/worlds/collective_follow_omni.wbt) | 70.8 s |
| `mixed_d.csv` | [Mixed D](webots/worlds/collective_follow_omni_mixed_d.wbt) | 59.3 s |
| `seed_83.csv` | [Seed 83](webots/worlds/collective_follow_omni_seed83.wbt) | 71.9 s |
| `wide_inward.csv` | [Wide inward](webots/worlds/collective_follow_omni_wide_inward.wbt) | 66.6 s |
| `wide_mixed.csv` | [Wide mixed headings](webots/worlds/collective_follow_omni_wide_mixed.wbt) | 71.7 s |
| `wide_mixed_outward.csv` | [Same positions, outward headings](webots/worlds/collective_follow_omni_wide_mixed_outward.wbt) | 29.7 s |
| `wide_diverging.csv` | [Widest outward start](webots/worlds/collective_follow_omni_wide_diverging.wbt) | 0 s |

For the percentages in Section 5.5 we started counting at the first sample of a compact stretch lasting at least 2 s. We divided the number of shared-motion samples from then on by the total number of samples remaining, including that first sample. A brief turn can break a continuous stretch without reducing the percentage much. In the matched outward run, the first sustained meeting was at 296.256 s. Over the remaining 63.744 s, the group stayed within 45 cm throughout and met the movement and alignment criteria for 66% of that time.
