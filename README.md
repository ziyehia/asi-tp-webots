# Lab 1 — Braitenberg Vehicles

The experiments use the Webots e-puck v2. The wall-following and light-attraction trials use the standard robot. For collective motion, we added a lamp and compass to each robot’s turret. [Appendix — Controllers, trial setups and data](CODE_DOCUMENTATION.md)

## 2. Matrix-based wall following

We chose to follow the wall on the robot’s right. This gives the controller a consistent response when it approaches a wall head-on. Both front sensors steer it left, bringing the wall onto its right for the side sensors to track.

### 2.1 Control law and distance correction

The wall-following controller maps the eight raw proximity readings $\mathbf{s} = [ps_0, \dots, ps_7]^\top$ directly to left and right wheel velocities $\mathbf{v} = [v_L, v_R]^\top$ (in rad/s) through a fixed affine law. The controller applies this same sum at each step.

$$
\mathbf{v} = \mathbf{v}_0 + W^\top (\mathbf{s} - \mathbf{s}_0) = W^\top \mathbf{s} + \mathbf{b}, \qquad \mathbf{b} = \mathbf{v}_0 - W^\top \mathbf{s}_0,
$$

where $W \in \mathbb{R}^{8 \times 2}$ is the weight matrix, $\mathbf{v}_0 = [2, 2]^\top\,\text{rad/s}$ is the cruise speed, and $\mathbf{s}_0$ is a constant sensor reference folded into the bias $\mathbf{b}$. The controller clips wheel requests to $\pm 6.28\,\text{rad/s}$ before sending them to the motors. On the e-puck, the sensor directions are measured here relative to the forward axis. `ps0` and `ps7` sit near the front ($\pm 17^\circ$), `ps1` and `ps6` sit front-diagonal ($\pm 45^\circ$), `ps2` faces straight right ($-90^\circ$), and `ps3` faces rear-right (about $-150^\circ$).

To establish a wall-distance reference, we placed the e-puck parallel to the right-hand wall with its centre 6 cm from the wall (about 2.3 cm of body clearance for a 3.7 cm chassis radius). Averaging 16 stationary samples of `ps2` gave **159.72 raw units**. Because a higher `ps2` reading means the robot is closer to the wall, we gave `ps2` a negative weight on the left wheel and an equal positive weight on the right wheel, turning left while keeping the mean requested wheel speed at 2 rad/s before clipping.

We started from an empirical weight of 320 in the Webots Braitenberg example's scaling (`speed_unit = 0.00628`, `range = 512`), which converts to $320 \times 0.00628 / 512 \approx \mathbf{0.0039}\,\text{rad/s}$ per raw unit. At this scale, a 100-unit error shifts each wheel by 0.39 rad/s (~20% of the cruise speed). We tested this controller from three parallel starts at 5, 6 and 7 cm from the wall.

Starting at 6 cm produced a straight path, but starting 1 cm closer or farther caused sustained oscillations across the target distance. With `ps2` alone, the controller keeps correcting the distance even when the robot is already heading back toward the setpoint.

### 2.2 Adding heading damping

To estimate heading relative to the wall, we used the right-side diagonal difference `ps1 − ps3`. The two sensors sit at different angles and distances from the wall, so their readings differed even at the parallel pose. Averaging 16 stationary samples gave **16.13** at $0^\circ$, **39.35** at $5^\circ$ toward the wall, and **−0.51** at $5^\circ$ away. At the calibration distance, a larger difference called for a left turn, so `ps1` took the same signs as `ps2` and `ps3` took the opposite signs.

We chose a change of 0.70 rad/s per wheel across the two tilted poses so that the heading term would act on roughly the same scale as the distance term. Dividing by the measured 39.86-unit span gave a gain of 0.0176. Relative to the parallel reading, the correction magnitudes were about 0.41 rad/s per wheel for the toward-wall pose and 0.29 rad/s for the away pose. At forward speed $v$ and a small heading error $\theta$ measured positive away from the wall, the distance changes at $v\sin\theta \approx v\theta$. The diagonal difference therefore gives an indirect signal for damping the distance oscillations.

| Parallel starting position | Distance only | With heading correction |
| --- | ---: | ---: |
| 1 cm too close (5 cm) | 68.9 | 6.6 |
| 1 cm too far (7 cm) | 54.0 | 6.6 |

*RMS error in `ps2` (raw units) over 5–15 s, after the initial adjustment and before the first corner. RMS includes both sustained offset and fluctuations.*

Adding the heading term cut RMS error by ~90%, replacing repeated overshoots with small steady fluctuations ([Appendix Figure A1](CODE_DOCUMENTATION.md#heading-correction-on-the-first-straight)).

### 2.3 Handling a wall ahead

Along a clear straight, the two front sensors `ps0` and `ps7` averaged ~67 raw units, rising above 180 at the first corner. Both were given weights to steer left. An initial test with a gain of 0.010 and no background subtraction caused the robot to circle continuously because the ~67-unit ambient reading acted as a permanent obstacle. We subtracted a baseline of 66 from both sensors via the bias $\mathbf{b}$ so the front contribution stayed near zero on open straights.

With the baseline subtracted, we compared front gains of 0.004 and 0.018 from the same 5 cm start. With 0.018 the robot reached a $15^\circ$ turn with its centre 6.1 cm from the front wall. With 0.004 it reached that angle at 5.0 cm. Turning sooner kept the front readings lower and brought the peak wheel request down from 10.1 to 6.2 rad/s, just below the controller’s 6.28 rad/s cap. [Appendix Figure A3](CODE_DOCUMENTATION.md#first-corner-experiment)

### 2.4 Reaching the wall from the centre

Testing from the centre of the square exposed a flaw in the bias. Referencing `ps2` to 159.72 made open-space readings (~67) look "too far from the wall," commanding ~2.65 and 1.35 rad/s and trapping the robot in a tight rightward orbit with a nominal turning radius of 8 cm. In 70 s it stayed within 19 cm of the starting point. [Calculation and logs.](CODE_DOCUMENTATION.md#how-the-matrix-changed)

We redesigned the matrix around a single **66-unit baseline** on all eight sensors so that open space yields nearly equal 2 rad/s wheel commands. Because the actual open-space mean was closer to 67, the mean commands in the centre-start run were 1.975 and 2.025 rad/s, consistent with the slight curve on the way to the perimeter.

We reversed the sign of `ps2` so it steers toward a wall on the right. The front-right contribution from `ps1` can oppose the attraction from `ps2` and `ps3` along a straight wall. At an outer corner the `ps1` reading can drop first, allowing the other two sensors to steer the robot around the turn.

We kept the front gain close to its tested corner value (0.017) and tried 0.025 for the right diagonal pair. The small `ps6` term (0.008) was intended to steer away from walls on the front-left. At the 6 cm parallel pose the diagonal pair contributes $0.025 \times 16.13 \approx 0.40$ rad/s per wheel. The centered `ps2` reading is about 94, so a side gain around $0.40 / 94 \approx 0.0043$ would balance those contributions.

In the stepped arena, 0.0045 pulled the robot very close after right turns, while 0.0030 let it cut across the room. We kept the intermediate value of 0.0037. With this matrix, the straight-wall RMS errors were 6.1 and 5.5 raw units for the 5 cm and 7 cm starts. [Matrix changes and tuning logs](CODE_DOCUMENTATION.md#how-the-matrix-changed)

| Centered input ($s_i - 66$) | Left wheel | Right wheel |
| --- | ---: | ---: |
| `ps0`, `ps7` (each) | −0.017 | +0.017 |
| `ps1` | −0.025 | +0.025 |
| `ps2` | +0.0037 | −0.0037 |
| `ps3` | +0.025 | −0.025 |
| `ps6` | +0.008 | −0.008 |
| `ps4`, `ps5` | 0 | 0 |

*Weights in rad/s per raw unit above the 66-unit open-space baseline, with $\mathbf{v}_0 = [2, 2]^\top\,\text{rad/s}$.*

In matched east-start runs, lowering the diagonal gain to 0.0176 reduced the count from three laps to two and increased wheel clipping. Removing `ps6` still gave three laps. A baseline of 67 made the initial square path straighter in a 40 s test. The perimeter validation used 66 throughout. [Matched comparisons and logs.](CODE_DOCUMENTATION.md#checking-one-setting-at-a-time)

### 2.5 Perimeter validation and limitations

The ten-segment arena added three right turns to the left turns tested in the square. We timed the approach until the centre came within 7 cm of a wall. From the square centre this took **10.9 s**. All four square runs completed three laps, with at least 12 mm of estimated clearance.

Across five stepped starts the approach took **8.4–18.8 s**. In 610 s each run completed **three to four laps** covering all ten segments. Two runs reached an estimated body clearance near zero at outer corners. The logged poses cannot resolve whether contact occurred. In the square centre trial, disabling Supervisor reproduced the logged sensor readings and wheel commands. [Lap criteria and run logs](CODE_DOCUMENTATION.md#acquisition-and-laps) · [Corner clearance in Figure A2](CODE_DOCUMENTATION.md#clearance-through-a-stepped-arena-corner)

<p align="center">
  <img src="img/wall_follow_acquisition.svg" alt="Old and new centre-start tracks in the square, and the new track around all ten wall segments of the stepped arena" width="550">
</p>

*Figure 1. Square-arena comparison from the same centre pose (old vs. new matrix) and full stepped-arena traversal including the lower-left pocket.*

In the submission video `demonstration_follow_wall.webm`, the robot starts near the centre, reaches the perimeter and follows it through the stepped corners.

The square and stepped validation runs used brushed aluminium. With the final matrix and the same east-facing start, a run with dark matte walls reached a wall but completed zero laps in 610 s. This result applies to the two simulated finishes tested. [Wall-finish comparison.](CODE_DOCUMENTATION.md#checking-one-setting-at-a-time)

[Controller, trial setup and raw results](CODE_DOCUMENTATION.md#wall-following)

## 3. Speed and obstacle avoidance

The hidden parameter is **the sensor-and-controller update period** $T$. In Webots, `TIME_STEP = 64 ms` sets both the controller loop period and the proximity sensors' `samplingPeriod` (four `basicTimeStep = 16 ms` physics steps per update); shortening the loop alone without lowering the sensor sampling period would not reduce the reaction delay. If an obstacle becomes detectable just after a sample, the robot can travel almost $vT$ before the next update, where $v$ is its approach speed. Doubling $v$ while keeping the same distance between readings therefore requires halving $T$.

With both wheels turning at the same angular speed $\omega$, the e-puck travels at $v=r\omega$ under the no-slip assumption. With a wheel radius $r=0.020\,\mathrm{m}$ and $T=64\,\mathrm{ms}$, it travels **2.56 mm per update** at the 2 rad/s cruise setting and **8.04 mm** at the 6.28 rad/s command limit. These displacements describe how far the robot moves before it can react. Narrow passages and obstacles that enter the sensors' field of view late leave less room to use that reaction distance.

To account for the turn as well, consider a stationary wall approached head-on. Let $d$ be the gap from the robot's body to the wall when the wall first comes within sensor range. In the worst case, the robot travels $vT$ before the next reading. Suppose it then turns through 90° at constant wheel speeds, with room to turn to the side. The centre of the robot advances another $R$ toward the wall during the turn, where $R$ is the turning radius. For wheel separation $L$ and unequal linear wheel speeds $v_L$ and $v_R$ during the turn,

$$
R=\frac{L}{2}\left|\frac{v_R+v_L}{v_R-v_L}\right|.
$$

<p align="center">
  <img src="img/obstacle_avoidance_geometry.svg" alt="Top view of three robot positions. The initial body-to-wall gap d is split into travel vT before the next reading, advance R during the turn and remaining clearance." width="480">
</p>

*Figure 2. The blue line traces the robot’s centre. The dashed guides mark the edge closest to the wall at each stage. The remaining clearance is $d-vT-R$ (not to scale).*

With immediate motor response after the update and an approximately circular body, the robot clears the wall if $vT+R<d$. The approach speed must therefore satisfy $v<(d-R)/T$, with $d>R$. An in-place turn ($v_R=-v_L$) gives $R=0$. Scaling both wheel speeds during a turn by the same factor leaves $R$ unchanged. Finite wheel acceleration and gradual steering can use up more of the gap, so the estimate assumes an ideal turn.

For example, suppose the tightest approach leaves a 30 mm detection gap and the robot turns by stopping one wheel. With a wheel separation of 52 mm, this gives $R=26\,\mathrm{mm}$. At $T=64\,\mathrm{ms}$, the approach speed must be **below 6.25 cm/s**. The 2 rad/s cruise setting gives **4.0 cm/s**, which satisfies the bound in this example.

For the actual arena, choose a speed within the controller’s limit and below the smallest $(d-R)/T$ across the approaches the robot must handle. The 30 mm gap and the one-wheel turn are assumptions for the example. A numerical speed for the arena requires a conservative detection gap and a feasible turn.

## 4. Attraction to a light source

We first wrote a light-following prototype by adding a light term to the Webots example’s proximity controller. The eight ambient light sensors give lower readings as the light gets stronger, so we used `1 - reading / 4095`, clipped to [0, 1], to make brighter readings give a larger command. A sensor on the left sped up the right wheel, and a sensor on the right sped up the left wheel. This makes the robot turn toward the brighter side. [Our first light-following controller](webots/controllers/epuck_braitenberg_and_light/epuck_braitenberg_and_light.c)

We mirrored the weights across the robot and chose their magnitudes from the sensor positions. The side pair (`ls2` and `ls5`) gets **1.0** for a strong turn toward an off-centre lamp. The front diagonal pair (`ls1` and `ls6`) gets **0.75** to start correcting before the lamp is directly to the side. The rear pair (`ls3` and `ls4`) gets **0.5**, so light behind the robot has some influence, and the forward pair (`ls0` and `ls7`) gets **0.25** for gentler corrections when the robot is nearly aligned. These were starting values based on geometry. With a lamp ahead and to one side, the prototype turned about 9° toward it in the first half-second on either side.

In the combined controller, we kept the wall-following weights from Question 2. We expressed the light weights as a single signed list for the right wheel, in order from `ls0` to `ls7` **(−0.25, −0.75, −1.0, −0.5, +0.5, +1.0, +0.75, +0.25)**. The left wheel receives the opposite correction. Splitting the prototype’s gain of 1.5 into two opposing corrections of 0.75 preserves the light-induced speed difference and keeps the mean at 2 rad/s before clipping. The gain was enough to pull the robot away from the wall in the test below. Even with full brightness on one side, light alone changes each wheel command by at most $0.75(0.25+0.75+1.0+0.5)=1.875\,\mathrm{rad/s}$. At cruise speed, this correction alone stays within the controller’s 6.28 rad/s cap. [Combined controller](webots/controllers/epuck_wall_and_light/epuck_wall_and_light.c)

If a wall lies between the robot and a lamp, their steering corrections can oppose each other. For instance, if both front proximity readings `ps0` and `ps7` reach 150 raw units, their contribution per wheel is $2\times0.017(150-66)=2.856\,\mathrm{rad/s}$. That exceeds the maximum light correction, so the front-wall terms win unless the other proximity terms offset them. This comparison illustrates how a nearby wall can take priority and is based on the weights.

We compared two runs from the same pose near the right wall with a single lamp. With the lamp off, the robot followed the wall and stayed at least 23 cm from the lamp position. With the lamp on, it left the wall and passed within 5 mm of the lamp's centre after 12.2 s. The final world has two overhead `PointLight` sources with visible markers and no collision bodies. The robot passed within 2.4 mm of the first lamp's centre in the floor plane and was still approaching the second lamp, 35 cm away, when the 20 s run ended. [Two-lamp world](webots/worlds/wall_and_light.wbt)

The robot keeps moving after it reaches a lamp. Its steering depends on the light readings on both sides, so multiple lamps can reinforce or oppose each other depending on where the robot is facing.

The submission video `demonstration_follow_light.webm` shows the robot leaving the wall and passing near both lamps while continuing to move.

## 5. Collective motion

We wanted the e-pucks to stay near one another and travel in a common direction from mixed starting positions and headings. This leaves the formation free to change as the group moves. Every robot runs the same local controller, with no robot ID or assigned leader.

### 5.1 Measuring cohesion and alignment

The **heading** is the direction a robot faces, measured as an angle from a common compass reference. The **bearing** of a neighbour is the direction from the observing robot to that neighbour, measured relative to the observer’s forward axis. Two robots can face the same way while one is directly behind the other.

We measured **cohesion** when the two most distant robots were at most 45 cm apart, and **alignment** when every pair of headings differed by at most 20°. The group counted as **moving together** when both conditions held and each robot had moved at least 6 mm over the preceding 0.512 s. The 24 s trials compare controller variants. The longer trials measure how soon all five gather and whether they stay together afterwards.

We also counted **pair-seconds below 8 cm**. Two pairs under 8 cm for one second contribute two pair-seconds. The threshold leaves a small margin around the 7.4 cm nominal contact distance for two e-pucks. The pose logs measure spacing, and physical contact remains unverified. [Measurement script and worked comparison](CODE_DOCUMENTATION.md#checking-the-24-s-trials)

### 5.2 Starting with light attraction

We carried over the idea of steering toward the brighter side from Question 4. Each robot carries an omnidirectional lamp. Light ahead increases its approach speed, and light from the side affects steering. The wheel commands are $v_L=u-\delta$ and $v_R=u+\delta$, where $u$ is their mean and positive $\delta$ turns the robot left.

With the lamps on, the offset pair closed its gap from 20.5 cm to 11.7 cm, and the front robot travelled farther from its starting point than it did with the lamps off. In Mixed A, the five robots stayed within 45 cm of one another for the full **24 s** but recorded no interval of shared motion. [Light trials and starting poses](CODE_DOCUMENTATION.md#collective-following)

We tried short-range repulsion using all eight infrared sensors. One variant cut the accumulated time below 8 cm in Mixed A from 36.7 to 20.9 s across all pairs, but still produced no interval of shared motion. It also left the face-to-face pair stalled under 8 cm apart. The light-only baseline handled that encounter by turning right and allowing about 1.9 s of forward clearance before resuming light tracking. We kept that passing rule. [Pair tests](CODE_DOCUMENTATION.md#collective-following) · [Repulsion tests](CODE_DOCUMENTATION.md#short-range-repulsion-trials)

### 5.3 Sharing headings locally

The light sensors indicate where brighter neighbours are. They give no direct reading of the direction those neighbours are travelling. To share that information, we added a compass to each robot and used the emitter and receiver already present in the Webots e-puck model. Every 64 ms, each robot broadcasts a single value, its heading, within **32 cm**. That is roughly four chassis diameters, leaving room to react before close encounters while keeping communication local in a 3 m arena. A robot can hear neighbours on either side or behind it. The same rule runs on all five robots, and the Supervisor only records their poses.

Each receiver compares the headings it hears with its own. The mean sine of the heading differences gives a signed steering correction. A neighbour pointing slightly left calls for a left turn, while a neighbour pointing slightly right calls for a right turn. The mean cosine tells us how closely the headings agree. When they disagree, the controller lowers the forward speed so the robots can turn before closing the gap. These terms adjust the steering difference $\delta$ and the mean wheel speed $u$ from Section 5.2. Outside radio range, the robot continues to use light attraction and local obstacle avoidance.

### 5.4 Regulating spacing and validating group motion

We also used the receiver’s local bearing and Webots signal strength to estimate where each neighbour was relative to the robot. The signal follows an inverse-square model, so a strength $S$ gives an estimated distance $d=1/\sqrt{S}$. We used **16 cm** as a spacing reference. That is about twice the chassis diameter and halfway across the communication range. A neighbour farther away attracts the robot, and a closer neighbour repels it. Below **12 cm** the repulsion grows faster to give the robots more room before contact. A neighbour ahead changes the forward speed. A neighbour to the side changes the steering. The forward time-of-flight sensor limits speed near an obstacle, and the passing rule can override the group corrections. [Controller and control law](CODE_DOCUMENTATION.md#heading-alignment)

With heading steering alone, the longest stretch of shared motion across the four mixed starts was **0.26 s**. In Mixed A, the group stayed compact for all 24 s with each of the three controllers. Adding speed and spacing corrections produced **20.10 s** of shared motion. The close-approach total fell to **11.46 pair-seconds**, compared with **42.88** with heading steering alone and **36.67** with light attraction and avoidance. [Mixed A comparison and raw logs](CODE_DOCUMENTATION.md#checking-the-24-s-trials)

| Five-robot start | Moving together, light and avoidance | Moving together, final controller |
| --- | ---: | ---: |
| Mixed A | 0 s | 20.10 s |
| Mixed B | 0 s | 18.56 s |
| Mixed C | 0 s | 19.52 s |
| Mixed D | 0 s | 11.65 s |

*Longest continuous intervals in 24 s runs from matched starting poses.*

After fixing the gains, we tried three more layouts. Their longest shared stretches ranged from **15.1 to 20.9 s**. We then extended the runs to see whether the group would stay together after it gathered. [Additional layouts and logs](CODE_DOCUMENTATION.md#checking-the-24-s-trials)

### 5.5 Staying together after meeting

We ran seven trials for **six simulated minutes (360 s)** with the same controller. We counted a meeting from the first time all five came within a 45 cm group span and stayed within it for at least 2 s. The wider starts placed every robot beyond the 32 cm radio range of every other robot, so they had to come closer before exchanging headings.

<p align="center">
  <img src="img/collective_motion_timeline.svg" alt="Timelines for seven six-minute runs. Six groups met and stayed within 45 cm through the end. The matched wide groups met at 46.8 s with mixed headings and at 296.3 s with outward headings. The widest outward start had no sustained meeting.">
</p>

*Figure 3. Long-run cohesion and shared motion. Each dot marks the first sustained meeting. The light bar spans the time the group stayed within 45 cm, and the dark segments mark when all five moved together. The percentage uses the time from the first meeting to the end of the run. The two wide starts with a 68 cm initial gap used the same positions.*

Six of the seven groups met and **stayed within 45 cm of one another until logging ended**. After meeting, they spent **66–89%** of their remaining time moving together. In Mixed A, the longest uninterrupted stretch of shared motion lasted **70.8 s**, and the group met the movement and alignment criteria for **89%** of the full run.

The matched wide starts show how initial headings affected the time to meet. At the same positions, the mixed-heading group gathered at **46.8 s**, while the outward-facing group gathered at **296.3 s (4 min 56 s)** and stayed together for the remaining **64 s**. The widest outward start had no sustained meeting within six minutes. Some distances in the logged trials fell to around one chassis diameter, so maintaining clearance remains a limitation. The spacing estimate also relies on Webots providing bearing and signal strength. A physical implementation would need a way to estimate both quantities. [Long-run protocol and logs](CODE_DOCUMENTATION.md#long-run-cohesion)

The submission also includes `demonstration_group_movement.webm`, a short visual example of collective motion. The six-minute results come from the pose logs.
