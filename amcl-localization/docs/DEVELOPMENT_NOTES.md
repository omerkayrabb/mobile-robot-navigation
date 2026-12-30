> Historical working notes from before the final recordings. Statements such as "not a
> completed submission" refer to that stage; see ../README.md for the final results.

# ME48B HW3 — Omer Kayra Bekar — version 0.4.0

Regional AMCL localization and autonomous hall navigation for ROS Noetic.
This is a revised implementation, not a completed submission. Four separate
Admin-confirmed successful runs and their bags are still required.

## v7 changes (0.4.0): clock reset, sensor freshness, escape loop

- **Clock reset (e.g. 1750551.759 -> 0.018).** All `now - t` timers, ScanMotion
  (`stamp <= last_stamp`) and the Python tf listener froze after a backward jump.
  The navigator now detects it (tick clock and scan stamps), stops, cancels the
  goal, rebuilds all time-based state and the tf listener, checks Admin status,
  respawns only if the robot is inactive, re-seeds AMCL from the SAME regional
  prior in amcl_params.yaml (`/initialpose`, no global_localization), then
  restarts LOCALIZE. If this fails within 120 s it stops with a clear error.
  A bag that spans a reset must NOT be submitted; rerun with a new run_id.
- **Sensor freshness** is judged in simulation time (stamp vs /clock, <=1.5 s;
  wall time only catches dead publishers, 10 s) instead of 3 wall seconds, which
  mislabelled a slow shared simulator as stale.
- **LOCAL_CLEARANCE <-> ESCAPE loop.** The explorer declared its start cell
  blocked whenever it was never crossed by a ray or lay inside the 0.225 m
  inflation, and a stale LOCAL_CLEARANCE label could linger. Start-cell planning
  now relaxes to the real footprint radius around the robot. ESCAPE enters at
  0.15 m and exits at 0.19 m (was 0.20/0.25 vs footprint floor 0.145), replans on
  exit, flips rotation every 15 s, and only fails after 90 s (was 15 s).
- 72 local checks pass (47 old + new). Not tested: real ROS, AMCL, Gazebo.

## Findings from test4.bag

The bag spans 448.867 simulation seconds. Odometry covers 445.468 seconds and
accumulates 27.492 m of encoder travel, with 10.459 m final encoder displacement.
The run contains no move_base goal, no nonempty move_base status array, and no
Admin arrival event. It remained in exploration/localization.

At approximately 53 seconds after the first recorded odometry, consecutive AMCL
position estimates differ by 20.29 m over 3.6 seconds. Encoder displacement over
the same interval is 0.19 m. This is an estimate change, not physical teleportation.
Only 7 of 135 AMCL updates satisfy both configured covariance bounds; passing
covariance briefly does not establish a stable, correct pose.

1,406 of 3,907 velocity messages are exactly zero. The longest continuous run of
zero commands lasts 4.25 seconds. The console also reports repeated missing
scan-time transforms. Not every zero command can be attributed to TF from the
bag because TF and navigator diagnostics were not recorded.

Independent registration of consecutive laser scans indicates substantial
heading disagreement with encoder odometry. In 105 selected two-second windows
with mostly straight encoder motion, the heading disagreement has about 7.17
degrees RMS. This is a sensor-consistency measurement, not ground-truth error.
The cause of the encoder/laser disagreement cannot be identified from this bag
alone. In particular, it does not prove a specific simulator or wheel fault.

## Corrections

- Buffer pending scans until the exact timestamped odometry TF becomes available.
  Use only scans at most 0.5 simulation seconds old, retaining the newest raw scan
  for collision checks. Missing/stale transforms still stop motion.
- Correct the private exploration trajectory by matching laser scans to a recent
  reference scan. Raw encoder increments supply a short-term initial estimate.
  A robust nearest-neighbor/SVD alignment estimates translation and rotation;
  residual, overlap and correction-size gates reject unreliable matches.
- Build and follow the exploration map in this private local coordinate system,
  instead of accumulating all scans directly in drifting encoder odometry.
  This trajectory has no globally known origin and does not use the static map,
  AMCL pose, a hidden spawn pose or Gazebo ground truth.
- Queue AMCL callbacks until matching local scan-motion history is available,
  and compare each pose with the buffered scan closest to its timestamp.
- Evaluate AMCL pose stability against time-aligned laser-corrected local motion.
  Do not classify ordinary map-to-encoder corrections as AMCL jumps solely
  because encoder heading drifted. Missing local motion history rejects confidence.
- Increase AMCL odom_alpha2 from 0.10 to 0.50 to allow more rotation uncertainty
  during translation; reduce resample_interval from 4 to 2. These settings are
  motivated by test4 and still require actual AMCL/server validation.
- Include full exception tracebacks and scan-registration residual/TF-age logging.

The scan matcher is private to the navigator. It publishes no TF and overwrites
no odometry. AMCL still uses exactly robot/odom, robot/base_footprint and robot/map
as required in the assignment. move_base retains the required frames and planners.
The static map, regional initial prior, 3,000–10,000 particles, 15 m laser range,
0.40 laser_sigma_hit, covariance thresholds and recording allowlist are retained.
Neither global_localization nor Gazebo ground-truth interfaces are used.

## Local exploration and confidence

Reachable frontiers in a small occupancy grid guide room exit. Occupied cells
are inflated, paths favor clearance, and visited/rejected goals discourage loops.
The minimum exploration requirements are 6 m encoder travel, 3 m displacement
in the corrected local trajectory, 35 simulation seconds and a long sightline.
A sightline is a corridor hint, not proof of exiting the room.

Before requesting the hall, AMCL must maintain largest planar covariance
eigenvalue <= 0.16 m² and yaw variance <= 0.06 rad², with at least 5 accepted
updates over 10 seconds and at least 0.6 m additional encoder travel. Its pose
must agree with the provided map and remain stable relative to local scan motion.
The map check requires 55% nearby obstacle endpoints and 85% free ray interiors.
Small covariance alone is insufficient in repeated office geometry.

The navigator is the sole publisher of robot/cmd_vel. move_base writes to
robot/navigation_cmd_vel; the navigator forwards it only in NAVIGATE, with
sensor/pose and footprint checks. Close obstacles can trigger a checked slow
escape in LOCALIZE. Sparse/noisy scans and a circular footprint are limitations.

## Verification

- 47 local regression checks passed: 39 controller/geometry/map checks and 8
  scan-motion checks. They include delayed TF, stale sensors, encoder heading
  drift, unreliable registration, timestamp handling and NumPy-only operation.
- The new ScanMotion implementation processed 2,228 usable scans from test4:
  one initialization, 2,214 accepted updates and 13 rejected updates. The longest
  rejection streak was 3 scans. Median matching residual was 0.0324 m and the
  95th percentile 0.0604 m. These are scan-registration residuals, NOT absolute
  robot-position accuracy.
- An offline comparison against the provided map, using the first 100 seconds
  and the same regional alignment search, reduced the clipped mean endpoint
  distance from approximately 0.382 m for raw encoder accumulation to 0.145 m
  for scan-corrected accumulation. This is supporting consistency evidence,
  not a verified initial pose or a coordinate injected into runtime code.
- Python 3.8-compatible syntax, launch/package XML, YAML, shell syntax, installed
  helper paths, topic allowlist and archive integrity were checked.

Offline replay interpolates the recorded odometry because TF is intentionally
absent from the required bag. It does not replay the ROS callback scheduler,
run AMCL with the changed settings, execute a newly planned trajectory, or test
Gazebo collisions and hall arrival. The next school run is still necessary.

Run local tests from the package directory:

```bash
python3 tests/test_hw3.py
python3 tests/test_scan_motion.py
```

Optional offline bag replay requires the `rosbags` Python package. The laser
translation below is the measured TF from this robot, not a hidden world pose:

```bash
python3 tests/replay_bag.py /path/to/hw3_omer.bekar_test4.bag --laser-x=-0.032
```

The runtime uses NumPy. SciPy is optional: if installed, its KD-tree accelerates
correspondences; otherwise a bounded NumPy-only implementation is used.

## Final submission

Only after the implementation is working, record four independent successful
runs using IDs 1, 2, 3, 4. Check Admin events in each bag. The eight allowed topics
are robot/odom, robot/scan, robot/cmd_vel, robot/amcl_pose, robot/map,
robot/move_base/goal, robot/move_base/status and /hw3/events. No additional TF or
particlecloud recording is introduced.

Create a fresh hw3_omer.bekar.zip containing the package and all four successful
bags. test4 is a diagnostic failed run and must not be counted as a successful run.
