# Localization and navigation in a repetitive office

ME 48B Mobile Robotics, homework 3. ROS Noetic, Python, AMCL, move_base, Gazebo.

The robot knows only its rough starting region, not its room, in a building where many rooms look alike. It has to
find out where it is, then drive to a target hall.

![Four recorded runs](docs/runs.png)

**Approach**
- Explore a small private occupancy grid until the robot leaves the room, so AMCL sees distinctive geometry.
- Correct drifting odometry by matching consecutive laser scans.
- Trust AMCL only when covariance is low *and* the pose agrees with the map and the laser-corrected
  motion. In repeated rooms, low covariance alone can be confidently wrong.
- Only then send the goal to move_base, with footprint and stale-sensor checks on every command.

**Results: 4 of 4 submitted runs reached the hall**, confirmed by the simulator's arrival event.

| Run | Target | Goal sent at | Arrived (simulator time) |
|---|---|---|---|
| 1 | Hall 0, West Lobby | 158 s | 197 s |
| 2 | Hall 2, East Bay | 178 s | 298 s |
| 3 | Hall 2, East Bay | 159 s | 206 s |
| 4 | Hall 2, East Bay | 209 s | 231 s |

"Goal sent" is measured from the start of the recording, a few seconds before the simulator timer.
These are the submitted runs; earlier development runs failed, as described in
[`docs/DEVELOPMENT_NOTES.md`](docs/DEVELOPMENT_NOTES.md).

**Tests (no ROS needed, NumPy only)**

    python3 tests/test_hw3.py          # 72 tests
    python3 tests/test_scan_motion.py  # 8 tests

Full runs need the course simulator, which is not included.
