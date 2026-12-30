#!/usr/bin/env python3
"""Pure geometry and input checks used by the HW3 controller."""
import math


# Escape hysteresis (metres from base center to the nearest laser endpoint).
# Entry is just outside the 0.145 m footprint-check floor (0.105 + 0.04), so
# ESCAPE only fires in a real pinch; exit is above entry so it cannot chatter.
ESCAPE_ENTER = 0.15
ESCAPE_EXIT = 0.19


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def sector(scan, center, half_width):
    """Minimum valid range in a sector; insufficient data means blocked.

    Angles are radians and may use either [-pi, pi] or [0, 2*pi].
    Positive infinity is a no-return ray, not a nearby obstacle.
    """
    values = []
    count = 0
    for i, value in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        if abs(wrap(angle - center)) > half_width:
            continue
        count += 1
        if value == float('inf'):
            values.append(min(scan.range_max, 15.0))
        elif math.isfinite(value) and scan.range_min <= value <= scan.range_max:
            values.append(value)
    if count < 2 or len(values) < 0.7 * count:
        return 0.0
    return min(values)


def covariance_ok(cov, xy_limit, yaw_limit):
    """Check the largest planar covariance eigenvalue and yaw variance."""
    xx, yy, xy, yx, aa = (cov[i] for i in (0, 7, 1, 6, 35))
    if not all(math.isfinite(v) for v in (xx, yy, xy, yx, aa)):
        return False
    if xx < 0 or yy < 0 or aa < 0 or abs(xy - yx) > 1e-5:
        return False
    if xx * yy - xy * xy < -1e-8:
        return False
    largest = 0.5 * (xx + yy + math.sqrt((xx - yy)**2 + 4 * xy**2))
    return largest < xy_limit and aa < yaw_limit


def event_for_robot(data, robot_name):
    """Require exact robot identity; never match another student's event.

    The handout specifies JSON events but not their precise key names.
    Match exact leaf values for either the namespace or the username.
    Unknown formats are logged by the caller, never treated as success.
    """
    def leaves(value):
        if isinstance(value, dict):
            return [leaf for item in value.values() for leaf in leaves(item)]
        if isinstance(value, list):
            return [leaf for item in value for leaf in leaves(item)]
        return [value] if isinstance(value, str) else []
    values = leaves(data)
    username = robot_name[:-4].replace('_', '.') if robot_name.endswith('_tb3') else ''
    ours = any(v.lstrip('/') in (robot_name, username) for v in values)
    return ours, ours and 'goal_reached_killed' in values


def parse_goal(data):
    if not isinstance(data, dict):
        raise ValueError('Goal response must be a JSON object')
    values = tuple(float(data[key]) for key in ('x', 'y', 'yaw'))
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Non-finite goal coordinates')
    return values


def scan_points(scan, laser_pose):
    """Nearby laser endpoints in base_footprint, using the measured TF offset."""
    tx, ty, yaw = laser_pose
    points = []
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        a = scan.angle_min + i*scan.angle_increment + yaw
        x, y = tx+r*math.cos(a), ty+r*math.sin(a)
        if math.hypot(x, y) < 1.0:
            points.append((x, y))
    return points


def arc_position(v, w, t):
    if abs(w) < 1e-8:
        return v*t, 0.0
    return v*math.sin(w*t)/w, v*(1.0-math.cos(w*t))/w


def motion_clear(points, v, w, radius=0.105, margin=0.04):
    """Check a one-second arc for the assignment's circular footprint.

    If already inside the padded margin, no nearby obstacle may get closer.
    Rotation in place preserves a circular footprint. Actual footprint overlap
    still blocks motion. This is a local static-scan check, not a contact sensor.
    """
    initial = [math.hypot(x, y) for x, y in points]
    if initial and min(initial) <= radius+0.003:
        return False
    floors = [min(radius+margin, d) for d in initial]
    for step in range(1, 21):
        cx, cy = arc_position(v, w, step*0.05)
        if any(math.hypot(x-cx, y-cy) < floor-1e-6
               for (x, y), floor in zip(points, floors)):
            return False
    return True


def escape_command(points, scan, laser_yaw=0.0, flip=False):
    """Prefer a slow translation that increases clearance, else rotate away.

    flip reverses the fallback rotation so a stuck escape can try the other way."""
    if not points:
        return 0.0, 0.0
    closest = min(points, key=lambda p: math.hypot(*p))
    initial = math.hypot(*closest)
    options = []
    for v in (-0.04, 0.04):
        direction = (math.pi if v < 0 else 0.0)-laser_yaw
        if sector(scan, direction, math.radians(30)) < 0.40:
            continue
        if motion_clear(points, v, 0):
            clearance = min(math.hypot(x-v, y) for x, y in points)
            if clearance-initial > 0.002:
                options.append((clearance, v))
    if options:
        return max(options)[1], 0.0
    away = math.atan2(-closest[1], -closest[0])
    w = 0.35 if away >= 0 else -0.35
    if flip:
        w = -w
    return (0.0, w) if motion_clear(points, 0, w) else (0.0, 0.0)
