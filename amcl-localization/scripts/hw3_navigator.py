#!/usr/bin/env python3
"""Spawn, explore with LiDAR, localize with AMCL, and navigate to a hall."""
import json
import math
import os
import sys
import threading
import time
import traceback
from collections import deque

import actionlib
import rosgraph
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseArray, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger, Empty

# Also resolve the helper when catkin runs this script through a devel relay.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hw3_logic import (clamp, covariance_ok, event_for_robot, parse_goal, sector,
                       wrap, scan_points, motion_clear, escape_command,
                       ESCAPE_ENTER, ESCAPE_EXIT)


from hw3_explorer import RoomExplorer
from hw3_alignment import MapConsistency
from hw3_scan_motion import ScanMotion


class Navigator:
    def __init__(self):
        self.robot = rospy.get_param('~robot_name', 'omer_bekar_tb3').strip('/')
        self.ns = '/' + self.robot
        self.lock = threading.RLock()
        self.state = 'STARTUP'
        self.scan = None
        self.scan_queue = deque(maxlen=20)
        self.mapped_scan_stamp = None
        self.scan_tf_age = None
        self.scan_tf_error = 'no scan received'
        self.odom = None
        self.pose = None
        self.particlecloud = None
        self.particle_wall = 0.0
        self.cloud_ratio = 0.0
        self.cloud_threshold = rospy.get_param('~cloud_threshold', 0.85)
        self.pending_poses = deque(maxlen=20)
        self.scan_wall = self.odom_wall = self.pose_wall = 0.0
        self.nav_wall = 0.0
        self.nav_cmd = Twist()
        self.distance = 0.0
        self.origin = None
        self.started = None
        self.stable_since = None
        self.stable_samples = 0
        self.corridor_seen = False
        self.previous_correction = None
        self.spawn_requested = False
        self.goal = None
        self.goal_sent = False
        self.arrival_event = None
        self.other_kill = False
        self.attempts = 0
        self.relocalizations = 0
        self.bad_pose_since = None
        self.navigation_pose_jump = False
        self.wall_mode = 'BUILD_LOCAL_MAP'
        self.explorer = RoomExplorer()
        self.scan_motion = ScanMotion()
        self.explore_pose = None
        self.map_check = None
        self.map_match = (0.0, 0.0)
        self.stable_anchor = None
        self.stable_distance = 0.0
        self.tf_listener = tf.TransformListener()
        self.laser_pose = None
        self.recovery_start = None
        self.closest_base = float('inf')
        self.last_progress_log = 0.0
        # Clock-reset handling, sim-time sensor freshness, escape bookkeeping.
        self.last_clock = None
        self.clock_jump_seen = False
        self.last_scan_stamp = None
        self.clock_resets = 0
        self.resync_start = 0.0
        self.resync_status_done = False
        self.prior_repeat = 0
        self.prior_last = 0.0
        self.escape_flip = False
        self.escape_flip_at = 0.0
        self.escape_count = 0
        self.sensor_wall_timeout = rospy.get_param('~sensor_wall_timeout', 10.0)
        self.sensor_sim_timeout = rospy.get_param('~sensor_sim_timeout', 1.5)
        self.resync_timeout = rospy.get_param('~resync_timeout', 120.0)
        self.escape_timeout = rospy.get_param('~escape_timeout', 90.0)
        self.initial_pub = rospy.Publisher(self.ns + '/initialpose', PoseWithCovarianceStamped, queue_size=1)
        self.xy_limit = rospy.get_param('~xy_variance_limit', 0.16)
        self.yaw_limit = rospy.get_param('~yaw_variance_limit', 0.06)
        self.cmd_pub = rospy.Publisher(self.ns + '/cmd_vel', Twist, queue_size=1)
        self.client = actionlib.SimpleActionClient(self.ns + '/move_base', MoveBaseAction)
        rospy.Subscriber(self.ns + '/map', OccupancyGrid, self.on_map, queue_size=1)
        rospy.Subscriber(self.ns + '/scan', LaserScan, self.on_scan, queue_size=1)
        rospy.Subscriber(self.ns + '/odom', Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber(self.ns + '/amcl_pose', PoseWithCovarianceStamped, self.on_pose, queue_size=1)
        rospy.Subscriber(self.ns + '/navigation_cmd_vel', Twist, self.on_nav_cmd, queue_size=1)
        rospy.Subscriber('/hw3/events', String, self.on_event, queue_size=100)
        rospy.Subscriber(self.ns + '/particlecloud', PoseArray,
                         self.on_particles, queue_size=1)
        rospy.on_shutdown(self.shutdown)

    @staticmethod
    def yaw(orientation):
        return tf.transformations.euler_from_quaternion(
            [orientation.x, orientation.y, orientation.z, orientation.w])[2]

    def on_map(self, msg):
        if self.map_check is None:
            self.map_check = MapConsistency(msg)

    def on_scan(self, msg):
        stamp = msg.header.stamp.to_sec()
        with self.lock:
            # A scan stamped well before the previous one means /clock went backwards.
            if self.last_scan_stamp is not None and stamp < self.last_scan_stamp - 1.0:
                self.clock_jump_seen = True
            self.last_scan_stamp = stamp
            self.scan, self.scan_wall = msg, time.monotonic()
            self.scan_queue.append(msg)

    def on_odom(self, msg):
        with self.lock:
            p = msg.pose.pose.position
            if not all(math.isfinite(v) for v in (p.x, p.y)):
                return
            if self.spawn_requested:
                if self.origin is None:
                    self.origin = (p.x, p.y)
                    rospy.loginfo('First encoder odometry: x=%.3f y=%.3f', p.x, p.y)
                elif self.odom is not None:
                    old = self.odom.pose.pose.position
                    step = math.hypot(p.x - old.x, p.y - old.y)
                    if step < 0.5:
                        self.distance += step
                    else:
                        self.stable_since = None
                        self.stable_samples = 0
                        rospy.logwarn('Odometry discontinuity; not counted as travel.')
            self.odom, self.odom_wall = msg, time.monotonic()

    def on_pose(self, msg):
        # AMCL can publish before this node has processed the matching scan.
        # Evaluate once local scan-motion history reaches the pose timestamp.
        with self.lock:
            self.pending_poses.append((msg, time.monotonic()))

    def process_pending_poses(self):
        with self.lock:
            while self.pending_poses:
                msg, received = self.pending_poses[0]
                if (self.scan_motion.good_stamp is None or
                        msg.header.stamp.to_sec() > self.scan_motion.good_stamp):
                    break
                self.pending_poses.popleft()
                self.evaluate_pose(msg, received)

    def evaluate_pose(self, msg, received=None):
        with self.lock:
            self.pose, self.pose_wall = msg, time.monotonic() if received is None else received
            if self.state not in ('LOCALIZE', 'NAVIGATE') or self.odom is None:
                return
            now = rospy.get_time()
            p = msg.pose.pose
            local = self.scan_motion.at(msg.header.stamp.to_sec())
            if local is None:
                self.map_match = (0.0, 0.0)
                self.stable_since = None
                self.stable_samples = 0
                self.stable_anchor = None
                return
            # Encoder heading drift is not an AMCL jump. Compare against the
            # independent, time-aligned scan-motion trajectory instead.
            angle = wrap(self.yaw(p.orientation) - local[2])
            correction = (p.position.x - math.cos(angle)*local[0] + math.sin(angle)*local[1],
                          p.position.y - math.sin(angle)*local[0] - math.cos(angle)*local[1],
                          angle)
            jumped = False
            if self.previous_correction is not None:
                old = self.previous_correction
                jumped = (math.hypot(correction[0]-old[0], correction[1]-old[1]) > 0.7
                          or abs(wrap(correction[2]-old[2])) > 0.45)
            self.previous_correction = correction
            if jumped and self.state == 'NAVIGATE':
                self.navigation_pose_jump = True
                rospy.logwarn('AMCL pose jumped relative to scan motion; stopping to re-localize.')
            self.map_match = (0.0, 0.0)
            pose_stamp = msg.header.stamp.to_sec()
            matching_scan = min(tuple(self.scan_queue),
                                key=lambda s: abs(s.header.stamp.to_sec()-pose_stamp), default=None)
            if (self.map_check is not None and self.laser_pose is not None and matching_scan is not None
                    and abs(matching_scan.header.stamp.to_sec()-pose_stamp) <= 0.25):
                self.map_match = self.map_check.score(
                    matching_scan, (p.position.x,p.position.y,self.yaw(p.orientation)), self.laser_pose)
            # Compare against the start of the whole confidence window, not only
            # the preceding update, so gradual pose drift cannot pass the gate.
            anchor = self.stable_anchor
            anchored = (anchor is None or
                        (math.hypot(correction[0]-anchor[0],correction[1]-anchor[1]) < 0.35
                         and abs(wrap(correction[2]-anchor[2])) < 0.25))
            good = (all(math.isfinite(v) for v in correction) and not jumped and anchored
                    and covariance_ok(msg.pose.covariance, self.xy_limit, self.yaw_limit)
                    and self.map_match[0] >= 0.55 and self.map_match[1] >= 0.85
                    and self.particle_confidence(msg)
                    and self.exploration_ready(now))
            if self.state == 'NAVIGATE':
                return
            if good:
                if self.stable_since is None:
                    self.stable_since = now
                    self.stable_anchor = correction
                    self.stable_distance = self.distance
                self.stable_samples += 1
            else:
                self.stable_since = None
                self.stable_samples = 0
                self.stable_anchor = None

    def on_particles(self, msg):
        with self.lock:
            self.particlecloud = msg
            self.particle_wall = time.monotonic()

    def particle_confidence(self, msg):
        cloud = self.particlecloud
        self.cloud_ratio = 0.0

        if cloud is None or not cloud.poses:
            return False

        if time.monotonic() - self.particle_wall > 10.0:
            return False

        if cloud.header.frame_id.lstrip('/') != self.robot + '/map':
            return False

        age = rospy.get_time() - cloud.header.stamp.to_sec()
        if not -0.25 <= age <= 5.0:
            return False

        p = msg.pose.pose
        heading = self.yaw(p.orientation)
        count = 0

        for particle in cloud.poses:
            distance = math.hypot(
                particle.position.x - p.position.x,
                particle.position.y - p.position.y
            )
            angle = abs(wrap(self.yaw(particle.orientation) - heading))

            if distance <= 0.5 and angle <= math.radians(20):
                count += 1

        self.cloud_ratio = count / float(len(cloud.poses))

        rospy.loginfo_throttle(
            5.0, 'PARTICLES: concentration=%.1f%% count=%d',
            100.0 * self.cloud_ratio, len(cloud.poses)
        )

        return self.cloud_ratio >= self.cloud_threshold

    def on_nav_cmd(self, msg):
        with self.lock:
            if self.state == 'NAVIGATE':
                self.nav_cmd, self.nav_wall = msg, time.monotonic()

    def on_event(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            rospy.logwarn('Unrecognized Admin event: %s', msg.data)
            return
        ours, arrived = event_for_robot(data, self.robot)
        if not ours:
            if 'goal_reached_killed' in msg.data:
                rospy.loginfo('Admin arrival event (identity not matched): %s', msg.data)
            return
        rospy.loginfo('Our Admin event: %s', msg.data)
        with self.lock:
            if not self.spawn_requested:
                return
            if arrived and self.goal_sent:
                self.arrival_event = msg.data
            elif 'killed' in msg.data or 'despawn' in msg.data:
                self.other_kill = True

    def exploration_ready(self, now):
        if self.origin is None or self.odom is None or self.started is None:
            return False
        p = self.odom.pose.pose.position
        displacement = math.hypot(p.x-self.origin[0], p.y-self.origin[1])
        if self.explore_pose is not None:
            displacement = math.hypot(self.explore_pose[0], self.explore_pose[1])
        return (self.distance >= rospy.get_param('~min_travel', 6.0)
                and displacement >= rospy.get_param('~min_displacement', 3.0)
                and now-self.started >= rospy.get_param('~min_localize_time', 35.0)
                and self.corridor_seen)

    def sensors_fresh(self):
        """Freshness in SIMULATION time (stamps vs /clock); wall time only catches dead publishers.

        A 3 s wall-clock limit falsely flags a slow shared simulator (real-time
        factor << 1) as stale. A stamp from the future/past of /clock (negative
        or huge age) means the clock was reset and is also not fresh."""
        wall = time.monotonic()
        if self.scan is None or self.odom is None:
            return False
        if (wall-self.scan_wall > self.sensor_wall_timeout
                or wall-self.odom_wall > self.sensor_wall_timeout):
            return False
        if self.scan.header.frame_id.lstrip('/') != self.robot + '/base_scan':
            return False
        now = rospy.get_time()
        for msg in (self.scan, self.odom):
            age = now - msg.header.stamp.to_sec()
            if not (-0.25 <= age <= self.sensor_sim_timeout):
                return False
        return True

    def laser_geometry(self, scan):
        if self.laser_pose is None:
            try:
                translation, rotation = self.tf_listener.lookupTransform(
                    self.robot + '/base_footprint', scan.header.frame_id, rospy.Time(0))
                roll, pitch, yaw = tf.transformations.euler_from_quaternion(rotation)
                if abs(roll) > 0.05 or abs(pitch) > 0.05:
                    rospy.logwarn_throttle(5.0, 'Unexpected tilted laser frame; holding still.')
                    return None
                self.laser_pose = (translation[0], translation[1], yaw)
                rospy.loginfo('Laser relative to robot center: x=%.3f y=%.3f yaw=%.3f', *self.laser_pose)
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                rospy.logwarn_throttle(5.0, 'Waiting for base_scan to base_footprint TF; holding still.')
                return None
        return scan_points(scan, self.laser_pose)

    def safe_command(self, v=0.0, w=0.0):
        cmd = Twist()
        if not self.sensors_fresh() or not all(map(math.isfinite, (v, w))):
            self.cmd_pub.publish(cmd)
            return
        if abs(v)+abs(w) < 1e-8:
            self.cmd_pub.publish(cmd)
            return
        scan = self.scan
        usable = sum(r == float('inf') or
                     (math.isfinite(r) and scan.range_min <= r <= scan.range_max)
                     for r in scan.ranges)
        if not scan.ranges or usable < 0.9*len(scan.ranges):
            rospy.logwarn_throttle(3.0, 'Too many invalid laser rays; holding still.')
            self.cmd_pub.publish(cmd)
            return
        points = self.laser_geometry(scan)
        if points is None:
            self.cmd_pub.publish(cmd)
            return
        self.closest_base = min((math.hypot(x, y) for x, y in points), default=float('inf'))
        yaw = self.laser_pose[2]
        # Start recovery before reaching the hard footprint boundary.
        if self.state == 'LOCALIZE':
            now = rospy.get_time()
            if self.closest_base < ESCAPE_ENTER and self.recovery_start is None:
                self.recovery_start = now
                self.escape_flip, self.escape_flip_at = False, now
                self.escape_count += 1
                if self.explorer.goal is not None:
                    self.explorer.blacklist.append((self.explorer.goal, now))
                self.explorer.goal = None
                self.explorer.path = []
                rospy.logwarn('Close obstacle %.3fm from base center; starting checked escape #%d.', self.closest_base, self.escape_count)
            if self.recovery_start is not None:
                if self.closest_base >= ESCAPE_EXIT:
                    self.recovery_start = None
                    self.explorer.last_plan = -1e9  # replan from the cleared pose
                    self.cmd_pub.publish(cmd)
                    return
                if now-self.recovery_start > self.escape_timeout:
                    self.fail('No escape completed in %.0f seconds; inspect scan/footprint.' % self.escape_timeout)
                    return
                if now-self.escape_flip_at > 15.0:
                    # Not out yet: try the opposite rotation instead of repeating.
                    self.escape_flip, self.escape_flip_at = not self.escape_flip, now
                    rospy.logwarn('ESCAPE still active; reversing fallback rotation.')
                v, w = escape_command(points, scan, yaw, self.escape_flip)
                self.wall_mode = 'ESCAPE_NEAR_OBSTACLE'
                rospy.logwarn_throttle(3.0, 'ESCAPE: nearest_base=%.3f v=%.2f w=%.2f', self.closest_base, v, w)
        v, w = clamp(v, -0.06, 0.18), clamp(w, -0.5, 0.5)
        direction = (0.0 if v >= 0 else math.pi)-yaw
        clearance = sector(scan, direction, math.radians(25))
        limit = max(0.0, (clearance-0.23)*0.6)
        v = math.copysign(min(abs(v), limit), v)
        # Scale the requested arc; if translation is unsafe, check rotation alone.
        candidates = [(v*s, w*s) for s in (1.0, 0.5, 0.25)] + [(0.0, w)]
        for cv, cw in candidates:
            if motion_clear(points, cv, cw):
                cmd.linear.x, cmd.angular.z = cv, cw
                break
        else:
            rospy.logwarn_throttle(3.0, 'Requested motion blocked by footprint check; nearest_base=%.3f', self.closest_base)
        self.cmd_pub.publish(cmd)

    def scan_with_transform(self, now):
        # Scan and TF callbacks arrive independently. Keep pending scans so a
        # newer scan cannot continually replace one whose transform just arrived.
        with self.lock:
            pending = tuple(self.scan_queue)
        self.scan_tf_age = None
        for scan in reversed(pending):
            age = now - scan.header.stamp.to_sec()
            if age < 0. or age > 0.5:
                continue
            if scan.header.frame_id.lstrip('/') != self.robot + '/base_scan':
                continue
            try:
                trans, rot = self.tf_listener.lookupTransform(
                    self.robot+'/odom', self.robot+'/base_footprint', scan.header.stamp)
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as exc:
                self.scan_tf_error = str(exc)
                continue
            pose = (trans[0], trans[1], tf.transformations.euler_from_quaternion(rot)[2])
            self.scan_tf_age = age
            return scan, pose
        return None

    def update_scan_motion(self, now):
        scan, odom = self.scan, self.odom
        if self.laser_geometry(scan) is None:
            return False
        p=odom.pose.pose
        pose=(p.position.x,p.position.y,self.yaw(p.orientation))
        aligned = self.scan_with_transform(now)
        if aligned is None:
            rospy.logwarn_throttle(5., 'No scan with matching odom TF within 0.5s: %s', self.scan_tf_error)
            return False
        mapped_scan, scan_pose = aligned
        stamp = mapped_scan.header.stamp.to_sec()
        if stamp != self.mapped_scan_stamp:
            good = self.scan_motion.update(mapped_scan,scan_pose,self.laser_pose,stamp)
            self.mapped_scan_stamp = stamp
            if not good:
                rospy.logwarn_throttle(3., 'Scan matching rejected: residual=%.3f bad_streak=%d',
                                       self.scan_motion.error, self.scan_motion.bad_streak)
                return False
            if self.state == 'LOCALIZE':
                self.explorer.integrate(mapped_scan,self.scan_motion.pose,self.laser_pose,now)
        if self.scan_motion.good_stamp is None or now-self.scan_motion.good_stamp > .5:
            return False
        if self.scan_motion.bad_streak:
            return False
        self.explore_pose = self.scan_motion.predict(pose)
        self.process_pending_poses()
        return self.explore_pose is not None

    def room_exit(self, now):
        if not self.update_scan_motion(now):
            return 0., 0.
        scan = self.scan
        pose = self.explore_pose
        # Use laser-corrected local pose, predicted only across the latest short
        # encoder interval. Collision filtering still uses the newest scan.
        command=self.explorer.command(scan,pose,self.laser_pose,now, integrate=False)
        self.wall_mode=self.explorer.mode
        # A narrow sightline can identify corridor geometry; a broad minimum
        # would always hit the corridor sidewalls and reject a valid corridor.
        long_view=max(sector(scan,a,math.radians(3))
                      for a in (0.,math.pi/2,math.pi,-math.pi/2))
        if self.distance>2. and long_view>4.:
            self.corridor_seen=True
        return command

    def call_admin(self, action, timeout=30.0):
        name = self.ns + '/hw3/' + action
        rospy.wait_for_service(name, timeout=timeout)
        response = rospy.ServiceProxy(name, Trigger)()
        if not response.success:
            raise RuntimeError('%s failed: %s' % (name, response.message))
        rospy.loginfo('%s: %s', action, response.message)
        return response.message

    def wait_for_recorder(self):
        master = rosgraph.Master(rospy.get_name())
        expected = {self.ns + '/' + name for name in
                    ('odom', 'scan', 'cmd_vel', 'amcl_pose', 'map', 'move_base/goal', 'move_base/status')}
        expected.add('/hw3/events')
        deadline = time.monotonic() + 45.0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            _, subscribers, _ = master.getSystemState()
            recorded = {topic for topic, nodes in subscribers if self.ns + '/hw3_recorder' in nodes}
            if expected.issubset(recorded):
                time.sleep(1.0)
                return
            time.sleep(0.25)
        raise RuntimeError('Recorder did not subscribe to all eight required topics; spawn cancelled.')

    def start(self):
        status = json.loads(self.call_admin('status'))
        if status.get('active') is not False:
            raise RuntimeError('Robot already active or status unrecognized. Stop old launch; use hw3/despawn first.')
        self.wait_for_recorder()
        if rospy.is_shutdown():
            return
        if not rospy.get_param('/use_sim_time', False):
            raise RuntimeError('Expected /use_sim_time=true in the simulator environment.')
        with self.lock:
            self.spawn_requested = True
            self.odom = None
            self.origin = None
            self.distance = 0.0
        self.call_admin('spawn')
        self.state = 'WAIT_SENSORS'
        self.sensor_deadline = time.monotonic() + 90.0
        rospy.loginfo('Spawn accepted. Waiting for fresh scan and encoder odometry.')

    def send_goal(self):
        if self.goal is None:
            payload = json.loads(self.call_admin('get_goal'))
            self.goal = parse_goal(payload)
            rospy.loginfo('Assigned hall: %s', payload.get('hall_name', payload.get('hall_id', '?')))
        if not self.client.wait_for_server(rospy.Duration(2.0)):
            rospy.logwarn('Waiting for move_base action server.')
            return False
        x, y, yaw = self.goal
        # Remove obstacle observations accumulated while map->odom was uncertain.
        clear_name = self.ns + '/move_base/clear_costmaps'
        rospy.wait_for_service(clear_name, timeout=5.0)
        rospy.ServiceProxy(clear_name, Empty)()
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.robot + '/map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        q = tf.transformations.quaternion_from_euler(0, 0, yaw)
        (goal.target_pose.pose.orientation.x, goal.target_pose.pose.orientation.y,
         goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w) = q
        with self.lock:
            self.nav_cmd, self.nav_wall = Twist(), 0.0
            self.state = 'NAVIGATE'
            self.goal_sent = True
            self.navigation_pose_jump = False
            self.client.send_goal(goal)
            self.attempts += 1
            self.bad_pose_since = None
        rospy.loginfo('NAVIGATE: target=(%.2f, %.2f), attempt=%d', x, y, self.attempts)
        return True

    def fail(self, reason):
        self.state = 'ERROR'
        if self.goal_sent:
            self.client.cancel_goal()
        self.cmd_pub.publish(Twist())
        rospy.logerr('%s Robot stopped. Keep the log; Ctrl+C to close the bag.', reason)

    def handle_clock_reset(self, previous, now):
        """/clock went backwards (simulator restarted/reset). Every stored
        timestamp is now in the "future", which silently freezes all
        `now - t > limit` timers, scan matching (stamp <= last_stamp) and the
        TF buffer. Stop, drop all time-based state and resynchronise."""
        self.clock_resets += 1
        rospy.logerr('ROS clock jumped backward (%.3f -> %.3f), reset #%d. Stopping, clearing '
                     'time-based state and resynchronising. If this run spans the reset, '
                     'do NOT submit its bag.', previous, now, self.clock_resets)
        self.cmd_pub.publish(Twist())
        if self.goal_sent:
            try:
                self.client.cancel_all_goals()
            except Exception:
                rospy.logwarn('Could not cancel move_base goal after clock reset.')
        with self.lock:
            self.scan = self.odom = self.pose = None
            self.particlecloud = None
            self.particle_wall = 0.0
            self.cloud_ratio = 0.0
            self.scan_queue.clear()
            self.pending_poses.clear()
            self.last_scan_stamp = self.mapped_scan_stamp = None
            self.scan_wall = self.odom_wall = self.pose_wall = 0.0
            self.scan_tf_age, self.scan_tf_error = None, 'clock reset'
            self.scan_motion, self.explorer = ScanMotion(), RoomExplorer()
            self.explore_pose, self.map_match = None, (0.0, 0.0)
            self.stable_since, self.stable_samples = None, 0
            self.stable_anchor, self.stable_distance = None, 0.0
            self.previous_correction = None
            self.recovery_start = None
            self.corridor_seen = False
            self.origin, self.distance = None, 0.0
            self.started = None
            self.last_progress_log = now
            self.goal, self.goal_sent = None, False
            self.nav_cmd, self.nav_wall = Twist(), 0.0
            self.navigation_pose_jump, self.bad_pose_since = False, None
            self.clock_jump_seen = False
            # tf (v1) Python listener drops new data older than what it holds.
            self.tf_listener = tf.TransformListener()
            self.state = 'RESYNC'
            self.resync_start = time.monotonic()
            self.resync_status_done = False

    def publish_regional_prior(self):
        """Re-seed AMCL with the SAME regional prior as amcl_params.yaml (not
        /global_localization, no hidden spawn pose)."""
        base = self.ns + '/amcl/'
        g = lambda k, d: rospy.get_param(base + k, d)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.robot + '/map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.position.x = g('initial_pose_x', 1.66)
        msg.pose.pose.position.y = g('initial_pose_y', -12.46)
        q = tf.transformations.quaternion_from_euler(0, 0, g('initial_pose_a', 0.0))
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = q
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = g('initial_cov_xx', 36.0), g('initial_cov_yy', 36.0), g('initial_cov_aa', 9.8696044)
        msg.pose.covariance = cov
        self.initial_pub.publish(msg)

    def resync(self, now):
        if time.monotonic()-self.resync_start > self.resync_timeout:
            self.fail('Could not resynchronise after the clock reset. Restart the launch with a NEW '
                      'run_id; this bag spans a clock reset and must not be submitted.')
            return
        if not self.resync_status_done:
            try:
                status = json.loads(self.call_admin('status', timeout=5.0))
            except Exception as exc:
                rospy.logwarn_throttle(5.0, 'Admin status unavailable after clock reset: %s', exc)
                return
            self.resync_status_done = True
            if status.get('active') is False:
                rospy.logwarn('Robot no longer active after the reset; respawning via Admin service.')
                try:
                    self.call_admin('spawn', timeout=15.0)
                except Exception as exc:
                    rospy.logerr('Respawn failed: %s', exc)
                    self.resync_status_done = False
                    return
            else:
                rospy.loginfo('Robot still active after the clock reset; restarting localization.')
        if self.sensors_fresh() and now > 0.0:
            self.publish_regional_prior()
            self.prior_repeat, self.prior_last = 2, now
            self.state, self.started = 'LOCALIZE', now
            rospy.loginfo('Resynchronised at t=%.3f. LOCALIZE restarted from the regional prior.', now)
        else:
            rospy.logwarn_throttle(5.0, 'RESYNC: waiting for fresh scan/odom on the new clock.')

    def tick(self):
        now = rospy.get_time()
        previous, self.last_clock = self.last_clock, now
        jumped = self.clock_jump_seen or (previous is not None and now < previous - 1.0)
        if jumped:
            if self.state in ('FINISHED', 'ERROR', 'STARTUP'):
                self.clock_jump_seen = False
            else:
                self.handle_clock_reset(previous if previous is not None else float('nan'), now)
                return
        if self.state == 'RESYNC':
            self.cmd_pub.publish(Twist())
            self.resync(now)
            return
        if self.prior_repeat > 0 and now-self.prior_last >= 1.0:
            self.publish_regional_prior()
            self.prior_repeat -= 1
            self.prior_last = now
        if self.arrival_event is not None and self.state != 'FINISHED':
            self.state = 'FINISHED'
            self.client.cancel_goal()
            rospy.loginfo('SUCCESS: Admin confirmed goal_reached_killed for %s. Wait 2 seconds, then Ctrl+C.', self.robot)
        if self.state in ('FINISHED', 'ERROR'):
            self.cmd_pub.publish(Twist())
            return
        if self.other_kill:
            self.fail('Admin removed the robot without a verified arrival event.')
            return
        if self.state == 'WAIT_SENSORS':
            self.cmd_pub.publish(Twist())
            if self.sensors_fresh() and now > 0:
                self.state = 'LOCALIZE'
                self.started = now
                rospy.loginfo('LOCALIZE: laser-corrected room exploration; waiting for verified AMCL confidence.')
            elif time.monotonic() > self.sensor_deadline:
                self.fail('No valid scan/odometry. Check topics, frame names and simulation clock.')
            return
        if not self.sensors_fresh():
            self.safe_command()
            self.stable_since = None
            self.stable_samples = 0
            rospy.logwarn_throttle(5.0, 'Scan/odometry missing or stale, or scan frame incorrect; holding still.')
            return
        if self.state == 'LOCALIZE':
            if now-self.started > rospy.get_param('~localize_timeout', 600.0):
                self.fail('Localization timeout. Inspect local exploration and map-match scores.')
                return
            if time.monotonic()-self.pose_wall > 10.0:
                self.stable_since = None
                self.stable_samples = 0
            if (self.stable_since is not None and self.stable_samples >= 5
                    and now-self.stable_since >= rospy.get_param('~stable_time', 10.0)
                    and self.distance-self.stable_distance >= 0.6
                    and self.pose is not None
                    and self.particle_confidence(self.pose)):
                self.state = 'GET_GOAL'
                self.goal_wait_start = now
                self.nav_start = now
                self.safe_command()
                rospy.loginfo('Localized after %.1f m. Stopping exploration before requesting goal.', self.distance)
                return
            self.safe_command(*self.room_exit(now))
            if now-self.last_progress_log > 5.0:
                cov = [round(self.pose.pose.covariance[i], 4) for i in (0, 7, 35)] if self.pose else []
                p = self.odom.pose.pose.position
                net = math.hypot(p.x-self.origin[0], p.y-self.origin[1])
                front = sector(self.scan, 0, math.radians(32))
                right = sector(self.scan, -math.pi/2, math.radians(12))
                rospy.loginfo('LOCALIZE: travel=%.2fm net=%.2fm front=%.2f right=%.2f mode=%s cov=%s stable_samples=%d corridor_hint=%s match=%s scan_error=%.3f tf_age=%s',
                              self.distance, net, front, right, self.wall_mode, cov,
                              self.stable_samples, self.corridor_seen, tuple(round(v,2) for v in self.map_match),
                              self.scan_motion.error, self.scan_tf_age)
                self.last_progress_log = now
        elif self.state == 'GET_GOAL':
            self.safe_command()
            if now-self.goal_wait_start > 60.0:
                self.fail('move_base not ready within 60 simulation seconds.')
            else:
                self.send_goal()
        elif self.state == 'NAVIGATE':
            if now-self.nav_start > rospy.get_param('~navigation_timeout', 1200.0):
                self.fail('Navigation timeout; no Admin arrival confirmation.')
                return
            if not self.update_scan_motion(now):
                self.safe_command()
                return
            confident = (self.pose is not None and time.monotonic()-self.pose_wall < 15.0
                         and covariance_ok(self.pose.pose.covariance, 0.8, 0.4)
                         and self.map_match[0]>=0.40 and self.map_match[1]>=0.75
                         )
            if not confident:
                self.safe_command()
                if self.bad_pose_since is None:
                    self.bad_pose_since = now
                if now-self.bad_pose_since > 5.0:
                    self.client.cancel_goal()
                    self.relocalizations += 1
                    if self.relocalizations > 2:
                        self.fail('Repeated loss of localization; inspect AMCL tuning.')
                        return
                    self.state, self.started = 'LOCALIZE', now
                    self.stable_since, self.stable_samples = None, 0
                    self.previous_correction = None
                    self.stable_anchor = None
                    rospy.logwarn('Lost confidence; cancelling navigation and collecting more scans.')
                return
            self.bad_pose_since = None
            state = self.client.get_state()
            if state == GoalStatus.SUCCEEDED:
                self.state, self.admin_wait_start = 'WAIT_ADMIN', now
                self.safe_command()
                rospy.loginfo('move_base succeeded. Waiting for Admin confirmation; not yet counted as complete.')
            elif state in (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.LOST,
                           GoalStatus.PREEMPTED, GoalStatus.RECALLED):
                self.safe_command()
                if self.attempts >= 4:
                    self.fail('Navigation failed repeatedly: ' + self.client.get_goal_status_text())
                else:
                    self.state, self.goal_wait_start = 'GET_GOAL', now
                    rospy.logwarn('Navigation ended (%s); resending the same assigned goal.', state)
            elif time.monotonic()-self.nav_wall < 1.0:
                self.safe_command(self.nav_cmd.linear.x, self.nav_cmd.angular.z)
            else:
                self.safe_command()
        elif self.state == 'WAIT_ADMIN':
            self.safe_command()
            if now-self.admin_wait_start > 20.0:
                self.fail('No matching goal_reached_killed event. Check /hw3/events and hw3/status.')

    def shutdown(self):
        if self.goal_sent:
            self.client.cancel_goal()
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.04)

    def run(self):
        try:
            self.start()
            while not rospy.is_shutdown():
                # Service/action waits occur without locking callbacks.
                self.tick()
                time.sleep(0.1)
        except (rospy.ROSInterruptException, KeyboardInterrupt):
            pass
        except Exception as exc:
            rospy.logerr('Navigator exception:\n%s', traceback.format_exc())
            self.fail(str(exc))
            rospy.spin()


if __name__ == '__main__':
    rospy.init_node('hw3_navigator')
    Navigator().run()
