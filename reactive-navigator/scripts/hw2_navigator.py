#!/usr/bin/env python3
# ME48B Homework 2 - Autonomous Navigator
# AI use:explain ROS concepts and support debugging and code improvements.

import math
import rospy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class HW2Navigator:

    def __init__(self):
        self.robot_name = rospy.get_param("~robot_name")

        self.pub = rospy.Publisher(
            "/" + self.robot_name + "/cmd_vel",
            Twist,
            queue_size=10
        )

        self.sub_scan = rospy.Subscriber(
            "/" + self.robot_name + "/scan",
            LaserScan,
            self.scan_callback
        )

        self.sub_odom = rospy.Subscriber(
            "/" + self.robot_name + "/odom",
            Odometry,
            self.odom_callback
        )

        self.sub_goals = rospy.Subscriber(
            "/hw2/goals",
            PoseArray,
            self.goals_callback
        )

        self.x = None
        self.y = None
        self.yaw = None
        self.start_y = None

        self.front = None
        self.left = None
        self.right = None

        self.goals = None

        self.state = "EXIT_ROOM"
        self.exit_phase = "TURN_CORRIDOR"

        self.wall_dir = 1
        self.side_baseline = None
        self.gap_start = None
        self.gap_confirm = 0

        self.phase_start = rospy.Time.now()

        rospy.on_shutdown(self.stop)

        rospy.Timer(
            rospy.Duration(0.05),
            self.control_loop
        )

        rospy.loginfo(
            "navigator started for %s",
            self.robot_name
        )

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        _, _, self.yaw = euler_from_quaternion(
            [q.x, q.y, q.z, q.w]
        )

        if self.start_y is None:
            self.start_y = self.y

    def scan_callback(self, msg):

        def valid(index):
            if index >= len(msg.ranges):
                return float("inf")

            value = msg.ranges[index]

            if not math.isfinite(value):
                return float("inf")

            if value < msg.range_min or value > msg.range_max:
                return float("inf")

            return value

        self.front = valid(0)
        self.left = valid(30)
        self.right = valid(330)

    def goals_callback(self, msg):
        if len(msg.poses) >= 3:
            self.goals = [
                (p.position.x, p.position.y)
                for p in msg.poses[:3]
            ]

    def drive(self, v=0.0, w=0.0):
        cmd = Twist()

        cmd.linear.x = max(
            -0.26, min(0.26, v)
        )

        cmd.angular.z = max(
            -1.8, min(1.8, w)
        )

        self.pub.publish(cmd)

    def stop(self):
        if hasattr(self, "pub"):
            self.drive(0.0, 0.0)

    def turn_to(self, angle, threshold=0.055):
        error = wrap(angle - self.yaw)

        if abs(error) < threshold:
            self.drive()
            return True

        angular_speed = max(
            -0.8,
            min(0.8, 1.5 * error)
        )

        self.drive(0.0, angular_speed)
        return False

    def change_phase(self, phase):
        self.exit_phase = phase
        self.phase_start = rospy.Time.now()
        self.gap_confirm = 0

        rospy.loginfo("EXIT phase: %s", phase)

    def exit_room_step(self):

        corridor_y = self.goals[0][1]

        side = (
            1 if self.start_y > corridor_y else -1
        )

        if side * (self.y - corridor_y) <= -0.10:
            self.drive()
            return True

        corridor_heading = -side * math.pi / 2.0

        elapsed = (
            rospy.Time.now() - self.phase_start
        ).to_sec()

        if self.exit_phase == "TURN_CORRIDOR":

            if self.turn_to(corridor_heading):
                self.change_phase("APPROACH_WALL")

            return False

        if self.exit_phase == "APPROACH_WALL":

            if self.front < 0.68 or elapsed > 6.0:
                self.drive()
                self.change_phase("TURN_ALONG_WALL")
            else:
                self.drive(0.11, 0.0)

            return False

        if self.exit_phase == "TURN_ALONG_WALL":

            heading = (
                0.0 if self.wall_dir == 1 else math.pi
            )

            if self.turn_to(heading):
                self.side_baseline = None
                self.change_phase("FOLLOW_WALL")

            return False

        if self.exit_phase == "FOLLOW_WALL":

            if (self.wall_dir == 1) == (side == -1):
                side_ray = self.left
            else:
                side_ray = self.right

            if self.side_baseline is None:
                if math.isfinite(side_ray):
                    self.side_baseline = side_ray

            if self.front < 0.42:
                self.drive()
                self.wall_dir *= -1
                self.change_phase("TURN_ALONG_WALL")
                return False

            if self.side_baseline is not None:

                opening = side_ray > max(
                    1.75,
                    self.side_baseline + 0.65
                )

                if opening:
                    self.gap_confirm += 1
                else:
                    self.gap_confirm = 0

                if self.gap_confirm >= 4:
                    self.gap_start = (self.x, self.y)
                    self.change_phase("CENTER_GAP")
                    return False

            if elapsed > 28.0:
                self.wall_dir *= -1
                self.change_phase("TURN_ALONG_WALL")
                return False

            self.drive(0.095, 0.0)
            return False

        if self.exit_phase == "CENTER_GAP":

            dx = self.x - self.gap_start[0]
            dy = self.y - self.gap_start[1]

            distance = math.hypot(dx, dy)

            if distance > 0.78:
                self.change_phase("TURN_IN")

            elif self.front < 0.38:
                self.drive()
                self.wall_dir *= -1
                self.change_phase("TURN_ALONG_WALL")

            else:
                self.drive(0.075, 0.0)

            return False

        if self.exit_phase == "TURN_IN":

            if self.turn_to(corridor_heading):
                self.change_phase("CROSS")

            return False

        if self.exit_phase == "CROSS":

            if self.front < 0.39:
                self.drive()
                self.wall_dir *= -1
                self.change_phase("TURN_ALONG_WALL")
            else:
                self.drive(0.095, 0.0)

            return False

        self.drive()
        return False

    def go_to_goal_step(self, goal_x, goal_y):

        dx = goal_x - self.x
        dy = goal_y - self.y

        distance = math.hypot(dx, dy)

        if distance <= 0.25:
            self.drive()
            return True

        target_angle = math.atan2(dy, dx)

        error = wrap(target_angle - self.yaw)

        if abs(error) > 0.30:

            angular_speed = max(
                -1.0,
                min(1.0, 1.5 * error)
            )

            self.drive(0.0, angular_speed)

        else:

            speed = max(
                0.035,
                min(0.22, 0.75 * distance)
            )

            speed *= max(
                0.30,
                math.cos(error)
            )

            angular_speed = max(
                -0.65,
                min(0.65, 1.7 * error)
            )

            self.drive(speed, angular_speed)

        return False

    def change_state(self, new_state):

        self.drive()

        rospy.loginfo(
            "STATE: %s -> %s",
            self.state,
            new_state
        )

        self.state = new_state

    def control_loop(self, event):

        if (
            self.x is None
            or self.yaw is None
            or self.front is None
            or self.goals is None
            or self.start_y is None
        ):
            return

        if self.state == "EXIT_ROOM":

            if self.exit_room_step():
                self.change_state("GOAL_1")

        elif self.state == "GOAL_1":

            if self.go_to_goal_step(*self.goals[0]):
                self.change_state("GOAL_2")

        elif self.state == "GOAL_2":

            if self.go_to_goal_step(*self.goals[1]):
                self.change_state("DYNAMIC")

        elif self.state == "DYNAMIC":

            self.go_to_goal_step(*self.goals[2])

        else:
            self.drive()


if __name__ == "__main__":

    rospy.init_node("hw2_navigator")

    HW2Navigator()

    rospy.spin()
