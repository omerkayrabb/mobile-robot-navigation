import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from hw3_logic import sector, covariance_ok, event_for_robot, parse_goal, scan_points, motion_clear, escape_command

class GeometryTests(unittest.TestCase):
    def scan(self, origin=0, value=5.0):
        return NS(ranges=[value]*360, angle_min=origin, angle_increment=math.pi/180,range_min=0.12,range_max=15.)
    def test_reported_front_left_close_point_can_escape_backward(self):
        s=self.scan()
        for degree,r in [(63,.122),(62,.124),(59,.125),(61,.131),(58,.132),(56,.134),(60,.135),(55,.138)]:
            s.ranges[degree]=r
        for degree in range(160,201):s.ranges[degree]=.879
        points=scan_points(s,(-.032,0.,0.))
        self.assertFalse(motion_clear(points,.04,0.))
        self.assertTrue(motion_clear(points,-.04,0.))
        self.assertEqual(escape_command(points,s),(-.04,0.))
    def test_sidewall_does_not_block_safe_in_place_turn(self):
        self.assertTrue(motion_clear([(.02,.12)],0.,-.35))
    def test_footprint_overlap_stops_even_rotation(self):
        self.assertFalse(motion_clear([(.01,.10)],0.,-.35))
    def test_swept_body_detects_obstacle_outside_front_cone(self):
        self.assertFalse(motion_clear([(.20,.10)],.12,0.))
    def test_escape_does_not_reverse_into_rear_obstacle(self):
        s=self.scan();s.ranges[180]=.15
        v,w=escape_command([(.02,.12),(-.15,0)],s)
        self.assertEqual(v,0.)
        self.assertLess(w,0.)
    def test_tf_offset_changes_distance_from_robot_center(self):
        s=self.scan(value=float('inf'));s.ranges[0]=.20
        self.assertAlmostEqual(scan_points(s,(-.032,0,0))[0][0],.168)
    def test_existing_close_obstacle_cannot_be_approached(self):
        self.assertFalse(motion_clear([(.12,0.)],.01,0.))
        self.assertTrue(motion_clear([(.12,0.)],-.01,0.))
    def test_angles_both_conventions(self):
        for start in (0,-math.pi):
            s=self.scan(start)
            i=round(((-math.pi/2-start)%(2*math.pi))/s.angle_increment)%360
            s.ranges[i]=0.4
            self.assertAlmostEqual(sector(s,-math.pi/2,.2),.4)
            self.assertEqual(sector(s,0,.2),5.)
    def test_invalid_forward_data_blocks(self):
        for val in (float('nan'),0.,-float('inf')):
            self.assertEqual(sector(self.scan(value=val),0,.2),0.)
    def test_positive_infinity_clear(self):
        self.assertEqual(sector(self.scan(value=float('inf')),0,.2),15.)
    def test_correlated_uncertainty(self):
        c=[0.]*36;c[0]=c[7]=.10;c[35]=.03
        self.assertTrue(covariance_ok(c,.16,.06))
        c[1]=c[6]=.09
        self.assertFalse(covariance_ok(c,.16,.06))
    def test_invalid_covariance(self):
        c=[0.]*36
        for v in (-1,float('nan'),float('inf')):
            c[0]=v
            self.assertFalse(covariance_ok(c,.16,.06))
    def test_other_students_do_not_complete(self):
        self.assertEqual(event_for_robot({'robot_name':'sude_elcan_tb3','event':'goal_reached_killed'},'omer_bekar_tb3'),(False,False))
    def test_only_exact_admin_completion(self):
        self.assertEqual(event_for_robot({'robot_name':'omer_bekar_tb3','event':'goal_reached_killed'},'omer_bekar_tb3'),(True,True))
        self.assertEqual(event_for_robot({'robot_name':'omer_bekar_tb3','event':'despawn'},'omer_bekar_tb3'),(True,False))
        self.assertEqual(event_for_robot({'robot_name':'omer_bekar_tb3_other','event':'goal_reached_killed'},'omer_bekar_tb3'),(False,False))
    def test_goal_validation(self):
        self.assertEqual(parse_goal({'x':1,'y':2,'yaw':0}),(1.,2.,0.))
        for data in ({'x':float('nan'),'y':2,'yaw':0},{'x':1,'y':2}):
            with self.assertRaises((ValueError,KeyError)): parse_goal(data)

# Minimal ROS substitutes exercise controller decisions without claiming ROS integration.
class Twist:
    def __init__(self):
        self.linear=NS(x=0.,y=0.,z=0.);self.angular=NS(x=0.,y=0.,z=0.)
for name in ('actionlib','rosgraph','rospy','tf','actionlib_msgs.msg','geometry_msgs.msg','move_base_msgs.msg','nav_msgs.msg','sensor_msgs.msg','std_msgs.msg','std_srvs.srv'):
    sys.modules[name]=MagicMock()
sys.modules['geometry_msgs.msg'].Twist=Twist
sys.modules['rospy'].get_time.return_value=100.
sys.modules['rospy'].get_param.side_effect=lambda name,default=None:default
class MissingTransform(Exception):
    pass
for name in ('LookupException', 'ConnectivityException', 'ExtrapolationException'):
    setattr(sys.modules['tf'], name, MissingTransform)
spec=importlib.util.spec_from_file_location('navigator',ROOT/'scripts/hw3_navigator.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)

class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.n=mod.Navigator();self.n.started=0.
        self.n.state='LOCALIZE'
        self.n.tf_listener=MagicMock()
        self.n.sensors_fresh=lambda:True
        self.n.scan=GeometryTests().scan()
        self.n.odom=NS(pose=NS(pose=NS(position=NS(x=4.,y=0.))))
        self.n.origin=(0.,0.);self.n.distance=7.
        self.n.odom.pose.pose.orientation=NS()
        self.n.yaw=lambda orientation:0.
        self.n.laser_pose=(0.,0.,0.)
    def queued_scan(self, stamp):
        scan=GeometryTests().scan()
        scan.header=NS(stamp=NS(to_sec=lambda:stamp),frame_id='omer_bekar_tb3/base_scan')
        self.n.on_scan(scan)
        return scan
    def fake_motion(self):
        self.n.scan_motion=MagicMock(bad_streak=0)
        self.n.scan_motion.pose=(0.,0.,0.)
        self.n.scan_motion.predict.return_value=(0.,0.,0.)
        def update(scan, raw, laser, stamp):
            self.n.scan_motion.good_stamp=stamp
            return True
        self.n.scan_motion.update.side_effect=update
    def test_delayed_tf_uses_previous_timestamped_scan(self):
        older=self.queued_scan(99.8)
        self.queued_scan(100.)
        def lookup(target,source,stamp):
            if stamp.to_sec()>99.9:raise MissingTransform('future extrapolation')
            return (1.,2.,0.),(0.,0.,0.,1.)
        self.n.tf_listener.lookupTransform.side_effect=lookup
        mod.tf.transformations.euler_from_quaternion.return_value=(0.,0.,.2)
        scan,pose=self.n.scan_with_transform(100.)
        self.assertIs(scan,older)
        self.assertEqual(pose,(1.,2.,.2))
        self.assertAlmostEqual(self.n.scan_tf_age,.2)
    def test_delayed_tf_does_not_starve_as_new_scans_arrive(self):
        self.fake_motion()
        self.n.explorer=MagicMock(mode='EXPLORE_FRONTIER')
        self.n.explorer.command.return_value=(.1,0.)
        self.queued_scan(99.8)
        for now in (100.,100.2,100.4,100.6):
            latest=self.queued_scan(now)
            def lookup(target,source,stamp):
                if stamp.to_sec()>now-.1:raise MissingTransform('future extrapolation')
                return (0.,0.,0.),(0.,0.,0.,1.)
            self.n.tf_listener.lookupTransform.side_effect=lookup
            self.assertEqual(self.n.room_exit(now),(.1,0.))
            # Collision handling must not receive the buffered older scan.
            self.assertIs(self.n.explorer.command.call_args.args[0],latest)
        self.assertEqual(self.n.explorer.integrate.call_count,4)
    def test_stale_transformable_scan_still_stops(self):
        self.queued_scan(99.)
        self.assertEqual(self.n.room_exit(100.),(0.,0.))
        self.n.tf_listener.lookupTransform.assert_not_called()
    def test_encoder_heading_drift_alone_is_not_an_amcl_jump(self):
        import numpy as np
        self.n.state='NAVIGATE'
        self.n.yaw=lambda q:q.z
        self.n.scan_motion.history.extend([(99.8,np.array([0.,0.,0.])),(100.,np.array([.1,0.,0.]))])
        def pose(stamp,x):
            return NS(header=NS(stamp=NS(to_sec=lambda:stamp)),
                      pose=NS(pose=NS(position=NS(x=x,y=2.),orientation=NS(z=0.)),covariance=[0.]*36))
        self.n.evaluate_pose(pose(99.8,1.))
        self.n.odom.pose.pose.orientation=NS(z=1.)
        self.n.odom.pose.pose.position.x=9.
        self.n.evaluate_pose(pose(100.,1.1))
        self.assertFalse(self.n.navigation_pose_jump)
        np.testing.assert_allclose(self.n.previous_correction,(1.,2.,0.))
    def test_missing_scan_history_clears_confidence(self):
        self.n.state='LOCALIZE';self.n.stable_samples=8;self.n.stable_since=90.
        self.n.map_match=(1.,1.)
        self.n.evaluate_pose(NS(header=NS(stamp=NS(to_sec=lambda:100.)),pose=NS(pose=NS())))
        self.assertEqual(self.n.stable_samples,0)
        self.assertEqual(self.n.map_match,(0.,0.))
    def test_amcl_callback_waits_for_matching_scan_motion(self):
        msg=NS(header=NS(stamp=NS(to_sec=lambda:100.)))
        self.n.evaluate_pose=MagicMock()
        self.n.on_pose(msg)
        self.n.scan_motion.good_stamp=99.8
        self.n.process_pending_poses()
        self.n.evaluate_pose.assert_not_called()
        self.n.scan_motion.good_stamp=100.
        self.n.process_pending_poses()
        self.assertIs(self.n.evaluate_pose.call_args.args[0],msg)
        self.assertEqual(len(self.n.pending_poses),0)
    def test_pose_map_check_uses_timestamp_matched_scan(self):
        import numpy as np
        older=self.queued_scan(100.)
        self.queued_scan(100.6)
        self.n.scan_motion.history.append((100.,np.zeros(3)))
        self.n.map_check=MagicMock()
        self.n.map_check.score.return_value=(1.,1.)
        msg=NS(header=NS(stamp=NS(to_sec=lambda:100.)),
               pose=NS(pose=NS(position=NS(x=1.,y=2.),orientation=NS()),covariance=[0.]*36))
        self.n.evaluate_pose(msg)
        self.assertIs(self.n.map_check.score.call_args.args[0],older)
    def test_missing_all_transforms_still_stops(self):
        self.queued_scan(100.)
        self.n.tf_listener.lookupTransform.side_effect=MissingTransform('missing odom frame')
        self.assertEqual(self.n.room_exit(100.),(0.,0.))
        self.assertEqual(self.n.scan_tf_error,'missing odom frame')
    def test_buffered_scan_is_not_integrated_twice(self):
        self.fake_motion()
        self.queued_scan(99.8)
        self.n.tf_listener.lookupTransform.return_value=((0.,0.,0.),(0.,0.,0.,1.))
        self.n.explorer=MagicMock(mode='EXPLORE_FRONTIER')
        self.n.explorer.command.return_value=(.1,0.)
        self.n.room_exit(100.)
        self.n.room_exit(100.1)
        self.assertEqual(self.n.explorer.integrate.call_count,1)
    def test_all_invalid_scan_never_allows_rotation(self):
        self.n.scan=GeometryTests().scan(value=float('nan'))
        self.n.safe_command(.12,.35)
        msg=self.n.cmd_pub.publish.call_args.args[0]
        self.assertEqual(msg.linear.x,0.);self.assertEqual(msg.angular.z,0.)
    def test_positive_infinity_scan_allows_clear_forward_motion(self):
        self.n.scan=GeometryTests().scan(value=float('inf'))
        self.n.safe_command(.12,0.)
        msg=self.n.cmd_pub.publish.call_args.args[0]
        self.assertEqual(msg.linear.x,.12)
    def test_controller_escapes_reported_front_left_obstacle(self):
        self.n.state='LOCALIZE'
        self.n.laser_pose=(-.032,0.,0.)
        self.n.scan.ranges[63]=.122
        self.n.safe_command(.12,0.)
        msg=self.n.cmd_pub.publish.call_args.args[0]
        self.assertLess(msg.linear.x,0.)
        self.assertEqual(msg.angular.z,0.)
        self.assertEqual(self.n.wall_mode,'ESCAPE_NEAR_OBSTACLE')
    def test_navigation_does_not_invent_escape_commands(self):
        self.n.state='NAVIGATE';self.n.laser_pose=(-.032,0.,0.)
        self.n.scan.ranges[63]=.122
        self.n.safe_command(.12,0.)
        msg=self.n.cmd_pub.publish.call_args.args[0]
        self.assertEqual(msg.linear.x,0.)
        self.assertIsNone(self.n.recovery_start)
    def test_safety_blocks_forward_obstacle(self):
        self.n.scan.ranges[0]=.2
        self.n.safe_command(.18,.2)
        msg=self.n.cmd_pub.publish.call_args.args[0]
        self.assertEqual(msg.linear.x,0.)
        self.assertEqual(msg.angular.z,.2)
    def test_stale_data_stops_motion(self):
        self.n.sensors_fresh=lambda:False
        self.n.safe_command(.18,.5)
        msg=self.n.cmd_pub.publish.call_args.args[0]
        self.assertEqual(msg.linear.x,0.);self.assertEqual(msg.angular.z,0.)
    def test_spinning_is_not_exploration(self):
        self.n.corridor_seen=True
        self.n.odom.pose.pose.position.x=.1
        self.assertFalse(self.n.exploration_ready(100.))
    def test_exploration_requires_corridor_hint(self):
        self.assertFalse(self.n.exploration_ready(100.))
        self.n.corridor_seen=True
        self.assertTrue(self.n.exploration_ready(100.))
    def test_admin_event_required(self):
        self.n.state='NAVIGATE';self.n.spawn_requested=True;self.n.goal_sent=True
        self.n.on_event(NS(data=json.dumps({'robot_name':'sude_elcan_tb3','event':'goal_reached_killed'})))
        self.assertIsNone(self.n.arrival_event)
        self.n.on_event(NS(data=json.dumps({'robot_name':'omer_bekar_tb3','event':'goal_reached_killed'})))
        self.n.tick()
        self.assertEqual(self.n.state,'FINISHED')
        self.n.client.cancel_goal.assert_called()
    def test_actual_output_has_one_owner(self):
        tree=ET.parse(ROOT/'launch/hw3.launch')
        node=next(n for n in tree.findall('.//node') if n.attrib['name']=='move_base')
        remaps={n.attrib['from']:n.attrib['to'] for n in node.findall('remap')}
        self.assertEqual(remaps['cmd_vel'],'/$(arg robot_name)/navigation_cmd_vel')
    def test_recording_topic_allowlist(self):
        tree=ET.parse(ROOT/'launch/hw3.launch')
        rec=next(n for n in tree.findall('.//node') if n.attrib['pkg']=='rosbag')
        # launch substitutions include spaces, so compare the literal topic suffix.
        args=rec.attrib['args'].split('$(arg bag_file) ',1)[1]
        topics=args.replace('$(arg robot_name)','omer_bekar_tb3').split()
        expected={'/omer_bekar_tb3/'+s for s in ('odom','scan','cmd_vel','amcl_pose','map','move_base/goal','move_base/status')}
        expected.add('/hw3/events')
        self.assertEqual(set(topics),expected);self.assertEqual(len(topics),8)

class AlignmentTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        from hw3_alignment import MapConsistency
        from sim_room_exit import walls
        from hw3_explorer import line_cells
        grid=np.zeros((120,280),dtype=int)
        for x1,y1,x2,y2 in walls:
            a=(round((x1+1)/.05),round((y1+1)/.05))
            b=(round((x2+1)/.05),round((y2+1)/.05))
            for x,y in line_cells(a,b):grid[y,x]=100
        info=NS(resolution=.05,width=280,height=120,origin=NS(position=NS(x=-1.,y=-1.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
        self.check=MapConsistency(NS(info=info,data=grid.ravel().tolist()))
    def test_correct_pose_matches_map(self):
        from sim_room_exit import scan_world,walls
        score=self.check.score(scan_world(1,1,0,walls),(1,1,0),(-.032,0,0))
        self.assertGreater(score[0],.9);self.assertGreater(score[1],.9)
    def test_wrong_pose_fails_map_match(self):
        from sim_room_exit import scan_world,walls
        score=self.check.score(scan_world(1,1,0,walls),(9,3.5,0),(-.032,0,0))
        self.assertTrue(score[0]<.55 or score[1]<.85)
    def test_no_finite_returns_cannot_verify_pose(self):
        score=self.check.score(GeometryTests().scan(value=float('inf')),(1,1,0),(-.032,0,0))
        self.assertEqual(score,(0.,0.))
    def test_outside_map_pose_fails(self):
        from sim_room_exit import scan_world,walls
        score=self.check.score(scan_world(1,1,0,walls),(40,40,0),(-.032,0,0))
        self.assertEqual(score,(0.,0.))

class ClockResetAndEscapeTests(ControllerTests):
    """v7: clock reset, sim-time freshness, LOCAL_CLEARANCE/ESCAPE loop."""
    def stamped(self, stamp):
        return NS(to_sec=lambda:stamp)
    def setUp(self):
        super().setUp()
        mod.tf.transformations.quaternion_from_euler.return_value=(0.,0.,0.,1.)
    def test_backward_clock_jump_clears_time_state_and_enters_resync(self):
        self.n.last_clock=1750551.759
        self.n.explorer.last_map_time=1750551.7
        self.n.scan_motion.last_stamp=1750551.7
        mod.rospy.get_time.return_value=0.018
        try:
            self.n.tick()
        finally:
            mod.rospy.get_time.return_value=100.
        self.assertEqual(self.n.state,'RESYNC')
        self.assertEqual(self.n.clock_resets,1)
        self.assertIsNone(self.n.scan);self.assertIsNone(self.n.odom)
        self.assertEqual(self.n.explorer.last_map_time,-1e9)
        self.assertIsNone(self.n.scan_motion.last_stamp)
        self.assertEqual(self.n.distance,0.)
    def test_scan_stamp_going_backward_flags_clock_jump(self):
        self.queued_scan(1750551.7)
        self.assertFalse(self.n.clock_jump_seen)
        self.queued_scan(0.018)
        self.assertTrue(self.n.clock_jump_seen)
    def test_no_false_clock_jump_for_normal_progress(self):
        self.n.last_clock=99.9
        self.n.state='WAIT_SENSORS';self.n.sensors_fresh=lambda:False
        self.n.sensor_deadline=1e18
        self.n.tick()
        self.assertEqual(self.n.state,'WAIT_SENSORS');self.assertEqual(self.n.clock_resets,0)
    def test_resync_respawns_inactive_robot_and_reseeds_amcl(self):
        self.n.state='RESYNC';self.n.resync_start=__import__('time').monotonic()
        calls=[]
        def admin(action,timeout=30.0):
            calls.append(action)
            return json.dumps({'active':False}) if action=='status' else '{}'
        self.n.call_admin=admin
        self.n.sensors_fresh=lambda:True
        self.n.resync(5.0)
        self.assertEqual(calls,['status','spawn'])
        self.assertEqual(self.n.state,'LOCALIZE')
        self.n.initial_pub.publish.assert_called()
    def test_resync_does_not_respawn_active_robot(self):
        self.n.state='RESYNC';self.n.resync_start=__import__('time').monotonic()
        calls=[]
        self.n.call_admin=lambda a,timeout=30.0:(calls.append(a),json.dumps({'active':True}))[1]
        self.n.sensors_fresh=lambda:True
        self.n.resync(5.0)
        self.assertEqual(calls,['status'])
    def test_resync_times_out_instead_of_hanging(self):
        self.n.state='RESYNC';self.n.resync_start=__import__('time').monotonic()-1000
        self.n.resync(5.0)
        self.assertEqual(self.n.state,'ERROR')
    def test_sensor_freshness_uses_sim_time_not_wall_clock(self):
        n=self.n;del n.sensors_fresh
        n.sensors_fresh=mod.Navigator.sensors_fresh.__get__(n)
        t=__import__('time').monotonic()
        n.scan=NS(header=NS(stamp=self.stamped(99.9),frame_id='omer_bekar_tb3/base_scan'))
        n.odom=NS(header=NS(stamp=self.stamped(99.95)))
        n.scan_wall=n.odom_wall=t-8.   # slow simulator: old in wall time, fresh in sim time
        self.assertTrue(n.sensors_fresh())
        n.scan.header.stamp=self.stamped(97.)       # genuinely stale in sim time
        self.assertFalse(n.sensors_fresh())
        n.scan.header.stamp=self.stamped(1750551.7) # stamp from before a clock reset
        self.assertFalse(n.sensors_fresh())
        n.scan.header.stamp=self.stamped(99.9);n.scan_wall=t-60.  # dead publisher
        self.assertFalse(n.sensors_fresh())
    def test_escape_not_triggered_in_normal_wall_clearance(self):
        self.n.laser_pose=(0.,0.,0.)
        self.n.scan.ranges[90]=.19  # 19 cm: old code (<0.20) started ESCAPE here
        self.n.safe_command(.1,0.)
        self.assertIsNone(self.n.recovery_start)
    def test_escape_has_hysteresis_and_replans_on_exit(self):
        self.n.laser_pose=(0.,0.,0.)
        self.n.scan.ranges[90]=.14
        self.n.safe_command(.1,0.)
        self.assertIsNotNone(self.n.recovery_start)
        self.n.scan.ranges[90]=.17  # between enter(.15) and exit(.19): still escaping
        self.n.safe_command(.1,0.)
        self.assertIsNotNone(self.n.recovery_start)
        self.n.scan.ranges[90]=.20
        self.n.safe_command(.1,0.)
        self.assertIsNone(self.n.recovery_start)
        self.assertEqual(self.n.explorer.last_plan,-1e9)
    def test_escape_flip_reverses_fallback_rotation(self):
        s=GeometryTests().scan()
        pts=[(.02,.12),(-.15,0)];s.ranges[180]=.15
        a=escape_command(pts,s);b=escape_command(pts,s,0.,True)
        self.assertEqual(a[0],0.);self.assertEqual(a[1],-b[1])

class ExplorerStartCellTests(unittest.TestCase):
    def setUp(self):
        from hw3_explorer import RoomExplorer
        self.E=RoomExplorer
    def test_empty_grid_start_is_not_local_clearance(self):
        e=self.E();e.plan((0.,0.,0.),10.)
        self.assertNotEqual(e.mode,'LOCAL_CLEARANCE')
    def test_start_inside_planning_inflation_next_to_wall_still_plans(self):
        e=self.E()
        # wall 0.20 m to the left (inside .225 inflation, outside .13 hard zone)
        for ix in range(-30,31):e.grid[e.cell(ix*.1,.20)]=6
        for ix in range(-30,31):
            for iy in range(-20,2):
                c=e.cell(ix*.1,iy*.1)
                if c not in e.grid:e.grid[c]=-3
        e.plan((0.,0.,0.),10.)
        self.assertNotEqual(e.mode,'LOCAL_CLEARANCE')
        self.assertTrue(e.path)
    def test_truly_blocked_start_is_local_clearance(self):
        e=self.E();e.grid[e.cell(.05,0.)]=6
        e.plan((0.,0.,0.),10.)
        self.assertEqual(e.mode,'LOCAL_CLEARANCE')

if __name__=='__main__':unittest.main(verbosity=2)
