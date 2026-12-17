"""Exercise stop confirmation and recovery gates without a robot or a ROS graph."""
from collections import Counter, defaultdict, deque
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import Mock, patch
import sys
import math

import numpy as np
from geometry_msgs.msg import TransformStamped

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from survey_rooms import GoalStatus, Survey, revisit_limit
from survey_geometry import Grid, doorway_pair, framing_pose


class RecoveryTests(TestCase):
    def test_door_pair_requires_distinct_stops_wall_and_open_gap(self):
        door = {"jambs_map_xy":[[0.,-.20],[0.,.20]]}
        normal = np.array([1.,0.])
        def view(x,wall=(.35,0.),y=0.,start=1.):
            return ("door",np.array([x,y]),np.array(wall),[(start+i*.30)*1e9 for i in range(3)])
        first = view(-.30,start=0.)
        def pair(second):
            return doorway_pair([first,second],door,normal)
        np.testing.assert_allclose(pair(view(-.12)),[.35,0.])
        self.assertIsNone(doorway_pair([first],door,normal))
        self.assertIsNone(pair(view(-.29)))                     # same position, new heading
        self.assertIsNone(pair(view(-.12,start=.2)))            # overlapping frames
        self.assertIsNone(pair(view(-.12,wall=(.5,0.))))        # wall mismatch
        self.assertIsNone(pair(view(-.12,y=.4)))                # through jamb
        self.assertIsNone(pair(view(.08)))                      # not outside
        self.assertIsNone(pair(("door",*view(-.12)[1:3],[1.,2.,3.])))

    def test_framing_uses_lens_position_and_only_safe_candidates(self):
        points = np.array([[.25,0.],[.45,0.],[.50,0.],[.60,0.]])
        def select(choices):
            return framing_pose(choices,np.array([.25,0.]),np.zeros(2),np.array([.075,0.]))
        np.testing.assert_allclose(select(points),[.45,0.])
        self.assertIsNone(select(points[[0,3]]))
        self.assertIsNone(select(points[:0]))

    def test_strong_missing_door_hint_keeps_priority_after_two_rechecks(self):
        clue = dict(scanned=True,views=[],door_ids=[42])
        rooms = {"R1":dict(scanned=True,views=[]),"R4":clue}
        node = SimpleNamespace(floor=Mock(scale="auto"),grid=Mock(),rooms=rooms,
                               fruit={7:"R2",23:"R3"},doors=dict.fromkeys(rooms),
                               failed=defaultdict(list),rechecks=Counter(R4=2))
        node.has_missing_hint = lambda r:Survey.has_missing_hint(node,r)
        node.floor.room_goal.return_value = np.array([1.,0.])
        choices = Survey.room_choices(node,None,None,np.zeros(2))
        self.assertEqual(min(choices,key=lambda c:c[:-1])[-2],"R4")
        self.assertEqual(revisit_limit(clue,node.fruit),4)
        self.assertEqual(revisit_limit({"edge_ids":[42]},node.fruit),2)
        node.fruit[42]="R5"
        self.assertFalse(node.has_missing_hint(clue))
        self.assertFalse(Survey.room_choices(node,None,None,np.zeros(2)))

    def test_refocused_door_frames_remain_door_only_evidence(self):
        with TemporaryDirectory() as folder:
            node = SimpleNamespace(face=lambda yaw:True,still=1.,last_odom=2.,
                                   pending=deque(),hits=defaultdict(list),stable=defaultdict(list),
                                   robot=lambda:(np.zeros(2),0.),out=Path(folder),get_clock=Mock())
            node.get_clock.return_value.now.return_value.nanoseconds = 10**9
            def stopped_frame():
                stats = node.scan_stats
                stats["frames"] += 1
                stamp = 10**9+stats["frames"]*250_000_000
                stats["first_ns"] = stats["first_ns"] or stamp
                stats["last_ns"] = stamp
                node.hits[(7,"banana")].append((stamp,np.array([.7,.1])))
            node.step = stopped_frame
            self.assertTrue(Survey.observe_once(node,"R1","door_refocus",.2))
            self.assertEqual([v[0] for v in node.stable[(7,"banana")]],["door"])
            self.assertGreaterEqual(node.scan_stats["last_ns"]-node.scan_stats["first_ns"],2e9)
            self.assertTrue(Survey.observe_once(node,"R1","inside_threshold_refocus",.2))
            self.assertEqual([v[0] for v in node.stable[(7,"banana")]],["door","inside_threshold_refocus"])

    def test_guarded_turn_rate_is_bounded_by_clearance_and_stalled_odometry(self):
        for wall_distance,expected in ((None,.50),(.24,.42),(.13,0.)):
            with self.subTest(wall_distance=wall_distance):
                xy = np.array([.6,.6])
                blocked = np.zeros((120,120),dtype=bool)
                if wall_distance is not None:
                    blocked[:,round((xy[0]+wall_distance)/.01)] = True
                tr = TransformStamped()
                tr.header.stamp.sec = 1
                tr.transform.translation.x,tr.transform.translation.y = xy
                tr.transform.rotation.w = 1.
                node = SimpleNamespace(robot=lambda:(xy,0.),centre_speed=.085,centre_turn_rate=.50,
                                       turn_radius=math.hypot(.15,.15),half_extents=(.15,.15),
                                       turn_grid=(np.zeros(2),.01,blocked),turn_stamp=10**9,
                                       get_clock=Mock(),tf=Mock(),odom_frame="odom",base="base",
                                       approach_pub=Mock(),get_logger=Mock(),step=Mock())
                node.get_clock.return_value.now.return_value.nanoseconds = 10**9
                node.tf.lookup_transform.return_value = tr
                clock = [0.]
                def step():
                    clock[0]+=.04
                    self.assertLess(clock[0],4.)
                node.step.side_effect = step
                with patch("survey_rooms.time.monotonic",side_effect=lambda:clock[0]), \
                     patch("survey_rooms.local_waypoint",return_value=xy+[0.,.2]):
                    self.assertFalse(Survey.guarded_drive(node,xy+[0.,.35],"R3"))
                commands = [c.args[0] for c in node.approach_pub.publish.call_args_list]
                self.assertAlmostEqual(max(m.angular.z for m in commands),expected)
                self.assertTrue(all(m.linear.x==0. for m in commands))
                self.assertEqual(commands[-1].angular.z,0.)

    def test_completed_survey_waits_for_registration_without_an_exploration_goal(self):
        floor = Mock(scale="auto")
        floor.register.return_value = None,"clutter"
        node = SimpleNamespace(robot=lambda:(np.zeros(2),0.),floor=floor,fit=Mock(),
                               grid=Mock(),get_logger=Mock(),doors={},grid_stamp=10,
                               rooms={"R3":{"scanned":True,"fruit":"strawberry"}},
                               fruit={7:"R1",23:"R2",42:"R3"},target="strawberry",
                               move=Mock(),wait_for_recovery=Mock())
        with patch("survey_rooms.coverage_goal") as explore:
            self.assertFalse(Survey.survey_next(node))
        explore.assert_not_called()
        node.move.assert_not_called()
        node.wait_for_recovery.assert_called_once()

    def test_parking_wait_ignores_distant_open_cells(self):
        data = np.zeros((120,120),dtype=np.int8)
        data[28:33,38:43] = data[70:75,70:75] = 100
        pos,end = np.array([1.5,1.5]),np.array([3.,1.5])
        node = SimpleNamespace(grid=Grid(data,[0.,0.],.05),pose=lambda:(pos,0.),
                               turn_grid=None,robot=lambda:(pos,0.),failed={},rechecks={},
                               parking_footprint_clear=lambda:True)
        def wait(reason,changed):
            revised = data.copy()
            revised[70:75,70:75] = 0
            node.grid = Grid(revised,[0.,0.],.05)
            self.assertFalse(changed())
            node.grid = Grid(np.zeros_like(revised),[0.,0.],.05)
            self.assertTrue(changed())
        node.wait_for_recovery = wait
        with patch("survey_rooms.time.monotonic",side_effect=[0.,3.,6.]):
            Survey.wait_for_path(node,"parking blocked",towards=end)

    def test_overlapping_footprint_requires_two_fresh_clear_samples(self):
        data = np.full((40,40),100,dtype=np.int8)
        pos,end = np.array([.5,.5]),np.array([1.1,.8])
        node = SimpleNamespace(grid=Grid(data,[0.,0.],.05),pose=lambda:(pos,0.),
                               turn_grid=None,robot=lambda:(pos,0.),failed={},rechecks={},
                               turn_stamp=10**9, parking_footprint_clear=Mock(side_effect=[False,False,True,True,True]))
        def wait(reason,changed):
            node.grid = Grid(np.zeros_like(data),[0.,0.],.05)
            self.assertFalse(changed())
            self.assertFalse(changed())
            self.assertFalse(changed())
            node.turn_stamp+=500000000
            self.assertTrue(changed())
        node.wait_for_recovery = wait
        with patch("survey_rooms.time.monotonic",side_effect=[0.,3.,6.,9.,12.]):
            Survey.wait_for_path(node,"footprint blocked",towards=end)

    def test_parking_cannot_cut_from_another_room_when_its_exit_is_blocked(self):
        from survey_geometry import Alignment, Floor
        fit = Alignment(0.,np.zeros(2),1.)
        floor = Floor(Path(__file__).resolve().parents[1]/"config/survey.yaml","auto")
        door = {"axis":1,"inward":1,"jambs_map_xy":[[4.,3.9],[5.,3.9]]}
        node = SimpleNamespace(floor=floor,fit=fit,doors={"R3":door},get_logger=Mock(),
                               robot=lambda:(np.array([4.5,1.5]),0.),move=Mock(),
                               cross_door=Mock(return_value=False),guarded_drive=Mock())
        self.assertFalse(Survey.enter_for_parking(node,"R3"))
        node.cross_door.assert_called_once_with("R8",False)
        node.move.assert_not_called()
        node.guarded_drive.assert_not_called()

    def test_unassigned_marker_cannot_vote_or_steer_the_room_scan(self):
        stamp = 1000000000
        frame = dict(source_stamp_ns=stamp, image_width=854, image_height=480,
                     ids=[1], labels=[None], marker_corners=[[[30,30],[90,30],[90,90],[30,90]]])
        pos = np.zeros(2)
        node = SimpleNamespace(pending=deque([frame]),pose=lambda _: (pos,0.),phase="inside_0",
                               fit=SimpleNamespace(to_floor=lambda p:p),
                               floor=SimpleNamespace(interior=lambda *args:True),
                               angles=set(),current="R3",camera=(1.,pos,0.,.18),
                               grid=Mock(),scan_stats=Counter(),sightings={},hits={},tight_walls=[])
        node.grid.wall_in_view.return_value = None
        Survey.read_camera(node)
        self.assertEqual(1,node.scan_stats["unassigned_id_ignored"])
        self.assertFalse(node.sightings or node.hits or node.tight_walls)

    def test_outstanding_goal_blocks_resume_until_terminal_result(self):
        future = Mock()
        future.done.return_value = False
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = future
        cancel_reply = handle.cancel_goal_async.return_value
        cancel_reply.done.return_value = True
        acceptance = Mock()
        acceptance.done.return_value = False
        acceptance.result.return_value = handle
        node = SimpleNamespace(sending=acceptance,active=None,goal_result=None,
                               cancel_request=None,next_cancel=0.)
        with patch("survey_rooms.rclpy.ok",return_value=True):
            self.assertFalse(Survey.cancel(node,confirmed=False))
            acceptance.done.return_value = True
            self.assertFalse(Survey.cancel(node,confirmed=False))
            handle.cancel_goal_async.assert_called_once()
            future.done.return_value = True
            future.result.return_value.status = GoalStatus.STATUS_UNKNOWN
            self.assertFalse(Survey.cancel(node,confirmed=False))
            future.result.return_value.status = GoalStatus.STATUS_CANCELED
            self.assertTrue(Survey.cancel(node,confirmed=False))
            self.assertIsNone(node.active)

    def test_stale_sensors_report_independently(self):
        node = SimpleNamespace(last_camera=99.,last_odom=99.,last_scan=99.,last_map=91.,
                               pose=lambda: (np.zeros(2),0.))
        with patch("survey_rooms.time.monotonic",return_value=100.):
            self.assertEqual([],Survey.stale_inputs(node))
            node.last_scan = 96.
            self.assertEqual(1,len(Survey.stale_inputs(node)))
            self.assertIn("laser scan",Survey.stale_inputs(node)[0])
            node.last_odom = 90.
            node.last_camera = 88.
            node.last_map = 80.
            node.pose = lambda: None
            self.assertEqual(5,len(Survey.stale_inputs(node)))

    def test_stationary_fresh_data_required_after_stop(self):
        clock = [100.]
        node = SimpleNamespace(paused=False,pending=[],phase="inside_6",approach_pub=Mock(),
                               save=Mock(),get_logger=Mock(),room_in_progress="R3",
                               pending_rooms=lambda: ["R3"],cancel=Mock(return_value=True),
                               nav=Mock(),spin=Mock(),stale_inputs=lambda: [],still=99.,
                               last_odom=100.,stamp=4,odom_stamp=4,scan_stamp=4,deadline=200.,
                               get_clock=Mock())
        def tick(running):
            self.assertFalse(running)
            clock[0] += .1
            node.last_odom = clock[0]
            node.odom_stamp += 100000000
            node.scan_stamp += 100000000
            if clock[0] > 103.:
                node.stamp += 100000000
            self.assertLess(clock[0],105.)
        node.step = tick
        with patch("survey_rooms.time.monotonic",side_effect=lambda:clock[0]), \
             patch("survey_rooms.rclpy.ok",return_value=True):
            Survey.wait_for_recovery(node,"camera expired",phase="inside_6")
        self.assertGreater(clock[0],103.3)
        self.assertGreater(node.deadline,203.3)
        self.assertFalse(node.paused)
        self.assertEqual(["waiting_for_data","surveying"],[c.args[0] for c in node.save.call_args_list])
        node.approach_pub.publish.assert_called_once()

    def test_blocked_path_waits_for_new_free_cells(self):
        data = np.zeros((70,70),dtype=np.int8)
        data[30:33,30:33] = 100
        def grid(raster):
            return Grid(raster,[0.,0.],.05)
        position = np.array([1.5,1.5])
        node = SimpleNamespace(grid=grid(data),pose=lambda:(position,0.),turn_grid=None,
                               robot=lambda:(position,0.),failed={"R2":[0]},rechecks=Counter(),
                               blocked_turns={"R2":[position]})
        def wait(reason,changed):
            self.assertFalse(changed())
            node.grid = grid(data.copy())
            self.assertFalse(changed())
            node.grid = grid(np.zeros_like(data))
            self.assertTrue(changed())
        node.wait_for_recovery = wait
        with patch("survey_rooms.time.monotonic",side_effect=[0.,1.,3.,6.]):
            Survey.wait_for_path(node,"doorway blocked")
        self.assertEqual(node.failed,{})
        self.assertTrue(np.array_equal(node.visited,[position]))


if __name__ == "__main__":
    main()
