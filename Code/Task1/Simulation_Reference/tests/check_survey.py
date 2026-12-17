"""ROS-free regression checks for layout registration, ambiguity and room membership."""
from pathlib import Path
import math
import sys
import unittest

import cv2
import numpy as np
import yaml

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB/"scripts"))
from survey_geometry import Alignment, Floor, Grid, coverage_goal, forward_arc_clear, local_waypoint, marker_vector, rotation, turn_distances
from survey_measure import measure_entrance, verify_alignment
from survey_geometry import forward_turn_space, image_margin, measured_door_segment, parking_lanes, ray_through_door, rear_scan_clear, stable_wall_hits


class SurveyGeometry(unittest.TestCase):
    def test_short_measured_exit_rejects_unknown_cells_and_an_off_centre_start(self):
        data = np.zeros((60,60),dtype=np.int8)
        centre = np.array([1.3,1.3])
        normal = np.array([0.,1.])
        def segment(offset):
            return measured_door_segment(Grid(data,[0.,0.],.05),centre+offset,centre,normal,
                                         -.30,.425,(.13,.11))
        np.testing.assert_allclose(segment([0.,.20]),[1.3,1.0])
        self.assertIsNone(segment([.12,.20]))
        self.assertIsNone(segment([0.,.60]))
        for obstacle in (-1,100):
            data[25:28,26] = obstacle
            self.assertIsNone(segment([0.,.20]))

    def test_forward_turn_space_requires_improving_clearance_over_whole_advance(self):
        blocked = np.zeros((120,120),bool)
        blocked[:,:44] = True
        p = np.array([.60,.60])
        def advance(yaw,remaining=.07):
            return forward_turn_space(p,yaw,remaining,.085,(.13,.11),np.zeros(2),.01,blocked)
        self.assertAlmostEqual(advance(0.),.045)
        self.assertEqual(advance(math.pi),0.)
        self.assertEqual(advance(0.,.01),0.)
        blocked[:,76:] = True
        self.assertEqual(advance(0.),0.)

    def test_parking_stays_on_the_entry_line_and_requires_room_depth(self):
        floor = Floor(LAB/"config/survey.yaml","auto")
        floor.measured_rooms["R3"] = np.array([.25,.9,1.6,1.8])
        fit = Alignment(0.,np.zeros(2),1.)
        door = {"axis":1,"inward":1,"jambs_map_xy":[[.3,.9],[.85,.9]]}
        pos = np.array([.575,1.04])
        data = np.zeros((100,100),dtype=np.int8)
        def goal():
            grid = Grid(data,[0.,0.],.025)
            return floor.parking_goal("R3",fit,grid,grid.reachable(pos),door,pos,(.15,.15))
        dest = goal()
        self.assertLess(abs(dest[0]-pos[0]),.025)
        self.assertGreater(dest[1]-.9,.30)
        data[47:49,:] = -1
        self.assertIsNone(goal())

    def test_parking_uses_distinct_turn_safe_stages_and_a_measured_open_passage(self):
        data = np.zeros((120,140),dtype=np.int8)
        data[:43,64:70] = 100
        data[77:,64:70] = 100
        door = {"jambs_map_xy":[[1.34,.86],[1.34,1.54]]}
        normal = np.array([1.,0.])
        def lanes():
            grid = Grid(data,[0.,0.],.02)
            return parking_lanes(grid,grid.reachable([.5,1.2]),door,normal,(.15,.15))
        choices = lanes()
        self.assertGreaterEqual(len(choices),2)
        for i,(stage,inner) in enumerate(choices):
            self.assertTrue(.25<=1.34-stage[0]<=.65)
            self.assertAlmostEqual(inner[0],1.50)
            self.assertAlmostEqual(inner[1],stage[1])
            self.assertLessEqual(abs(stage[1]-1.2),.12)
            for other,_ in choices[:i]:
                self.assertGreaterEqual(np.linalg.norm(stage-other),.14)
        for obstruction in (-1,100):
            data[43:77,66:68] = obstruction
            self.assertFalse(lanes())

    def test_labels_require_a_continuous_stopped_view(self):
        wall = np.array([1.,0.])
        hits = [(0,wall),(250000000,wall),(600000000,wall)]
        self.assertIsNotNone(stable_wall_hits(hits))
        self.assertIsNone(stable_wall_hits(hits[:2]+[(2000000000,wall)]))
        self.assertIsNone(stable_wall_hits(hits[:2]+[(600000000,wall+1.)]))

    def test_door_ray_and_full_image(self):
        camera = np.array([0.,0.])
        door = [[1.,-.25],[1.,.25]]
        self.assertTrue(ray_through_door(camera,np.array([2.,.2]),door))
        for xy in ([.8,0.],[2.,.49],[2.,1.],[-1.,0.],[0.,1.]):
            self.assertFalse(ray_through_door(camera,np.array(xy),door))
        square = np.array([[10,10],[60,10],[60,60],[10,60]])
        self.assertGreater(image_margin(square,100,80),.035)
        self.assertLess(image_margin(square-[9,0],100,80),.035)
        self.assertLess(image_margin(square[:3],100,80),0)

    def test_reverse_requires_measured_clear_rear_sector(self):
        ranges = np.ones(360)
        def safe(scan, start=0., yaw=0.):
            return rear_scan_clear(scan,start,np.pi/180,.04,4.,np.zeros(2),yaw,(.13,.11),.08)
        self.assertTrue(safe(ranges))
        for bad in (.12,0.,np.nan,np.inf,4.1):
            ranges[180] = bad
            self.assertFalse(safe(ranges))
        self.assertFalse(safe(np.ones(181),-np.pi/2))
        ranges[:] = 1.
        ranges[0] = .12
        self.assertFalse(safe(ranges,yaw=np.pi))
        self.assertTrue(safe(ranges))

    def setUp(self):
        self.floor = Floor(LAB/"config/survey.yaml",1.)
        meta = yaml.safe_load((LAB/"maps/arena.yaml").read_text())
        pgm = cv2.imread(str(LAB/"maps"/meta["image"]),cv2.IMREAD_GRAYSCALE)[::-1]
        # A range sensor measures the face exposed to free space, never wall cores.
        free = pgm==254
        visible = cv2.dilate(free.astype("uint8"),np.ones((3,3),np.uint8)) > 0
        self.data = np.where(free,0,np.where((pgm==0)&visible,100,-1))
        self.origin,self.res = meta["origin"][:2],meta["resolution"]

    def test_first_view_from_narrow_bay(self):
        # A 40 cm observed free strip is typical of a 50 cm bay seen on a
        # coarse LiDAR map. Its centre cells have only 20 cm of clearance.
        data = np.full((50, 45), -1)
        data[4:30, 13:21] = 0
        data[30:46, 4:31] = 0
        data[4:46, 32:44] = 0  # Separate observed area across an unknown strip.
        grid = Grid(data, [0, 0], .05)
        robot = grid.world([16, 10])
        candidates = grid.reachable(robot)
        self.assertTrue(len(candidates))
        self.assertTrue(np.all(grid.cells(candidates)[:, 0] < 31))
        goal = coverage_goal(grid, candidates, [robot])
        self.assertLessEqual(np.linalg.norm(goal-robot), .75)
        self.assertGreaterEqual(np.linalg.norm(goal-robot), .15)
        self.assertGreaterEqual(grid.clearance[tuple(grid.cells(goal)[::-1])], .20 - 1e-6)
        self.assertFalse(len(grid.reachable(grid.world([31, 10]))))

    def test_full_turn_needs_corner_clearance_on_both_sides(self):
        # 50 cm between a wall face and unknown space on the other side.
        raw = np.zeros((48, 48), np.uint8)
        raw[:, :10] = 254
        raw[:, 30:] = 255
        raw[:, 10:12] = 253
        points = np.array([[.50,.6], [.46,.6], [.5,.02], [-.1,.2]])
        distances = turn_distances(points,np.zeros(2),.025,raw >= 254,.34)
        np.testing.assert_allclose(distances,[.25,.21,.02,0],atol=1e-7)
        self.assertTrue(distances[0] > np.sqrt(2)*.15 > distances[1])

    def test_forward_centring_checks_motion_and_rejects_reverse(self):
        blocked = np.zeros((60,60),bool)
        blocked[:,34:] = True
        xy,origin = np.array([.65,.75]),np.zeros(2)
        self.assertFalse(forward_arc_clear(xy,0,.085,0,.15,origin,.025,blocked))
        self.assertTrue(forward_arc_clear(xy,np.pi/2,.06,0,.15,origin,.025,blocked))
        self.assertFalse(forward_arc_clear(xy,np.pi/2,-.02,0,.15,origin,.025,blocked))

    def test_turn_before_exiting_around_door_jamb(self):
        blocked = np.zeros((140,140),bool)
        blocked[65:76,:65] = True
        origin = np.zeros(2)
        start,end = np.array([.70,.40]),np.array([.70,1.05])
        waypoint = local_waypoint(start,end,origin,.01,blocked,.15)
        self.assertIsNotNone(waypoint)
        self.assertGreater(waypoint[0],start[0]+.08)
        # Closing this doorway must never yield a shortcut through the wall.
        blocked[65:76,:] = True
        self.assertIsNone(local_waypoint(start,end,origin,.01,blocked,.15))

    def test_rectangular_footprint_checks_its_orientation_in_a_gap(self):
        blocked = np.zeros((80,80),bool)
        blocked[:28] = True
        blocked[53:] = True
        xy,origin = np.array([.4,.405]),np.zeros(2)
        self.assertTrue(forward_arc_clear(xy,0,.02,0,(.13,.11),origin,.01,blocked))
        self.assertFalse(forward_arc_clear(xy,np.pi/2,.02,0,(.13,.11),origin,.01,blocked))

    def test_registered_rooms_use_live_free_space(self):
        # A completely unrelated map origin must not change room identities.
        shift = np.array([8.2,-6.3])
        grid = Grid(self.data,np.asarray(self.origin)+shift,self.res)
        fit,reason = self.floor.register(grid)
        self.assertIsNotNone(fit,reason)
        import json
        geom = json.loads((LAB/"config/static/arena.json").read_text())
        tr = geom["world_from_arena"]
        centre = np.array([3.17,4.75])
        oracle = rotation(tr["yaw_rad"])@centre + tr["translation_m"][:2]+shift
        np.testing.assert_allclose(fit.to_map(centre),oracle,atol=.13)
        available = grid.reachable(oracle)
        aisle = self.floor.aisle_goal(fit,grid,available,oracle)
        self.assertTrue(np.all(fit.to_floor(aisle) > self.floor.aisle[:2]))
        self.assertTrue(np.all(fit.to_floor(aisle) < self.floor.aisle[2:]))
        self.assertEqual(len(self.floor.rooms),8)
        for name in self.floor.rooms:
            goal = self.floor.room_goal(name,fit,grid,available)
            self.assertIsNotNone(goal,name)
            self.assertTrue(self.floor.interior(name,fit.to_floor(goal)))
            self.assertTrue(self.floor.interior(name,fit.to_floor(goal),.29))
            self.assertGreaterEqual(grid.clearance[tuple(grid.cells(goal)[::-1])],.24)

    def test_off_centre_pocket_in_a_measured_bay(self):
        self.floor.measured_rooms["R4"] = np.array([0.,0.,.48,1.])
        fit = Alignment(0.,np.zeros(2),1.)
        grid = Grid(np.zeros((30,30)),[0.,0.],.05)
        # All other cells have already been rejected by Grid.reachable.
        available = np.array([[.12,.82],[.52,.50]])
        np.testing.assert_allclose(self.floor.room_goal("R4",fit,grid,available),available[0])
        self.assertIsNone(self.floor.room_goal("R4",fit,grid,available[1:]))

    def test_one_wall_cannot_assign_room_numbers(self):
        data = np.full((80,80),-1)
        data[20:40,10:60] = 0
        data[40,10:60] = 100
        fit,_ = self.floor.register(Grid(data,[0,0],.05))
        self.assertIsNone(fit)
        fit,_ = Floor(LAB/"config/survey.yaml","auto").register(Grid(data,[0,0],.05))
        self.assertIsNone(fit)

    def test_auto_registration_on_rotated_metric_maps(self):
        import json
        walls = json.loads((LAB/"config/static/arena.json").read_text())["walls"]
        floor = Floor(LAB/"config/survey.yaml","auto")
        for scales,yaw in (([1.2,1.2],.61),([.82,.82],-1.19),([1.18,.86],2.04)):
            with self.subTest(scales=scales):
                oracle = Alignment(yaw,np.array([2.07,-1.18]),scales)
                delta = np.array([-.4,-.4])
                arena = np.array([[0.,0.],[0.,6.],[6.4,0.],[6.4,6.]])
                origin = np.min(oracle.to_map(arena),axis=0)+delta
                size = np.ceil((np.max(oracle.to_map(arena),axis=0)-delta-origin)/.04).astype(int)
                cells = np.indices(size[::-1]).reshape(2,-1)[::-1].T
                xy = oracle.to_floor(origin+(cells+.5)*.04)
                free = np.all((xy>floor.inner_lo)&(xy<floor.inner_hi),axis=1)
                for w in walls:
                    rect = np.asarray(w["bounds_m"])
                    free &= ~np.all((xy>rect[:2])&(xy<rect[2:]),axis=1)
                free = free.reshape(tuple(size[::-1]))
                faces = cv2.dilate(free.astype("uint8"),np.ones((3,3),np.uint8))>0
                grid = Grid(np.where(free,0,np.where(faces,100,-1)),origin,.04)
                fit,note = floor.register(grid)
                self.assertIsNotNone(fit,note)
                np.testing.assert_allclose(fit.scale,scales,rtol=.04)
                np.testing.assert_allclose(fit.to_map(arena),oracle.to_map(arena),atol=.15)
                self.assertTrue(verify_alignment(floor,grid,oracle))
                outside = np.pad(grid.data,25,constant_values=-1)
                outside[:,2:4] = 100
                contaminated = Grid(outside,origin-25*grid.res,grid.res)
                retained,note = floor.register(contaminated,oracle)
                self.assertIsNotNone(retained,note)
                np.testing.assert_allclose(retained.to_map(arena),oracle.to_map(arena),atol=.15)
                blocked = Grid(np.full(grid.data.shape,100),origin,grid.res)
                self.assertFalse(verify_alignment(floor,blocked,oracle))
                for name,entry in floor.entrances.items():
                    door = measure_entrance(grid,fit,entry)
                    self.assertIsNotNone(door,name)
                    axis = 0 if entry[0] in ("north","south") else 1
                    self.assertAlmostEqual(door["width_m"],(entry[3]-entry[2])*scales[axis],delta=.17)

    def test_measured_door_respects_footprint_and_requires_two_wall_faces(self):
        data = np.zeros((50,50),dtype=np.int8)
        data[20:25,:20] = 100
        data[20:25,28:] = 100
        fit = Alignment(0.,np.zeros(2),1.)
        entrance = ("north",1.,1.,1.4)
        def measure(minimum):
            return measure_entrance(Grid(data,[0.,0.],.05),fit,entrance,minimum)
        self.assertIsNotNone(measure(.36))
        self.assertIsNone(measure(.48))
        data[20:25,28:] = -1
        self.assertIsNone(measure(.36))

    def test_exterior_free_rays_do_not_hide_measured_walls(self):
        # Thin arena walls allow RTAB to mark some cells outside the floor free.
        data = np.pad(self.data,12,constant_values=-1)
        data[:10,::3] = 0
        data[-10:,::3] = 0
        data[::3,:10] = 0
        data[::3,-10:] = 0
        grid = Grid(data,np.asarray(self.origin)-12*self.res,self.res)
        fit,reason = self.floor.register(grid)
        self.assertIsNotNone(fit,reason)

    def test_ray_stops_at_unknown_or_first_wall(self):
        data = np.zeros((30,60))
        data[:,30] = 100
        grid = Grid(data,[0,0],.05)
        hit = grid.wall_in_view(np.array([.4,.5]),0)
        self.assertLess(abs(hit[0]-1.41),.04)
        data[:,20] = -1
        self.assertIsNone(Grid(data,[0,0],.05).wall_in_view(np.array([.4,.5]),0))

    def test_refine_observed_marker_corners_before_rejecting_pose(self):
        pixels = np.array([[356.,191.],[560.,192.],[565.,394.],[353.,393.]])
        vec = marker_vector(pixels,854,480,np.pi/3,.18)
        self.assertIsNotNone(vec)
        self.assertTrue(.60 < vec[0] < .70)
        pixels[2] += [60.,45.]
        self.assertIsNone(marker_vector(pixels,854,480,np.pi/3,.18))

    def test_side_wall_marker_preserves_depth_and_left_right(self):
        side = .18
        half = side/2
        board = np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]])
        yaw = .65
        orient = np.array([[np.cos(yaw),0.,-np.sin(yaw)],[0.,-1.,0.],
                           [-np.sin(yaw),0.,-np.cos(yaw)]])
        k = np.array([[554.26,0.,319.5],[0.,554.26,239.5],[0.,0.,1.]])
        pixels,_ = cv2.projectPoints(board,cv2.Rodrigues(orient)[0],np.array([.28,.02,2.2]),k,None)
        vector = marker_vector(pixels,640,480,np.pi/3,side)
        np.testing.assert_allclose(vector,[2.2,-.28],atol=.01)


if __name__ == "__main__":
    unittest.main()
