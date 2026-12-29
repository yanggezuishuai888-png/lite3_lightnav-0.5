"""Offline regression cases for the base_link tracker, independent of ROS."""
from math import cos, sin, hypot, radians, pi
import unittest
from lite3_lightnav.geometry import (tracking_decision, to_odom, TurnGate, ramp_velocity, braking_velocity)

BASE = (0., 0., 0.)
LINE = tuple((.15*i, 0., 0.) for i in range(1, 11))
# Rounded local shape from the hallway run, prediction 265.
RIGHT = [(x, y, radians(a)) for (x, _, _), y, a in zip(
    LINE, [0., 0., .001, .001, -.003, -.013, -.028, -.051, -.078, -.108],
    [0., 0., -.07, -.77, -2.53, -4.75, -7.37, -9.93, -11.58, -11.51])]


def decide(pts, speed=.3, rotating=False):
    return tracking_decision(pts, BASE, .30, .30, speed=speed, rotating=rotating, origin=BASE)


def ray(deg):
    a = radians(deg)
    return [(x*cos(a), x*sin(a), a) for x, _, _ in LINE]


class RecordedPredictionTests(unittest.TestCase):
    def test_report_tracks_bend_and_respects_model_stop(self):
        import csv
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from scripts.check_tracking import inspect_predictions

        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            output = folder / "report.csv"
            for i in (0, 1):
                data = dict(waypoints=RIGHT, horizon=len(RIGHT), fps=10, is_stop=bool(i))
                (folder / f"vln-{i:04}.json").write_text(json.dumps(data))
            counts, extended = inspect_predictions(folder, .3, output)
            self.assertEqual(counts, {"forward": 1, "model_stop": 1})
            self.assertEqual(extended, 1)
            with output.open(newline="") as fp:
                bend, stop = list(csv.DictReader(fp))
            self.assertAlmostEqual(float(bend["lookahead_m"]), 1.4)
            self.assertLess(float(bend["curvature_per_m"]), 0.)
            self.assertEqual(float(stop["target_v_mps"]), 0.)
            self.assertEqual(inspect_predictions(folder, .1)[1], 0)
            with self.assertRaises(FileExistsError):
                inspect_predictions(folder, .1, output)

    def test_invalid_frame_does_not_leave_partial_report(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from scripts.check_tracking import inspect_predictions

        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            output = folder / "report.csv"
            (folder / "vln-0000.json").write_text("{}")
            with self.assertRaisesRegex(ValueError, "vln-0000"):
                inspect_predictions(folder, .3, output)
            self.assertFalse(output.exists())


class GeometryTests(unittest.TestCase):
    def test_gentle_bend_steers_early_in_either_direction(self):
        for side in (-1, 1):
            pts = [(x, y*side, a*side) for x, y, a in RIGHT]
            d = decide(pts)
            self.assertTrue(d.extended_lookahead)
            self.assertAlmostEqual(d.lookahead_m, 1.4)
            self.assertAlmostEqual(hypot(*d.target_xy), 1.4)
            self.assertLess(d.velocity[1]*side, 0.)
            self.assertAlmostEqual(d.velocity[1], d.velocity[0]*d.curvature)
            self.assertLessEqual(d.velocity[0], decide(pts, rotating=True).velocity[0])
            self.assertLessEqual(abs(d.velocity[1]), .30)

    def test_gentle_bend_speed_feedback_and_pose(self):
        origin = (2., 4., pi/2)
        d = tracking_decision(to_odom(origin, RIGHT), (2.,4.1,pi/2),
                              .3,.3, speed=.28, origin=origin)
        self.assertTrue(d.extended_lookahead)
        self.assertAlmostEqual(d.lookahead_m, 1.36)
        self.assertLess(d.velocity[1], 0.)
        self.assertEqual(decide(RIGHT, speed=0.).lookahead_m, .25)
        self.assertFalse(decide(RIGHT, rotating=True).extended_lookahead)

    def test_long_lookahead_bounded_by_speed_and_remaining_path(self):
        for speed, distance in [(.15,1.10), (.225,1.25), (.30,1.40), (.32,1.40)]:
            self.assertAlmostEqual(decide(RIGHT, speed).lookahead_m, distance)
        self.assertFalse(decide(RIGHT, .14).extended_lookahead)
        d = decide(RIGHT[:-1])
        self.assertTrue(d.extended_lookahead)
        self.assertAlmostEqual(d.lookahead_m, hypot(*RIGHT[-2][:2]))
        self.assertAlmostEqual(d.target_xy[0], RIGHT[-2][0])
        self.assertLess(d.velocity[1], -.02)

    def test_long_lookahead_rejects_corner_cutting(self):
        # Endpoint direction alone looks plausible, but the arc would skip the approach.
        pts = list(LINE[:7]) + [(1.2,-.065,-.3),(1.35,-.14,-.4),(1.5,-.22,-.5)]
        d = decide(pts)
        self.assertFalse(d.extended_lookahead)
        self.assertAlmostEqual(d.lookahead_m, .45)

    def test_no_extension_on_uncertain_or_sharp_paths(self):
        for pts in [LINE, RIGHT[:7], RIGHT[:-1]+[(1.5,-.1,+.2)],
                    RIGHT[:-1]+[(1.5,-.1,-.8)], RIGHT[:-1]+[(1.2,-.1,-.2)],
                    RIGHT[:-1]+[(1.5,-.35,-.2)], RIGHT[:-1]+[(1.5,-.04,-.2)],
                    [(x,y,0.) for x,y,_ in RIGHT]]:
            with self.subTest(end=pts[-1]):
                self.assertFalse(decide(pts).extended_lookahead)

    def test_dynamic_preview(self):
        for speed, dist in [(0.,.25),(.2,.3),(.3,.45),(.6,.55)]:
            d = decide(LINE,speed)
            self.assertAlmostEqual(d.lookahead_m,dist)
            self.assertAlmostEqual(d.target_xy[0], dist)
            self.assertEqual(d.velocity, (.3,0.))

    def test_right_turn_interpolation(self):
        pts = [(x,y,0.) for x,y in [(.132,-.023),(.271,-.075),(.401,-.149),
                                      (.525,-.235),(.647,-.325),(.765,-.417)]]
        d = decide(pts)
        self.assertEqual(d.target_index,3)
        self.assertAlmostEqual(hypot(*d.target_xy), .45)
        self.assertAlmostEqual(d.velocity[0],.188,delta=.002)
        self.assertAlmostEqual(d.velocity[1],-.30)
        self.assertAlmostEqual(d.velocity[0]*d.curvature, d.velocity[1])
        mirrored = decide([(x,-y,-a) for x,y,a in pts])
        self.assertAlmostEqual(mirrored.velocity[1],.30)

    def test_preview_reduces_speed_not_heading(self):
        line = decide(LINE)
        future = decide([(x,y,0. if x < .6 else .6) for x,y,_ in LINE])
        self.assertLess(future.velocity[0],line.velocity[0])
        self.assertEqual(future.velocity[1],0.)
        curve = decide([(x,max(x-.6,0.)*.6,0.) for x,y,_ in LINE])
        self.assertLess(curve.velocity[0],line.velocity[0])
        self.assertEqual(curve.velocity[1],0.)

    def test_lag_and_global_pose(self):
        origin = (3.,5.,pi/2)
        d = tracking_decision(to_odom(origin,LINE),(3.,5.1,pi/2),.3,.3,
                              speed=.3,origin=origin)
        self.assertAlmostEqual(d.target_xy[0],.45)
        self.assertAlmostEqual(d.target_xy[1],0.)
        self.assertEqual(d.target_index,3)

    def test_short_stop_and_invalid(self):
        self.assertEqual(decide([]).kind,'none')
        self.assertEqual(decide([(-1.,0.,0.)]).kind,'none')
        self.assertEqual(decide([(0.,0.,0.)]*10).kind,'none')
        self.assertEqual(decide([(float('nan'),0.,0.)]).kind,'none')
        self.assertLess(decide([(.09,0.,0.)]).velocity[0],.07)
        self.assertEqual(decide([(.15,0.,0.)]*5).target_xy,(.15,0.))

    def test_hysteresis_and_distinct_predictions(self):
        gate = TurnGate()
        self.assertFalse(gate.update(decide(ray(60)),1,True))
        self.assertFalse(gate.update(decide(ray(60)),1,True))
        self.assertFalse(gate.update(decide(ray(-60)),2,True))
        self.assertFalse(gate.update(decide(ray(-60)),3,False))
        self.assertTrue(gate.update(decide(ray(-60)),3,True))
        self.assertEqual(decide(ray(-25),rotating=False).kind,'forward')
        self.assertEqual(decide(ray(-25),rotating=True).kind,'turn')
        self.assertFalse(gate.update(decide(ray(-10),rotating=True),4,True))
        self.assertFalse(gate.rotating)

    def test_rotation_prefix_before_walking_behind(self):
        # Reproduces the pattern found in dec07-full / vln-0862.
        pts = [(0., .005, i*.315) for i in range(1,7)]
        pts += [(-.075, .144, 2.087), (-.30, .513, 2.139)]
        d = decide(pts)
        self.assertEqual((d.kind,d.velocity), ('turn',(0.,.3)))
        self.assertEqual(decide(pts[6:]).kind, 'none')
        self.assertEqual(decide(pts[:6]+[(-.3,-.5,-2.)]).kind, 'none')

    def test_lateral_requires_matching_yaw(self):
        d = decide(ray(-90))
        self.assertEqual(d.kind, 'turn')
        self.assertEqual(d.velocity, (0.,-.3))
        self.assertEqual(decide([(0.,.2,0.),(0.,.5,0.)]).kind,'none')
        self.assertEqual(decide([(0.,.2,-pi/2)]).kind,'none')

    def test_yaw_wrap_and_passed_turn_points(self):
        for sign in [1.,-1.]:
            pts = [(0.,0.,radians(a)*sign) for a in (12, 35, 90, 175, -175)]
            self.assertGreater(decide(pts).velocity[1]*sign,0.)
            pts = [(0.,0.,radians(a)*sign) for a in (-18, 0, 16, 36)]
            self.assertGreater(decide(pts).velocity[1]*sign,0.)

    def test_regular_ramps_and_stop(self):
        cmd = (0.,0.)
        for i in range(12):
            cmd = ramp_velocity(cmd,decide(LINE),.05)
            self.assertAlmostEqual(cmd[0],(i+1)*.025)
        turn = ramp_velocity(cmd,decide(ray(60)),.05)
        self.assertEqual(turn,(0.,.06))
        self.assertEqual(ramp_velocity(turn,decide([]),.05),(0.,0.))
        self.assertEqual(braking_velocity(LINE,BASE,(.3,-.1),(.15,.05),.5),(.15,0.))
