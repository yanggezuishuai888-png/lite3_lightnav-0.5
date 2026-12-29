"""Local regression tests. No HTTP, hardware, or real velocity publisher."""
from concurrent.futures import Future
import base64
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2
import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry

from scripts.review_stop import render
from lite3_lightnav.cloud_stream import Frame, CloudStream, CloudReady
from lite3_lightnav.geometry import tracking_decision
from lite3_lightnav.lite3_live import Lite3Live, FrameSampler, DEFAULT_INSTRUCTION

STRAIGHT = tuple((i / 10, 0., 0.) for i in range(1, 11))
STATIC = ((0., 0., 0.),) * 10


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


class TraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(domain_id=149)

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        args = SimpleNamespace(trace_dir=scratch.name, velocity_topic="/test_only/preview",
                               teleop_topic="/test_only/manual", trial=True, trial_seconds=3,
                               odom_source="leg", image_topic="/test_only/image", request_hz=5,
                               instruction=DEFAULT_INSTRUCTION, post_stop_seconds=3.)
        self.cloud = Mock()
        self.node = n = Lite3Live(args, self.cloud)
        self.addCleanup(n.destroy_node)
        self.addCleanup(n.close)
        self.path = n.trace.path
        n.velocity_pub = Mock()
        n.velocity_problem = lambda now: None
        n.dispatch = Mock()
        n.sampler = FrameSampler(10.)
        n.source_time = (True, time.monotonic())
        n.armed_until = time.monotonic() + 3.
        self.stamp = n.get_clock().now().nanoseconds - 180_000_000
        self.index = 0

    def predict(self, points, stop=False):
        n = self.node
        stamp = self.stamp + self.index * 60_000_000
        odom = Odometry()
        odom.header.stamp = Time(nanoseconds=stamp).to_msg()
        odom.pose.pose.orientation.w = 1.
        odom.header.frame_id, odom.child_frame_id = "odom", "base_link"
        n.on_odom(odom)
        msg = Image(width=640, height=480, step=640, encoding="mono8")
        msg.header.stamp = odom.header.stamp
        msg.data = bytes([self.index*70+10]) * (640*480)
        n.on_image(msg, {"source_timestamp": stamp})
        f = Frame(stamp, time.monotonic(), "mono8", 640, 480, 640, bytes(msg.data),
                  n.get_clock().now().nanoseconds)
        api = Mock(timings={'body_bytes': 100, 'parse_ms': 0.}, request_started_at=time.monotonic())
        api.predict.return_value = (200, dict(is_stop=stop, fps=10, horizon=len(points),
                                               waypoints=list(map(list, points))), 40, f'r{self.index}')
        stream = CloudStream("test", DEFAULT_INSTRUCTION)
        stream.api, stream.episode = api, n.generation
        pred = stream.predict(f, n.generation, time.monotonic()+1)
        self.assertEqual(pred.input_jpeg, base64.b64decode(stream.history[0]))
        self.index += 1
        return pred

    def deliver(self, pred):
        n = self.node
        f = Future()
        f.set_result(pred)
        n.future = (f, n.generation, pred.frame)
        n.on_cloud_ready()

    def test_model_stop_and_readonly(self):
        n = self.node
        self.deliver(self.predict(STRAIGHT))
        n.control_tick(time.monotonic())
        first = n.velocity_pub.publish.call_args.args[0].linear.x
        self.assertAlmostEqual(first, .025)  # first 50 ms of the start ramp
        trigger = self.predict(STATIC, True)
        latest = Image(width=640, height=480, step=640, encoding="mono8")
        latest.header.stamp = Time(nanoseconds=trigger.frame.stamp_ns+50000000).to_msg()
        latest.data = b'\xc0' * (640*480)
        n.on_image(latest, {'source_timestamp': 0})
        self.deliver(trigger)
        self.assertEqual(n.velocity_pub.publish.call_args.args[0].linear.x, 0.)
        count = n.velocity_pub.publish.call_count
        self.deliver(self.predict(STRAIGHT))
        self.assertEqual(n.velocity_pub.publish.call_count, count)
        self.assertTrue(n.ended)
        self.assertIsNone(n.plan)
        self.assertFalse(n.armed_until)
        n.trace.close()
        folder = self.path / 'stop-001'
        self.assertEqual((folder/'trigger.jpg').read_bytes(), trigger.input_jpeg)
        self.assertEqual(cv2.imread(str(folder/'latest.jpg'), 0).mean(), 192.)
        self.assertEqual(rows(folder/'stop.json')[0]['request_id'], 'r1')
        events = rows(folder/'window.jsonl')
        preds = [e for e in events if e['event']=='prediction']
        self.assertEqual([p['outcome'] for p in preds], ['aligned','model_stop','post_stop'])
        self.assertEqual([p['is_stop'] for p in preds], [False, True, False])
        report = render(folder).read_text()
        self.assertIn('id="trigger"', report)
        self.assertEqual(report.count('<svg '), 3)
        self.assertIn('post_stop', report)
        self.assertEqual(preds[0]['valid_count'], 10)
        self.assertEqual(preds[0]['waypoints'], list(map(list, STRAIGHT)))
        self.assertTrue(all((folder/p['image']).is_file() for p in preds))
        control = next(e for e in events if e['event']=='control')
        self.assertEqual(control['target_velocity'], [.3, 0.])
        self.assertEqual(control['command_velocity'], [first, 0.])
        self.assertEqual(control['lookahead_m'], .25)
        self.assertFalse(control['extended_lookahead'])

    def test_live_dispatch_deadline(self):
        n = self.node
        n.post_seconds = 0.48
        self.cloud.prepare.return_value = CloudReady(10, 'test-config', 10.)
        self.cloud.predict.return_value = self.predict(STRAIGHT)
        trigger = self.predict(STATIC, True)
        n.dispatch = Lite3Live.dispatch.__get__(n)
        self.deliver(trigger)
        n.future[0].result(timeout=1)
        n.on_cloud_ready()
        self.cloud.prepare.assert_called_once_with(1)
        self.assertTrue(n.ended)
        self.assertEqual(n.generation, 1)
        msg = Image(width=4, height=4, step=4, encoding="mono8")
        msg.data = bytes(16)
        msg.header.stamp = n.get_clock().now().to_msg()
        n.on_image(msg, {'source_timestamp':0})
        n.future[0].result(timeout=1)
        n.on_cloud_ready()
        self.assertIsNone(n.plan)
        self.assertFalse(n.armed_until)
        self.assertEqual(n.velocity_pub.publish.call_count, 1)
        time.sleep(0.5)
        msg.header.stamp = n.get_clock().now().to_msg()
        n.on_image(msg, {'source_timestamp':0})
        n.dispatch()
        self.assertEqual(self.cloud.predict.call_count, 1)
        self.assertIsNone(n.future)

    def test_no_target(self):
        n = self.node
        self.deliver(self.predict(STATIC))
        n.control_tick(time.monotonic())
        self.assertFalse(n.armed_until)
        self.assertFalse(n.ended)
        self.deliver(self.predict(STRAIGHT))
        n.trace.close()
        rows_ = rows(self.path/'stop-001'/'window.jsonl')
        ctl = next(e for e in rows_ if e['event']=='control')
        self.assertEqual(ctl['valid_count'], 0)
        self.assertEqual(ctl['target_velocity'], [0., 0.])
        self.assertEqual(rows_[-1]['valid_count'], 10)

    def test_no_extra_requests(self):
        n = self.node
        n.post_seconds = 0.
        self.deliver(self.predict(STATIC, True))
        Lite3Live.dispatch(n)
        self.assertIsNone(n.future)
        self.assertTrue(n.ended)

    def test_turn_confirmation_and_emergency_stop(self):
        n = self.node
        corner = tuple((.025*i, -.11*i, -1.35) for i in range(1,11))
        self.deliver(self.predict(corner))
        for _ in range(5):
            n.control_tick(time.monotonic())
        self.assertEqual(n.turn_gate.confirmations, 1)
        self.assertEqual(n.tracking_mode, "confirm_turn")
        self.assertEqual(n.last_velocity, (0.,0.))
        self.deliver(self.predict(corner))
        n.control_tick(time.monotonic())
        self.assertEqual(n.tracking_mode, "rotate")
        self.assertLess(n.last_velocity[1], 0.)
        self.assertEqual(n.last_velocity[0], 0.)
        self.deliver(self.predict(STATIC, True))
        self.assertFalse(n.armed_until)
        self.assertFalse(n.turn_gate.rotating)
        self.assertEqual(n.velocity_pub.publish.call_args.args[0].angular.z, 0.)

    def test_teleop_preempts_turn(self):
        from geometry_msgs.msg import Twist
        n = self.node
        for _ in range(2):
            self.deliver(self.predict(((0.,0.,.5),)*10))
            n.control_tick(time.monotonic())
        self.assertTrue(n.turn_gate.rotating)
        manual = Twist()
        manual.linear.y = .08
        n.on_teleop(manual)
        self.assertFalse(n.armed_until)
        self.assertFalse(n.turn_gate.rotating)
        n.control_tick(time.monotonic())
        self.assertEqual(n.velocity_pub.publish.call_args.args[0].linear.y, .08)

    def test_timeout_stops_turn_and_expiry_disarms(self):
        n = self.node
        self.deliver(self.predict(((0.,0.,.4),)*10))
        n.turn_gate.rotating = True
        n.last_velocity = (0.,.25)
        n.plan.command_sent = True
        mode, cmd = n.tracking_velocity(.8, n.current_decision(), time.monotonic())
        self.assertEqual((mode,cmd), ("waiting",(0.,0.)))
        self.assertFalse(n.turn_gate.rotating)
        n.armed_until = time.monotonic()-.1
        n.control_tick(time.monotonic())
        self.assertFalse(n.armed_until)
        self.assertEqual(n.velocity_pub.publish.call_args.args[0].angular.z, 0.)

    def test_speed_feedback_and_nonfinite_velocity(self):
        n = self.node
        self.deliver(self.predict(STRAIGHT))
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
        msg.pose.pose.orientation.w = 1.
        msg.twist.twist.linear.x = .30
        msg.header.stamp = Time(nanoseconds=self.stamp+200_000_000).to_msg()
        n.on_odom(msg)
        self.assertAlmostEqual(n.forward_speed, .3*.2/.35)
        self.assertAlmostEqual(n.current_decision().lookahead_m, 1.5*n.forward_speed)
        msg.twist.twist.linear.x = float('nan')
        msg.header.stamp = Time(nanoseconds=self.stamp+210_000_000).to_msg()
        n.on_odom(msg)
        self.assertFalse(n.armed_until)
        self.assertIsNone(n.odom)

    def test_recording_window(self):
        trace = self.node.trace
        # Move the origin instead of sleeping. The trace writer uses event time.
        trace.record("outside_before")
        trace.start -= 5.2
        trace.record("before")
        trace.record("stop", episode=0, reason="test")
        trace.start -= 2.8
        trace.record("after")
        trace.start -= .5
        trace.record("outside_after")
        trace.close()
        window = rows(self.path/'stop-001'/'window.jsonl')
        self.assertEqual([e['event'] for e in window], ['before', 'stop', 'after'])
        self.assertEqual(rows(self.path/'events.jsonl')[-1]['dropped'], 0)

    def test_turn_and_filter(self):
        turn = tracking_decision([(0.,0.,.05), (0.,0.,.18)], (0.,0.,0.), .3, .3)
        self.assertEqual((turn.kind, turn.valid_count, turn.target_index), ('turn',1,1))
        fwd = tracking_decision([(0.,0.,0.), (.045,0.,0.), (.5,-.1,0.)], (0.,0.,0.), .3, .3)
        self.assertEqual((fwd.valid_count, fwd.target_index), (1,2))
        self.assertLess(fwd.velocity[1],0)
