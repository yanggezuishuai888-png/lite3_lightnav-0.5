#!/usr/bin/env python3
"""Lite3 + LightNav cloud inference with an opt-in, bounded ROS 2 walking trial."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from getpass import getpass
import json
from math import atan2, cos, hypot, isfinite, sin
import os
from pathlib import Path as FilePath
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

# Support direct invocation from any working directory as well as python -m.
LIVE_DIR = FilePath(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(LIVE_DIR))

from lite3_lightnav.cloud_stream import CloudStream, Frame, Prediction
from lite3_lightnav.geometry import TurnGate, braking_velocity, ramp_velocity, to_odom, tracking_decision
from lite3_lightnav.stop_trace import AFTER, StopTrace, decision_fields, prediction_ref

IMAGE_TOPIC = "/lite3/camera/infra1/image_rect_raw"
TELEOP_TOPIC = "/lightnav/cmd_vel_teleop"
DEFAULT_INSTRUCTION = (
    "Walk through open, unobstructed areas and keep your distance from obstacles. "
    "Continue until you find the red fire extinguisher, then stop. "
    "Stay well away from stair railings."
)
ODOM_SOURCES = {"leg": ("/lite3/leg_odom2", "odom"), "ekf": ("/odometry/filtered", "ekf_odom")}
BASE_FRAME = "base_link"
MAX_PLAN_AGE = 0.75
MIN_REMAINING = 0.20
CONTROL_PERIOD = 0.05
MAX_TRACK_TIME = 1.0
ZERO_WAIT = 0.50
SPEED_FILTER_TIME = 0.15
TURN_SPEED_TOLERANCE = 0.08
TRIAL_SECONDS = 3.0
MAX_LINEAR = 0.30
MAX_ANGULAR = 0.30
TELEOP_TIMEOUT = 0.50
ODOM_MAX_AGE = 0.25
MIN_FUTURE_TOLERANCE = -0.05


def planar_pose(position, orientation):
    x, y = position.x, position.y
    qx, qy, qz, qw = orientation.x, orientation.y, orientation.z, orientation.w
    norm = qx*qx + qy*qy + qz*qz + qw*qw
    if not all(map(isfinite, (x, y, norm))) or not 0.9 < norm < 1.1:
        raise ValueError("里程计包含无效的位姿")
    yaw = atan2(2*(qw*qz + qx*qy), norm - 2*(qy*qy + qz*qz))
    return x, y, yaw


def prediction_age(pred, now, stamp):
    frame = pred.frame
    # Age cannot run backwards if the PC wall clock is corrected after reception.
    transit = (frame.received_ros_ns - frame.stamp_ns) / 1e9 if frame.received_ros_ns else 0.0
    return max((stamp - frame.stamp_ns) / 1e9, now - frame.received + max(0.0, transit))


@dataclass
class Plan:
    prediction: Prediction
    points: tuple
    aligned_at: float
    command_sent: bool = False
    origin: tuple | None = None

    @property
    def track_until(self):
        return min(MAX_TRACK_TIME, len(self.prediction.points) / self.prediction.fps)

    @property
    def fresh_until(self):
        return min(MAX_PLAN_AGE, self.track_until - MIN_REMAINING)

    @property
    def disarm_at(self):
        return self.track_until + ZERO_WAIT


class FrameSampler:
    """Mark new slots on a fixed source-time grid without accumulating drift."""

    def __init__(self, fps):
        self.period_ns = round(1e9 / fps)
        self.origin_ns = None
        self.last_slot = -1

    def take(self, stamp_ns):
        if self.origin_ns is None:
            self.origin_ns = stamp_ns
        slot = (stamp_ns - self.origin_ns + self.period_ns // 2) // self.period_ns
        if slot <= self.last_slot:
            return False
        self.last_slot = slot
        return True


class Lite3Live(Node):
    def __init__(self, args, cloud):
        super().__init__("lite3_lightnav")
        self.velocity_topic = self.resolve_topic_name(args.velocity_topic)
        teleop_topic = self.resolve_topic_name(args.teleop_topic)
        if args.trial and teleop_topic == self.velocity_topic:
            self.destroy_node()
            raise ValueError("遥控输入与速度输出必须使用不同的话题")
        self.cloud = cloud
        self.latest_image = None
        self.post_seconds = args.post_stop_seconds
        self.diagnostic_until = 0.0
        self.http_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="lightnav-http")
        self.future = None
        self.sampler = None
        self.frame = None
        self.last_image_at = None
        self.rate_started_at = 0.0
        self.received_frames = 0
        self.sampled_frames = 0
        self.submitted_steps = 0
        self.previous_stamp = -1
        self.sent_stamp = -1
        self.generation = 0
        self.next_request = 0.0
        self.request_period = 1 / args.request_hz
        self.submitted_at = None
        self.last_aligned_at = None
        self.last_capture_ns = None
        self.ended = False
        self.plan = None
        self.visible_plan = False
        self.local_timeout = 0.0
        self.armed_until = 0.0
        self.tracking_mode = "normal"
        self.last_velocity = (0.0, 0.0)
        self.last_control_time = None
        self.turn_gate = TurnGate()
        self.forward_speed = 0.0
        self.planar_speed = 0.0
        self.zero_until = 0.0
        self.trial_seconds = args.trial_seconds
        self.teleop = None
        self.odom = None
        self.leg_history_start_ns = None
        self.odom_source = args.odom_source
        self.odom_topic, self.odom_frame = ODOM_SOURCES[self.odom_source]
        self.link = (False, 0.0)
        self.source_time = (False, 0.0)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self) if self.odom_source == "ekf" else None
        self.path_pub = self.create_publisher(Path, "/lightnav/path", 1)
        self.local_pub = self.create_publisher(Path, "/lightnav/path_local", 1)
        self.status_pub = self.create_publisher(String, "/lightnav/status", 10)
        self.timing_pub = self.create_publisher(String, "/lightnav/timing", 30)
        self.velocity_pub = self.create_publisher(Twist, args.velocity_topic, 1) if args.trial else None
        latest_best_effort = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                       reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, args.image_topic, self.on_image, latest_best_effort)
        odom_qos = QoSProfile(depth=20) if self.odom_source == "leg" else qos_profile_sensor_data
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, odom_qos)
        self.create_subscription(Bool, "/lite3/gateway/link_valid", self.on_link, 1)
        self.create_subscription(Bool, "/lite3/gateway/source_time_valid", self.on_source_time, 1)
        self.create_service(Trigger, "/lightnav/new_episode", self.reset_episode)
        if self.velocity_pub:
            self.create_subscription(Twist, args.teleop_topic, self.on_teleop, latest_best_effort)
            self.create_service(SetBool, "/lightnav/arm", self.arm)
        # Only the ROS executor mutates the plan and the episode. HTTP wakes it on completion.
        self.cloud_ready = self.create_guard_condition(self.on_cloud_ready)
        self.request_timer = self.create_timer(
            self.request_period, self.on_request_due,
            clock=Clock(clock_type=ClockType.STEADY_TIME), autostart=False)
        self.create_timer(CONTROL_PERIOD, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(5.0, self.log_frame_rates)
        mode = (f"低速试跑，等待授权，输出 {self.velocity_topic}，遥控输入 {teleop_topic}"
                if args.trial else "仅观测，不发布速度")
        if args.trial:
            mode += "；轨迹最迟 750 ms 开始减速，1 s 内降至零速，最迟 1.5 s 解除授权"
        self.trace = StopTrace(args.trace_dir)
        self.trace.record("session", instruction=args.instruction, odom_frame=self.odom_frame,
                          image_topic=args.image_topic, request_hz=args.request_hz,
                          velocity_topic=self.velocity_topic if args.trial else None,
                          post_stop_seconds=self.post_seconds)
        self.get_logger().info(f"停车诊断目录 {self.trace.path}，模型停车后最多 {self.post_seconds:g} 秒只读推理")
        self.notice(f"{mode}；图像 {args.image_topic}；里程计 {self.odom_topic} "
                    f"({self.odom_frame} → {BASE_FRAME})；指令 {args.instruction}")
        self.cloud_ready.trigger()

    def notice(self, message):
        self.status_pub.publish(String(data=message))
        self.get_logger().info(message)

    def trace_timing(self, event, frame=None, prediction=None, reason=None, **metrics):
        if self.timing_pub.get_subscription_count() == 0:
            return
        stamp = self.get_clock().now().nanoseconds
        now = time.monotonic()
        data = {"event": event, "pc_time_ns": stamp, "odom_source": self.odom_source}
        if frame is not None:
            data.update(image_stamp_ns=frame.stamp_ns, pc_received_ns=frame.received_ros_ns,
                        gateway_publish_ns=frame.published_ns,
                        capture_to_event_ms=(stamp - frame.stamp_ns) / 1e6,
                        receive_to_event_ms=(now - frame.received) * 1000)
        if prediction is not None:
            data.update(prediction.timings)
            data.update(http_ms=prediction.http_ms, request_id=prediction.request_id)
            if prediction.request_started_at is not None:
                data["receive_to_http_ms"] = (prediction.request_started_at - frame.received) * 1000
            if prediction.completed_at is not None:
                data["result_to_event_ms"] = (now - prediction.completed_at) * 1000
        if reason is not None:
            data["reason"] = reason
        data.update(metrics)
        self.timing_pub.publish(String(data=json.dumps(data, ensure_ascii=False)))

    def on_image(self, message, info):
        received = time.monotonic()
        received_ros_ns = self.get_clock().now().nanoseconds
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        channels = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(message.encoding)
        if (stamp <= 0 or channels is None or not message.width or not message.height or
            message.step < message.width * channels or len(message.data) != message.height * message.step):
            self.get_logger().warning("丢弃图像，检查时间戳、编码和步长", throttle_duration_sec=3.0)
            return
        if stamp <= self.previous_stamp:
            if self.previous_stamp - stamp > 1_000_000_000:
                self.end_episode("相机时间向后跳变，请检查时钟后重开任务")
            return
        self.previous_stamp = stamp
        self.latest_image = message
        self.last_image_at = received
        if self.sampler is None or (self.ended and received >= self.diagnostic_until):
            return
        self.received_frames += 1
        published = info["source_timestamp"]
        if self.timing_pub.get_subscription_count():
            self.timing_pub.publish(String(data=json.dumps({
                "event": "image", "image_stamp_ns": stamp, "pc_time_ns": received_ros_ns,
                "pc_received_ns": received_ros_ns, "gateway_publish_ns": published or None,
                "capture_to_receive_ms": (received_ros_ns - stamp) / 1e6,
                "odom_source": self.odom_source,
            })))
        # The local pose buffer cannot interpolate before its first measurement.
        if self.leg_history_start_ns is not None and stamp < self.leg_history_start_ns:
            self.get_logger().info("图像早于足式里程计缓存，等待下一帧", throttle_duration_sec=2.0)
            return
        if self.sampler.take(stamp):
            self.sampled_frames += 1
        elif self.frame is None or self.frame.stamp_ns == self.sent_stamp:
            return
        # Until a slot is submitted, a newer image in the same slot can replace it.
        self.frame = Frame(stamp, received, message.encoding, message.width, message.height,
                           message.step, bytes(message.data), received_ros_ns,
                           published if published > 0 else None)
        self.dispatch()

    def log_frame_rates(self):
        if self.sampler is None or self.ended:
            return
        now = time.monotonic()
        elapsed = now - self.rate_started_at
        if elapsed < 1.0:
            return
        self.get_logger().info(
            f"图像频率 收图 {self.received_frames / elapsed:.1f} Hz，"
            f"采样 {self.sampled_frames / elapsed:.1f} Hz，"
            f"推理提交 {self.submitted_steps / elapsed:.1f} Hz"
        )
        self.rate_started_at = now
        self.received_frames = self.sampled_frames = self.submitted_steps = 0

    def on_odom(self, message):
        if message.header.frame_id != self.odom_frame or message.child_frame_id != BASE_FRAME:
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if stamp <= 0:
            return
        twist = message.twist.twist.linear
        try:
            pose = planar_pose(message.pose.pose.position, message.pose.pose.orientation)
            if not isfinite(hypot(twist.x, twist.y)):
                raise ValueError("里程计速度无效")
        except ValueError as error:
            self.odom = None
            self.disarm(str(error))
            self.plan = None
            if self.odom_source == "leg":
                self.tf.clear()
                self.leg_history_start_ns = None
            return
        if self.odom_source == "leg":
            if self.odom is not None:
                gap_ns = stamp - self.odom[0]
                if gap_ns < -1_000_000_000:
                    self.odom = None
                    self.tf.clear()
                    self.leg_history_start_ns = None
                    self.end_episode("足式里程计时间向后跳变，请检查时钟后重开任务")
                    return
                if gap_ns <= 0:
                    return
                if gap_ns > ODOM_MAX_AGE * 1e9:
                    self.tf.clear()
                    self.leg_history_start_ns = stamp
                    self.disarm("足式里程计源时间出现断档")
                    self.plan = None
            # Store a private planar pose history. TF2 interpolates at image capture time.
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = BASE_FRAME
            x, y, yaw = pose
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = sin(yaw / 2)
            transform.transform.rotation.w = cos(yaw / 2)
            self.tf.set_transform(transform, "leg_odom2")
            if self.leg_history_start_ns is None:
                self.leg_history_start_ns = stamp
        # Odometry.twist is in child_frame_id (base_link). Use source time, not DDS jitter.
        dt = (stamp - self.odom[0]) / 1e9 if self.odom else 0.
        alpha = dt / (SPEED_FILTER_TIME + dt) if 0 < dt <= ODOM_MAX_AGE else 1.
        self.forward_speed += alpha * (max(0., twist.x) - self.forward_speed)
        self.planar_speed += alpha * (hypot(twist.x, twist.y) - self.planar_speed)
        self.odom = (stamp, time.monotonic(), pose)

    def on_link(self, message):
        self.link = (message.data, time.monotonic())
        if not message.data:
            self.disarm("网关链路失效")
            self.stop_teleop("网关链路失效")

    def on_source_time(self, message):
        self.source_time = (message.data, time.monotonic())
        if not message.data:
            self.disarm("狗端源时间失效")

    def on_teleop(self, message):
        x, y, yaw = message.linear.x, message.linear.y, message.angular.z
        if (not all(map(isfinite, (x, y, yaw))) or message.linear.z != 0.0 or
            message.angular.x != 0.0 or message.angular.y != 0.0):
            self.get_logger().warning("丢弃无效的平面遥控速度", throttle_duration_sec=2.0)
            return
        now = time.monotonic()
        problem = self.velocity_problem(now)
        if problem:
            self.get_logger().warning(f"暂不能遥控：{problem}", throttle_duration_sec=2.0)
            return
        command = Twist()
        length = hypot(x, y)
        scale = MAX_LINEAR / length if length > MAX_LINEAR else 1.0
        command.linear.x = x * scale
        command.linear.y = y * scale
        command.angular.z = max(-MAX_ANGULAR, min(MAX_ANGULAR, yaw))
        self.disarm("遥控接管")
        self.zero_until = 0.0
        if self.teleop is None:
            self.notice("遥控已接管；恢复自主需要重新授权")
        self.teleop = (command, now + TELEOP_TIMEOUT)

    def publish_path(self, publisher, points, stamp, fps, frame):
        path = Path()
        path.header.frame_id = frame
        path.header.stamp = Time(nanoseconds=stamp).to_msg()
        for i, (x, y, yaw) in enumerate(points, 1):
            pose = PoseStamped()
            pose.header.frame_id = frame
            pose.header.stamp = Time(nanoseconds=stamp + round(i * 1e9 / fps)).to_msg()
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = sin(yaw / 2)
            pose.pose.orientation.w = cos(yaw / 2)
            path.poses.append(pose)
        publisher.publish(path)

    def clear_paths(self):
        stamp = self.get_clock().now().nanoseconds
        self.publish_path(self.local_pub, (), stamp, 1, BASE_FRAME)
        self.publish_path(self.path_pub, (), stamp, 1, self.odom_frame)
        self.visible_plan = False

    def save_stop(self, reason, pred=None, *, zero_sent=False):
        latest = self.latest_image
        stamp = Time.from_msg(latest.header.stamp).nanoseconds if latest is not None else None
        self.trace.record("stop", episode=self.generation, reason=reason,
                          camera=latest, latest_image_stamp_ns=stamp, zero_sent=zero_sent,
                          jpeg=pred.input_jpeg if pred else None, **prediction_ref(pred))

    def disarm(self, reason, trigger=None):
        if self.armed_until:
            self.armed_until = 0.0
            self.tracking_mode = "normal"
            self.last_velocity = (0.0, 0.0)
            self.turn_gate.reset()
            self.last_control_time = None
            self.stop_velocity()
            prediction = trigger or (self.plan.prediction if self.plan else None)
            self.save_stop(reason, prediction, zero_sent=True)
            if self.future and self.future[2] is not None:
                pending = self.future[2]
                elapsed_ms = (time.monotonic() - self.submitted_at) * 1000
                reason += f"；待处理图戳={pending.stamp_ns}，提交后 {elapsed_ms:.1f} ms"
            self.trace_timing("disarm", prediction.frame if prediction else None,
                              prediction, reason=reason)
            self.notice(f"已解除试跑授权：{reason}")

    def stop_velocity(self):
        self.zero_until = time.monotonic() + 0.35
        self.velocity_pub.publish(Twist())

    def stop_teleop(self, reason):
        if self.teleop is not None:
            self.teleop = None
            self.stop_velocity()
            self.save_stop(reason, zero_sent=True)
            self.notice(f"已结束遥控：{reason}")

    def end_episode(self, reason, trigger=None):
        if self.ended:
            return
        self.ended = True
        self.request_timer.cancel()
        if self.armed_until:
            self.disarm(reason, trigger)
        else:
            self.save_stop(reason, trigger)
        self.plan = None
        self.clear_paths()
        self.notice(reason)
        # Serialize cleanup with any in-flight frame and the next prepare().
        self.http_worker.submit(self.cloud.close)

    def reset_episode(self, _request, response):
        self.disarm("重开导航任务")
        self.clear_paths()
        self.plan = None
        self.frame = None
        self.last_image_at = None
        self.previous_stamp = self.sent_stamp = -1
        self.ended = False
        self.diagnostic_until = 0.0
        self.generation += 1
        self.sampler = None
        self.next_request = 0.0
        self.last_aligned_at = self.last_capture_ns = None
        self.request_timer.cancel()
        self.dispatch()
        response.success = True
        response.message = "下一张新图从云端帧号 0 开始，运动仍需单独授权"
        return response

    def plan_problem(self, monotonic_now, *, tracking=False):
        if self.plan is None or self.ended:
            return f"没有可跟踪的 {self.odom_frame} 对齐轨迹"
        pred = self.plan.prediction
        ros_now = self.get_clock().now().nanoseconds
        capture_age = (ros_now - pred.frame.stamp_ns) / 1e9
        age = prediction_age(pred, monotonic_now, ros_now)
        limit = self.plan.disarm_at if tracking and self.plan.command_sent else self.plan.fresh_until
        if capture_age < MIN_FUTURE_TOLERANCE:
            return f"图像源时间超前 PC {-capture_age * 1000:.0f} ms"
        if age >= limit:
            return f"轨迹已过期（年龄 {age * 1000:.0f} ms，上限 {limit * 1000:.0f} ms）"
        if self.last_image_at is None or monotonic_now - self.last_image_at > ODOM_MAX_AGE:
            return "相机已断流"
        if not MIN_FUTURE_TOLERANCE <= (ros_now - self.previous_stamp) / 1e9 <= ODOM_MAX_AGE:
            return "最新图像源时间已过期或时钟偏差过大"
        if self.odom is None:
            return f"缺少 {self.odom_topic}"
        stamp, received, _ = self.odom
        if not MIN_FUTURE_TOLERANCE <= (ros_now - stamp) / 1e9 <= ODOM_MAX_AGE or monotonic_now - received > ODOM_MAX_AGE:
            return f"{self.odom_topic} 位姿已过期或时钟偏差过大"
        valid, received = self.source_time
        if not valid or monotonic_now - received > 1.5:
            return "狗端源时间状态无效"
        return self.velocity_problem(monotonic_now)

    def velocity_problem(self, now):
        valid, received = self.link
        if not valid or now - received > 1.5:
            return "网关链路状态无效"
        if self.count_publishers(self.velocity_topic) != 1:
            return "速度话题有其他发布者，请确认控制权"
        if self.count_subscribers(self.velocity_topic) < 1:
            return "速度话题没有订阅者"
        return None

    def arm(self, request, response):
        if not request.data:
            self.disarm("操作员解除")
            self.stop_teleop("操作员停车")
            response.success = True
            response.message = "已解除授权"
            return response
        now = time.monotonic()
        if self.teleop is not None:
            response.success = False
            response.message = "遥控正在接管，请停止发送遥控速度后重新授权"
            return response
        problem = self.plan_problem(now)
        if problem or self.armed_until or now < self.zero_until:
            response.success = False
            response.message = problem or "上一轮试跑尚未结束或正在发送停车命令"
            return response
        self.turn_gate.reset()
        self.last_control_time = None
        self.armed_until = now + self.trial_seconds
        self.trace.record("arm", episode=self.generation, seconds=self.trial_seconds)
        response.success = True
        response.message = f"低速试跑已授权 {self.trial_seconds:g} 秒，失效时提前停车"
        self.notice(response.message)
        return response

    def current_decision(self):
        return tracking_decision(self.plan.points, self.odom[2], MAX_LINEAR, MAX_ANGULAR,
                                 speed=self.forward_speed, origin=self.plan.origin,
                                 rotating=self.turn_gate.rotating)

    def log_prediction(self, pred, now, event, label, **metrics):
        frame = pred.frame
        points = self.plan.points if event == "aligned" else None
        decision = self.current_decision() if points is not None and self.odom is not None else None
        fields = decision_fields(decision)
        self.trace.record("prediction", episode=self.generation, outcome=event,
                          jpeg=pred.input_jpeg, fps=pred.fps, waypoints=pred.points,
                          aligned=points, odom_pose=self.odom[2] if self.odom else None,
                          armed=bool(self.armed_until), http_ms=pred.http_ms,
                          **prediction_ref(pred), **fields)
        parts = [f"{label} [ms] 图戳={frame.stamp_ns}"]
        if frame.received_ros_ns is not None:
            if frame.published_ns is not None:
                metrics["capture_to_gateway_ms"] = (frame.published_ns - frame.stamp_ns) / 1e6
                metrics["dds_ms"] = (frame.received_ros_ns - frame.published_ns) / 1e6
            metrics["capture_to_receive_ms"] = (frame.received_ros_ns - frame.stamp_ns) / 1e6
        if self.submitted_at is not None:
            metrics["queue_ms"] = (self.submitted_at - frame.received) * 1000
            if "receive_to_worker_ms" in pred.timings:
                metrics["worker_wait_ms"] = pred.timings["receive_to_worker_ms"] - metrics["queue_ms"]
        if pred.request_started_at is not None:
            metrics["receive_to_http_ms"] = (pred.request_started_at - frame.received) * 1000
        if pred.completed_at is not None:
            metrics["wake_ms"] = (now - pred.completed_at) * 1000
        self.trace_timing(event, frame, pred, waypoints=pred.points, is_stop=pred.stopped,
                          **fields, **metrics)
        stages = (
            ("capture_to_gateway_ms", "拍照→网关"), ("dds_ms", "网关→回调"),
            ("capture_to_receive_ms", "拍照→收图合计"), ("queue_ms", "等提交"),
            ("worker_wait_ms", "线程等待"), ("resize_convert_ms", "缩放转换"),
            ("jpeg_ms", "JPEG"), ("base64_ms", "Base64"), ("json_ms", "打包"),
            ("receive_to_http_ms", "收图→首发合计"),
            ("send_ms", "建连及写入"), ("wait_headers_ms", "等响应头"),
            ("read_ms", "读响应"), ("http_ms", "HTTP合计"), ("parse_ms", "解析"),
            ("wake_ms", "唤醒"), ("local_path_ms", "本体路径发布"),
            ("align_ms", "位姿对齐"), ("path_ms", "对齐路径发布"),
            ("capture_to_aligned_ms", "拍照→对齐"), ("gap_ms", "相邻对齐间隔"),
            ("previous_age_ms", "交接时上一轨迹年龄"),
        )
        values = {**pred.timings, **metrics, "http_ms": pred.http_ms}
        for key, name in stages:
            if key in values:
                parts.append(f"{name}={values[key]:.2f}")
        if "attempts" in values:
            parts.append(f"请求次数={values['attempts']} 请求体={values['body_bytes']}B")
        parts.append(f"is_stop={pred.stopped}")
        if decision is not None:
            v, w = decision.velocity
            parts.append(f"候选={decision.valid_count}/{len(points)} {decision.kind} "
                         f"参考速度=({v:.3f},{w:.3f})")
            if decision.curvature is not None:
                profile = "缓弯加长" if decision.extended_lookahead else "常规"
                parts.append(f"前瞻={decision.lookahead_m:.3f}m({profile}) 曲率={decision.curvature:.3f}/m "
                             f"远端弯角={decision.preview_angle:.3f}rad")
        parts.append(f"X-Request-Id={pred.request_id}")
        self.get_logger().info(" ".join(parts))

    def accept(self, pred, now):
        if pred.stopped:
            self.end_episode(f"LightNav 建议停车，X-Request-Id={pred.request_id}", pred)
            self.log_prediction(pred, now, "model_stop", "模型停车")
            # A fresh cloud context, permanently excluded from plan/velocity updates.
            if self.post_seconds and not self.trace.failed:
                self.diagnostic_until = now + self.post_seconds
                self.generation += 1
                self.frame = self.sampler = None
                self.notice("自主回合已结束，开始独立停车诊断，仅记录新预测")
            return
        stamp = self.get_clock().now().nanoseconds
        age = prediction_age(pred, now, stamp)
        if (stamp - pred.frame.stamp_ns) / 1e9 < MIN_FUTURE_TOLERANCE:
            self.disarm("新图像源时间超前 PC", pred)
            self.log_prediction(pred, now, "late", "忽略未来时间戳")
            return
        if age >= min(MAX_PLAN_AGE, len(pred.points) / pred.fps - MIN_REMAINING):
            self.log_prediction(pred, now, "late", f"忽略迟到航点，图龄 {age*1000:.0f} ms")
            return
        self.publish_path(self.local_pub, pred.points, pred.frame.stamp_ns, pred.fps, BASE_FRAME)
        self.local_timeout = pred.frame.received + MAX_PLAN_AGE
        self.visible_plan = True
        align_started = time.monotonic()
        try:
            delta = self.tf.lookup_transform(self.odom_frame, BASE_FRAME,
                                             Time(nanoseconds=pred.frame.stamp_ns))
            xyz = delta.transform
            origin = planar_pose(xyz.translation, xyz.rotation)
        except (TransformException, ValueError) as error:
            self.disarm(f"无对应拍摄时刻的 {self.odom_frame} 位姿", pred)
            self.plan = None
            self.log_prediction(pred, now, "pose_unavailable", "只有本体轨迹")
            self.get_logger().warning(f"拍摄时刻的 {self.odom_frame} 位姿不可用：{error}",
                                      throttle_duration_sec=3.0)
            self.publish_path(self.path_pub, (), pred.frame.stamp_ns, pred.fps, self.odom_frame)
            return
        points = to_odom(origin, pred.points)
        aligned_at = time.monotonic()
        stamp = self.get_clock().now().nanoseconds
        # A cloud callback may run before the next control timer. A late replacement
        # must never revive an authorization that already reached its hard limit.
        if self.armed_until and self.plan is not None:
            if prediction_age(self.plan.prediction, aligned_at, stamp) >= self.plan.disarm_at:
                self.disarm("新轨迹到达前已超过等待上限")
        self.plan = Plan(pred, points, aligned_at, origin=origin)
        self.publish_path(self.path_pub, points, pred.frame.stamp_ns, pred.fps, self.odom_frame)
        metrics = {
            "local_path_ms": (align_started - now) * 1000,
            "align_ms": (aligned_at - align_started) * 1000,
            "path_ms": (time.monotonic() - aligned_at) * 1000,
            "capture_to_aligned_ms": (stamp - pred.frame.stamp_ns) / 1e6,
        }
        if self.last_aligned_at is not None:
            metrics["gap_ms"] = (aligned_at - self.last_aligned_at) * 1000
            metrics["previous_age_ms"] = (stamp - self.last_capture_ns) / 1e6
        self.last_aligned_at = aligned_at
        self.last_capture_ns = pred.frame.stamp_ns
        self.log_prediction(pred, now, "aligned", "轨迹已对齐", **metrics)

    def tick(self):
        # The executor may service a control timer before an already-ready guard.
        if self.future and self.future[0].done():
            self.on_cloud_ready()
        now = time.monotonic()
        if self.velocity_pub:
            self.control_tick(now)
        if self.diagnostic_until and now >= self.diagnostic_until and not self.future:
            self.finish_diagnostics()
        if self.visible_plan and self.armed_until and self.tracking_mode == "waiting":
            self.clear_paths()
        if not self.armed_until and now >= self.local_timeout:
            self.plan = None
            if self.visible_plan:
                self.clear_paths()

    def on_request_due(self):
        self.request_timer.cancel()
        self.dispatch()

    def dispatch(self):
        if self.future or (self.ended and time.monotonic() >= self.diagnostic_until):
            return
        frame = self.frame
        if self.sampler is None:
            if not self.ended:
                self.notice("正在连接亮源云端并查询导航配置")
            future = self.http_worker.submit(self.cloud.prepare, self.generation)
            self.future = (future, self.generation, None)
        else:
            if frame is None or frame.stamp_ns == self.sent_stamp:
                return
            now = time.monotonic()
            if now - frame.received > ODOM_MAX_AGE:
                return
            remaining = self.next_request - now
            if remaining > 0:
                if self.request_timer.is_canceled():
                    self.request_timer.timer_period_ns = max(1, round(remaining * 1e9))
                    self.request_timer.reset()
                return
            self.request_timer.cancel()
            self.sent_stamp = frame.stamp_ns
            self.next_request = now + self.request_period
            self.submitted_at = now
            self.submitted_steps += 1
            future = self.http_worker.submit(self.cloud.predict, frame, self.generation,
                                             frame.received + MAX_PLAN_AGE)
            self.future = (future, self.generation, frame)
            self.trace_timing("submitted", frame)
        future.add_done_callback(lambda _: self.cloud_ready.trigger())

    def on_cloud_ready(self):
        if self.future is None:
            self.dispatch()
            return
        future, generation, frame = self.future
        if not future.done():
            return
        self.future = None
        if generation != self.generation:
            self.record_unused(future, generation, frame)
            self.dispatch()
            return
        if self.ended:
            if self.diagnostic_until:
                self.diagnostic_result(future, frame)
            else:
                self.record_unused(future, generation, frame)
            return
        now = time.monotonic()
        try:
            result = future.result()
        except Exception as error:
            stage = "云端连接或配置查询" if frame is None else "云端推理请求"
            self.trace_timing("error", frame, reason=str(error))
            self.end_episode(f"{stage}失败，检查后重开任务：{error}")
            return
        if frame is None:
            self.sampler = FrameSampler(result.video_fps)
            self.rate_started_at = now
            self.received_frames = self.sampled_frames = self.submitted_steps = 0
            self.trace_timing("config", elapsed_ms=result.elapsed_ms, request_id=result.request_id,
                              **result.timings)
            timings = result.timings
            details = ""
            if timings:
                details = (f"建连及写入 {timings['send_ms']:.1f} ms，"
                           f"等响应头 {timings['wait_headers_ms']:.1f} ms，"
                           f"读响应 {timings['read_ms']:.1f} ms，"
                           f"重连 {timings['reconnect_ms']:.1f} ms，")
            self.notice(f"云端配置就绪，画面采样 {result.video_fps:g} Hz，"
                        f"耗时 {result.elapsed_ms} ms，{details}X-Request-Id={result.request_id}，等待新图")
        elif result is None:
            self.trace_timing("expired_before_http", frame)
            self.get_logger().warning(f"图像 {frame.stamp_ns} 在发送前过期，"
                                      f"收图后 {(now - frame.received) * 1000:.1f} ms")
        else:
            self.accept(result, now)
        self.dispatch()

    def record_unused(self, future, generation, frame):
        # A reset or shutdown can invalidate an otherwise successful HTTP response.
        if frame is None or future.cancelled() or future.exception() is not None:
            return
        pred = future.result()
        if pred is not None:
            self.trace.record("prediction", episode=generation, outcome="superseded",
                              jpeg=pred.input_jpeg, fps=pred.fps, waypoints=pred.points,
                              **prediction_ref(pred), **decision_fields(None))

    def finish_diagnostics(self):
        self.diagnostic_until = 0.0
        self.request_timer.cancel()
        self.http_worker.submit(self.cloud.close)

    def diagnostic_result(self, future, frame):
        # Never call accept(), republish a path, re-arm, or extend the deadline here.
        try:
            result = future.result()
        except Exception as error:
            self.finish_diagnostics()
            self.trace.record("post_error", episode=self.generation, reason=str(error))
            self.notice(f"停车诊断请求失败，已停止补采：{error}")
            return
        if frame is None:
            self.sampler = FrameSampler(result.video_fps)
        elif result is not None:
            self.log_prediction(result, time.monotonic(), "post_stop", "停车后只读预测")
            if result.stopped:
                self.finish_diagnostics()
                self.notice("诊断回合再次收到停车建议，结束补采")
        self.dispatch()

    def tracking_velocity(self, age, decision, now):
        plan = self.plan
        dt = CONTROL_PERIOD if self.last_control_time is None else now-self.last_control_time
        self.last_control_time = now
        if age >= plan.fresh_until:
            self.turn_gate.reset()
            # Leave one control cycle before the final waypoint. Waiting never
            # produces motion, even if the robot drifts or a late result arrives.
            brake_end = plan.track_until - CONTROL_PERIOD
            if self.tracking_mode == "waiting" or age >= brake_end:
                return "waiting", (0.0, 0.0)
            scale = (brake_end - age) / (brake_end - plan.fresh_until)
            velocity = braking_velocity(plan.points, self.odom[2], decision.velocity, self.last_velocity, scale)
            return ("braking" if velocity[0] > 0 else "waiting"), velocity

        stopped = self.last_velocity[0] == 0. and self.planar_speed <= TURN_SPEED_TOLERANCE
        rotate = self.turn_gate.update(decision, plan.prediction.frame.stamp_ns, stopped)
        if decision.kind == "turn":
            if not rotate:
                return "confirm_turn", (0., 0.)
            return "rotate", ramp_velocity(self.last_velocity, decision, dt)
        if decision.kind == "none":
            return "no_target", (0., 0.)
        if self.tracking_mode == "rotate":
            # Do not carry a saturated in-place turn into the first forward command.
            return "recovering", (0., 0.)
        command = ramp_velocity(self.last_velocity, decision, dt)
        if self.tracking_mode in ("waiting", "braking", "recovering") and command != decision.velocity:
            return "recovering", command
        # Hysteresis keeps status and traces readable on noisy, nearly straight paths.
        threshold = 0.8 if self.tracking_mode == "curve" else 1.0
        if abs(decision.curvature) >= 0.65*threshold or decision.preview_angle >= 0.14*threshold:
            return "curve", command
        return "normal", command

    def control_tick(self, now):
        if self.teleop is not None:
            command, deadline = self.teleop
            problem = self.velocity_problem(now)
            if problem or now >= deadline:
                self.stop_teleop(problem or "遥控速度超时")
            else:
                self.velocity_pub.publish(command)
            return
        if not self.armed_until:
            if now < self.zero_until and self.count_publishers(self.velocity_topic) == 1:
                self.velocity_pub.publish(Twist())
            return
        problem = self.plan_problem(now, tracking=True)
        if problem or now >= self.armed_until:
            self.disarm(problem or f"{self.trial_seconds:g} 秒试跑结束")
            return
        plan = self.plan
        age = prediction_age(plan.prediction, now, self.get_clock().now().nanoseconds)
        decision = self.current_decision()
        mode, (forward, angular) = self.tracking_velocity(age, decision, now)
        if mode == "no_target":
            self.disarm("无可跟踪的前进或转向航点")
            self.record_control(plan, decision, age, "no_target", (0.0, 0.0))
            return
        command = Twist()
        command.linear.x = forward
        command.angular.z = angular
        computed = time.monotonic()
        self.velocity_pub.publish(command)
        published = time.monotonic()
        self.last_velocity = (forward, angular)
        self.record_control(plan, decision, age, mode, self.last_velocity)
        if mode != self.tracking_mode:
            if mode == "waiting":
                self.save_stop("零速等待新轨迹", plan.prediction, zero_sent=True)
            self.tracking_mode = mode
            label = {"braking": "轨迹更新延迟，沿原轨迹减速", "waiting": "零速等待新轨迹",
                     "curve": "进入弯道跟踪",
                     "confirm_turn": "先停车，等待同向新预测及低速反馈",
                     "rotate": "已确认原地转向，线速度保持为零",
                     "recovering": "逐步恢复速度", "normal": "恢复正常跟踪"}[mode]
            pred = plan.prediction
            self.trace_timing("tracking_mode", pred.frame, pred, mode=mode,
                              plan_age_ms=age * 1000, linear_x=forward, angular_z=angular)
            self.notice(f"{label}，轨迹年龄 {age*1000:.0f} ms，"
                        f"线速度 {forward:.3f} m/s，角速度 {angular:.3f} rad/s")
        if not plan.command_sent:
            plan.command_sent = True
            pred = plan.prediction
            total = (self.get_clock().now().nanoseconds - pred.frame.stamp_ns) / 1e6
            wait_ms = (now - plan.aligned_at) * 1000
            compute_ms = (computed - now) * 1000
            publish_ms = (published - computed) * 1000
            self.trace_timing("first_command", pred.frame, pred, wait_control_ms=wait_ms,
                              control_ms=compute_ms, publish_ms=publish_ms,
                              capture_to_command_ms=total)
            self.get_logger().info(
                f"首次速度 [ms] 图戳={pred.frame.stamp_ns} 等控制={wait_ms:.2f} "
                f"检查及计算={compute_ms:.2f} 发布={publish_ms:.2f} 拍照→发速度={total:.2f}")

    def record_control(self, plan, decision, age, mode, command):
        self.trace.record("control", episode=self.generation, mode=mode,
                          filtered_forward_mps=self.forward_speed, planar_speed_mps=self.planar_speed,
                          turn_confirmations=self.turn_gate.confirmations,
                          odom_stamp_ns=self.odom[0], odom_pose=self.odom[2],
                          plan_age_ms=age*1000, command_velocity=command,
                          **prediction_ref(plan.prediction), **decision_fields(decision))

    def close(self):
        if rclpy.ok():
            self.disarm("节点退出")
            self.stop_teleop("节点退出")
        self.http_worker.shutdown(wait=True, cancel_futures=True)
        if self.future:
            self.record_unused(*self.future)
            self.future = None
        self.cloud.close()
        self.trace.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image-topic", default=IMAGE_TOPIC)
    parser.add_argument("--trace-dir", default=str(LIVE_DIR / "diagnostics"),
                        help="各次试跑独立的诊断记录根目录")
    parser.add_argument("--post-stop-seconds", type=float, default=AFTER,
                        help="模型停车后额外只读推理的时间，0 到 3 秒，0 关闭额外云端请求")
    parser.add_argument("--odom-source", choices=ODOM_SOURCES, default="leg",
                        help="位姿来源，默认 leg 使用原始足式里程计，ekf 使用融合里程计")
    parser.add_argument("--instruction", default=DEFAULT_INSTRUCTION)
    parser.add_argument("--request-hz", type=float, default=4.0)
    parser.add_argument("--trial", action="store_true", help="开放试跑服务和遥控入口，启动时自主未授权")
    parser.add_argument("--trial-seconds", type=float, default=TRIAL_SECONDS,
                        help="单次自主授权的最长秒数（默认 3）")
    parser.add_argument("--velocity-topic", default="/lightnav/cmd_vel_preview")
    parser.add_argument("--teleop-topic", default=TELEOP_TOPIC,
                        help="接收遥控 Twist 的话题（默认 /lightnav/cmd_vel_teleop）")
    args = parser.parse_args()
    if not 0 <= args.post_stop_seconds <= AFTER:
        parser.error("停车后补采时间须为 0 到 3 秒")
    args.instruction = args.instruction.strip()
    if not 1 <= len(args.instruction) <= 8192 or not 1 <= args.request_hz <= 10:
        parser.error("指令须为 1–8192 字符，请求频率须为 1–10 Hz")
    if not isfinite(args.trial_seconds) or args.trial_seconds <= 0:
        parser.error("试跑秒数须为有限的正数")
    key = (os.getenv("LIGHT_API_KEY") or getpass("Light API Key（输入不显示）: ")).strip()
    if not (key.startswith("lr-") and key[3:].isascii() and key[3:].isalnum()):
        parser.error("请输入完整的 Light API Key")
    def exit_on_term(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, exit_on_term)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Lite3Live(args, CloudStream(key, args.instruction))
    except ValueError as error:
        rclpy.try_shutdown()
        parser.error(str(error))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
