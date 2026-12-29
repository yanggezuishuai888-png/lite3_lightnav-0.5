"""Single worker thread owns JPEG encoding, HTTPS and episode history."""
from collections import OrderedDict
from dataclasses import dataclass, field
from http.client import HTTPSConnection
import time
from uuid import uuid4

import cv2
import numpy as np

from .cloud_client import (HOST, LightNavAPI, encode_frame, finite_number,
                          require_vln_session, validate_prediction)


STARTUP_SOCKET_TIMEOUT = 10.0
PREDICTION_SOCKET_TIMEOUT = 2.0


@dataclass(frozen=True)
class Frame:
    stamp_ns: int
    received: float
    encoding: str
    width: int
    height: int
    step: int
    pixels: bytes
    received_ros_ns: int | None = None
    published_ns: int | None = None


@dataclass(frozen=True)
class CloudReady:
    elapsed_ms: int
    request_id: str
    video_fps: float
    timings: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Prediction:
    frame: Frame
    points: tuple
    fps: float
    stopped: bool
    http_ms: int
    request_id: str
    request_started_at: float | None = None
    completed_at: float | None = None
    timings: dict = field(default_factory=dict)

    input_jpeg: bytes = field(default=b"", repr=False)
    frame_index: int | None = None


class CloudStream:
    def __init__(self, key, instruction):
        self.key = key
        self.instruction = instruction
        self.connection = None
        self.api = None
        self.episode = None
        self.index = 0
        self.history = OrderedDict()

    def close(self):
        if self.api is not None:
            self.api.release()
        if self.connection is not None:
            self.connection.close()
        self.connection = self.api = self.episode = None
        self.history.clear()

    def prepare(self, generation):
        self.close()
        started = time.monotonic()
        connection = HTTPSConnection(HOST, timeout=STARTUP_SOCKET_TIMEOUT)
        self.connection = connection
        api = LightNavAPI(connection, self.key)
        try:
            _, config, _, request_id = api.call("GET", "/v1/navigation/config")
            require_vln_session(config)
            if config.get("max_pixels_per_frame", 0) < 384 * 288:
                raise RuntimeError("云端当前针孔图像像素预算小于 384×288")
            video_fps = config.get("video_fps")
            if (not finite_number(video_fps) or not 0 < video_fps <= 1e9 or
                not finite_number(1e9 / video_fps)):
                raise RuntimeError("云端导航配置缺少有效的 video_fps")
            reconnect_started = time.monotonic()
            # A server that closes the GET connection needs a new handshake.
            # Finish that handshake before the node chooses its first image.
            if connection.sock is None:
                connection.connect()
            api.timings["reconnect_ms"] = (time.monotonic() - reconnect_started) * 1000
            connection.timeout = PREDICTION_SOCKET_TIMEOUT
            connection.sock.settimeout(PREDICTION_SOCKET_TIMEOUT)
        except Exception:
            self.close()
            raise
        self.api = api
        self.episode = generation
        self.index = 0
        return CloudReady(round((time.monotonic() - started) * 1000), request_id, video_fps,
                          api.timings)

    def predict(self, frame, generation, deadline):
        started = time.monotonic()
        if self.episode != generation:
            raise RuntimeError("当前导航回合的云端连接尚未就绪")
        pixels = np.frombuffer(frame.pixels, dtype=np.uint8).reshape(frame.height, frame.step)
        if frame.encoding == "mono8":
            image = pixels[:, :frame.width]
        else:
            image = pixels[:, :frame.width * 3].reshape(frame.height, frame.width, 3)
        scale = min(384 / frame.width, 288 / frame.height, 1.0)
        if scale < 1:
            size = (max(1, round(frame.width * scale)), max(1, round(frame.height * scale)))
            image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        if frame.encoding == "mono8":
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        elif frame.encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        resized = time.monotonic()
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            raise ValueError("JPEG 编码失败")
        compressed = time.monotonic()
        input_jpeg = jpeg.tobytes()
        encoded = encode_frame(input_jpeg, "当前相机帧")
        timings = {
            "receive_to_worker_ms": (started - frame.received) * 1000,
            "resize_convert_ms": (resized - started) * 1000,
            "jpeg_ms": (compressed - resized) * 1000,
            "base64_ms": (time.monotonic() - compressed) * 1000,
            "attempts": 1,
        }
        try:
            if time.monotonic() >= deadline:
                return None
            index = self.index
            self.history[index] = encoded
            if len(self.history) > 120:
                self.history.popitem(last=False)
            logical_id = str(uuid4())
            status, result, elapsed, request_id = self.api.predict(
                [index], self.instruction, self.history, logical_id,
            )
            request_started_at = self.api.request_started_at
            timings.update(self.api.timings)
            if status == 409:
                missing = result["missing"]
                if (time.monotonic() >= deadline or not missing or
                    any(type(i) is not int or i >= index or i not in self.history for i in missing)):
                    raise RuntimeError(f"无法在截止时间内补齐历史帧，X-Request-Id={request_id}")
                indices = sorted(set(missing) | {index})
                if sum(len(self.history[i]) for i in indices) > 60 * 1024 * 1024:
                    raise RuntimeError("补帧请求超过预算，请重开任务")
                status, result, extra, request_id = self.api.predict(
                    indices, self.instruction, self.history, logical_id,
                )
                elapsed += extra
                timings["attempts"] = 2
                for name, value in self.api.timings.items():
                    timings[name] += value
                if status != 200:
                    raise RuntimeError(f"补帧后仍缺帧，X-Request-Id={request_id}")
            checking = time.monotonic()
            validate_prediction(result)
            points = tuple(tuple(p) for p in result["waypoints"])
            self.index += 1
            timings["parse_ms"] += (time.monotonic() - checking) * 1000
            return Prediction(frame, points, result["fps"], result["is_stop"], elapsed, request_id,
                              request_started_at, time.monotonic(), timings, input_jpeg, index)
        except Exception:
            # Notify ROS before cleanup. Its HTTP worker releases the session
            # asynchronously so a slow DELETE cannot delay disarming.
            self.episode = None
            if self.connection is not None:
                self.connection.close()
            raise
