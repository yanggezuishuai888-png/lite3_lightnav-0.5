"""Shared LightNav VLN transport, session handling and response checks."""
import base64
from contextlib import contextmanager
import json
import logging
import math
import re
from http.client import HTTPException, HTTPSConnection
from time import monotonic

HOST = "api.lightorigins.cn"
DEFAULT_TOPIC = "/lite3/camera/infra1/image_rect_raw"
FRAME_FPS = 10
MAX_IMAGE_BYTES = 6 * 1024 * 1024


def encode_frame(data, name):
    if not (0 < len(data) <= MAX_IMAGE_BYTES and data.startswith(b"\xff\xd8\xff")):
        raise ValueError(f"{name} 应为非空 JPEG，大小最多 6 MiB")
    return base64.b64encode(data).decode("ascii")


class LightNavAPI:
    def __init__(self, connection, api_key):
        self.connection = connection
        self.api_key = api_key
        self.session_id = None
        self.request_started_at = None
        self.timings = {}

    def call(self, method, path, payload=None, logical_id=None):
        packing = monotonic()
        headers = {"Authorization": f"Bearer {self.api_key}"}
        body = None
        if payload is not None:
            headers.update({"Content-Type": "application/json", "X-Logical-Request-ID": logical_id})
            headers["X-Session-ID"] = self.session_id or "NEW_SESSION"
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        start = self.request_started_at = monotonic()
        stage = "连接或发送请求"
        stage_start = start
        try:
            self.connection.request(method, path, body=body, headers=headers)
            sent = stage_start = monotonic()
            stage = "等待响应头"
            with self.connection.getresponse() as response:
                headers_at = stage_start = monotonic()
                stage = "读取响应体"
                status = response.status
                request_id = response.getheader("X-Request-Id", "")
                if payload is not None and status == 200 and self.session_id is None:
                    value = response.getheader("X-Session-ID", "")
                    if value in (".", "..", "NEW_SESSION") or not re.fullmatch(r"[A-Za-z0-9_.:-]{1,128}", value):
                        raise RuntimeError(f"首帧响应缺少有效的 X-Session-ID，不重发首帧，X-Request-Id={request_id}")
                    self.session_id = value
                raw = response.read()
        except OSError as error:
            raise RuntimeError(f"{stage}失败，已等待 {(monotonic()-stage_start)*1000:.1f} ms，"
                               f"{error}") from error
        finished = monotonic()
        elapsed = round((finished - start) * 1000)
        self.timings = {
            "json_ms": (start - packing) * 1000,
            "send_ms": (sent - start) * 1000,
            "wait_headers_ms": (headers_at - sent) * 1000,
            "read_ms": (finished - headers_at) * 1000,
            "body_bytes": len(body) if body else 0,
        }
        try:
            result = json.loads(raw)
        except ValueError:
            raise RuntimeError(f"HTTP {status}，响应不是 JSON，X-Request-Id={request_id}") from None
        self.timings["parse_ms"] = (monotonic() - finished) * 1000
        if isinstance(result, dict) and (status == 200 or (
            status == 409 and self.session_id and "error" not in result
            and "expected_step" not in result and isinstance(result.get("missing"), list)
        )):
            return status, result, elapsed, request_id
        detail = None
        if isinstance(result, dict):
            detail = result.get("error") or result.get("detail")
        detail = str(detail).replace(self.api_key, "[redacted]")
        if self.session_id:
            detail = detail.replace(self.session_id, "[redacted]")
        raise RuntimeError(f"HTTP {status}，X-Request-Id={request_id}，{detail[:260]}")

    def release(self):
        """Release only the session allocated to this episode. Never retry inference."""
        session, self.session_id = self.session_id, None
        if session is None:
            return
        try:
            self.connection.request("DELETE", "/v1/navigation/sessions/" + session,
                                    headers={"Authorization": f"Bearer {self.api_key}"})
            with self.connection.getresponse() as response:
                response.read()
                if response.status in (204, 404):
                    return
                reason = f"HTTP {response.status}"
        except (OSError, HTTPException) as error:
            reason = type(error).__name__
        logging.getLogger(__name__).warning("未确认云端会话释放（%s）", reason)

    def predict(self, indices, instruction, images, logical_id):
        if self.session_id is None and indices != [0]:
            raise RuntimeError("导航会话必须从第 0 帧开始")
        return self.call("POST", "/v1/inference", {
            "model": "LightNav-0.5",
            "task": "vln",
            "instruction": instruction,
            "camera": "pinhole",
            "frames": [images[i] for i in indices],
            "frame_indices": indices,
        }, logical_id)


def finite_number(n):
    return type(n) in (float, int) and math.isfinite(n)


def validate_prediction(result):
    points = result.get("waypoints")
    horizon = result.get("horizon")
    fps = result.get("fps")
    if (type(result.get("is_stop")) is not bool or type(horizon) is not int or horizon <= 0 or
        not finite_number(fps) or fps <= 0 or not isinstance(points, list) or len(points) != horizon or
        any(not isinstance(point, list) or len(point) != 3 or not all(map(finite_number, point))
            for point in points)):
        raise ValueError("响应中的 is_stop、horizon、fps 或 waypoints 格式异常")
    return points[-1]


def require_vln_session(config):
    modes = config.get("session_modes")
    allowed = modes.get("vln") if isinstance(modes, dict) else None
    if not isinstance(allowed, list) or "explicit" not in allowed:
        raise RuntimeError("云端未声明支持 VLN 显式会话，未上传图像")


@contextmanager
def replay_session(key):
    """One HTTP connection per offline episode, including cleanup on Ctrl+C."""
    connection = HTTPSConnection(HOST, timeout=30)
    api = LightNavAPI(connection, key)
    try:
        yield api
    finally:
        try:
            api.release()
        finally:
            connection.close()
