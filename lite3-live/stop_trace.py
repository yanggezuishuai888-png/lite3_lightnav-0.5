"""Bounded, asynchronous local flight recorder. Only the writer touches files."""
from collections import deque
import json
from pathlib import Path
import queue
import sys
import threading
import time
from uuid import uuid4

import cv2
import numpy as np

BEFORE = 5.0
AFTER = 3.0


def prediction_ref(pred):
    if pred is None:
        return {}
    return dict(image_stamp_ns=pred.frame.stamp_ns, request_id=pred.request_id,
                frame_index=pred.frame_index, is_stop=pred.stopped)


def decision_fields(decision):
    if decision is None:
        return dict(valid_count=None, target_index=None, kind=None, target_velocity=None)
    return dict(valid_count=decision.valid_count, target_index=decision.target_index,
                kind=decision.kind, target_velocity=decision.velocity,
                target_xy=decision.target_xy, lookahead_m=decision.lookahead_m,
                extended_lookahead=decision.extended_lookahead,
                curvature=decision.curvature, preview_angle=decision.preview_angle,
                heading_error=decision.heading_error, speed_limit=decision.speed_limit)


def camera_jpeg(msg):
    # The ROS message owns its data. Only the writer converts the latest full-size view.
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if msg.encoding == "mono8":
        image = data[:, :msg.width]
    else:
        image = data[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", image)
    if not ok:
        raise ValueError("无法编码停车时的相机图像")
    return encoded.tobytes()


def line(row):
    return json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n'


class StopTrace:
    def __init__(self, root):
        suffix = time.strftime('%Y%m%d-%H%M%S') + '-' + uuid4().hex[:8]
        self.path = Path(root).expanduser() / suffix
        self.start = time.monotonic()
        self.queue = queue.Queue(maxsize=256)
        self.dropped = 0
        self.failed = False
        self.worker = threading.Thread(target=self._run, name='lightnav-trace', daemon=True)
        self.worker.start()

    def record(self, event, *, jpeg=None, camera=None, **fields):
        if self.failed:
            return
        row = dict(event=event, t=round(time.monotonic()-self.start, 6),
                   pc_ns=time.time_ns(), **fields)
        try:
            self.queue.put_nowait((row, jpeg, camera))
        except queue.Full:
            self.dropped += 1
            if self.dropped == 1:
                print("诊断写入队列已满，开始丢弃诊断记录", file=sys.stderr)

    def close(self):
        while self.worker.is_alive():
            try:
                self.queue.put(None, timeout=0.1)
                break
            except queue.Full:
                continue
        self.worker.join()

    @staticmethod
    def _append(folder, start, row, jpeg):
        item = dict(row, relative_s=round(row['t'] - start, 6))
        if jpeg and row['event'] == 'prediction':
            name = f"{row['episode']}-{row['image_stamp_ns']}.jpg"
            (folder / name).write_bytes(jpeg)
            item['image'] = name
        with (folder / 'window.jsonl').open('a', encoding='utf8') as out:
            out.write(line(item))

    def _run(self):
        history = deque()
        windows = []
        counter = 0
        try:
            self.path.mkdir(mode=0o700, parents=True)
            with (self.path / 'events.jsonl').open('x', encoding='utf8', buffering=1) as events:
                while True:
                    entry = self.queue.get()
                    if entry is None:
                        events.write(line(dict(event='closed', dropped=self.dropped)))
                        return
                    row, jpeg, camera = entry
                    now = row['t']
                    while history and history[0][0]['t'] < now - BEFORE:
                        history.popleft()
                    windows = [(folder, start) for folder, start in windows if now-start <= AFTER]
                    if row['event'] == 'stop':
                        counter += 1
                        folder = self.path / f'stop-{counter:03d}'
                        folder.mkdir()
                        row['folder'] = folder.name
                        if jpeg:
                            (folder / 'trigger.jpg').write_bytes(jpeg)
                        if camera is not None:
                            try:
                                (folder / 'latest.jpg').write_bytes(camera_jpeg(camera))
                            except (ValueError, cv2.error) as exc:
                                row['camera_error'] = str(exc)
                        (folder / 'stop.json').write_text(line(row), encoding='utf8')
                        for past, image in history:
                            self._append(folder, now, past, image)
                        windows.append((folder, now))
                    events.write(line(row))
                    for folder, start in windows:
                        self._append(folder, start, row, jpeg)
                    history.append((row, jpeg if row['event'] == 'prediction' else None))
                    del entry, camera
        except Exception as exc:
            self.failed = True
            print(f"诊断保存失败，已停止写入 {self.path} ({exc})", file=sys.stderr)
