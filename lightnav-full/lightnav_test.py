"""从 MCAP 截取短片，或上传本地连续 JPEG，收到停车建议即停止。"""
import argparse
import csv
from getpass import getpass
from http.client import HTTPException
import json
import math
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lightnav_core.client import (DEFAULT_TOPIC, FRAME_FPS, HOST, encode_frame,
                                  replay_session, require_vln_session)
from lightnav_full import predict

DEFAULT_INSTRUCTION = "Move forward along the hallway."


def write_json(path, value):
    with path.open("x", encoding="utf-8") as file:
        json.dump(value, file, ensure_ascii=False, indent=2)
        file.write("\n")


def extract(args):
    import cv2
    import numpy as np
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    with (args.bag / "metadata.yaml").open(encoding="utf-8") as file:
        import yaml
        metadata = yaml.safe_load(file)["rosbag2_bagfile_information"]
    start_ns = metadata["starting_time"]["nanoseconds_since_epoch"]
    duration_ns = metadata["duration"]["nanoseconds"]
    if args.start + args.seconds > duration_ns / 1e9:
        raise ValueError("选段超出包的总时长")

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    try:
        topics = {item.name: item.type for item in reader.get_all_topics_and_types()}
        if topics.get(args.topic) != "sensor_msgs/msg/Image":
            raise ValueError(f"找不到 image 话题 {args.topic}")
        reader.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))
        reader.seek(start_ns + round(args.start * 1e9))
        args.out.mkdir(parents=True, exist_ok=False)
        with (args.out / "frames.csv").open("x", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["index", "image_stamp_ns", "bag_stamp_ns", "bag_offset_s"])
            anchor = last_stamp = None
            count = 0
            wanted = round(args.seconds * FRAME_FPS)
            period = 10**9 // FRAME_FPS
            while reader.has_next() and count < wanted:
                _, data, bag_stamp = reader.read_next()
                frame = deserialize_message(data, Image)
                stamp = frame.header.stamp.sec * 10**9 + frame.header.stamp.nanosec
                if stamp <= 0 or (last_stamp is not None and stamp <= last_stamp):
                    raise ValueError("图像 header 时间戳为空或未严格递增")
                last_stamp = stamp
                if anchor is None:
                    anchor = stamp
                target = anchor + count * period
                if stamp < target - 18_000_000:
                    continue
                if stamp > target + 35_000_000:
                    raise ValueError(f"第 {count} 个采样时刻附近有掉帧，换一段再试")
                if frame.encoding != "mono8":
                    raise ValueError(f"采样脚本预期 mono8，实际为 {frame.encoding}")
                gray = np.frombuffer(frame.data, dtype=np.uint8).reshape(frame.height, frame.step)[:, :frame.width]
                if gray.shape != (480, 640):
                    raise ValueError(f"此脚本针对 640×480，实际为 {frame.width}×{frame.height}")
                gray = cv2.resize(gray, (384, 288), interpolation=cv2.INTER_AREA)
                bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                path = args.out / f"frame{count:04d}.jpg"
                if not cv2.imwrite(str(path), bgr, [cv2.IMWRITE_JPEG_QUALITY, 90]):
                    raise OSError(f"无法写入 {path}")
                writer.writerow([count, stamp, bag_stamp, f"{(bag_stamp - start_ns)/1e9:.6f}"])
                count += 1
            if count != wanted:
                raise ValueError(f"选段只导出 {count} 帧，预期 {wanted} 帧")
    finally:
        reader.close()

    print(f"{args.out} 已导出 {count} 帧 384×288 JPEG 和 frames.csv。")


def replay(api, images, instruction, out):
    _, config, _, config_id = api.call("GET", "/v1/navigation/config")
    require_vln_session(config)
    fps = config.get("video_fps")
    print(f"配置查询成功  video_fps={fps}  X-Request-Id={config_id}")
    write_json(out / "config.json", config)
    if len(images) > 1 and fps != FRAME_FPS:
        raise ValueError(f"云端配置为 {fps} Hz，导出图像为 {FRAME_FPS} Hz，请按当前配置重新采样")

    with (out / "summary.csv").open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["frame", "http_ms", "attempts", "is_stop", "horizon", "fps",
                         "end_x_m", "end_y_m", "end_yaw_rad", "x_request_id"])
        for i in range(len(images)):
            result, trace = predict(api, i, 0, images.__getitem__, instruction)
            elapsed = trace["http_ms"]
            attempts = trace["attempts"]
            request_id = trace["x_request_id"]
            x, y, yaw = result["waypoints"][-1]
            write_json(out / f"vln-{i:04d}.json", result)
            stop = result["is_stop"]
            writer.writerow([i, elapsed, attempts, stop, result["horizon"], result["fps"], x, y, yaw, request_id])
            file.flush()
            print(f"帧 {i:02d}  HTTP {elapsed} ms  stop={stop}  末点=({x:+.2f} m, {y:+.2f} m, {yaw:+.2f} rad)")
            if stop:
                break


def run(args):
    if args.out.exists():
        raise ValueError(f"输出目录已存在，请换一个路径：{args.out}")
    if not 1 <= args.limit <= 4096:
        raise ValueError("--limit 应在 1 到 4096 之间")
    files = sorted(args.frames.glob("frame[0-9][0-9][0-9][0-9].jpg"))[:args.limit]
    if not files:
        raise ValueError(f"{args.frames} 中找不到 frame0000.jpg 等 JPEG")
    if [path.name for path in files] != [f"frame{i:04d}.jpg" for i in range(len(files))]:
        raise ValueError("图像文件名应从 frame0000.jpg 开始连续编号")
    images = [encode_frame(path.read_bytes(), path) for path in files]
    instruction = args.instruction.strip()
    if not 1 <= len(instruction) <= 8192:
        raise ValueError("指令应为 1 到 8192 个字符")
    api_key = os.environ.get("LIGHT_API_KEY", "") or getpass("Light API Key（输入不显示）: ")
    api_key = api_key.strip()
    if not (api_key.startswith("lr-") and api_key.isascii() and
            all(c.isalnum() for c in api_key[3:]) and len(api_key) > 3):
        raise ValueError("请输入控制台生成的完整 lr- API Key")
    args.out.mkdir(parents=True, exist_ok=False)
    print(f"发送到 {HOST}，最多预测 {len(images)} 帧，结果保存到 {args.out}")
    with replay_session(api_key) as api:
        replay(api, images, instruction, args.out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    export = commands.add_parser("extract", help="从 ROS 2 MCAP 导出 10 Hz 图像")
    export.add_argument("bag", type=Path)
    export.add_argument("--start", type=float, required=True)
    export.add_argument("--seconds", type=float, default=3)
    export.add_argument("--topic", default=DEFAULT_TOPIC)
    export.add_argument("--out", type=Path, required=True)
    command = commands.add_parser("replay", help="上传录制的连续 JPEG，收到停车建议即结束")
    command.add_argument("frames", type=Path)
    command.add_argument("--out", type=Path, required=True)
    command.add_argument("--instruction", default=DEFAULT_INSTRUCTION)
    command.add_argument("--limit", type=int, default=10)
    args = parser.parse_args()
    try:
        if args.command == "extract":
            if not (math.isfinite(args.start) and math.isfinite(args.seconds) and
                    args.start >= 0 and 0.1 <= args.seconds <= 400):
                raise ValueError("起点须非负，时长须为 0.1 到 400 秒")
            extract(args)
        else:
            run(args)
    except (OSError, ValueError, RuntimeError, HTTPException, ImportError) as error:
        parser.exit(1, f"测试失败：{error}\n")


if __name__ == "__main__":
    main()
