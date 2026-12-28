"""按 10 Hz 导出整段 Lite3 MCAP，并分段上传至 LightNav-0.5 进行云端推理。"""
import argparse
import csv
from functools import lru_cache
from getpass import getpass
from hashlib import sha256
from http.client import HTTPException
import json
import os
from uuid import uuid4

from pathlib import Path
import sys

# Load the shared client independently of the launch directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lightnav_core.client import (DEFAULT_TOPIC, FRAME_FPS, HOST, encode_frame,
                                  replay_session, require_vln_session, validate_prediction)

PERIOD_NS = 10**9 // FRAME_FPS
INDEX_COLUMNS = ("index", "sample_slot", "image_stamp_ns", "bag_offset_s")
SUMMARY_COLUMNS = ("frame", "bag_offset_s", "episode_start", "cloud_frame", "http_ms",
                   "attempts", "is_stop", "end_x_m", "end_y_m", "end_yaw_rad", "x_request_id")


def extract(args):
    import cv2
    import numpy as np
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    try:
        topics = {item.name: item.type for item in reader.get_all_topics_and_types()}
        if topics.get(args.topic) != "sensor_msgs/msg/Image":
            raise ValueError(f"找不到 image 话题 {args.topic}")
        bag_start = reader.get_metadata().starting_time
        if hasattr(bag_start, "nanoseconds"):
            bag_start_ns = bag_start.nanoseconds
        else:
            import yaml
            with (args.bag / "metadata.yaml").open(encoding="utf-8") as metadata_file:
                start = yaml.safe_load(metadata_file)["rosbag2_bagfile_information"]["starting_time"]
            bag_start_ns = start["nanoseconds_since_epoch"]
        reader.set_filter(rosbag2_py.StorageFilter(topics=[args.topic]))
        args.out.mkdir(parents=True, exist_ok=False)
        pending_index = args.out / "frames.csv.incomplete"
        count = skipped = 0
        first_stamp = previous = None
        last_slot = -1

        def save(sample, stamp_ns, stamp_bag_ns, slot):
            if sample.encoding != "mono8":
                raise ValueError(f"预期 mono8，实际为 {sample.encoding}")
            image = np.frombuffer(sample.data, np.uint8).reshape(sample.height, sample.step)[:, :sample.width]
            if image.shape != (480, 640):
                raise ValueError(f"预期 640×480，实际为 {sample.width}×{sample.height}")
            image = cv2.resize(image, (384, 288), interpolation=cv2.INTER_AREA)
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            path = args.out / f"frame{count:04d}.jpg"
            if not cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 90]):
                raise OSError(f"写帧失败 {path}")
            writer.writerow((count, slot, stamp_ns, f"{(stamp_bag_ns - bag_start_ns) / 1e9:.6f}"))

        with pending_index.open("x", encoding="utf-8", newline="") as index:
            writer = csv.writer(index)
            writer.writerow(INDEX_COLUMNS)
            while reader.has_next():
                _, data, bag_stamp = reader.read_next()
                frame = deserialize_message(data, Image)
                stamp = frame.header.stamp.sec * 10**9 + frame.header.stamp.nanosec
                if stamp <= 0 or (previous is not None and stamp <= previous[1]):
                    raise ValueError("图像 header 时间戳为空或未严格递增")
                if first_stamp is None:
                    first_stamp = stamp
                newest_slot = (stamp - first_stamp) // PERIOD_NS
                while last_slot < newest_slot:
                    last_slot += 1
                    target = first_stamp + last_slot * PERIOD_NS
                    closest = (frame, stamp, bag_stamp)
                    if previous is not None and abs(previous[1] - target) <= abs(stamp - target):
                        closest = previous
                    if abs(closest[1] - target) > 40_000_000:
                        skipped += 1
                        continue
                    save(*closest, last_slot)
                    count += 1
                    if count % 500 == 0:
                        print(f"已导出 {count} 帧", flush=True)
                previous = (frame, stamp, bag_stamp)
        if not count:
            raise ValueError("包内没有可采样的图像")
        pending_index.rename(args.out / "frames.csv")
        print(f"完成 {count} 帧，缺帧跳过 {skipped} 个采样时刻，目录 {args.out}")
    finally:
        reader.close()


def atomic_json(path, data):
    temporary = path.with_suffix(".tmp")
    with temporary.open("w", encoding="utf-8") as file:
        json.dump(data, file, ensure_ascii=False, allow_nan=False, indent=2)
        file.write("\n")
    temporary.replace(path)


def prediction_path(out, index):
    return out / f"vln-{index:04d}.json"


def report_row(result):
    meta = result["_lightnav_replay"]
    return [meta["frame"], meta["bag_offset_s"], meta["episode_start"], meta["cloud_frame"],
            meta["http_ms"], meta["attempts"], result["is_stop"],
            *validate_prediction(result), meta["x_request_id"]]


def predict(api, index, start, get_frame, instruction):
    cloud_index = index - start
    logical_id = str(uuid4())
    frame = get_frame(index)
    status, result, elapsed, request_id = api.predict(
        [cloud_index], instruction, {cloud_index: frame}, logical_id,
    )
    attempts = 1
    if status == 409:
        missing = result["missing"]
        if not missing or any(type(i) is not int or not 0 <= i < cloud_index for i in missing):
            raise ValueError(f"第 {index} 帧无法补齐历史，missing={missing}，X-Request-Id={request_id}")
        indices = sorted(set(missing) | {cloud_index})
        images = {i: get_frame(start + i) for i in indices}
        if sum(len(s) for s in images.values()) > 60 * 1024 * 1024:
            raise ValueError("补帧请求接近 64 MiB 上限，请用较短的段")
        status, result, retry_ms, request_id = api.predict(indices, instruction, images, logical_id)
        elapsed += retry_ms
        attempts += 1
        if status != 200:
            raise RuntimeError(f"第 {index} 帧补传后仍缺帧，X-Request-Id={request_id}")
    validate_prediction(result)
    return result, {"http_ms": elapsed, "attempts": attempts, "x_request_id": request_id}


def run_batch(api_for_episode, frames, args, instruction, get_frame, cursor, end, writer, summary):
    while cursor < end:
        start = cursor
        with api_for_episode() as api:
            for index in range(start, min(end, start + args.segment_frames)):
                if index > start and int(frames[index]["sample_slot"]) - int(frames[index - 1]["sample_slot"]) > 1:
                    break
                result, trace = predict(api, index, start, get_frame, instruction)
                result["_lightnav_replay"] = {
                    "frame": index, "bag_offset_s": frames[index]["bag_offset_s"],
                    "episode_start": start, "cloud_frame": index - start, **trace,
                }
                atomic_json(prediction_path(args.out, index), result)
                writer.writerow(report_row(result))
                summary.flush()
                cursor = index + 1
                if cursor % 25 == 0 or result["is_stop"] or cursor == end:
                    print(f"{cursor}/{len(frames)} 帧  bag={frames[index]['bag_offset_s']}s  "
                          f"HTTP={trace['http_ms']}ms  stop={result['is_stop']}", flush=True)
                if result["is_stop"]:
                    break


def replay(args):
    if args.limit is not None and args.limit < 1:
        raise ValueError("--limit 至少为 1")
    if not 1 <= args.segment_frames <= 300:
        raise ValueError("--segment-frames 范围为 1–300")
    instruction = args.instruction.strip()
    if not 1 <= len(instruction) <= 8192:
        raise ValueError("指令应为 1 到 8192 个字符")
    source = args.frames.resolve()
    index_path = source / "frames.csv"
    with index_path.open(encoding="utf-8") as file:
        frames = list(csv.DictReader(file))
    if not frames or any(int(row["index"]) != i for i, row in enumerate(frames)):
        raise ValueError("导帧索引为空或编号不连续")
    manifest = {"frames": str(source), "index_sha256": sha256(index_path.read_bytes()).hexdigest(),
                "instruction": instruction, "video_fps": FRAME_FPS}
    state = args.out / "job.json"
    if args.resume:
        if json.loads(state.read_text(encoding="utf-8")) != manifest:
            raise ValueError("导帧目录、索引或指令已变更，请使用新的输出目录")
    else:
        args.out.mkdir(parents=True, exist_ok=False)
        atomic_json(state, manifest)

    committed = sorted(args.out.glob("vln-*.json"), key=lambda p: int(p.stem.rsplit("-", 1)[1]))
    if len(committed) > len(frames) or any(p != prediction_path(args.out, i) for i, p in enumerate(committed)):
        raise ValueError("历史响应文件缺失或编号不连续，请检查输出目录")
    end = min(len(frames), args.limit or len(frames))
    with (args.out / "summary.csv").open("w", newline="", encoding="utf-8") as summary:
        writer = csv.writer(summary)
        writer.writerow(SUMMARY_COLUMNS)
        for path in committed:
            result = json.loads(path.read_text(encoding="utf-8"))
            writer.writerow(report_row(result))
        summary.flush()
        cursor = len(committed)
        if cursor >= end:
            print(f"已有 {cursor}/{len(frames)} 帧，当前目标已完成。")
            return

        key = (os.environ.get("LIGHT_API_KEY") or getpass("Light API Key（输入不显示）: ")).strip()
        if not (key.startswith("lr-") and key[3:].isascii() and key[3:].isalnum()):
            raise ValueError("请输入控制台生成的完整 lr- API Key")

        def api_for_episode():
            return replay_session(key)

        @lru_cache(maxsize=300)
        def get_frame(i):
            file = source / f"frame{i:04d}.jpg"
            return encode_frame(file.read_bytes(), file)

        with api_for_episode() as api:
            _, config, _, request_id = api.call("GET", "/v1/navigation/config")
        require_vln_session(config)
        if config.get("video_fps") != FRAME_FPS:
            raise ValueError(f"API 当前采样配置为 {config.get('video_fps')}，与导出的 10 Hz 不同")
        if config.get("max_pixels_per_frame", 0) < 384 * 288:
            raise ValueError("当前云端针孔相机像素预算小于 384×288")
        atomic_json(args.out / "config.json", config)
        print(f"API 配置通过，X-Request-Id={request_id}。将上传索引 {cursor}–{end-1} 的图像到 {HOST}。", flush=True)

        run_batch(api_for_episode, frames, args, instruction, get_frame, cursor, end, writer, summary)
        print(f"已保存 {end}/{len(frames)} 帧的预测，结果目录 {args.out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    export = sub.add_parser("extract", help="读取 MCAP，逐帧导出整包")
    export.add_argument("bag", type=Path)
    export.add_argument("--topic", default=DEFAULT_TOPIC)
    export.add_argument("--out", type=Path, required=True)
    run = sub.add_parser("replay", help="上传已导出的帧并保存云端结果")
    run.add_argument("frames", type=Path)
    run.add_argument("--out", type=Path, required=True)
    run.add_argument("--instruction", default="Follow the corridor ahead. At corners, follow the visible walkway.")
    run.add_argument("--limit", type=int, help="只处理到指定总帧数，包含已有结果")
    run.add_argument("--resume", action="store_true")
    run.add_argument("--segment-frames", type=int, default=300)
    args = parser.parse_args()
    try:
        (extract if args.command == "extract" else replay)(args)
    except KeyboardInterrupt:
        parser.exit(130, "\n已中断。回放可使用 --resume 继续。\n")
    except (OSError, ValueError, RuntimeError, KeyError, HTTPException, ImportError) as error:
        parser.exit(1, f"失败：{error}\n回放中断时可用同样参数加 --resume 继续。\n")


if __name__ == "__main__":
    main()
