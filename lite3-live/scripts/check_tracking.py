"""用保存的预测逐帧复算真机选点与曲率。无需 ROS、网络或 API Key。"""
import argparse
from collections import Counter
import csv
import json
import sys
from math import isfinite
from pathlib import Path
from contextlib import contextmanager
from tempfile import TemporaryDirectory

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lite3_lightnav.cloud_client import validate_prediction
from lite3_lightnav.geometry import tracking_decision

# Match the live trial limits. Each prediction starts at its own capture pose.
ORIGIN = (0.0, 0.0, 0.0)
MAX_LINEAR = 0.30
MAX_ANGULAR = 0.30
COLUMNS = ("file", "assumed_speed_mps", "kind", "valid_count", "target_x_m", "target_y_m",
           "lookahead_m", "extended", "curvature_per_m", "target_v_mps", "target_w_radps")


def evaluate(data, speed):
    validate_prediction(data)
    if data["is_stop"]:
        return ("model_stop", 0, None, None, None, False, None, 0., 0.)
    decision = tracking_decision(data["waypoints"], ORIGIN, MAX_LINEAR, MAX_ANGULAR,
                                 speed=speed, origin=ORIGIN)
    v, w = decision.velocity
    if not (0 <= v <= MAX_LINEAR and abs(w) <= MAX_ANGULAR):
        raise ValueError(f"跟踪目标速度超出限制 {decision.velocity}")
    return (decision.kind, decision.valid_count, *(decision.target_xy or (None, None)),
            decision.lookahead_m, decision.extended_lookahead, decision.curvature, v, w)


@contextmanager
def csv_report(output):
    if output is None:
        yield None
        return
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        report = Path(temp) / "tracking.csv"
        with report.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(COLUMNS)
            yield writer
        # Publish only complete reports. An existing file is never replaced.
        output.hardlink_to(report)


def inspect_predictions(folder, speed, output=None):
    if not isfinite(speed) or speed < 0:
        raise ValueError("假设前进速度必须是非负有限数")
    paths = sorted(folder.glob("vln-*.json"), key=lambda p: int(p.stem.rsplit("-", 1)[1]))
    if not paths:
        raise ValueError(f"{folder} 中未找到 vln-*.json")
    counts = Counter()
    extended = 0
    with csv_report(output) as writer:
        for path in paths:
            try:
                row = evaluate(json.loads(path.read_text(encoding="utf-8")), speed)
            except (TypeError, ValueError, AttributeError) as error:
                raise ValueError(f"{path.name} 数据无效，{error}") from error
            if writer is not None:
                writer.writerow((path.name, speed, *row))
            counts[row[0]] += 1
            extended += row[5]
    return counts, extended


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--predictions", type=Path, required=True, help="含 vln-*.json 的录包推理结果目录")
    parser.add_argument("--speed", type=float, default=MAX_LINEAR, help="假设的机身前进速度，默认 0.30 m/s")
    parser.add_argument("--csv", type=Path, help="另存逐帧报告，使用新文件名")
    args = parser.parse_args()
    try:
        counts, extended = inspect_predictions(args.predictions, args.speed, args.csv)
    except (OSError, ValueError) as error:
        parser.exit(1, f"复算失败，{error}\n")
    print(f"共 {sum(counts.values())} 帧，假设速度 {args.speed:g} m/s，各类决策 {dict(counts)}，"
          f"其中加长前瞻 {extended} 帧")
    if args.csv:
        print(f"已保存 {args.csv}")
