# 录制数据测试 ｜ 短片、整包和跟踪复算

[项目首页](../README.md) · [环境配置](../lite3-live/docs/setup.md) · [会话处理](../lightnav_core/README.md) · [直接复算已有预测](#offline)

| 已有数据 | 入口 | 处理方式 |
| --- | --- | --- |
| MCAP 中的一段走廊或连续 JPEG | [lightnav_test.py](lightnav_test.py) | 选择片段，默认最多请求 10 帧，模型建议停车后结束 |
| 整个 MCAP | [lightnav_full.py](lightnav_full.py) | 按时间导帧，分段推理，可断点续跑 |
| 保存的 `vln-*.json` | [check_tracking.py](../lite3-live/scripts/check_tracking.py) | 直接复算前瞻距离、曲率和目标速度，不调用云端 |

以下命令在 `~/lightnav/lightnav-full` 下执行。每次导帧或新任务都使用新的输出目录。**只有 replay 会上传画面和消耗 API 额度**，按提示输入密钥。所有测试均不向底盘发送速度。

## 1. 准备录包

```bash
source /opt/ros/jazzy/setup.bash
BAG="$HOME/bag/your_mcap_directory"
ros2 bag info "$BAG"
```

将 `BAG` 换成含 `metadata.yaml` 的 MCAP 目录。默认导出 `/lite3/camera/infra1/image_rect_raw`，支持用 `--topic` 指定其他 `640×480 mono8` 话题。导出结果是 10 Hz 的 `384×288` JPEG 和时间索引。现场录包见[录制命令](../lite3-live/docs/diagnostics.md)。

## 2. 选取短片

以下示例从第 30 秒开始导出 3 秒图像，再对前 10 帧发起云端推理。短片工具要求图像时间连续，若存在明显缺帧，可改用整包工具。

```bash
python3 lightnav_test.py extract "$BAG" --start 30 --seconds 3 --out frames-short
python3 lightnav_test.py replay frames-short --limit 10 --out results/short \
  --instruction 'Walk straight down the hallway.'
```

已有从 `frame0000.jpg` 开始连续编号的 JPEG 时，可跳过导帧，直接用短片工具回放。短片与整包的 `frames.csv` 列不同，请使用对应的工具。

## 3. 整包导出、回放与续跑

以第一幅图像的时间戳为起点，每 100 ms 选取最近的一帧。偏差超过 40 ms 时跳过该时刻，在 `frames.csv` 的 `sample_slot` 中保留缺口。`frames.csv.incomplete` 表示导出未完成。

```bash
python3 lightnav_full.py extract "$BAG" --out frames-run
python3 lightnav_full.py replay frames-run --limit 10 --out results/run
```

检查 `results/run/summary.csv` 的时间、停车标志和末点。确认图像可上传且额度足够后，再执行下方的续跑。去掉 `--limit` 会处理余下全部图像，可能产生数千次请求。

```bash
python3 lightnav_full.py replay frames-run --out results/run --resume
```

- 默认指令为 `Follow the corridor ahead. At corners, follow the visible walkway.`。自定义 `--instruction` 时，续跑必须使用相同原文。
- `--limit` 是包含已完成帧的总数。Ctrl+C 中断后，从第一张尚未保存的图开始新会话。若请求已到云端而本地未保存，续跑可能重复计费。
- 每段最多 300 帧，可用 `--segment-frames` 调整至 1～300。模型建议停车、遇到采样缺口或达到段长时，下一帧重新从会话内编号 0 开始。这里的切段仅用于回放。
- 续跑检查导帧目录、索引摘要、指令与采样频率。不要移动或替换图像。历史响应文件需从 0 开始连续编号。

### 整包输出和验收

| 输出 | 作用 |
| --- | --- |
| `job.json` | 本机输入路径、索引摘要、指令和采样频率，供续跑校验 |
| `config.json` | 云端配置 |
| `summary.csv` | 全局帧号、bag 时间、分段起点、段内编号、耗时、停车建议及末点 |
| `vln-*.json` | 单帧预测及 `_lightnav_replay` 回放信息 |

比较 `frames.csv` 与 `summary.csv` 的数据行数。全包跑完时，两者一致。用 bag 时间找到感兴趣的一帧，将对应 JSON 在[官方轨迹工具](https://platform-docs.lightorigins.cn/zh-cn/models/navigation/viewer/)中打开。每一帧的原点是当时的机器人位姿。

<a id="offline"></a>

## 4. 本地复算跟踪结果

在同一批预测上改变假设速度，检查控制器何时延长前瞻、何时按曲率限速。将 `results/run` 换为短片、整包或其他已有预测目录，CSV 文件需使用新名字。

```bash
python3 ../lite3-live/scripts/check_tracking.py --predictions results/run --speed 0.30 --csv results/fast.csv
python3 ../lite3-live/scripts/check_tracking.py --predictions results/run --speed 0.10 --csv results/slow.csv
```

| CSV 字段 | 含义 |
| --- | --- |
| `file`、`kind` | 原文件和决策类型。前进、转向、无目标、模型建议停车分别为 forward、turn、none、model_stop |
| `valid_count`、`target_x_m`、`target_y_m` | 有效候选数和选中目标的前向、左向位置 |
| `lookahead_m`、`extended` | 前瞻距离、是否为末端缓弯选用远目标 |
| `curvature_per_m` | 跟踪曲率，正值左转、负值右转 |
| `target_v_mps`、`target_w_radps` | 目标线速度和目标角速度，未经过实机控制周期的加减速限制 |

`--speed` 模拟里程计反馈，实机控制器的 0.30 m/s 速度上限保持不变。脚本逐帧以拍摄位姿为原点，不模拟连续运动、云端时延、转向确认和授权保护。需要分析实际发布速度时，查看[真机停车记录](../lite3-live/docs/diagnostics.md)。

省略 `--csv` 只显示统计。对同一段 3377 帧历史预测逐帧复算，假设速度为 0.30 m/s 时有 188 帧加长前瞻，0.10 m/s 时为 0 帧。这组数字只用于核对选点逻辑，实际转向效果需要里程计反馈验证。
