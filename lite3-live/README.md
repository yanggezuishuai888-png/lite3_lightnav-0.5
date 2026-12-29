# Lite3 实时接入 LightNav-0.5

[项目首页](../README.md) · [环境依赖](docs/setup.md) · [话题与 TF](docs/interfaces.md) · [转弯跟踪](docs/tracking.md) · [停车回看](docs/diagnostics.md)

`lite3_lightnav/lite3_live.py` 在 PC 上启动 ROS 2 节点 `/lite3_lightnav`。它把实时左红外图像和导航指令发给 LightNav 云端，将返回的航点对齐到本地里程计坐标系，并在试跑授权期间计算速度。

使用 `~/ros2_ws` 的 ROS 2 Jazzy、Domain 74、CycloneDDS、传感器网关和静态 URDF。LightNav 默认使用网关送来的原始足式里程计，可用 `--odom-source ekf` 切回融合里程计。狗端的双目红外相机和 Sender 需提前切换到 `stereo-ir`，由各自的运维入口管理。API Key 从当前进程环境读取，或在启动时通过终端输入，输入不会回显。

**仅观测 → 速度预演 → 有人监护的短试跑**。本目录不启动狗端服务。网关、URDF 和 EKF 由独立工作空间提供，源码包不含这些组件。没有外部网关时先看 [自建环境](docs/setup.md)。

## 目录导览

| 目录 | 内容 |
| --- | --- |
| `lite3_lightnav/` | [真机节点](lite3_lightnav/lite3_live.py)、[跟踪与曲率调速](lite3_lightnav/geometry.py)、[云端推理](lite3_lightnav/cloud_stream.py)、[停车记录](lite3_lightnav/stop_trace.py) |
| `scripts/` | [启动](scripts/run_lite3.sh)、[录包](scripts/record_latency.sh)、[停车回看](scripts/review_stop.py)、[离线复算](scripts/check_tracking.py)、[运行测试](scripts/run_tests.sh) |
| `tests/` | [轨迹跟踪](tests/test_geometry.py)、[云端会话](tests/test_session.py)、[控制及停车诊断](tests/test_stop_trace.py) |
| `config/` | [RViz 显示配置](config/lightnav.rviz) |
| `docs/` | [环境配置](docs/setup.md)、[接口](docs/interfaces.md)、[跟踪参数](docs/tracking.md)、[延时排查](docs/diagnostics.md) |

根目录的 `./run_lite3.sh` 是指向 `scripts/run_lite3.sh` 的相对软链接，两种启动方式使用相同的节点和参数。默认诊断目录仍为 `lite3-live/diagnostics/`。

## 1. 启动 PC 数据链路

每个新 PC 终端先加载环境。已有组件直接复用，缺少的组件各用一个终端启动。

```bash
source ~/ros2_ws/scripts/pc_ros_env.bash
```

```bash
# 终端 1，接收图像和里程计，同时启动 PC 的 command_sender
bash ~/ros2_ws/scripts/run_receiver.sh --camera stereo-ir

# 终端 2，发布本体静态 TF
ros2 launch urdf_pkg static_tf.launch.py

# 可选的终端 3，仅使用 --odom-source ekf 时需要 EKF 位姿和动态 TF
ros2 launch ekf_pkg ekf.launch.py
```

检查实际话题、对端和坐标树。

```bash
ros2 topic list -t
ros2 topic info -v /lite3/camera/infra1/image_rect_raw
ros2 topic info -v /lite3/leg_odom2
```

PC 使用 `--camera stereo-ir` 接收左右红外图。LightNav、配套 RViz 和延时录包默认只使用左红外 `infra1`。若将两端网关切回彩色收发，可用 `--image-topic /lite3/camera/color/image_raw` 指定节点的 RGB 输入。

无线传感器网关保留狗端源时间。检查节点选择的源里程计和 LightNav 日志中的「图像源戳相对 PC 年龄」，以及 `/lite3/gateway/link_valid`、`/lite3/gateway/source_time_valid`。使用 EKF 模式时，可运行 `ros2 run tf2_ros tf2_echo ekf_odom base_link` 检查动态 TF。

## 2. 观察、预演和实机试跑

| 启动方式 | 速度输出 |
| --- | --- |
| `./run_lite3.sh` | 只推理和发布轨迹，无速度发布器 |
| `./run_lite3.sh --trial` | 自主授权或遥控接管时输出到 `/lightnav/cmd_vel_preview` |
| `./run_lite3.sh --trial --velocity-topic /cmd_vel` | 自主授权或遥控接管时输出到 PC 的 `/cmd_vel`，由现有网关转发 |

**注意遥控入口。** `arm` 控制自主跟踪。试跑模式的遥控输入可以独立接管，输出到 `/cmd_vel` 时，请先确认没有其他遥控节点持续发指令。

<a id="observe"></a>

### 先看轨迹

```bash
cd ~/lightnav/lite3-live
./run_lite3.sh --instruction 'Walk straight down the hallway.'
```

上面的示例只观察沿走廊直行的预测，不控制机器狗。省略 `--instruction` 时，默认指令为 `Walk through open, unobstructed areas and keep your distance from obstacles. Continue until you find the red fire extinguisher, then stop. Stay well away from stair railings.`

沿开阔、无障碍的区域行走，与障碍物保持距离。找到红色灭火器后停下。远离楼梯护栏。

默认左红外图是灰度图，无法验证灭火器是否为红色。要按颜色识别目标，先让两端网关收发彩色图，再启动 `./run_lite3.sh --image-topic /lite3/camera/color/image_raw` 进行观测。节点没有独立的灭火器检测器，模型返回停车信号也可能有其他原因。

指令无法恢复过曝区域丢失的细节，也无法保证行人检测和避障，当前节点没有独立测距保护。

默认值在 `lite3_lightnav/lite3_live.py` 的 `DEFAULT_INSTRUCTION`，也可在启动时用 `--instruction` 指定本次任务。

按提示输入 API Key。节点先连接亮源并查询导航配置，启动阶段的套接字超时为 10 秒。看到「云端配置就绪，画面采样 10 Hz」后，节点才取新到达的画面开始采样。推理请求的套接字超时为 2 秒，新轨迹按拍照时间判断，图龄达到 750 ms 会被丢弃，短预测可能更早到期。

在另一个已加载 ROS 环境的终端打开 RViz。

```bash
rviz2 -d ~/lightnav/lite3-live/config/lightnav.rviz
```

RViz 默认使用三维 Orbit 视角，并显示 TF 坐标轴、名字和父子连线。左侧展开 `TF → Tree` 可以查看父子关系。足式模式可以用默认的 `base_link` 和 `/lightnav/path_local` 看本体轨迹，足式位姿历史只在 LightNav 节点内部使用。若选择 EKF 模式且已发布 `ekf_odom → base_link`，可将 Fixed Frame 改为 `ekf_odom`，将 Path 的 Topic 改为 `/lightnav/path`，查看里程计坐标系里的轨迹。

看到「轨迹已对齐」和 `/lightnav/path`，说明相机、云端推理和拍摄时刻的位姿已接通。节点需拿到对齐后的轨迹才能接受试跑授权。

查看状态可执行 `ros2 topic echo /lightnav/status`。云端出错或收到停车建议后，排查原因，再按需重开同一任务。换指令需重新启动节点。

```bash
ros2 service call /lightnav/new_episode std_srvs/srv/Trigger '{}'
```

<a id="preview"></a>

### 再预演速度

退出观察节点，在 `~/lightnav/lite3-live` 启动预演。在另一已加载环境的终端执行 `echo`，为预演速度话题提供订阅者。

```bash
./run_lite3.sh --trial --instruction 'Walk straight down the hallway.'
```

```bash
ros2 topic echo /lightnav/cmd_vel_preview
```

等轨迹对齐后，从另一已加载环境的终端申请授权。

```bash
# 开启本次试跑
ros2 service call /lightnav/arm std_srvs/srv/SetBool '{data: true}'

```

需要提前解除授权时单独执行。

```bash
ros2 service call /lightnav/arm std_srvs/srv/SetBool '{data: false}'
```

服务会检查对齐轨迹、相机与所选里程计的新鲜度、网关状态和速度话题的发布者及订阅者。收到 `success: false` 时，根据返回的 `message` 排查。

### 遥控接管

把 TEL 的 `Twist` 输出重映射到 `/lightnav/cmd_vel_teleop`。也可用 `--teleop-topic` 指定 TEL 已有的独立输出话题。PC `/cmd_vel` 由 LightNav 节点独占发布。使用 ROS 2 键盘遥控时，在已加载 ROS 环境的终端运行下列命令。

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/lightnav/cmd_vel_teleop -p speed:=0.3 -p turn:=0.3
```

收到遥控消息时解除自主授权。遥控在云端失败或 EKF 不可用时也可使用，仍需有效的网关链路和唯一的速度发布者。遥控速度连续 **0.50 秒**未更新时发零速度并结束接管。键盘按 `k` 可立即请求零速度。切回自主前，TEL 要停止发布，持续发送零速度也会保持接管。等待遥控结束和零速度发送完成后，重新调用 `arm` 才能恢复自主。遥控平面线速度上限为 **0.30 m/s**，角速度上限为 **0.30 rad/s**。

### 最后做低速实机验证

在空旷平地由现场人员监护，先确认遥控接管或厂家停机方式有效。退出预演节点，确认狗端 `command_receiver` 在线，且 **PC 的 `command_sender`** 已订阅 `/cmd_vel`。用 `ros2 topic info -v /cmd_vel` 核对端点。

```bash
cd ~/lightnav/lite3-live
./run_lite3.sh --trial --velocity-topic /cmd_vel \
  --trial-seconds 3 --request-hz 5 --instruction 'Walk straight down the hallway.'
```

上例将单次自主授权设为 3 秒，按走廊长度和现场测试范围调整。轨迹对齐后执行同样的 `/lightnav/arm` 调用，收到 `success: true` 才开始自主运动。在 PC 用 `ros2 topic echo /cmd_vel` 查看速度发布情况。狗端是否收到并执行，由实际接收和运动验证。

自主直行最高 **0.30 m/s**，角速度绝对值最高 **0.30 rad/s**。[轨迹跟踪](docs/tracking.md)说明弯道调速和原地转向。当前控制器跟踪新鲜航点，单条预测无法保证完成整次掉头。图像、轨迹、所选里程计或网关失效会解除授权，恢复后需重新授权。独立避障仍由外部系统负责，实机时观察走廊尽头的预测和动作。

## 3. 录包与停车回看

在 `~/lightnav/lite3-live` 执行。使用单独终端运行录包命令，按 Ctrl+C 结束。回看工具读取本地已有的停车记录。

```bash
# 录制 ROS 2 传感器和时间诊断
./scripts/record_latency.sh

# 生成最近一次停车的 HTML 报告
python3 scripts/review_stop.py --open
```

默认在模型建议停车后另开最多 3 秒的只读诊断回合，仍会上传画面。加 `--post-stop-seconds 0` 可关闭。见[停车排查](docs/diagnostics.md)和[录包预测复算](../lightnav-full/README.md#offline)。

## 4. 本地测试

```bash
cd ~/lightnav/lite3-live
./scripts/run_tests.sh --geometry    # 只测轨迹和曲率，无需 ROS
./scripts/run_tests.sh               # 全部真机模块测试，需 ROS 2 Jazzy
```

测试使用模拟 HTTP 响应和隔离的 ROS 环境，不需要 API Key 或真实机器狗。录包回放模块的测试见[环境配置](docs/setup.md)。
