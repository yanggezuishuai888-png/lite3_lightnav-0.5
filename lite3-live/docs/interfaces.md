# 数据流、话题与服务

[项目首页](../../README.md) · [实机指南](../README.md) · [接口](interfaces.md) · [跟踪](tracking.md) · [诊断](diagnostics.md)

```text
D435i 左红外 → 狗端网关 → UDP → PC /lite3/camera/infra1/image_rect_raw
                                       │
                                       ▼
                            PC /lite3_lightnav（节点）
                                       │
                             最新 JPEG + 指令 + 帧号
                                       ▼
                                 LightNav 云端
                                       │
                               预测航点 + is_stop
                                       ▼
          /lightnav/path_local（拍摄时的本体轨迹）
                       │
       从所选里程计查询拍摄时刻的本体位姿
                       │
                       ▼
          /lightnav/path（对齐到所选里程计坐标系）
                       │
           + 当前里程计位姿
                       │
         /lightnav/arm 授权后，计算前进与转向速度
                       │
                选择速度来源 ← /lightnav/cmd_vel_teleop（遥控优先）
                       │
                       ├─ 预演 → /lightnav/cmd_vel_preview
                       └─ 实机 → PC /cmd_vel
                                  → command_sender → UDP
                                  → 狗端 command_receiver → 狗端 /cmd_vel
```

### 订阅与 TF

| 输入 | 来源 | 用途 |
| --- | --- | --- |
| `/lite3/camera/infra1/image_rect_raw` | 传感器网关 | 读取左红外 `mono8` 灰度图，按比例缩放并复制为三通道后编码为 JPEG |
| `/lite3/leg_odom2` | 传感器网关，默认 `--odom-source leg` | 直接读取狗端足式 `Odometry`。节点缓存 `odom → base_link` 位姿，并按原始图像时间戳插值，缓存仅在节点内使用 |
| `/odometry/filtered` 和 `ekf_odom → base_link` | `ekf_pkg`，使用 `--odom-source ekf` 时 | 从过滤里程计获取当前位姿，从 TF 查询拍摄位姿 |
| `/lite3/gateway/link_valid` | 传感器网关 | 判断 PC 与 Lite3 的链路是否有效 |
| `/lite3/gateway/source_time_valid` | 传感器网关 | 判断狗端传感器的源时间是否有效 |
| `/lightnav/cmd_vel_teleop` | 键盘或 TEL 节点 | `--trial` 模式下接收 `geometry_msgs/msg/Twist`，包括零速度。合法且可转发的遥控消息优先，并解除自主授权 |

拍照时，模型预测目标在狗前方 50 cm。等待响应期间，狗已向前走了 10 cm。用拍照时的位姿把目标固定在里程计坐标系，控制器再从当前位置追踪，剩余距离就是 40 cm。

PC 接收网关送来的原始频率图像，再按云端配置的 `video_fps` 单独给 LightNav 采样。`video_fps=10` 时，以相机源时间戳划分 100 ms 采样时段，每段取一张实际收到的图。保留图像原始时间戳供 TF 查询，缺帧时跳过该时段。

图像采样与推理请求各自计频。默认最多发起 4 次推理请求/秒，使用 `--request-hz 5` 可把提交上限设为 5 Hz。同时只保留一个在途请求。请求完成后立即唤醒 ROS 处理结果，到达下一次允许提交的时间就取最新采样图。同一采样时段内，更新的图像可以替换尚未提交的图像。速度控制器独立按 20 Hz 检查授权、轨迹和传感器时效。节点约每 5 秒记录「收图 / 采样 / 推理提交」三种频率。每个导航回合沿用启动时的 `--instruction`。图像发送到亮源云端并消耗 API 额度。

### 发布话题

| 话题 | 内容 |
| --- | --- |
| `/lightnav/path_local` | 以拍摄时的 `base_link` 为参考的预测航点。配套 RViz 默认显示此话题，查询拍摄位姿失败时也可以用它观察预测 |
| `/lightnav/path` | 对齐到 `odom`（足式模式）或 `ekf_odom`（EKF 模式）的航点。跟踪器使用同一坐标系下的航点 |
| `/lightnav/status` | 运行模式、授权、停车建议、云端错误和解除授权等事件 |
| `/lightnav/cmd_vel_preview` 或 PC 端 `/cmd_vel` | 选中的自主或遥控 `Twist`，输出话题由启动参数选定。`linear.x` 为前进速度，`linear.y` 为横移速度，`angular.z` 为转向速度 |

### 服务

| 服务 | 用法 |
| --- | --- |
| `/lightnav/arm`（`std_srvs/srv/SetBool`） | `--trial` 模式提供。`data: true` 请求一次自主授权，默认最多 3 秒，可用 `--trial-seconds` 设置。`data: false` 停止当前运动并解除自主授权。新的遥控输入仍可接管 |
| `/lightnav/new_episode`（`std_srvs/srv/Trigger`） | 清空当前轨迹、解除试跑授权，下张新图按云端帧号 0 开始。沿用原指令，换指令需重新启动节点 |

模型返回 `is_stop=true` 或云端请求失败时会结束当前回合、清空轨迹并解除授权。收到模型停车信号后默认额外开启一次最多 3 秒的独立只读推理，详情见[停车诊断](diagnostics.md)。排查后调用 `new_episode` 恢复导航推理，实机运动需要再次授权。

## 自建网关对接

- 图像是 `sensor_msgs/msg/Image`，订阅使用 `BEST_EFFORT`、`KEEP_LAST(1)`。模型只接收选中的单路图像，支持 `mono8`、`rgb8` 和 `bgr8`。
- 两种里程计都是 `nav_msgs/msg/Odometry`。`header.frame_id` 必须匹配 `odom` 或 `ekf_odom`，`child_frame_id` 为 `base_link`。速度使用机身系的 `twist.twist.linear`。EKF 模式还需按图像时间戳查询动态 TF。
- 两项网关状态都是 `std_msgs/msg/Bool`，要周期发布。授权检查要求链路和源时钟均有效，更新间隔不能超过 1.5 s。用 `ros2 topic info -v` 对照发布者、订阅者与 QoS。历史包中的 `time_valid` 不能直接当作 `source_time_valid`。
- 路径是 `nav_msgs/msg/Path`，状态和 `/lightnav/timing` 为 `std_msgs/msg/String`。后者仅在有订阅者时发布 JSON。速度和遥控使用 `geometry_msgs/msg/Twist`。
- 模型坐标约定为机身前方 +x、左方 +y，偏航逆时针为正。正式试跑前核对实际底盘与机身的轴向、速度单位和时间戳。

## 会话与采样

节点按[亮源导航会话协议](https://platform-docs.lightorigins.cn/zh-cn/api-reference/#inference--session-recovery)检查 `session_modes.vln` 是否包含 `explicit`。首帧从编号 0 开始，自动发送 `X-Session-ID: NEW_SESSION`，后续预测和补帧沿用首帧响应头返回的 ID。每轮结束时尝试释放会话。重开导航与停车诊断均建立独立会话，无需手工填写 ID。

会话实现见 [共享客户端](../../lightnav_core/README.md)。运行时的时间窗口、丢弃与停车原因见 [诊断指南](diagnostics.md)。
