# 环境配置与外部依赖

[项目首页](../../README.md) · [录制数据测试](../../lightnav-full/README.md) · [实机接入](../README.md)

示例以 Ubuntu 24.04、Bash、Python 3.12、ROS 2 Jazzy 为基线。下文用 `~/lightnav` 表示工程根目录，解压到其他位置时请替换路径。脚本按自身位置寻找共享模块。

## 1. 录制数据与云端调用

使用 Python 3.10 及以上版本。已有 JPEG 的云端推理和已有 JSON 的本地复算都只依赖标准库。导出 MCAP 图像和运行实机节点需要 ROS 2。

需要真实预测时，在 [亮源控制台](https://platform.lightorigins.cn/keys) 创建密钥，按程序提示输入。已设置 `LIGHT_API_KEY` 时优先读取环境变量。请勿将密钥写入代码、命令历史、截图或视频。使用自己的实拍图前先确认可以上传。

## 2. ROS 2 数据包与图像

先按 [ROS 2 Jazzy 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 准备 ROS 2 和软件源。已安装 Jazzy 的 Ubuntu 机器按需补齐下列组件。

```bash
sudo apt install python3-opencv python3-numpy python3-yaml \
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap ros-jazzy-rosbag2-py \
  ros-jazzy-rclpy ros-jazzy-sensor-msgs ros-jazzy-nav-msgs \
  ros-jazzy-geometry-msgs ros-jazzy-std-msgs ros-jazzy-std-srvs \
  ros-jazzy-tf2-ros-py ros-jazzy-tf2-msgs
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -c 'import cv2, numpy, yaml, rclpy, rosbag2_py, tf2_ros'
cd ~/lightnav
python3 -B -m unittest discover -s lightnav-full
(
  unset CYCLONEDDS_URI ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
  export ROS_DOMAIN_ID=149 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
  python3 -B -m unittest discover -s lite3-live
)
```

若 Python 环境中找不到 `rclpy`，检查 `which python3` 是否指向系统解释器，重新打开未激活 Conda 的终端。RViz、CycloneDDS 和键盘遥控按需安装。

```bash
sudo apt install ros-jazzy-rviz2 ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-teleop-twist-keyboard
```

## 3. 实机依赖边界

| 部分 | 本项目提供 | 外部提供 |
| --- | --- | --- |
| PC | LightNav 客户端、控制器、诊断和 RViz 配置 | ROS 2 运行环境、传感器接收、速度发送、可选 EKF 和 URDF |
| Lite3 | PC 侧 ROS 接口约定 | 狗端相机驱动、传感器 Sender、速度 Receiver、底盘控制和停机措施 |
| 云端 | 请求构造、采样、重试和结果校验 | 亮源 API 服务、账号和推理额度 |

当前环境在 PC 使用 `~/ros2_ws`，Jazzy、Domain 74、CycloneDDS。狗端使用 `~/workspace/lite3_ws`，Foxy、Domain 0，跨机通信走 UDP 网关。Domain 不同由网关衔接。命令 `run_lite3.sh` 和 `record_latency.sh` 会加载 `${LITE3_ROS_WS:-$HOME/ros2_ws}/scripts/pc_ros_env.bash`。使用同款工作空间但路径不同时可设置 `LITE3_ROS_WS`。

已有自建 ROS 图像源、尚未安装该网关的读者，可在自己的 ROS 环境直接运行下列观测命令。先确认话题类型为 `sensor_msgs/msg/Image`，编码支持 `mono8`、`rgb8` 或 `bgr8`。没有对应里程计时，只能查看本体轨迹。实际话题名请按现场修改。

```bash
source /opt/ros/jazzy/setup.bash
python3 lite3-live/lite3_live.py --image-topic /camera/image_raw \
  --instruction 'Walk straight down the hallway.' --post-stop-seconds 0
```

该命令会向云端发送相机画面。实机控制还要满足 [接口与时钟要求](interfaces.md)，不要伪造有效状态绕过检查。
