# Agras MID360 ROS 驱动

这个项目提供 DJI Agras 版 MID360 的 ROS2 驱动。主驱动直接接收并解析 Agras UDP 数据，独立于 Livox SDK2。ROS1 驱动和两个版本共用的协议源码仍在项目中。

- `mid360_agras_driver/` 是 ROS2 功能包，包含驱动、配置、launch 和 RViz。
- `mid360_agras_livox_compat/` 保留旧的 ROS 2 启动命令，转到同一个 Agras 驱动。
- `common/` 是 ROS1 和 ROS2 共用的 UDP 和协议实现。
- `ros1/` 是保留的 ROS1 功能包。内有 `COLCON_IGNORE`，避免 ROS2 构建时出现同名包。

上游项目为 [xiaobai0818/mid360-agras-ros（Gitee）](https://gitee.com/xiaobai0818/mid360-agras-ros.git)。

原作者的 [中文 README](src/mid360-agras-ros/mid360_agras_driver/README.md) 和 [英文 README](src/mid360-agras-ros/mid360_agras_driver/README.en.md) 按原文保存在驱动包内。其中的目录和启动默认值对应原版本。

## 构建

使用 ROS 2 Humble。在构建前，加载提供 `livox_ros_driver2/msg/CustomMsg` 的工作区，或者在同一工作区放入已配置为 ROS 2 的官方包。Agras 节点链接官方消息类型，UDP 和设备控制走 Agras 驱动。

```bash
source /opt/ros/humble/setup.bash
# 若 Livox 包在另一个工作区，先 source 该工作区的 install/setup.bash
colcon build --symlink-install --packages-up-to mid360_agras_livox_compat
source install/setup.bash
```

只需要新入口时，可以改用 `--packages-up-to mid360_agras_driver`。包含 `mid360_agras_livox_compat` 的构建也会安装旧入口，供使用旧命令的脚本迁移。

## 启动

```bash
ros2 launch mid360_agras_driver rviz_MID360_launch.py
ros2 launch mid360_agras_driver msg_MID360_launch.py
ros2 launch mid360_agras_driver driver_MID360_launch.py namespace:=agras
```

| 启动文件 | 默认点云类型 | 界面 |
| --- | --- | --- |
| `driver_MID360_launch.py` | `xfer_format=0`，`sensor_msgs/msg/PointCloud2` | 无 |
| `rviz_MID360_launch.py` | `xfer_format=0`，`sensor_msgs/msg/PointCloud2` | RViz，可用 `rviz:=false` 关闭 |
| `msg_MID360_launch.py` | `xfer_format=1`，`livox_ros_driver2/msg/CustomMsg` | 无 |

两种格式都使用 `/livox/lidar`，每次启动只发布其中一种。IMU 独立发布到 `/livox/imu`。传 `namespace:=agras` 可使用 `/agras/livox/lidar` 和 `/agras/livox/imu`。旧 ROS 2 自有 CustomMsg、`xfer_format=4` 和额外 `/pointcloud` 话题已退役。需要读取旧自有消息的 rosbag 时，可使用之前的 `a9a99cf` 构建环境。

各 ROS 2 启动入口默认使用 `shutdown_on_exit:=true`，驱动退出时结束整个 Launch。将驱动作为实车编排的一部分时，可传 `shutdown_on_exit:=false`，让同一 Launch 中的其他节点继续运行，便于双雷达 `auto` 模式回退到主雷达。

- 点云默认 **20 Hz**，频率参数限幅到 `0.5–100 Hz`。可传 `publish_freq:=10.0` 使用官方普通 MID360 的默认频率。IMU 按实际收包转发。
- 点云和 IMU 默认 Frame 均为 `livox_frame`，可分别用 `frame_id` 和 `imu_frame_id` 设置消息头。需要安装外参时另配实际 TF。
- QoS 为 Reliable、Volatile、Keep Last，深度 `256`。`multi_topic:=1` 使点云和 IMU 带 IP 后缀（如 `livox/lidar_192_168_1_10`），深度变为 `64`。
- `params_file` 默认读 `MID360_ros.yaml`，`user_config_path` 默认读 `MID360_agras.yaml`。显式的 Launch 参数优先于 YAML。`data_src=0` 是实时 UDP 输入，`output_data_type=0` 是 ROS 发布。
- ROS 2 消息布局、话题及 QoS 对照 [官方 MID360 源码](https://github.com/Livox-SDK/livox_ros_driver2/tree/21445540f0d100dc86a7e6df312dd70bbdb4afdf)。

## 网络与设备控制

默认在 `192.168.1.20/24` 的有线网口接收来自 `192.168.1.10` 的数据。Agras 设备发现用 UDP `50000`、控制用 `60000`、点云用 `60001`、IMU 用 `60003`。设备配置采用 Agras YAML，`configure_dest=false` 默认沿用设备当前的投递设置。

传 `passive:=true` 可以接收已在发送的数据。该选项禁用设备控制，包括写 FOV、改变数据目的地址、开始采样和退出待机。本地裁剪参数仍有效。同一台设备的 UDP 端口应只由一个驱动实例占用。

### 时间戳和 IMU

`timestamp_source:=host` 为默认值。点云与 IMU 使用主机收包时的系统时间。包内点时间按官方驱动的 `time_interval × 100 / dot_num` 计算，单位纳秒。点云帧头使用首个发布点的时间。CustomMsg 的 `timebase` 为同一整数时间，`offset_time` 是相对首点的纳秒差。PointCloud2 的 `timestamp` 为绝对纳秒，以 `FLOAT64` 存储，低位纳秒可能舍入。主机收包时间含网络和调度延迟。

`timestamp_source:=device` 需要先在实体设备上验证。此模式等待点云和 IMU 都有连续、同类型的同步时间，检查可表示范围、相对主机的粗略时间域以及两路时间一致性。小范围倒退包会被丢弃并计数。时间失效或大幅跳变时暂停两路输出，恢复设备时钟后重启驱动。时间戳和组帧使用物理时钟，`use_sim_time` 无法替换设备或主机收包时间。

`diagnostics` 报告两路原始 `time_type`、时间戳、异常和队列丢弃、估算丢包及过滤统计。IMU 透传原始六轴值并拒发 NaN 和 Inf。官方普通 MID360 实际使用 `rad/s` 和 `g`，Agras 原始单位和轴向须由实体设备验证。IMU 的 `orientation_covariance[0]=-1` 表示无姿态估计。诊断会显示六轴重复样本计数及幅值峰值，硬件量程和饱和阈值有待实测。

Tag 原始字节透传，Agras Tag 位含义及双回波线号待真机验证。单回波 `line` 按包内顺序对 4 取模。驱动保留 Agras 的全零填充点过滤与 `80 m` 量程裁剪。可用 `publish_fill:=true max_range:=0.0` 查看未经这两种过滤的数据。

### 多雷达时间基准

驱动沿用 MID360 的 ROS 逐点时间格式。将来做多雷达融合时，优先让所有设备使用同一个已验证的 PTP 主时钟，再检查时间基准、锁定状态和两路逐点时间偏差。当前实测的 Agras 是 `time_type=0`，PTP 能力仍需实机验证。

至少一台设备无法硬件同步时，先用同一台主机的收包时间联调。用两台雷达同时看到的运动目标测量固定偏差、抖动和漂移。按采样逐点时间对齐，`publish_freq` 和 ROS 命名空间分别控制组帧频率和话题名称。

## 无雷达自检

用上述命令构建并加载包含旧启动别名的工作区后，在本仓库根目录执行：

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187 python3 \
  src/mid360-agras-ros/common/test/ros2_smoke_test.py
```

测试使用 `127.0.0.1` / `127.0.0.2` 和临时 UDP 端口发送模拟数据，检查话题、消息字段、QoS、主机和设备时间语义、参数校验、被动接收、设备时钟失效和异常 IMU。回环测试关闭 RViz。

## Humble 实机测试

2026-11-27 在一台 Agras MID360 上，以默认 `timestamp_source:=host` 和 `publish_freq=20.0` 分别测试改造前的两个 Livox 兼容入口。

| 项目 | 实测结果 |
| --- | --- |
| PointCloud2 | 9 秒收到 180 帧，约 20 Hz。校验了字段偏移、26 字节点布局和逐点绝对时间 |
| Livox CustomMsg | 9 秒收到 180 帧，约 20 Hz。校验了官方消息类型、点数、`timebase` 和 `offset_time` |
| IMU | 原始 UDP 和 ROS 各测 25 秒，平均分别为 190.96 Hz 和 191.15 Hz，每秒 186–197 个样本。ROS 测量窗口内驱动收到 4,779 包，订阅端收到 4,779 条消息 |
| 设备时间 | 两路原始 `time_type=0`。8 秒采样内原始时间戳连续递增。选用 `timestamp_source:=device` 时，驱动报告未同步并暂停发布点云与 IMU |

这台设备实际从 `192.168.1.10` 发往 `192.168.1.20:60001/60003`。控制口在同次测试中读回 `192.168.1.5:56301/56401`，与抓到的 UDP 目的端口不同。实测使用默认设置 `configure_dest:=false`。

IMU 实测频率和波动来自收到的设备数据。`publish_freq` 只控制点云组帧。启动驱动后，可分别运行以下命令观察发布频率与时间源状态。

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /diagnostics --once
```

### 统一驱动实机复测

2026-11-30 在工控机的 Humble Docker 容器内，以 ROS 域 `6` 和 `passive:=true` 测试统一驱动。PointCloud2 和官方 CustomMsg 各收到 175 帧，均为 `20.00 Hz`。核对了消息类型、QoS、首点时间、逐点时间和 IMU 同一主机时间基准。IMU 两轮分别为 `170.48 Hz` 和 `172.27 Hz`，驱动诊断未记录 IMU 丢包、队列丢弃或无效样本。两路设备报文仍为 `time_type=0`。`timestamp_source:=device` 报告等待同步，并停止发布两路数据。

## ROS1

使用 ROS Noetic。将 `src/mid360-agras-ros/ros1/mid360_agras_driver` 符号链接到独立 catkin 工作区的 `src/`，再运行 `catkin_make`。ROS1 的 launch 名和点云默认频率沿用原版本。
