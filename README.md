# ros2-mid360

这是一个用于 MID360 / FAST-LIO / PX4-MAVROS 无人机定点任务的 ROS 2 工作区。

本仓库保存当前已经跑通的 3D 雷达定点任务基准代码，主要包含：

- 通过 `livox_ros_driver2` 接入 Livox MID360 雷达
- FAST-LIO 里程计与建图
- `drone_bridge`：把 FAST-LIO 输出的里程计转换为 MAVROS odometry 输出
- `docs/` 下的 PX4 / QGC / MAVROS 配置和排查说明
- `third_party/Livox-SDK2` 下的本地 Livox-SDK2 源码快照

基准提交：

```text
7658f5509e1fa9dcbdbbec7a4c4b672ff2d6c683
baseline: dingdain git2026.5.30 complete 3D lidar hold-position task
```

## 工程结构

```text
.
├── src/
│   ├── FAST_LIO_ROS2/        # fast_lio 功能包
│   ├── drone_bridge/         # FAST-LIO 里程计到 MAVROS odometry 的桥接包
│   └── livox_ros_driver2/    # Livox ROS 2 驱动 submodule
├── third_party/
│   └── Livox-SDK2/           # 本基准使用的本地 SDK 源码快照
├── docs/                     # PX4、EKF2、FAST-LIO、MID360 说明
├── tools/                    # 监控和检查脚本
├── .gitignore
└── .gitmodules
```

以下工作区生成目录不会提交到 Git：

```text
build/
install/
log/
bag/
```

## 已验证环境

当前基准机器：

- Ubuntu 22.04.5 LTS
- ROS 2 Humble
- Livox-SDK2 快照：`b86ba5e34c88250f58801ad1467b7edde831259d`

进行 PX4 飞行测试前，请按照 `docs/` 中的说明准备 PX4、QGroundControl、MAVROS 和飞控网络参数。

## 网络与 IP 分配规则

本工程把 SSH 远程登录网络和 MID360 雷达数据网络分开使用，避免雷达 UDP 数据、DDS 发现和普通局域网通信互相干扰。

当前基准记录中的分配如下：

```text
用途              网卡/来源           IP
SSH/普通局域网    路由器/Wi-Fi/上位机  192.168.1.120
MID360 主机网口   enp1s0              192.168.2.50/24
MID360 雷达       雷达本体             192.168.2.154
```

规则：

- `192.168.1.x` 网段用于 SSH 登录、GitHub、QGC 或普通局域网通信；不要把 MID360 雷达配置到这个网段。
- `192.168.2.x` 网段专用于 MID360 有线网口；主机固定为 `192.168.2.50/24`，雷达固定为 `192.168.2.154`。
- MID360 驱动配置文件必须和主机/雷达 IP 保持一致：`src/livox_ros_driver2/config/MID360_config.json`。
- 当前 MID360 使用单播数据流，不使用 `multicast_ip`。点云和 IMU 数据从 `192.168.2.154` 发往 `192.168.2.50`。
- 启动前先确认雷达网口地址，不要只看 SSH 能不能连上；SSH 可用不代表雷达网段正确。

快速检查：

```bash
ip -brief address show enp1s0
ping -c 2 -I enp1s0 192.168.2.154
```

预期：

```text
enp1s0 包含 192.168.2.50/24
192.168.2.154 可以 ping 通
```

如果新电脑的普通局域网 SSH 地址变化，只更新 SSH 连接方式即可；不要因此修改 `MID360_config.json` 里的 `host_ip` 和 `lidar_ip`。只有当雷达专用网卡或 MID360 本体 IP 被重新规划时，才同步修改 netplan、UFW 和 `MID360_config.json`。

## 新电脑恢复步骤

克隆仓库并同时拉取 submodule：

```bash
git clone --recursive git@github.com:mapetsss/ros2-mid360.git
cd ros2-mid360
```

如果克隆时忘记加 `--recursive`，进入仓库后再执行：

```bash
git submodule update --init --recursive
```

安装常用编译工具：

```bash
sudo apt update
sudo apt install -y build-essential cmake git python3-colcon-common-extensions python3-rosdep
```

如果这台机器还没有初始化过 `rosdep`，先执行：

```bash
sudo rosdep init
rosdep update
```

加载 ROS 2 环境：

```bash
source /opt/ros/humble/setup.bash
```

先编译并安装 Livox-SDK2：

```bash
cd third_party/Livox-SDK2
mkdir -p build
cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig
```

回到 ROS 2 工作区并安装依赖：

```bash
cd ../../..
rosdep install --from-paths src --ignore-src -r -y
```

如果目标机器需要 MAVROS：

```bash
sudo apt install -y ros-humble-mavros ros-humble-mavros-extras
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
```

编译工作区：

```bash
colcon build --symlink-install
source install/setup.bash
```

## 主要启动命令

启动 MID360 Livox 驱动：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

使用 MID360 配置启动 FAST-LIO：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml
```

启动 FAST-LIO 到 MAVROS odometry 的桥接：

```bash
ros2 launch drone_bridge fastlio_to_px4_odom.launch.py
```

监控关键话题：

```bash
./tools/monitor_mid360_fastlio.sh all
```

## 关键话题

当前基准版本的典型数据流：

```text
/livox/lidar and /livox/imu
  -> fast_lio
  -> /Odometry and /cloud_registered
  -> drone_bridge
  -> /mavros/odometry/out
```

## 注意事项

- 不要提交 `build/`、`install/`、`log/`、rosbag、点云文件、模型权重或视频文件。
- `src/livox_ros_driver2` 和 ikd-Tree 目录是 Git submodule；克隆后需要执行 `git submodule update --init --recursive`。
- `third_party/Livox-SDK2` 是源码快照，不是嵌套 Git 仓库。它用于保证新电脑可以重新编译本基准版本使用的 SDK。
- 每次 clone、换电脑或改依赖之后，飞行测试都要保守进行。解锁前先确认 PX4 EKF2 和 MAVROS 配置正确。

## 后续开发建议

修改 PX4 EKF2 速度输入、控制逻辑或传感器坐标系前，先新建分支：

```bash
git switch -c feature/px4-ekf2-velocity-input
```

每次提交前先检查状态：

```bash
git status --short -uall
git diff --stat
```
