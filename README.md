# ros2-mid360

ROS 2 workspace for a MID360 / FAST-LIO / PX4-MAVROS drone hold-position baseline.

This repository keeps the working baseline code for a 3D LiDAR hold-position task:

- Livox MID360 driver through `livox_ros_driver2`
- FAST-LIO odometry and mapping
- `drone_bridge` conversion from FAST-LIO odometry to MAVROS odometry output
- PX4 / QGC / MAVROS setup notes under `docs/`
- A local Livox-SDK2 source snapshot under `third_party/Livox-SDK2`

Baseline commit:

```text
7658f5509e1fa9dcbdbbec7a4c4b672ff2d6c683
baseline: dingdain git2026.5.30 complete 3D lidar hold-position task
```

## Repository Layout

```text
.
├── src/
│   ├── FAST_LIO_ROS2/        # fast_lio package
│   ├── drone_bridge/         # FAST-LIO odometry to MAVROS odometry bridge
│   └── livox_ros_driver2/    # Livox ROS 2 driver submodule
├── third_party/
│   └── Livox-SDK2/           # local SDK source snapshot used by this baseline
├── docs/                     # PX4, EKF2, FAST-LIO, MID360 notes
├── tools/                    # monitor scripts
├── .gitignore
└── .gitmodules
```

Generated workspace directories are intentionally ignored:

```text
build/
install/
log/
bag/
```

## Tested Environment

Current baseline machine:

- Ubuntu 22.04.5 LTS
- ROS 2 Humble
- Livox-SDK2 snapshot: `b86ba5e34c88250f58801ad1467b7edde831259d`

For PX4 flight testing, prepare PX4, QGroundControl, MAVROS, and the vehicle network parameters according to the notes in `docs/`.

## Restore On A New Computer

Clone with submodules:

```bash
git clone --recursive git@github.com:mapetsss/ros2-mid360.git
cd ros2-mid360
```

If the repository was cloned without `--recursive`, initialize submodules afterwards:

```bash
git submodule update --init --recursive
```

Install common tools:

```bash
sudo apt update
sudo apt install -y build-essential cmake git python3-colcon-common-extensions python3-rosdep
```

Initialize `rosdep` if this machine has not done it before:

```bash
sudo rosdep init
rosdep update
```

Source ROS 2:

```bash
source /opt/ros/humble/setup.bash
```

Build and install Livox-SDK2 first:

```bash
cd third_party/Livox-SDK2
mkdir -p build
cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig
```

Return to the workspace and install ROS dependencies:

```bash
cd ../../..
rosdep install --from-paths src --ignore-src -r -y
```

If MAVROS is needed on the target machine:

```bash
sudo apt install -y ros-humble-mavros ros-humble-mavros-extras
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
```

Build the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

## Main Launch Files

MID360 Livox driver:

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

FAST-LIO with MID360 config:

```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml
```

FAST-LIO odometry to MAVROS odometry bridge:

```bash
ros2 launch drone_bridge fastlio_to_px4_odom.launch.py
```

Monitor key topics:

```bash
./tools/monitor_mid360_fastlio.sh all
```

## Important Topics

Typical data flow for this baseline:

```text
/livox/lidar and /livox/imu
  -> fast_lio
  -> /Odometry and /cloud_registered
  -> drone_bridge
  -> /mavros/odometry/out
```

## Notes

- Do not commit `build/`, `install/`, `log/`, rosbag files, point cloud dumps, model weights, or videos.
- `src/livox_ros_driver2` and the ikd-Tree directories are Git submodules; use `git submodule update --init --recursive` after clone.
- `third_party/Livox-SDK2` is a source snapshot, not a nested Git repository. It is included so a new computer can rebuild the SDK version used by this baseline.
- Keep flight tests conservative after every clone or dependency change. Confirm PX4 EKF2 and MAVROS configuration before arming.

## Suggested Development Flow

Create a branch before changing PX4 EKF2 velocity input, control logic, or sensor frames:

```bash
git switch -c feature/px4-ekf2-velocity-input
```

Check status before every commit:

```bash
git status --short -uall
git diff --stat
```
