> ROS2 Fork repo maintainer: [Ericsiii](https://github.com/Ericsii)

> **Branch `no-livox`** — Livox support is kept, the *driver package* is not.
> `livox_ros_driver2` is no longer required and `livox_ros_driver2::CustomMsg`
> is gone: every sensor, Livox included, is read from
> `sensor_msgs/PointCloud2`. A Livox-style cloud (x y z intensity tag line
> timestamp) is handled by `lidar_type: 1`, which is the driver-free
> equivalent of the previous CustomMsg path. The `ros2` branch keeps the
> original driver-based support.

## Related Works and Extended Application

**SLAM:**

1. [ikd-Tree](https://github.com/hku-mars/ikd-Tree): A state-of-art dynamic KD-Tree for 3D kNN search.
2. [R2LIVE](https://github.com/hku-mars/r2live): A high-precision LiDAR-inertial-Vision fusion work using FAST-LIO as LiDAR-inertial front-end.
3. [LI_Init](https://github.com/hku-mars/LiDAR_IMU_Init): A robust, real-time LiDAR-IMU extrinsic initialization and synchronization package..
4. [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION): The integration of FAST-LIO with **Re-localization** function module.

**Control and Plan:**

1. [IKFOM](https://github.com/hku-mars/IKFoM): A Toolbox for fast and high-precision on-manifold Kalman filter.
2. [UAV Avoiding Dynamic Obstacles](https://github.com/hku-mars/dyn_small_obs_avoidance): One of the implementation of FAST-LIO in robot's planning.
3. [UGV Demo](https://www.youtube.com/watch?v=wikgrQbE6Cs): Model Predictive Control for Trajectory Tracking on Differentiable Manifolds.
4. [Bubble Planner](https://arxiv.org/abs/2202.12177): Planning High-speed Smooth Quadrotor Trajectories using Receding Corridors.

<!-- 10. [**FAST-LIVO**](https://github.com/hku-mars/FAST-LIVO): Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry. -->

## FAST-LIO
**FAST-LIO** (Fast LiDAR-Inertial Odometry) is a computationally efficient and robust LiDAR-inertial odometry package. It fuses LiDAR feature points with IMU data using a tightly-coupled iterated extended Kalman filter to allow robust navigation in fast-motion, noisy or cluttered environments where degeneration occurs. Our package address many key issues:
1. Fast iterated Kalman filter for odometry optimization;
2. Automaticaly initialized at most steady environments;
3. Parallel KD-Tree Search to decrease the computation;

## FAST-LIO 2.0 (2021-07-05 Update)
<!-- ![image](doc/real_experiment2.gif) -->
<!-- [![Watch the video](doc/real_exp_2.png)](https://youtu.be/2OvjGnxszf8) -->
<div align="left">
<img src="doc/real_experiment2.gif" width=49.6% />
<img src="doc/ulhkwh_fastlio.gif" width = 49.6% >
</div>

**Related video:**  [FAST-LIO2](https://youtu.be/2OvjGnxszf8),  [FAST-LIO1](https://youtu.be/iYCY6T79oNU)

**Pipeline:**
<div align="center">
<img src="doc/overview_fastlio2.svg" width=99% />
</div>

**New Features:**
1. Incremental mapping using [ikd-Tree](https://github.com/hku-mars/ikd-Tree), achieve faster speed and over 100Hz LiDAR rate.
2. Direct odometry (scan to map) on Raw LiDAR points (feature extraction can be disabled), achieving better accuracy.
3. Since no requirements for feature extraction, FAST-LIO2 can support many types of LiDAR including spinning (Velodyne, Ouster) and solid-state (Livox Avia, Horizon, MID-70) LiDARs, and can be easily extended to support more LiDARs.
4. Support external IMU.
5. Support ARM-based platforms including Khadas VIM3, Nivida TX2, Raspberry Pi 4B(8G RAM).

**Related papers**: 

[FAST-LIO2: Fast Direct LiDAR-inertial Odometry](doc/Fast_LIO_2.pdf)

[FAST-LIO: A Fast, Robust LiDAR-inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter](https://arxiv.org/abs/2010.08196)

**Contributors**

[Wei Xu 徐威](https://github.com/XW-HKU)，[Yixi Cai 蔡逸熙](https://github.com/Ecstasy-EC)，[Dongjiao He 贺东娇](https://github.com/Joanna-HE)，[Fangcheng Zhu 朱方程](https://github.com/zfc-zfc)，[Jiarong Lin 林家荣](https://github.com/ziv-lin)，[Zheng Liu 刘政](https://github.com/Zale-Liu), [Borong Yuan](https://github.com/borongyuan)

<!-- <div align="center">
    <img src="doc/results/HKU_HW.png" width = 49% >
    <img src="doc/results/HKU_MB_001.png" width = 49% >
</div> -->

## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
**Ubuntu >= 20.04**

The **default from apt** PCL and Eigen is enough for FAST-LIO to work normally.

ROS >= Foxy (Recommend to use ROS-Humble). [ROS Installation](https://docs.ros.org/en/humble/Installation.html)

### 1.2. **PCL && Eigen**
PCL    >= 1.8,   Follow [PCL Installation](https://pointclouds.org/downloads/#linux).

Eigen  >= 3.3.4, Follow [Eigen Installation](http://eigen.tuxfamily.org/index.php?title=Main_Page).

### <span id="1.3">1.3. Supported LiDAR inputs</span>

This branch takes **`sensor_msgs/PointCloud2` only** — no Livox driver package is
needed or used. Select the format with `preprocess.lidar_type`:

| `lidar_type` | expected input |
|---|---|
| `1` | Livox-style PointCloud2 (`x y z intensity tag line timestamp`) — HAP, Avia, Horizon, Mid-360, or a simulator plugin |
| `2` | Velodyne PointCloud2 (`x y z intensity time ring`) |
| `3` | Ouster PointCloud2. Both shapes work: the driver cloud (`x y z intensity t reflectivity ring ambient range`) and a simulator/bridge cloud (`x y z intensity ring`, no per-point time). The point type is chosen from the fields present, so no casting warnings are printed |
| `4` | tagged PointCloud2 without per-point time (`x y z intensity tag line`); the scan time is reconstructed from the yaw sweep |
| anything else | falls back to the generic PointCloud2 handler |

Anything that publishes a PointCloud2 with per-point fields works, including
Gazebo/gz-sim sensor plugins.


## 2. Build
Clone the repository and colcon build:

```bash
    cd <ros2_ws>/src # cd into a ros2 workspace folder
    git clone https://github.com/Ericsii/FAST_LIO_ROS2.git --recursive
    cd ..
    rosdep install --from-paths src --ignore-src -y
    colcon build --symlink-install
    . ./install/setup.bash # use setup.zsh if use zsh
```
- If you want to use a custom build of PCL, add the following line to ~/.bashrc
```export PCL_ROOT={CUSTOM_PCL_PATH}```
## 3. Directly run
Noted:

A. Please make sure the IMU and LiDAR are **Synchronized**, that's important.

B. The warning message "Failed to find match for field 'time'." means the timestamps of each LiDAR points are missed in the rosbag file. That is important for the forward propagation and backwark propagation.

C. We recommend to set the **extrinsic_est_en** to false if the extrinsic is give. As for the extrinsic initiallization, please refer to our recent work: [**Robust Real-time LiDAR-inertial Initialization**](https://github.com/hku-mars/LiDAR_IMU_Init).

### 3.1 Run with a launch file
```bash
cd <ros2_ws>
. install/setup.bash # use setup.zsh if use zsh
ros2 launch fast_lio mapping.launch.py config_file:=ouster64.yaml
```

Pick the config that matches your sensor's PointCloud2 format
(`livox_hap.yaml`, `avia.yaml`, `horizon.yaml`, `mid360.yaml`,
`ouster64.yaml`, `velodyne.yaml`), or copy one and adapt it. For simulation
pass `use_sim_time:=true`.

#### Livox (no driver)
`livox_hap.yaml` targets a Livox HAP published as a PointCloud2, e.g. by the
`livox_laser_simulation` plugin used in simulation:

```bash
ros2 launch fast_lio mapping.launch.py config_file:=livox_hap.yaml use_sim_time:=true
```

The cloud must carry `x y z intensity tag line timestamp`, where `timestamp`
is the absolute time of each point in seconds (the handler subtracts the
header stamp to get the per-point offset used for deskewing). If the
publisher omits `timestamp`, the offsets are simply zero — the scan is then
treated as instantaneous. `scan_line` must be at least the publisher's
`line_count`, because points with `line >= scan_line` are dropped. Set
`extrinsic_T`/`extrinsic_R` to the LiDAR pose in the IMU frame; the values
shipped correspond to the vl400 sentry (`imu_link` -> `livox_hap_link`).

### 3.2 Adapting a config for your own sensor

Edit the chosen yaml file:

1. LiDAR point cloud topic name: ``` lid_topic ```
2. IMU topic name: ``` imu_topic ```
3. ``` lidar_type ``` (see [1.3](#1.3)) and ``` scan_line ``` / ``` timestamp_unit ```
4. Translational extrinsic: ``` extrinsic_T ```
5. Rotational extrinsic: ``` extrinsic_R ``` (only support rotation matrix)
- The extrinsic parameters in FAST-LIO is defined as the LiDAR's pose (position and rotation matrix) in IMU body frame (i.e. the IMU is the base frame).
- Set parameter ```time_sync_en``` to true to use the simple software time sync between LiDAR and IMU. Turn it on **ONLY IF external time synchronization is really not possible**, since the software time sync cannot make sure accuracy.

### 3.3 TF and frame names

FAST-LIO estimates the pose of the **IMU**, not of the robot body, and it used
to publish everything under the fixed names `camera_init` (map) and `body`
(IMU). Both are now parameters:

```yaml
publish:
    map_frame:  odom     # was camera_init
    body_frame: body     # the IMU frame the estimate lives in
```

That is enough to place the output in a normal ROS tree, as long as `body`
becomes the parent of the robot root. `body` must **not** be renamed to an
existing URDF link such as `imu_link`, because robot_state_publisher already
gives that link a parent and TF allows exactly one.

The launch file does the join for you when you pass the robot root:

```bash
ros2 launch fast_lio mapping.launch.py config_file:=ouster128.yaml \
  use_sim_time:=true base_frame:=base_link
```

which starts a `static_transform_publisher` for `body -> base_link` using
`body_to_base_xyz` / `body_to_base_rpy` (defaults match the vl400 sentry, where
`base_link -> imu_link` is `-0.68 -0.01 0.10` with no rotation). The resulting
tree is:

```
odom --(FAST-LIO)--> body --(static)--> base_link --(robot_state_publisher)--> sensors
```

Set the RViz fixed frame to `odom`; `/Odometry`, `/cloud_registered` and
`/path` are then all expressed in `odom`.

### 3.4 PCD file save

1. Enable `pcd_save.pcd_save_en` in the config file and set the `map_file_path` to the path where the map will be saved.
2. Launch the fastlio2 according to README.
3. Open RQt and switch to `Plugins->Services->Service Caller`. Trigger the service `/map_save`, then the pcd map file will be generated

```pcl_viewer scans.pcd``` can visualize the point clouds.

*Tips for pcl_viewer:*
- change what to visualize/color by pressing keyboard 1,2,3,4,5 when pcl_viewer is running. 
```
    1 is all random
    2 is X values
    3 is Y values
    4 is Z values
    5 is intensity
```

## 4. Rosbag Example
### 4.1 Velodyne HDL-32E Rosbag

**NCLT Dataset**: Original bin file can be found [here](http://robots.engin.umich.edu/nclt/).

We produce [Rosbag Files](https://drive.google.com/drive/folders/1VBK5idI1oyW0GC_I_Hxh63aqam3nocNK?usp=sharing) and [a python script](https://drive.google.com/file/d/1leh7DxbHx29DyS1NJkvEfeNJoccxH7XM/view) to generate Rosbag files: ```python3 sensordata_to_rosbag_fastlio.py bin_file_dir bag_name.bag```**!!!This ros1 bag should be convert to ros2!!!** To convert ros1 bag to ros2 bag, please follow the documentation [Convert rosbag versions](https://ternaris.gitlab.io/rosbags/topics/convert.html)
    
Run:
```
roslaunch fast_lio mapping_velodyne.launch
rosbag play YOUR_DOWNLOADED.bag
```

## 5.Implementation on UAV
In order to validate the robustness and computational efficiency of FAST-LIO in actual mobile robots, we build a small-scale quadrotor which can carry a Livox Avia LiDAR with 70 degree FoV and a DJI Manifold 2-C onboard computer with a 1.8 GHz Intel i7-8550U CPU and 8 G RAM, as shown in below.

The main structure of this UAV is 3d printed (Aluminum or PLA), the .stl file will be open-sourced in the future.

<div align="center">
    <img src="doc/uav01.jpg" width=40.5% >
    <img src="doc/uav_system.png" width=57% >
</div>

## 6.Acknowledgments

Thanks for LOAM(J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time), [Livox_Mapping](https://github.com/Livox-SDK/livox_mapping), [LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) and [Loam_Livox](https://github.com/hku-mars/loam_livox).
