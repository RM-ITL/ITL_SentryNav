# Point-LIO

> ROS2 Fork repo maintainer: [LihanChen2004](https://github.com/LihanChen2004)

## ITL MID360 质量筛选

`preprocess.mid360_tag_filter` 控制 CustomMsg 输入的质量门，普通帧、拼帧的预处理和切帧路径共用。
`legacy` 保留原有 `(tag & 0x30) == 0 || (tag & 0x30) == 0x10`；
`reject_adhesion` 在此基础上追加拒绝 `(tag & 0x03) == 0x02`；
`strict` 使用 Small Point-LIO 等实现的 `(tag & 0x3F) == 0`，不检查高两保留位。

门位于 line 检查之后、有效点步长计数之前。点坐标、反射率、逐点 offset_time 换算及后续
距离/自过滤保持原流程；收紧门会改变抽样成员，保留点最大时间及实际输出帧末时间也可能变化。
标签为优仍可能有假回波，不能将该门等同于障碍物真值判断。

本包单独运行的默认值为 `legacy`，兼容其它 Livox 配置；ITL 的 MID360 YAML 和宿主建图/导航
入口默认 `strict`。宿主参数 `mid360_tag_filter` 覆盖 YAML，选项见
[参数表](../sentry_bringup/LAUNCH_ARGS.md)。其它 PointCloud2 雷达类型不使用本门。
参数启动时校验并设为只读，切换要重启，避免运行时参数值与实际筛选行为不一致。
原始 Livox/pipeline 输出不改，记录的原始包仍可用于对照。

## ITL 诊断轨迹输出

`publish.path_en` 仍控制可选的 `/path`，但它只保留最近 **1000** 个测量样本，完整路径按
steady clock 最多 **5 Hz** 发布，避免无限历史导致内存及序列化/带宽成本随运行时长增长。
路径 header 继承末样本的测量戳；重复戳替换末样本，测量回退或 frame 改变清除旧轨迹。
限频只影响诊断发布，不改变 LIO 求解、`/aft_mapped_to_init`、注册云、TF 或过滤默认。
`/path` 不再是完整会话轨迹；完整轨迹应由录包的逐帧里程计离线重建。
边界由 `include/bounded_path.hpp` 与 `test/bounded_path_test.cpp` 验证，不新增现场调参项。

## Point-LIO: Robust High-Bandwidth Lidar-Inertial Odometry

## Branch: RM25_SMBU_auto_sentry

- Feats: Prior pcd map input

## 1. Introduction

<div align="center">
    <div align="center">
        <img src="https://github.com/hku-mars/Point-LIO/raw/master/image/toc4.png" width = 75% >
    </div>
    <font color=#a0a0a0 size=2>The framework and key points of the Point-LIO.</font>
</div>

**New features:**

1. would not fly under degeneration.

2. high odometry output frequency, 4k-8kHz.

3. robust to IMU saturation and severe vibration, and other aggressive motions (75 rad/s in our test).

4. no motion distortion.

5. computationally efficient, robust, versatile on public datasets with general motions.

6. As an odometry, Point-LIO could be used in various autonomous tasks, such as trajectory planning, control, and perception, especially in cases involving very fast ego-motions (e.g., in the presence of severe vibration and high angular or linear velocity) or requiring high-rate odometry output and mapping (e.g., for high-rate feedback control and perception).

**Important notes:**

A. Please make sure the IMU and LiDAR are **Synchronized**, that's important.

B. Please obtain the saturation values of your used IMU (i.e., accelerator and gyroscope), and the units of the accelerator of your used IMU, then modify the .yaml file according to those settings, including values of 'satu_acc', 'satu_gyro', 'acc_norm'. That's improtant.

C. The warning message "Failed to find match for field 'time'." means the timestamps of each LiDAR points are missed in the rosbag file. That is important because Point-LIO processes at the sampling time of each LiDAR point.

D. We recommend to set the **extrinsic_est_en** to false if the extrinsic is given. As for the extrinsic initiallization, please refer to our recent work: [**Robust and Online LiDAR-inertial Initialization**](https://github.com/hku-mars/LiDAR_IMU_Init).

E. If you want to use Point-LIO without imu, set the "imu_en" as false, and provide a predefined value of gavity in "gravity_init" as true as possible in the yaml file, and keep the "use_imu_as_input" as 0.

## **1.1. Developers:**

The codes of this repo are contributed by:
[Dongjiao He (贺东娇)](https://github.com/Joanna-HE) and [Wei Xu (徐威)](https://github.com/XW-HKU)

## **1.2. Related paper**


Our paper is published on Advanced Intelligent Systems(AIS). [Point-LIO](https://onlinelibrary.wiley.com/doi/epdf/10.1002/aisy.202200459), DOI: 10.1002/aisy.202200459

## **1.3. Related video**

Our accompany video is available on **YouTube**.


<div align="center">
    <a href="https://youtu.be/oS83xUs42Uw" target="_blank"><img src="https://github.com/hku-mars/Point-LIO/raw/master/image/final.png" width=60% /></a>
</div>

## 2. What can Point-LIO do?


### 2.1 Simultaneous LiDAR localization and mapping (SLAM) without motion distortion

### 2.2 Produce high odometry output frequence and high bandwidth

### 2.3 SLAM with aggressive motions even the IMU is saturated

## **3. Prerequisites**

### **3.1 Ubuntu and [ROS2](https://www.ros.org/)**

Ubuntu >= 20.04

The default from apt PCL and Eigen is enough for FAST-LIO to work normally.

ROS >= Foxy (Recommend to use ROS-Humble). [ROS Installation](https://docs.ros.org/en/humble/Installation.html)

```sh
sudo apt-get install ros-$ROS_DISTRO-pcl-conversions
```

### **3.2 Eigen**

### **3.2 Eigen**

Following the official [Eigen installation](eigen.tuxfamily.org/index.php?title=Main_Page), or directly install Eigen by:

```sh

```sh
sudo apt-get install libeigen3-dev
```

### **3.3 livox_ros_driver2**

Follow [livox_ros_driver Installation](https://github.com/Livox-SDK/livox_ros_driver2).

*Remarks:*

- Since the Point-LIO supports Livox serials LiDAR, so the **livox_ros_driver** must be installed and **sourced** before run any Point-LIO luanch file.
- How to source? The easiest way is add the line ` source $Livox_ros_driver2_dir$/install/setup.bash ` to the end of file ` ~/.bashrc `, where ` $Livox_ros_driver2_dir$ ` is the directory of the livox ros driver workspace (should be the ` ws_livox ` directory if you completely followed the livox official document).

## 4. Build


Clone the repository and catkin_make:

```sh
```sh
    cd ~/$A_ROS_DIR$/src
    git clone https://github.com/LihanChen2004/Point-LIO.git
    cd ..
    rosdepc install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -
    colcon build --symlink-install -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash # use setup.zsh if use zsh
```

- Remember to source the livox_ros_driver2 before build (follow 3.3 **livox_ros_driver**)
- If you want to use a custom build of PCL, add the following line to ~/.bashrc
`export PCL_ROOT={CUSTOM_PCL_PATH}`

## 5. Directly run

### 5.1 For Mid360

Connect to your PC to Livox Mid360 LiDAR by following  [Livox-ros-driver2 installation](https://github.com/Livox-SDK/livox_ros_driver2), then

```sh
    cd ~/$Point_LIO_ROS_DIR$
    source install/setup.bash
    ros2 launch point_lio point_lio.launch.py
```

- For livox serials, Point-LIO only support the data collected by the ` msg_mid360_launch.py.launch ` since only its ` livox_ros_driver2/msg/CustomMsg ` data structure produces the timestamp of each LiDAR point which is very important for Point-LIO. ` rviz_mid360_launch.py ` can not produce it right now.

- If you want to change the frame rate, please modify the **publish_freq** parameter in the [msg_mid360_launch.py.launch](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/launch_ROS2/msg_MID360_launch.py) of [Livox-ros-driver2](https://github.com/Livox-SDK/livox_ros_driver2)

### 5.2 For Livox serials with external IMU

Need to setup some parameters befor run:

Edit ` config/mid360.yaml ` to set the below parameters:

1. LiDAR point cloud topic name: ` lid_topic `

2. IMU topic name: ` imu_topic `

3. Translational extrinsic: ` extrinsic_T `

4. Rotational extrinsic: ` extrinsic_R ` (only support rotation matrix)

    - The extrinsic parameters in Point-LIO is defined as the LiDAR's pose (position and rotation matrix) in IMU body frame (i.e. the IMU is the base frame). They can be found in the official manual.

5. Saturation value of IMU's accelerator and gyroscope: `satu_acc`, `satu_gyro`

6. The norm of IMU's acceleration according to unit of acceleration messages: ` acc_norm `

### 5.3 For Velodyne or Ouster (Velodyne as an example)

Step A: Setup before run

Edit ` config/veoldy16.yaml ` to set the below parameters:

1. LiDAR point cloud topic name: ` lid_topic `

2. IMU topic name: ` imu_topic ` (both internal and external, 6-aixes or 9-axies are fine)

3. Set the parameter `timestamp_unit` based on the unit of **time** (Velodyne) or **t** (Ouster) field in PoindCloud2 rostopic

4. Line number (we tested 16, 32 and 64 line, but not tested 128 or above): ` scan_line `

5. Translational extrinsic: ` extrinsic_T `

6. Rotational extrinsic: ` extrinsic_R ` (only support rotation matrix)

    - The extrinsic parameters in Point-LIO is defined as the LiDAR's pose (position and rotation matrix) in IMU body frame (i.e. the IMU is the base frame).

7. Saturation value of IMU's accelerator and gyroscope: `satu_acc`, `satu_gyro`

8. The norm of IMU's acceleration according to unit of acceleration messages: ` acc_norm `

Step B: Run below

```sh
    cd ~/$Point_LIO_ROS_DIR$
    source install/setup.bash
    ros2 launch point_lio point_lio.launch.py rviz:=True point_lio_cfg_dir:=/path/to/Point-LIO/config/velody16.yaml
```

Step C: Run LiDAR's ros driver or play rosbag.

### 5.4 PCD file save

Set ` pcd_save_enable ` in launch file to ` 1 `. All the scans (in global frame) will be accumulated and saved to the file ` Point-LIO/PCD/scans.pcd ` after the Point-LIO is terminated. `pcl_viewer scans.pcd` can visualize the point clouds.

*Tips for pcl_viewer:*

- change what to visualize/color by pressing keyboard 1,2,3,4,5 when pcl_viewer is running.

    `txt
        1 is all random
        2 is X values
        3 is Y values
        4 is Z values
        5 is intensity
    `

## **6. Examples**

The example datasets could be downloaded through [onedrive](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/hdj65822_connect_hku_hk/EmRJYy4ZfAlMiIJ786ogCPoBcGQ2BAchuXjE5oJQjrQu0Q?e=igu44W). Pay attention that if you want to test on racing_drone.bag, [0.0, 9.810, 0.0] should be input in 'mapping/gravity_init' in avia.yaml, and set the 'start_in_aggressive_motion' as true in the yaml. Because this bag start from a high speed motion. And for PULSAR.bag, we change the measuring range of the gyroscope of the built-in IMU to 17.5 rad/s. Therefore, when you test on this bag, please change 'satu_gyro' to 17.5 in avia.yaml.

## **6.1. Example-1: SLAM on datasets with aggressive motions where IMU is saturated**

<div align="center">
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example1.gif"  width="40%" />
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example2.gif"  width="54%" />
</div>

## **6.2. Example-2: Application on FPV and PULSAR**

<div align="center">
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example3.gif"  width="58%" />
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example4.gif"  width="35%" />
</div>

PULSAR is a self-rotating UAV actuated by only one motor, [PULSAR](https://github.com/hku-mars/PULSAR)

## 7. Contact us

If you have any questions about this work, please feel free to contact me <hdj65822ATconnect.hku.hk> and Dr. Fu Zhang <fuzhangAThku.hk> via email.
# 本工作区输入与自点云过滤约定

正式 Mid360 profile 从 `/sensor/mid360/lidar` 接收通过语义检查的 CustomMsg，从
`/sensor/mid360/imu` 接收规范化 IMU。原始数据仍在 `/livox/*` 录制；回放时须重建 pipeline。

`preprocess.self_filter_enable` 在本包默认关闭。开启时至少配置一种过滤体：

- `preprocess.self_filter_boxes`：每 6 个有限数为
  `[min_x,min_y,min_z,max_x,max_y,max_z]`，表示 LiDAR 坐标下箱体。
- `preprocess.self_filter_cylinders`：每 5 个有限数为
  `[center_x,center_y,radius,min_z,max_z]`，表示平行于 LiDAR Z 轴的有限高度圆柱；
  要求半径正数、`min_z < max_z`。

单位均为米，边界包含，多个体取并集；长度错误、非有限数或反向上下界会拒绝启动。
三个参数均只读，修改后重启 Point-LIO，不能用运行中参数设置替代重启。
MID360 普通/切帧在质量与步长筛选之后、体素之前应用相同几何判断，拼帧复用普通预处理。
保留点坐标、反射率和逐点时间不改写；删除尾点可能改变保留点最大时间。

ITL 新车 `first-trial` 的建图和导航入口默认使用 `chassis_520_near`：半径 0.55 m、
LiDAR z=0.310–0.520 m。在名义倒装和平地姿态下，该高度带对应离地约 0–0.21 m。
此配置删除近身圆柱内的回波，也会删除其中真实低物的返回；它不区分伪点和真实障碍。
该预设已有实车导航记录，默认选择不代表低物保留、定位影响或停车距离均已验收。
可显式选择 `chassis_520` 切回半径 0.361 m、相同高度带的底盘包络配置：
它对应 520×500 mm 名义外廓的外接圆，也覆盖矩形侧边空隙，不是 CAD 实体模型。
两者只适用于 `inverted_520`；通用 launch 的 `mid360_self_filter=configured` 保留 YAML 行为，
`off` 强制关闭。切换过滤配置须重启本次栈。
固定箱体用于相对雷达位置固定的已测部件；
没有按 TF 自动追踪底盘或读取 URDF/STP 的功能。
