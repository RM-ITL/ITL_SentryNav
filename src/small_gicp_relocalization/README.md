# small_gicp_relocalization

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/actions/workflows/build_and_test.yml/badge.svg?branch=main)](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/actions/workflows/build_and_test.yml)

A simple example: Implementing point cloud alignment and localization using [small_gicp](https://github.com/koide3/small_gicp.git)

Given a registered pointcloud (based on the odom frame) and prior pointcloud (mapped using [pointlio](https://github.com/SMBU-PolarBear-Robotics-Team/Point-LIO) or similar tools), the node will calculate the transformation between the two point clouds and publish the correction from the `map` frame to the `odom` frame.

## Dependencies

- ROS2 Humble
- small_gicp
- pcl
- OpenMP

## Build

```zsh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

git clone https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization.git

cd ..
```

1. Install dependencies

    ```zsh
    rosdepc install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
    ```

2. Build

    ```zsh
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
    ```

## ITL map and frame contract

The prior PCD contains **map-frame XYZ coordinates**. Loading it does not apply the live
odom-to-lidar pose. Export a bounded PCD and provenance manifest from a stopped mapping
recording using `scripts/export_registered_pcd.py`; the output is not installed automatically.
Only pair it with the occupancy map from the same coordinate origin.

Registered scans must already use odom coordinates. `registered_cloud_frame_alias` is an
explicit numeric alias (the ITL Point-LIO configuration uses `camera_init`); it does not add a
TF frame. Unexpected frames, invalid points, stale/future or non-increasing stamps are rejected.
Legacy `base_frame`/`lidar_frame` parameters no longer transform the prior and produce a warning.

Set `robot_base_frame` explicitly (`fake_yaw_base` in ITL). `/initialpose` is a finite pose of
that base in `map_frame`; the seed uses `T_map_base * T_base_odom`, including the current base
translation. A seed alone does not certify localization: a subsequent valid GICP result is
required. Published map-to-odom stamps belong to the successfully registered scan, and expired
results stop publishing. Empty/invalid prior maps fail startup.

The default ITL first-trial mode remains `lio_only`. Synthetic and recorded-cloud software
checks do not establish arbitrary-position relocalization accuracy or field robustness.
