// Copyright 2026 ITL
// Licensed under the Apache License, Version 2.0.
#ifndef POINT_LIO__ROS_TIME_HPP_
#define POINT_LIO__ROS_TIME_HPP_

#include <cmath>
#include "rclcpp/time.hpp"

// Preserve the existing primary cloud/odometry wire timestamp conversion.
// A derived stream must share this stamp, not independently round epoch * 1e9.
inline rclcpp::Time get_ros_time(double timestamp)
{
  int32_t sec = std::floor(timestamp);
  auto nanosec_d = (timestamp - std::floor(timestamp)) * 1e9;
  uint32_t nanosec = nanosec_d;
  return rclcpp::Time(sec, nanosec);
}

#endif
