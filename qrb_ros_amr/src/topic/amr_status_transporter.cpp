/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_status_transporter.hpp"
#include "amr_manager.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "common.hpp"

using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using namespace std::chrono_literals;

namespace qrb_ros
{
namespace amr
{
AMRStatusTransporter::AMRStatusTransporter(
  std::shared_ptr<AMRManager> & amr_manager, const rclcpp::NodeOptions & options)
: Node("amr_status_transporter", options),
  amr_manager_(amr_manager_)
{

}

AMRStatusTransporter::~AMRStatusTransporter()
{
}

void AMRStatusTransporter::init_publisher()
{

}

void AMRStatusTransporter::init_subscription()
{

}

void AMRStatusTransporter::notify_exception_event(bool exception, int error_code)
{

}

void AMRStatusTransporter::send_amr_status(const qrb_ros_amr_msgs::msg::AMRStatus msg)
{

}

void AMRStatusTransporter::publish_amr_status()
{

}

void AMRStatusTransporter::wheel_status_callback(
      const qrb_ros_amr_msgs::msg::WheelStatus::SharedPtr msg)
{

}

void AMRStatusTransporter::update_map(OccupancyGrid map)
{

}

void AMRStatusTransporter::send_amr_state_changed(int state)
{

}

void AMRStatusTransporter::init_tf_subscriber()
{

}

void AMRStatusTransporter::convert_tf_to_pose()
{

}

void AMRStatusTransporter::update_amr_pose(PoseStamped& pose)
{
  RCLCPP_DEBUG(logger_, "update_amr_pose");

}

bool AMRStatusTransporter::is_pose_change()
{

  return true;
}

bool AMRStatusTransporter::is_equal(double a, double b)
{

  return false;
}

void AMRStatusTransporter::pose_changed_callback(
      const PoseStamped::SharedPtr pose)
{

}

void AMRStatusTransporter::battery_status_callback(
      const sensor_msgs::msg::BatteryState::SharedPtr msg)
{

}

void AMRStatusTransporter::start_charging()
{
  RCLCPP_INFO(logger_, "Start charging");

}

void AMRStatusTransporter::stop_charging()
{
  RCLCPP_INFO(logger_, "Stop charging");

}
}  // namespace amr
}  // namespace qrb_ros