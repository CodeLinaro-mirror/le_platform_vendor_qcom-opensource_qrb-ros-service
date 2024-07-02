/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "topic/exception_subscriber.hpp"

constexpr char const* node_name = "navigation_exception_sub";
constexpr char const* topic_name = "exception";

namespace qrb_ros
{
namespace navigation
{
using namespace std::placeholders;

ExceptionSubscriber::ExceptionSubscriber(std::shared_ptr<NavigationService>& service)
  : Node(node_name),
  navigation_service_(service)
{
  RCLCPP_INFO(logger_, "Creating");
  init_subscriber();
  emergency_braking_ = false;
}

ExceptionSubscriber::~ExceptionSubscriber()
{
  RCLCPP_INFO(logger_, "Destroying");
}

void ExceptionSubscriber::init_subscriber()
{
  subscriber_ = this->create_subscription<Exception>(
    topic_name, 10, std::bind(&ExceptionSubscriber::topic_callback, this, _1));

  laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), std::bind(&ExceptionSubscriber::laser_callback, this, _1));
}

void ExceptionSubscriber::topic_callback(const Exception::SharedPtr msg)
{
  bool exception = msg->amr_exception;
  if (exception) {
    RCLCPP_INFO(logger_, "amr_exception, error_code: %d", msg->error_code);
  } else {
    RCLCPP_INFO(logger_, "normal");
  }

  navigation_service_->handle_amr_exception(exception);
}

void ExceptionSubscriber::laser_callback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  uint32_t len = scan->ranges.size();
  for (uint32_t i = 0; i < len; i++) {
    double range = scan->ranges[i];
    if ((range < 0.15) && (range >= scan->range_min)) {
      RCLCPP_INFO(logger_, "============Prevent collision, range:%f=============", range);
      navigation_service_->handle_amr_exception(true);
      emergency_braking_ = true;
      return;
    }
  }
  if (emergency_braking_) {
    navigation_service_->handle_amr_exception(false);
    emergency_braking_ = false;
  }
}
}  // namespace navigation
}  // namespace qrb_ros