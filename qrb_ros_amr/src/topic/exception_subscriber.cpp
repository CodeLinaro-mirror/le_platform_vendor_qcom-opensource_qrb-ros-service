/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "exception_subscriber.hpp"
#include "amr_manager.hpp"
#include "qrb_ros_amr_msgs/msg/exception.hpp"

namespace qrb_ros
{
namespace amr
{
ExceptionSubscriber::ExceptionSubscriber(
  std::shared_ptr<AMRManager>& amr_manager, const rclcpp::NodeOptions & options)
  : Node("exception_sub",options),
  amr_manager_(amr_manager)
{
}

ExceptionSubscriber::~ExceptionSubscriber()
{

}

void ExceptionSubscriber::init_subscription()
{

}

void ExceptionSubscriber::subscriber_callback(const qrb_ros_amr_msgs::msg::Exception::SharedPtr msg)
{

}
}  // namespace amr
}  // namespace qrb_ros
