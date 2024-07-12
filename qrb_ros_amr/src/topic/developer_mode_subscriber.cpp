/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "developer_mode_subscriber.hpp"

namespace qrb_ros
{
namespace amr
{
DeveloperModeSubscriber::DeveloperModeSubscriber(
  std::shared_ptr<AMRManager>& amr_manager,
  const rclcpp::NodeOptions & options)
  : Node("developer_sub", options),
  amr_manager_(amr_manager)
{
}

DeveloperModeSubscriber::~DeveloperModeSubscriber()
{
}

void DeveloperModeSubscriber::init_subscription()
{

}

void DeveloperModeSubscriber::sub_callback(const std_msgs::msg::Int16::ConstSharedPtr msg)
{

}

void DeveloperModeSubscriber::send_debug_message(int msg)
{
  RCLCPP_INFO(logger_,"send_debug_message = %s", StringUtil::msg_to_string(msg).c_str());

}

void DeveloperModeSubscriber::set_developer_mode(bool val)
{

}
}  // namespace amr
}  // namespace qrb_ros
