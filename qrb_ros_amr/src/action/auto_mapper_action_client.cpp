/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_manager.hpp"
#include "auto_mapper_action_client.hpp"
#include "cmd_action_server.hpp"

namespace qrb_ros
{
namespace amr
{
AutoMapperActionClient::AutoMapperActionClient(
  std::shared_ptr<AMRManager>& amr_manager, const rclcpp::NodeOptions& options)
  : Node("auto_mapper_client", options),
  amr_manager_(amr_manager)
{
}

AutoMapperActionClient::~AutoMapperActionClient()
{
}

void AutoMapperActionClient::start_ae()
{
}

void AutoMapperActionClient::cancel_goal()
{
  RCLCPP_INFO(this->get_logger(), "cancel all goal");
}

void AutoMapperActionClient::create_client()
{

}

void AutoMapperActionClient::send_goal()
{

}

void AutoMapperActionClient::goal_response_callback(
       std::shared_future<GoalHandleAE::SharedPtr> future)
{

}

void AutoMapperActionClient::feedback_callback(GoalHandleAE::SharedPtr,
  const std::shared_ptr<const AE::Feedback> feedback)
{
  RCLCPP_INFO(this->get_logger(), "Publish feedback!");
}

void AutoMapperActionClient::result_callback(const GoalHandleAE::WrappedResult & result)
{

}

}  // namespace amr
}  // namespace qrb_ros