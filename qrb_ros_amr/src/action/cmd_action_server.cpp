/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "qrb_ros_amr_msgs/action/cmd.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "cmd_action_server.hpp"
#include <iostream>
#include <memory>

namespace qrb_ros
{
namespace amr
{
std::shared_ptr<GoalHandleCmd> CmdActionServer::record_goal_ = NULL;

CmdActionServer::CmdActionServer(std::shared_ptr<AMRManager>& amr_manager,
  const rclcpp::NodeOptions & options)
: Node("cmd_action_server", options),
  amr_manager_(amr_manager)
{
}

CmdActionServer::~CmdActionServer()
{
}

void CmdActionServer::motion_pose_changed(Pose pose)
{

  RCLCPP_DEBUG(rclcpp::get_logger("cmd_action_server"), "Publish feedback");
}

void CmdActionServer::command_status_completed(bool cmdStatus)
{

  RCLCPP_INFO(rclcpp::get_logger("cmd_action_server"), "Goal finished!");
}

bool CmdActionServer::is_waiting_command_feedback()
{
  return is_waiting_command_;
}

void CmdActionServer::create_server()
{

}

void CmdActionServer::set_waiting_command_flag(bool flag)
{
}

rclcpp_action::GoalResponse CmdActionServer::handle_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const Cmd::Goal> goal)
{
  (void) uuid;
  RCLCPP_INFO(logger_, "Received request to handle goal");

  return rclcpp_action::GoalResponse::REJECT;
}

rclcpp_action::CancelResponse CmdActionServer::handle_cancel(
  const std::shared_ptr<GoalHandleCmd> goal_handle)
{
  RCLCPP_INFO(logger_, "Received request to cancel goal: %s",
             (Command::cmd_to_string(goal->command)).c_str());
  return rclcpp_action::CancelResponse::ACCEPT;
}

void CmdActionServer::handle_accepted(const std::shared_ptr<GoalHandleCmd> goal_handle)
{

}

void CmdActionServer::execute(const std::shared_ptr<GoalHandleCmd> goal_handle)
{

}
}  // namespace amr
}  // namespace qrb_ros