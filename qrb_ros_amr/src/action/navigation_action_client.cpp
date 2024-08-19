/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_manager.hpp"
#include "navigation_action_client.hpp"
#include "cmd_action_server.hpp"
#include "sub_cmd_service_server.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

constexpr char const * service_name = "sub_cmd";

namespace qrb_ros
{
namespace amr
{
NavigationActionClient::NavigationActionClient(
  std::shared_ptr<AMRManager> & amr_manager, const rclcpp::NodeOptions & options)
  : Node("navigator_client", options),
  amr_manager_(amr_manager)
{
}

NavigationActionClient::~NavigationActionClient()
{
}

void NavigationActionClient::create_nav_client()
{

}

void NavigationActionClient::start_p2p_nav(void* buffer)
{
}

void NavigationActionClient::start_follow_path(void* path)
{
}

void NavigationActionClient::follow_send_goal(void* path = NULL)
{

}

void NavigationActionClient::p2p_send_goal(void* buffer)
{

}

void NavigationActionClient::handle_sub_cmd(bool p2p, uint8_t sub_cmd)
{

}

void NavigationActionClient::cancel_p2p_navigation()
{

}

void NavigationActionClient::cancel_follow_path()
{

}

void NavigationActionClient::pause_p2p_navigation()
{

}

void NavigationActionClient::pause_follow_path()
{
  RCLCPP_INFO(logger_, "pause_follow_path");

}

void NavigationActionClient::resume_p2p_navigation()
{
}

void NavigationActionClient::resume_follow_path()
{
  RCLCPP_INFO(logger_, "resume_follow_path");

}

void NavigationActionClient::follow_feedback_callback(
  GoalHandleFollow::SharedPtr,
  const std::shared_ptr<const FollowPath::Feedback> feedback)
{
  RCLCPP_DEBUG(logger_, "[FOLLOW_PATH] Publish feedback");
}

void NavigationActionClient::p2p_feedback_callback(
  GoalHandleP2P::SharedPtr,
  const std::shared_ptr<const P2P::Feedback> feedback)
{
  RCLCPP_DEBUG(logger_, "[P2P] Publish feedback");
}

void NavigationActionClient::p2p_result_callback(const GoalHandleP2P::WrappedResult & result)
{

}

void NavigationActionClient::follow_result_callback(const GoalHandleFollow::WrappedResult & result)
{

}

void NavigationActionClient::follow_goal_response_callback(
    std::shared_future<GoalHandleFollow::SharedPtr> future)
{

}

void NavigationActionClient::p2p_goal_response_callback(
    std::shared_future<GoalHandleP2P::SharedPtr> future)
{

}

void NavigationActionClient::navigate_to_charging()
{

}

void NavigationActionClient::charging_station_goal_response_callback(
    std::shared_future<GoalHandleP2P::SharedPtr> future)
{

}

void NavigationActionClient::charging_station_feedback_callback(
  GoalHandleP2P::SharedPtr,
  const std::shared_ptr<const P2P::Feedback> feedback)
{
  RCLCPP_DEBUG(logger_, "[Charging station] Publish feedback");
}

void NavigationActionClient::charging_station_result_callback(const GoalHandleP2P::WrappedResult & result)
{

}

void NavigationActionClient::generate_pose(
  double& x, double& y, double& z, PoseStamped& pose)
{

}

bool NavigationActionClient::wait_for_service()
{

  return true;
}

bool NavigationActionClient::send_and_wait_for_request(SubCmd::Request::SharedPtr request)
{
  RCLCPP_INFO(logger_, "send_and_wait_for_request");

  return response_result_;
}
}  // namespace amr
}  // namespace qrb_ros
