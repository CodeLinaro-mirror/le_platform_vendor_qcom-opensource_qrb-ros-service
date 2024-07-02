/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "service/navigation_path_service_server.hpp"
#include <float.h>

constexpr char const * node_name = "navigation_path_service_server";
constexpr char const * service_name = "compute_follow_path";
constexpr char const * service_name2 = "compute_p2p_path";

using namespace std::placeholders;
using namespace std;

namespace qrb_ros
{
namespace navigation
{
NavigationPathServiceServer::NavigationPathServiceServer(
               std::shared_ptr<NavigationService>& service)
  : Node(node_name), navigation_service_(service)
{
  RCLCPP_INFO(logger_, "Creating");
  init_server();
}

NavigationPathServiceServer::~NavigationPathServiceServer()
{
  RCLCPP_INFO(logger_, "Destroying");
}

void NavigationPathServiceServer::init_server()
{
  server_ = this->create_service<ComputeFollowPath>(
    service_name,
    std::bind(&NavigationPathServiceServer::receive_follow_path_request,
    this,
    _1,
    _2));

  server2_ = this->create_service<ComputeP2pPath>(
    service_name2,
    std::bind(&NavigationPathServiceServer::receive_p2p_request,
    this,
    _1,
    _2));
}

void NavigationPathServiceServer::receive_follow_path_request(
    const std::shared_ptr<ComputeFollowPath::Request> request,
    std::shared_ptr<ComputeFollowPath::Response> response)
{
  vector<uint32_t> passing_ids;
  uint8_t nav_type;
  uint32_t len = request->passing_waypoint_ids.size();
  if (len != 0) {
    for(uint32_t i = 0; i < len; i++) {
      passing_ids.push_back(request->passing_waypoint_ids[i]);
    }
    nav_type = (uint8_t)Navigation_Type::QTI_FOLLOW_PATH;
  } else {
    nav_type = (uint8_t)Navigation_Type::FOLLOW_PATH;
  }
  RCLCPP_INFO(logger_, "nav_type: %s", StringUtil::nav_type_to_string(nav_type).c_str());

  switch ((Navigation_Type)nav_type) {
    case Navigation_Type::FOLLOW_PATH:
    {
      nav_msgs::msg::Path path;
      uint32_t goal = request->goal;
      bool res = navigation_service_->compute_follow_path(goal, path);
      RCLCPP_INFO(logger_, "get follow path %s", res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      response->path = path;
      break;
    }
    case Navigation_Type::QTI_FOLLOW_PATH:
    {
      nav_msgs::msg::Path path;
      uint32_t goal = request->goal;
      bool res = navigation_service_->compute_follow_path(goal, passing_ids, path);
      RCLCPP_INFO(logger_, "get follow path %s", res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      response->path = path;
      break;
    }
    default:
      RCLCPP_ERROR(logger_, "navigation type is error");
      break;
  }
}

void NavigationPathServiceServer::receive_p2p_request(
    const std::shared_ptr<ComputeP2pPath::Request> request,
    std::shared_ptr<ComputeP2pPath::Response> response)
{
  nav_msgs::msg::Path path;
  PoseStamped goal = request->goal;
  PoseStamped start = request->start;
  bool use_start = request->use_start;
  bool res = navigation_service_->compute_p2p_path(use_start, start, goal, path);
  RCLCPP_INFO(logger_, "get follow path %s", res ? "success" : "failed");
  response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
  response->path = path;
}
}  // namespace navigation
}  // namespace qrb_ros