/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "service/virtual_path_service_server.hpp"
#include <float.h>

constexpr char const * node_name = "virtual_path_service_server";
constexpr char const * service_name = "virtual_path";

using namespace std::placeholders;
using namespace std;

namespace qrb_ros
{
namespace navigation
{
VirtualPathServiceServer::VirtualPathServiceServer(
               std::shared_ptr<NavigationService>& service)
  : Node(node_name), navigation_service_(service)
{
  RCLCPP_INFO(logger_, "Creating");
  init_server();
}

VirtualPathServiceServer::~VirtualPathServiceServer()
{
  RCLCPP_INFO(logger_, "Destroying");
}

void VirtualPathServiceServer::init_server()
{
  service_ = this->create_service<VirtualPathService>(
    service_name,
    std::bind(&VirtualPathServiceServer::receive_request,
    this,
    _1,
    _2));
}

void VirtualPathServiceServer::receive_request(
    const std::shared_ptr<VirtualPathService::Request> request,
    std::shared_ptr<VirtualPathService::Response> response)
{
  uint8_t api_id = request->api_id;
  RCLCPP_INFO(logger_, "api id: %s", StringUtil::api_id_to_string(api_id).c_str());

  switch ((APIID)api_id) {
    case APIID::AddWaypoint:
    {
      point_2d waypoint;
      waypoint.x = request->waypoint.x;
      waypoint.y = request->waypoint.y;
      waypoint.angle = request->waypoint.z;
      uint32_t id = navigation_service_->add_waypoint(waypoint);
      RCLCPP_INFO(logger_, "add waypoint(%d)", id);
      response->result = id;
      response->waypoint_id = id;
      break;
    }
    case APIID::RemoveWaypoint:
    {
      uint32_t id = request->waypoint_id;
      bool res = navigation_service_->remove_waypoint(id);
      RCLCPP_INFO(logger_, "remove waypoint(%d) %s", id, res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      break;
    }
    case APIID::GetWaypointIDList:
    {
      vector<uint32_t> list;
      bool res = navigation_service_->get_waypoint_id_list(list);
      RCLCPP_INFO(logger_, "get waypoint id list %s", res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      uint32_t len = list.size();
      response->waypoint_id_list.reserve(len);
      response->waypoint_id_list.resize(len);
      for(uint32_t i = 0; i < len; i++) {
        response->waypoint_id_list[i] = list[i];
      }
      break;
    }
    case APIID::GetWaypoint:
    {
      point_2d waypoint;
      uint32_t id = request->waypoint_id;
      bool res = navigation_service_->get_waypoint(id, waypoint);
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      response->waypoint.x = waypoint.x;
      response->waypoint.y = waypoint.y;
      response->waypoint.z = waypoint.angle;
      RCLCPP_INFO(logger_, "get waypoint(id=%d)(%.2f,%.2f,%.2f) %s",
        id, waypoint.x, waypoint.y, waypoint.angle, res ? "success" : "failed");
      break;
    }
    case APIID::AddVirtualPath:
    {
      vector<uint32_t> adjacent_waypoints;
      uint32_t id = request->waypoint_id;
      uint32_t len = request->adjacent_waypoints.size();
      for(uint32_t i = 0; i < len; i++) {
        adjacent_waypoints.push_back(request->adjacent_waypoints[i]);
      }
      bool res = navigation_service_->add_virtual_path(id, adjacent_waypoints);
      RCLCPP_INFO(logger_, "add virtual path %s", res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      break;
    }
    case APIID::RemoveVirtualPath:
    {
      vector<uint32_t> adjacent_waypoints;
      uint32_t id = request->waypoint_id;
      uint32_t len = request->adjacent_waypoints.size();
      for(uint32_t i = 0; i < len; i++) {
        adjacent_waypoints.push_back(request->adjacent_waypoints[i]);
      }
      bool res = navigation_service_->remove_virtual_path(id, adjacent_waypoints);
      RCLCPP_INFO(logger_, "remove virtual path %s", res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      break;
    }
    case APIID::GetVirtualPath:
    {
      vector<uint32_t> adjacent_waypoints;
      uint32_t id = request->waypoint_id;
      bool res = navigation_service_->get_virtual_path(id, adjacent_waypoints);
      RCLCPP_INFO(logger_, "get virtual path %s", res ? "success" : "failed");
      response->result = uint8_t(res ? BoolValue::TRUE : BoolValue::FALSE);
      uint32_t len = adjacent_waypoints.size();
      response->adjacent_waypoints.reserve(len);
      response->adjacent_waypoints.resize(len);
      for(uint32_t i = 0; i < len; i++) {
        response->adjacent_waypoints[i] = adjacent_waypoints[i];
      }
      break;
    }
    case APIID::AddTargetWaypoint:
    {
      point_2d waypoint;
      waypoint.x = request->waypoint.x;
      waypoint.y = request->waypoint.y;
      waypoint.angle = request->waypoint.z;
      uint32_t id = navigation_service_->add_target_waypoint(waypoint);
      RCLCPP_INFO(logger_, "add target waypoint(%d)", id);
      response->result = id;
      response->waypoint_id = id;
      break;
    }
    case APIID::SetBypassing:
    {
      bool bypassing = request->bypassing;
      navigation_service_->set_bypassing_obstacle(bypassing);
      RCLCPP_INFO(logger_, "set bypassing obstacle(%d)", bypassing);
      break;
    }
    default:
      RCLCPP_ERROR(logger_, "api id is error");
      break;
  }
}
}  // namespace navigation
}  // namespace qrb_ros