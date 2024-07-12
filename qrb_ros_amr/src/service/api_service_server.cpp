/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "qrb_ros_amr_msgs/srv/api.hpp"
#include "nav_msgs/msg/path.hpp"
#include "api_service_server.hpp"
#include "amr_controller.hpp"

namespace qrb_ros
{
namespace amr
{
APIServiceServer::APIServiceServer(
  std::shared_ptr<AMRManager>& amr_manager,
  const rclcpp::NodeOptions& options)
: Node("api_server", options),
  amr_manager_(amr_manager)
{
}

APIServiceServer::~APIServiceServer()
{
}

void APIServiceServer::init_service()
{

}

void APIServiceServer::handle_api(const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<qrb_ros_amr_msgs::srv::API::Request> request,
  std::shared_ptr<qrb_ros_amr_msgs::srv::API::Response> response) {

  return;
}
}  // namespace amr
}  // namespace qrb_ros