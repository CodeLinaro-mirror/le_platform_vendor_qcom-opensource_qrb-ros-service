/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "qrb_ros_amr_msgs/srv/sub_cmd.hpp"
#include "sub_cmd_service_server.hpp"
#include "amr_manager.hpp"
#include <mutex>
#include <condition_variable>

namespace qrb_ros
{
namespace amr
{
SubCmdServer::SubCmdServer(
  std::shared_ptr<AMRManager>& amr_manager,
  const rclcpp::NodeOptions& options)
: Node("sub_cmd_server", options),
  amr_manager_(amr_manager)
{
}

SubCmdServer::~SubCmdServer()
{
}

void SubCmdServer::init_service()
{

}

void SubCmdServer::handle_sub_cmd(const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<qrb_ros_amr_msgs::srv::SubCmd::Request> request,
  std::shared_ptr<qrb_ros_amr_msgs::srv::SubCmd::Response> response)
{

}
}  // namespace amr
}  // namespace qrb_ros