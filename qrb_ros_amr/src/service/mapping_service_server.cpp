/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "mapping_service_server.hpp"

namespace qrb_ros
{
namespace amr
{
MappingServiceServer::MappingServiceServer(
  std::shared_ptr<AMRManager>& amr_manager,
  const rclcpp::NodeOptions& options)
: Node("mapping_server", options),
  amr_manager_(amr_manager)
{
  RCLCPP_INFO(logger_, "MappingServiceServer");
}

MappingServiceServer::~MappingServiceServer()
{
}

void MappingServiceServer::init_server()
{
}

void MappingServiceServer::handle_mapping(const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<qrb_ros_amr_msgs::srv::Mapping::Request> request,
  std::shared_ptr<qrb_ros_amr_msgs::srv::Mapping::Response> response) {

}
}  // namespace amr
}  // namespace qrb_ros