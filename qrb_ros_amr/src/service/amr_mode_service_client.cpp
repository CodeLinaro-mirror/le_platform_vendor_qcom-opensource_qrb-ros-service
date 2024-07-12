/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_mode_service_client.hpp"

#include <chrono>
#include <functional>
#include <iostream>
#include <memory>

using namespace std::chrono_literals;

namespace qrb_ros
{
namespace amr
{
AMRModeServiceClient::AMRModeServiceClient(
  std::shared_ptr<AMRManager>& amr_manager, const rclcpp::NodeOptions& options)
  : Node("amr_mode", options),
  amr_manager_(amr_manager)
{

}

AMRModeServiceClient::~AMRModeServiceClient()
{
}

void AMRModeServiceClient::send_request(
    const SetControlMode::Request::SharedPtr request)
{

}

bool AMRModeServiceClient::change_mode(uint8_t mode)
{
  RCLCPP_INFO(logger_, "change mode: %d", mode);

  return execute_result_;
}

bool AMRModeServiceClient::reset_odometer()
{
  RCLCPP_INFO(logger_, "reset odom");
  //TODO
  return execute_result_;
}
}  // namespace amr
}  // namespace qrb_ros
