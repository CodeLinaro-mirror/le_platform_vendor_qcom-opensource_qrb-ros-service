/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "cartographer_service_client.hpp"

constexpr char const * node_name = "cartographer_service_client";
constexpr char const * service_name = "qti_save_map";

namespace qrb_ros
{
namespace amr
{
CartographerServiceClient::CartographerServiceClient() : Node(node_name)
{
  RCLCPP_INFO(logger_, "Creating");
}

CartographerServiceClient::~CartographerServiceClient()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool CartographerServiceClient::destroy_cartographer_and_save_map()
{
  RCLCPP_INFO(logger_, "destroy_cartographer_and_save_map");

  return send_me_request();
}

bool CartographerServiceClient::launch_cartographer_and_clear_map()
{
  RCLCPP_INFO(logger_, "launch_cartographer_and_clear_map");

  return send_me_request();
}

bool CartographerServiceClient::send_me_request()
{

  return send_and_wait_for_request();
}

bool CartographerServiceClient::wait_for_service()
{
  // wait for connectting service

  return true;
}

bool CartographerServiceClient::send_and_wait_for_request()
{
  return true;
}

void CartographerServiceClient::init_client()
{
  RCLCPP_INFO(logger_, "init_client");

}
}  // namespace amr
}  // namespace qrb_ros