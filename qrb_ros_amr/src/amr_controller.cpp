/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_controller.hpp"
#include <iostream>

namespace qrb_ros
{
namespace amr
{

AMRController::AMRController()
{
  init_node();
  RCLCPP_INFO(logger_, "Init amr node");
}

AMRController::~AMRController()
{
}

void AMRController::init_node()
{

}
}  // namespace amr
}  // namespace qrb_ros
