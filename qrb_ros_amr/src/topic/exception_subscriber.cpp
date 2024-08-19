/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "rclcpp/rclcpp.hpp"
#include "exception_subscriber.hpp"
#include "amr_manager.hpp"
#include "qrb_ros_amr_msgs/msg/exception.hpp"

namespace qrb_ros
{
namespace amr
{
ExceptionSubscriber::ExceptionSubscriber(
  std::shared_ptr<AMRManager>& amr_manager, const rclcpp::NodeOptions & options)
  : Node("exception_sub",options),
  amr_manager_(amr_manager)
{
  init_subscription();
}

ExceptionSubscriber::~ExceptionSubscriber()
{

}

void ExceptionSubscriber::init_subscription()
{
  using namespace std::placeholders;
  sub_ = create_subscription<qrb_ros_amr_msgs::msg::Exception>(
    "exception", 10, std::bind(&ExceptionSubscriber::subscriber_callback, this, _1));
}

void ExceptionSubscriber::subscriber_callback(const qrb_ros_amr_msgs::msg::Exception::SharedPtr msg)
{
  int message;
  if(msg->amr_exception) {
    message = Message::AMR_EXCEPTION;
  } else {
    message = Message::AMR_NORMAL;
  }
  int error_code = msg->error_code;
  amr_manager_->process_event(message, error_code);
}
}  // namespace amr
}  // namespace qrb_ros
