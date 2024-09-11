// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <cinttypes>

#include "qrb_ros_audio_service/audio_common_client.hpp"

using namespace std::placeholders;

using qrb::audio_manager::audio_stream_cmd_name;
using qrb::audio_manager::Stream;
using qrb::audio_manager::StreamType;

#define AUDIO_COMMON_CLIENT_NODE_NAME "audio_commmon_client"
#define PLAYBACK_SERVER_NAME "ros_audio_playback"
#define RECORD_SERVER_NAME "ros_audio_capture"

namespace qrb_ros
{
namespace audio_service
{

AudioCommonClient * AudioCommonClient::instance = nullptr;

AudioCommonClient::AudioCommonClient(const rclcpp::NodeOptions & options)
  : Node(AUDIO_COMMON_CLIENT_NODE_NAME, options)
{
  playback_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions playback_sub_options;
  playback_sub_options.callback_group = playback_callback_group_;

  record_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions record_sub_options;
  record_sub_options.callback_group = record_callback_group_;

  playback_client_ = rclcpp_action::create_client<AudioCommonAction>(
      this, PLAYBACK_SERVER_NAME, playback_callback_group_);

  record_client_ = rclcpp_action::create_client<AudioCommonAction>(
      this, RECORD_SERVER_NAME, record_callback_group_);

  send_goal_options.goal_response_callback =
      std::bind(&AudioCommonClient::goal_response_callback, this, _1);
  send_goal_options.feedback_callback =
      std::bind(&AudioCommonClient::feedback_callback, this, _1, _2);
  send_goal_options.result_callback = std::bind(&AudioCommonClient::result_callback, this, _1);

  instance = this;
  Stream::register_callback(stream_cb);
}

void AudioCommonClient::goal_response_callback(
    const GoalHandleAudioCommonAction::SharedPtr & goal_handle)
{
  if (!goal_handle) {
    RCLCPP_ERROR(this->get_logger(), "goal was rejected by server");
  } else {
    RCLCPP_INFO(this->get_logger(), "goal accepted by server, waiting for result");
  }
}

void AudioCommonClient::feedback_callback(GoalHandleAudioCommonAction::SharedPtr,
    const std::shared_ptr<const AudioCommonAction::Feedback> feedback)
{
  RCLCPP_INFO_STREAM(this->get_logger(), "received feedback, current: %.2f" << feedback->timestamp);
}

void AudioCommonClient::result_callback(const GoalHandleAudioCommonAction::WrappedResult & result)
{
  auto audio_comm_handle = result.result->stream_handle;
  auto stream_handle = result.result->audio_service_stream_handle;
  auto command = result.result->command;
  auto ret = false;

  char result_str[100];
  snprintf(result_str, sizeof(result_str), "audio_comm_handle 0x%" PRIx64 " command %s",
      audio_comm_handle, command.c_str());

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      ret = true;
      RCLCPP_INFO(this->get_logger(), "goal was successed. %s", result_str);
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_INFO(this->get_logger(), "goal was aborted. %s", result_str);
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(this->get_logger(), "goal was canceled. %s", result_str);
      break;
    default:
      RCLCPP_ERROR(this->get_logger(), "unknown result code. %s", result_str);
      return;
  }

  qrb::audio_manager::AudioManager::on_task_completed(
      DOMAIN_ID_AUDIO_COMMON, stream_handle, audio_comm_handle, command, ret);
}

bool AudioCommonClient::stream_cb(const struct StreamConfigs & stream_configs,
    StreamCommand cmd,
    uint64_t audio_comm_handle)
{
  rclcpp_action::Client<AudioCommonAction>::SharedPtr client = nullptr;
  rclcpp_action::ClientGoalHandle<qrb_ros_audio_common_msgs::action::AudioCommon>::WrappedResult
      result;
  auto cmd_str = audio_stream_cmd_name[cmd];

  auto goal_msg = std::make_shared<AudioCommonAction::Goal>();
  goal_msg->command = cmd_str;
  goal_msg->file_path = stream_configs.source;

  client = (stream_configs.type == StreamType::PLAYBACK) ?
               AudioCommonClient::instance->playback_client_ :
               AudioCommonClient::instance->record_client_;

  RCLCPP_INFO(AudioCommonClient::instance->get_logger(),
      "receive cmd %s audio_comm_handle 0x%" PRIx64 "", cmd_str.c_str(), audio_comm_handle);

  if (!client->wait_for_action_server(std::chrono::seconds(0))) {
    RCLCPP_ERROR(AudioCommonClient::instance->get_logger(), "action server not available...");
    return false;
  }

  switch (cmd) {
    case StreamCommand::MUTE:
      goal_msg->mute = stream_configs.mute;
    case StreamCommand::START:
    case StreamCommand::STOP:
    case StreamCommand::CLOSE:
      goal_msg->stream_handle = audio_comm_handle;
      break;
    // It is crucial to ensure the successful creation of the common
    // audio stream (valid audio_comm_handle) for open goal, the audio
    // service client don't know whether it successful create due to there is
    // async operate.
    case StreamCommand::OPEN:
      if (stream_configs.type == StreamType::PLAYBACK) {
        goal_msg->audio_info.coding_format = stream_configs.coding_format;
        goal_msg->repeat = stream_configs.repeat;
        goal_msg->volume = stream_configs.volume;
      } else {
        goal_msg->audio_info.sample_rate = stream_configs.sample_rate;
        goal_msg->audio_info.channels = stream_configs.channels;
        goal_msg->audio_info.sample_format = stream_configs.sample_format;
        goal_msg->audio_info.coding_format = stream_configs.coding_format;
        goal_msg->pub_pcm = stream_configs.pub_pcm;
      }
      goal_msg->audio_service_stream_handle = stream_configs.stream_handle;
      break;
    default:
      RCLCPP_ERROR(AudioCommonClient::instance->get_logger(), "unknown cmd %s", cmd_str.c_str());
      return false;
  }

  try {
    client->async_send_goal(*goal_msg, AudioCommonClient::instance->send_goal_options);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(AudioCommonClient::instance->get_logger(), "caught exception: %s", e.what());
  }

  return true;
}

}  // namespace audio_service
}  // namespace qrb_ros

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::audio_service::AudioCommonClient)