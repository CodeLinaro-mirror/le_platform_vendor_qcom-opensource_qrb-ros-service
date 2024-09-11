/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef COMMON_HPP_
#define COMMON_HPP_

namespace qrb
{
namespace amr_manager
{
class Message
{
public:
  const static int AE_FINISH = 1;
  const static int P2PNAV_FINISH = 2;
  const static int FOLLOW_PATH_FINISH = 3;
  const static int LOW_POWER = 4;
  const static int NORMAL_POWER = 5;
  const static int RETURN_CHARGING_FINISH = 6;
  const static int AMR_EXCEPTION = 7;
  const static int AMR_NORMAL =8;
  const static int ME_FINISH = 9;
  const static int RETURN_CHARGING = 10;

  const static int ME = 21;
  const static int AE = 22;
  const static int P2PNAV = 23;
  const static int FOLLOW_PATH = 24;
  const static int WAYPOINT_FOLLOW_PATH = 25;

  const static int CANCEL = 31;
  const static int PAUSE = 32;
  const static int RESUME = 33;

  const static int INIT_AMR = 41;
  const static int RELEASE_AMR = 42;
  const static int ME_COMPLETED = 43;

  static std::string to_string(int msg)
  {
    std::string message;
    switch(msg) {
      case AE_FINISH:
        message = "AE_FINISH";
        break;
      case ME_FINISH:
        message = "ME_FINISH";
        break;
      case P2PNAV_FINISH:
        message = "P2PNAV_FINISH";
        break;
      case FOLLOW_PATH_FINISH:
        message = "FOLLOW_PATH_FINISH";
        break;
      case NORMAL_POWER:
        message = "NORMAL_POWER";
        break;
      case LOW_POWER:
        message = "LOW_POWER";
        break;
      case RETURN_CHARGING_FINISH:
        message = "RETURN_CHARGING_FINISH";
        break;
      case RETURN_CHARGING:
        message = "RETURN_CHARGING";
        break;
      case AMR_EXCEPTION:
        message = "AMR_EXCEPTION";
        break;
      case AMR_NORMAL:
        message = "AMR_NORMAL";
        break;
      case ME:
        message = "ME";
        break;
      case AE:
        message = "AE";
        break;
      case P2PNAV:
        message = "P2PNAV";
        break;
      case FOLLOW_PATH:
        message = "FOLLOW_PATH";
        break;
      case RELEASE_AMR:
        message = "RELEASE_AMR";
        break;
      case INIT_AMR:
        message = "INIT_AMR";
        break;
      case ME_COMPLETED:
        message = "ME_COMPLETED";
        break;
      case RESUME:
        message = "RESUME";
        break;
      case PAUSE:
        message = "PAUSE";
        break;
      case CANCEL:
        message = "CANCEL";
        break;
      default:
        message = "INVALID";
        break;
    }
    return message;
  }
};

class API
{
public:
  const static int INIT_AMR = 1;
  const static int RELEASE_AMR = 2;
  const static int GET_MAP = 3;
  const static int ENABLE_DEVELOPER_MODE = 11;
  const static int ME_COMPLETED = 12;

  static std::string to_string(int cmd)
  {
    std::string message;
    switch (cmd) {
      case INIT_AMR:
        message = "INIT_AMR";
        break;
      case RELEASE_AMR:
        message = "RELEASE_AMR";
        break;
      case GET_MAP:
        message = "GET_MAP";
        break;
      case ENABLE_DEVELOPER_MODE:
        message = "ENABLE_DEVELOPER_MODE";
        break;
      case ME_COMPLETED:
        message = "ME_COMPLETED";
        break;
      case 0:
        message = "[DEBUG] GET AMR STATE";
        break;
      default:
        message = "INVAILD API";
        break;
    }
    return message;
  }
};

class SubCommand
{
public:
  const static int CANCEL = 1;
  const static int PAUSE = 2;
  const static int RESUME = 3;

  static std::string to_string(int cmd)
  {
    std::string message;
    switch(cmd) {
      case CANCEL:
        message = "CANCEL";
        break;
      case PAUSE:
        message = "PAUSE";
        break;
      case RESUME:
        message = "RESUME";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }
};

class AMRStateMachine
{
public:
  const static int IN_ACTIVE = 1;
  const static int IDLE = 2;
  const static int READY = 3;
  const static int ON_AE = 4;
  const static int ON_FOLLOW_PATH = 5;
  const static int FOLLOW_PATH_WAIT = 6;
  const static int ON_P2PNAV = 7;
  const static int P2PNAV_WAIT = 8;
  const static int ON_RETURN_CHARGING = 9;
  const static int LOW_POWER_CHARGING = 10;
  const static int ON_ERROR = 11;
  const static int ON_ME = 12;
  const static int ME_DONE = 13;

  std::string to_string(int msg)
  {
    std::string message;
    switch(msg) {
      case IN_ACTIVE:
        message = "IN_ACTIVE";
        break;
      case IDLE:
        message = "IDLE";
        break;
      case READY:
        message = "READY";
        break;
      case ON_AE:
        message = "ON_AE";
        break;
      case ON_ME:
        message = "ON_ME";
        break;
      case ME_DONE:
        message = "ME_DONE";
        break;
      case ON_FOLLOW_PATH:
        message = "ON_FOLLOW_PATH";
        break;
      case FOLLOW_PATH_WAIT:
        message = "FOLLOW_PATH_WAIT";
        break;
      case ON_P2PNAV:
        message = "ON_P2PNAV";
        break;
      case P2PNAV_WAIT:
        message = "P2PNAV_WAIT";
        break;
      case ON_RETURN_CHARGING:
        message = "ON_RETURN_CHARGING";
        break;
      case LOW_POWER_CHARGING:
        message = "LOW_POWER_CHARGING";
        break;
      case ON_ERROR:
        message = "ON_ERROR";
        break;
      default:
        message = "INVALID_STATE";
        break;
    }
    return message;
  }
};
}  // namespace amr_manager
}  // namsapce qrb
#endif // COMMON_HPP_