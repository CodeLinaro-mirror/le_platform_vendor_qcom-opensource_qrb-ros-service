/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_COMMON
#define NAVIGATION_COMMON

namespace qrb {
namespace navigation_manager {
// point in 2d map
typedef struct {
  double x;     // x coordinate of point
  double y;     // y coordinate of point
  double angle; // angle of point, unit: degree
} point_2d;

enum class APIID {
  InitAMR = 1,
  ReleaseAMR = 2,
  GetMap = 3,
  GetAMRPose = 4,
  GetAMRStatus = 5,
  SendCmd = 6,
  SendSubCmd = 7,
  RegisterAMRMotionPathCB = 8,
  RegisterCommandStatusCB = 9,
  RegisterAMRStatusCB = 10,
  EnableDeveloperMode = 11,
  ME_Completed = 12,
  GetP2pPath = 13,
  GetFollowPath = 14,
  AddWaypoint = 15,
  RemoveWaypoint = 16,
  GetWaypointIDList = 17,
  GetWaypoint = 18,
  AddVirtualPath = 19,
  RemoveVirtualPath = 20,
  GetVirtualPath = 21,
  SetBypassing = 22,
  P2PNavigation = 23,
  QTIFollowPath = 24,
  FollowPath = 25,
  StartMapping = 26,
  StopMapping = 27,
  LoadMap = 28,
  RemoveWaypointAndVirtualPath = 29,
};

enum class Navigation_Type {
  P2P_ANGLE_ASTAR = 1, // global path from angle a star algorithm
  P2P = 2,             // global path from a star algorithm or follow path
  AE = 3,
  FOLLOW_PATH = 4,
  QTI_FOLLOW_PATH = 5,
};

enum class SubCommand {
  CANCEL = 1,
  PAUSE = 2,
  RESUME = 3,
};

class StringUtil {
public:
  static std::string api_id_to_string(int id) {
    std::string message;
    switch ((APIID)id) {
      case APIID::AddWaypoint:
        message = "AddWaypoint";
        break;
      case APIID::RemoveWaypoint:
        message = "RemoveWaypoint";
        break;
      case APIID::GetWaypointIDList:
        message = "GetWaypointIDList";
        break;
      case APIID::GetWaypoint:
        message = "GetWaypoint";
        break;
      case APIID::AddVirtualPath:
        message = "AddVirtualPath";
        break;
      case APIID::RemoveVirtualPath:
        message = "RemoveVirtualPath";
        break;
      case APIID::GetVirtualPath:
        message = "GetVirtualPath";
        break;
      case APIID::RemoveWaypointAndVirtualPath:
        message = "RemoveWaypointAndVirtualPath";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string nav_type_to_string(int type) {
    std::string message;
    switch ((Navigation_Type)type) {
      case Navigation_Type::P2P_ANGLE_ASTAR:
        message = "P2P_ANGLE_ASTAR";
        break;
      case Navigation_Type::P2P:
        message = "P2P";
        break;
      case Navigation_Type::AE:
        message = "AE";
        break;
      case Navigation_Type::QTI_FOLLOW_PATH:
        message = "QTI_FOLLOW_PATH";
        break;
      case Navigation_Type::FOLLOW_PATH:
        message = "FOLLOW_PATH";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string subcmd_to_string(int cmd) {
    std::string message;
    switch((SubCommand)cmd) {
      case SubCommand::CANCEL:
        message = "CANCEL";
        break;
      case SubCommand::PAUSE:
        message = "PAUSE";
        break;
      case SubCommand::RESUME:
        message = "RESUME";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }
};

/**
 * @enum navigator::BoolValue
 * @desc Enum class representing bool value.
 */
enum class BoolValue {
  FALSE = 0,
  TRUE = 1,
};

} // namespace navigation_manager
} // namespace qrb
#endif