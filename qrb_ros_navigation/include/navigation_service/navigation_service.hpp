/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_SERVICE_HPP_
#define NAVIGATION_SERVICE_HPP_

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_2d_msgs/msg/twist2_d.hpp"
#include "nav_msgs/msg/path.hpp"
#include "navigation_service/common.hpp"
#include "qrb_ros_navigation_msgs/action/follow_path.hpp"
#include "qrb_ros_navigation_msgs/srv/virtual_path.hpp"
#include "qrb_ros_robot_base_msgs/msg/exception.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Path = nav_msgs::msg::Path;
using PoseStamped = geometry_msgs::msg::PoseStamped;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigate = rclcpp_action::ServerGoalHandle<NavigateToPose>;
using FollowPath = nav2_msgs::action::FollowPath;
using GoalHandleFollow = rclcpp_action::ServerGoalHandle<FollowPath>;
using VirtualPathService = qrb_ros_navigation_msgs::srv::VirtualPath;
using Exception = qrb_ros_robot_base_msgs::msg::Exception;

namespace qrb {
namespace navigation_manager {
typedef std::function<void(uint64_t request_id, bool result)>
    navigation_completed_func_t;
typedef std::function<void(std::vector<point_2d> &path)>
    publish_real_path_func_t;
typedef std::function<void(std::vector<point_2d> &path, double x, double y)>
    publish_global_path_func_t;
typedef std::function<void(std::vector<point_2d> &path, double x, double y)>
    publish_local_path_func_t;
typedef std::function<void(geometry_msgs::msg::Twist &velocity)>
    publish_twist_func_t;
typedef std::function<void(geometry_msgs::msg::Twist& velocity, uint32_t duration)>
    publish_uninterruptable_twist_func_t;
typedef std::function<void(nav_2d_msgs::msg::Twist2D &twist)>
    get_robot_velocity_func_t;
typedef std::function<void(point_2d &p)> get_current_point_func_t;

struct narrow_area {
  double point1_x;
  double point1_y;
  double point2_x;
  double point2_y;
  double point3_x;
  double point3_y;
  double point4_x;
  double point4_y;
};

struct narrow_info {
  uint8_t id;
  narrow_area area;
  std::shared_ptr<point_2d> marked_point1;
  std::shared_ptr<point_2d> marked_point2;
};

/**
 * @class navigation_controller::NavigationService
 * @desc The NavigationService create nodes to control the Navigation.
 */
class NavigationService {
public:
  /**
   * @desc A constructor for NavigationService
   */
  NavigationService(std::string &local_conf_path,
                    std::string &global_conf_path);

  /**
   * @desc A destructor for NavigationService
   */
  ~NavigationService();

  // VirtualPathServiceServer
  uint32_t add_waypoint(point_2d &point);
  bool remove_waypoint(uint32_t id);
  bool get_waypoint_id_list(std::vector<uint32_t> &list);
  bool get_waypoint(uint32_t id, point_2d &point);
  bool add_virtual_path(uint32_t id, std::vector<uint32_t> &ids);
  bool remove_virtual_path(uint32_t id, std::vector<uint32_t> &ids);
  bool get_virtual_path(uint32_t id, std::vector<uint32_t> &ids);
  uint32_t add_target_waypoint(point_2d &point);
  void set_bypassing_obstacle(bool val);
  bool remove_waypoint_and_virtual_path();

  // FollowPathActionServer
  uint64_t request_follow_path(Path path);
  uint64_t request_follow_path(uint32_t goal,
                               std::vector<uint32_t> &passing_ids);
  uint32_t get_passing_waypoint_id(point_2d &current_point);
  bool request_stop_follow_path_navigation();
  void register_navigation_callback(navigation_completed_func_t cb);
  bool update_current_pose(PoseStamped &pose);
  void request_pause_follow_path();
  void request_resume_follow_path();

  // NavigationActionServer
  uint64_t request_navigation(geometry_msgs::msg::PoseStamped &pose1,
                              geometry_msgs::msg::PoseStamped &pose2,
                              uint8_t type);
  void
  add_node(std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> &executor);
  bool request_stop_p2p_navigation();

  // PathPublisher
  void register_publish_real_path_callback(publish_real_path_func_t cb);
  void register_publish_global_path_callback(publish_global_path_func_t cb);
  void register_publish_local_path_callback(publish_local_path_func_t cb);
  void register_publish_local_shape_path_callback(publish_local_path_func_t cb);
  //void register_publish_backward_shape_path_callback(publish_local_path_func_t cb);

  // TwistPublisher
  void register_publish_twist_callback(publish_twist_func_t cb);
  //void register_publish_uninterruptable_twist_callback(publish_uninterruptable_twist_func_t cb);
  void register_get_current_point_callback(get_current_point_func_t cb);

  // OdomSubscriber
  void register_get_robot_velocity_callback(get_robot_velocity_func_t cb);

  // ExceptionSubscriber
  void handle_amr_exception(bool exception);
  void handle_emergency(bool enter);

  // NavigationPathServiceServer
  bool compute_follow_path(bool use_start, uint32_t start, uint32_t goal,
                           std::vector<uint32_t> &list,
                           std::vector<point_2d> &point_list);
  bool compute_follow_path(bool use_start, uint32_t start, uint32_t goal,
                           std::vector<uint32_t> &passing_ids,
                           std::vector<uint32_t> &list,
                           std::vector<point_2d> &point_list);
  bool compute_p2p_path(bool use_start, geometry_msgs::msg::PoseStamped &start,
                        geometry_msgs::msg::PoseStamped &goal,
                        nav_msgs::msg::Path &path);
};
} // namespace navigation_manager
} // namespace qrb
#endif // NAVIGATION_SERVICE_HPP_