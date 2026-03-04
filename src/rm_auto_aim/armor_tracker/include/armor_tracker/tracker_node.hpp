// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#ifndef ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
#define ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_

// ROS
#include <geometry_msgs/msg/point.hpp>
#include <image_transport/image_transport.hpp>
#include <image_transport/publisher.hpp>
#include <image_transport/subscriber_filter.hpp>
#include <message_filters/subscriber.h>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/buffer.h>
#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// STD
#include <memory>
#include <string>
#include <vector>

#include "armor_tracker/tracker.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/top.hpp"
#include "auto_aim_interfaces/msg/dist.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"
#include "rm_utils/math/trajectory_compensator.hpp"

namespace rm_auto_aim
{
using tf2_filter = tf2_ros::MessageFilter<auto_aim_interfaces::msg::Armors>;
class ArmorTrackerNode : public rclcpp::Node
{
public:
  explicit ArmorTrackerNode(const rclcpp::NodeOptions & options);

private:
  void resultimageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg);
  void armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_ptr);
  void handleTop(const auto_aim_interfaces::msg::Target & target_msg);
  void publishTopMode(const auto_aim_interfaces::msg::Target & target_msg);
  void publishDist(const auto_aim_interfaces::msg::Target & target_msg);
  void publishMarkers(auto_aim_interfaces::msg::Target & target_msg);
  std::vector<std::pair<double, double>> getTrajectory(float pitch) const noexcept;
  Eigen::Vector2d projection_point(const Eigen::Vector3d& point3d, const Eigen::Matrix<double, 3, 4>& projection_matrix);
  // Maximum allowable armor distance in the XOY plane
  double max_armor_distance_;

  // The time when the last message was received
  rclcpp::Time last_time_;
  double dt_;

  // Armor tracker
  double s2qxyz_max_, s2qxyz_min_, s2qyaw_max_, s2qyaw_min_, s2qr_;
  double r_xyz_factor, r_yaw;
  double lost_time_thres_;
  
  std::unique_ptr<Tracker> tracker_;

  // Reset tracker service
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_tracker_srv_;

  // Change target service
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_target_srv_;

  // Subscriber with tf2 message_filter
  std::string target_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
  message_filters::Subscriber<auto_aim_interfaces::msg::Armors> armors_sub_;
  std::shared_ptr<tf2_filter> tf2_filter_;

  // Tracker info publisher
  rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr info_pub_;

  // Publisher
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;

  rclcpp::Publisher<auto_aim_interfaces::msg::Top>::SharedPtr top_pub_;

  rclcpp::Publisher<auto_aim_interfaces::msg::Dist>::SharedPtr dist_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr result_img_sub_;
  Eigen::Vector3d track_point;
  image_transport::Publisher tracker_img_pub_;
  // 弹道解算器
  std::unique_ptr<fyt::TrajectoryCompensator> trajectory_compensator_;

  //Handle rotate mode
  double v_top = 3.0;
  int top_state;
  int top_thres = 15;
  int top_count;
  int lost_top_count;
  int last_top; 

  //Handle shoot_mode
  int shoot_mode;
  int shoot_thres;
  auto_aim_interfaces::msg::Top top_msg;
  auto_aim_interfaces::msg::Dist dist_msg;

  float Calculate_pitch;
  float Calculate_yaw;

  // Visualization marker publisher
  visualization_msgs::msg::Marker position_marker_;
  visualization_msgs::msg::Marker linear_v_marker_;
  visualization_msgs::msg::Marker angular_v_marker_;
  visualization_msgs::msg::Marker armor_marker_;
  visualization_msgs::msg::Marker trajectory_marker_;
  visualization_msgs::msg::Marker aiming_point_marker_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
