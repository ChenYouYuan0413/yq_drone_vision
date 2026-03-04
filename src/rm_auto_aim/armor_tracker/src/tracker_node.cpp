// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#include "armor_tracker/tracker_node.hpp"
#include "rm_utils/math/utils.hpp"
#include "rm_utils/math/trajectory_compensator.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
// STD
#include <cmath>
#include <memory>
#include <vector>

namespace rm_auto_aim
{
ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions & options)
: Node("armor_tracker", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  // Maximum allowable armor distance in the XOY plane 在 XOY 平面内的最大允许防护距离
  // 基本参数：最大装甲距离
  max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);
  // 读取弹道补偿器类型参数并创建补偿器
  std::string compensator_type = this->declare_parameter<std::string>("solver.compensator_type", "ideal");
  trajectory_compensator_ = fyt::CompensatorFactory::createCompensator(compensator_type);
  if (!trajectory_compensator_) {
    RCLCPP_WARN(this->get_logger(), "Unknown compensator type '%s', fallback to 'ideal'", compensator_type.c_str());
    trajectory_compensator_ = fyt::CompensatorFactory::createCompensator("ideal");
  }
  trajectory_compensator_->iteration_times = this->declare_parameter("solver.iteration_times", 20);
  trajectory_compensator_->velocity = this->declare_parameter("solver.bullet_speed", 16.2);
  trajectory_compensator_->gravity = this->declare_parameter("solver.gravity", 9.8);
  trajectory_compensator_->resistance = this->declare_parameter("solver.resistance", 0.001);


  // Tracker 初始化：用于“匹配哪块装甲是同一个目标”
  double max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.15); //0.15
  double max_match_yaw_diff_ = this->declare_parameter("tracker.max_match_yaw_diff", 5.0); // 1.0
  tracker_ = std::make_unique<Tracker>(max_match_distance, max_match_yaw_diff_);
  tracker_->tracking_thres = this->declare_parameter("tracker.tracking_thres", 3);
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 2.0); 

  // EKF
  // xa = x_armor, xc = x_robot_center
  // state: xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r
  // measurement: xa, ya, za, yaw
  // f - Process function
  // EKF（扩展卡尔曼滤波）模型：核心数学逻辑
  auto f = [this](const Eigen::VectorXd & x) {
    Eigen::VectorXd x_new = x;
    // 过程模型 f：匀速模型
    x_new(0) += x(1) * dt_;
    x_new(2) += x(3) * dt_;
    x_new(4) += x(5) * dt_;
    x_new(6) += x(7) * dt_;
    return x_new;
  };
  // J_f - Jacobian of process function 过程函数的雅可比矩阵
  auto j_f = [this](const Eigen::VectorXd &) {
    Eigen::MatrixXd f(9, 9);
    // clang-format off
    f <<  1,   dt_, 0,   0,   0,   0,   0,   0,   0,
          0,   1,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   1,   dt_, 0,   0,   0,   0,   0, 
          0,   0,   0,   1,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   1,   dt_, 0,   0,   0,
          0,   0,   0,   0,   0,   1,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   1,   dt_, 0,
          0,   0,   0,   0,   0,   0,   0,   1,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   1;
    // clang-format on
    return f;
  };
  // h - Observation function
  auto h = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd z(4);
    double xc = x(0), yc = x(2), yaw = x(6), r = x(8);
    // 观测模型 h：由中心推装甲位置
    z(0) = xc - r * cos(yaw);  // xa
    z(1) = yc - r * sin(yaw);  // ya
    z(2) = x(4);               // za
    z(3) = x(6);               // yaw
    return z;
  };
  // J_h - Jacobian of observation function 观测函数的雅可比矩阵
  auto j_h = [](const Eigen::VectorXd & x) {
    Eigen::MatrixXd h(4, 9);
    double yaw = x(6), r = x(8);
    // clang-format off
    //    xc   v_xc yc   v_yc za   v_za yaw         v_yaw   r
    h <<  1,   0,   0,   0,   0,   0,   r*sin(yaw), 0,   -cos(yaw),
          0,   0,   1,   0,   0,   0,   -r*cos(yaw),0,   -sin(yaw),
          0,   0,   0,   0,   1,   0,   0,          0,   0,
          0,   0,   0,   0,   0,   0,   1,          0,   0;
    // clang-format on
    return h;
  };
  // update_Q - process noise covariance matrix 过程噪声协方差矩阵：速度越大噪声越大/越小
  s2qxyz_max_ = declare_parameter("ekf.sigma2_q_xyz_max", 0.1);
  s2qxyz_min_ = declare_parameter("ekf.sigma2_q_xyz_min", 0.05);
  s2qyaw_max_ = declare_parameter("ekf.sigma2_q_yaw_max", 10.0);
  s2qyaw_min_ = declare_parameter("ekf.sigma2_q_yaw_min", 5.0);
  s2qr_ = declare_parameter("ekf.sigma2_q_r", 80.0);
  auto u_q = [this](const Eigen::VectorXd & x_p) {
    double vx = x_p(1), vy = x_p(3), v_yaw = x_p(7);
    double dx = pow(pow(vx, 2) + pow(vy, 2), 0.5);
    double dy = abs(v_yaw);
    Eigen::MatrixXd q(9, 9);
    double x, y;
    x = exp(-dy) * (s2qxyz_max_ - s2qxyz_min_) + s2qxyz_min_;
    y = exp(-dx) * (s2qyaw_max_ - s2qyaw_min_) + s2qyaw_min_;
    double t = dt_, r = s2qr_;
    double q_x_x = pow(t, 4) / 4 * x, q_x_vx = pow(t, 3) / 2 * x, q_vx_vx = pow(t, 2) * x;
    double q_y_y = pow(t, 4) / 4 * y, q_y_vy = pow(t, 3) / 2 * x, q_vy_vy = pow(t, 2) * y;//change_mid x to y
    double q_r = pow(t, 4) / 4 * r;
    // clang-format off
    //    xc      v_xc    yc      v_yc    za      v_za    yaw     v_yaw   r
    q <<  q_x_x,  q_x_vx, 0,      0,      0,      0,      0,      0,      0,
          q_x_vx, q_vx_vx,0,      0,      0,      0,      0,      0,      0,
          0,      0,      q_x_x,  q_x_vx, 0,      0,      0,      0,      0,
          0,      0,      q_x_vx, q_vx_vx,0,      0,      0,      0,      0,
          0,      0,      0,      0,      q_x_x,  q_x_vx, 0,      0,      0,
          0,      0,      0,      0,      q_x_vx, q_vx_vx,0,      0,      0,
          0,      0,      0,      0,      0,      0,      q_y_y,  q_y_vy, 0,
          0,      0,      0,      0,      0,      0,      q_y_vy, q_vy_vy,0,
          0,      0,      0,      0,      0,      0,      0,      0,      q_r;
    // clang-format on
    return q;
  };
  // update_R - measurement noise covariance matrix 测量噪声协方差矩阵：距离越远噪声越大/越小
  r_xyz_factor = declare_parameter("ekf.r_xyz_factor", 0.05);
  r_yaw = declare_parameter("ekf.r_yaw", 0.02);
  auto u_r = [this](const Eigen::VectorXd & z) {
    Eigen::DiagonalMatrix<double, 4> r;
    double x = r_xyz_factor;
    r.diagonal() << abs(x * z[0]), abs(x * z[1]), abs(x * z[2]), r_yaw;
    return r;
  };
  // P - error estimate covariance matrix 误差估计协方差矩阵
  Eigen::DiagonalMatrix<double, 9> p0;
  p0.setIdentity();
  tracker_->ekf = ExtendedKalmanFilter{f, h, j_f, j_h, u_q, u_r, p0};

  // Reset tracker service 手动重置
  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/reset", [this](
                        const std_srvs::srv::Trigger::Request::SharedPtr,
                        std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::LOST;
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Tracker reset!");
      return;
    });

  // Change target service 切换目标
  change_target_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/change", [this](
                         const std_srvs::srv::Trigger::Request::SharedPtr,
                         std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::CHANGE_TARGET;
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Target change!");
      return;
    });

  // 订阅 detector 输出 + TF2 MessageFilter：保证有 TF 才处理
  // Subscriber with tf2 message_filter 使用 tf2 消息过滤器的订阅者
  // tf2 relevant
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  // Create the timer interface before call to waitForTransform,
  // to avoid a tf2_ros::CreateTimerInterfaceException exception
  // 在调用 waitForTransform 之前先创建定时器接口，以避免出现 tf2_ros::CreateTimerInterfaceException 异常
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(), this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // subscriber and filter
  armors_sub_.subscribe(this, "/detector/armors", rmw_qos_profile_sensor_data);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  tf2_filter_ = std::make_shared<tf2_filter>(
    armors_sub_, *tf2_buffer_, target_frame_, 1000, this->get_node_logging_interface(),
    this->get_node_clock_interface(), std::chrono::duration<int>(1));
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&ArmorTrackerNode::armorsCallback, this);

  // Measurement publisher (for debug usage)
  info_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/info", 10);

  // Marker Publisher
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS());

  // Top Info Publisher
  top_pub_ = this->create_publisher<auto_aim_interfaces::msg::Top>(
    "/tracker/top", rclcpp::SensorDataQoS());

  
  dist_pub_ = this->create_publisher<auto_aim_interfaces::msg::Dist>(
  "/tracker/dist", rclcpp::SensorDataQoS());

  tracker_img_pub_ = image_transport::create_publisher(this, "/tracker/tracker_result_img");
  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  position_marker_.ns = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  armor_marker_.ns = "armors";
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.03;
  armor_marker_.scale.z = 0.125;
  armor_marker_.color.a = 1.0;
  armor_marker_.color.r = 1.0;
  // 弹道轨迹点
  trajectory_marker_.ns = "trajectory";
  trajectory_marker_.type = visualization_msgs::msg::Marker::POINTS;
  trajectory_marker_.scale.x = 0.02;
  trajectory_marker_.scale.y = 0.02;
  trajectory_marker_.color.a = 1.0;
  trajectory_marker_.color.r = 1.0;
  trajectory_marker_.color.g = 0.75;
  trajectory_marker_.color.b = 0.79;
  trajectory_marker_.points.clear();

  aiming_point_marker_.ns = "aiming_point";
  aiming_point_marker_.type = visualization_msgs::msg::Marker::POINTS;
  aiming_point_marker_.scale.x = 0.03;
  aiming_point_marker_.scale.y = 0.03;
  aiming_point_marker_.color.a = 1.0;
  aiming_point_marker_.color.r = 0.0;
  aiming_point_marker_.color.g = 1.0;
  aiming_point_marker_.color.b = 0.0;
  aiming_point_marker_.points.clear();
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);
}

void ArmorTrackerNode::armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg)
{

  // Transform armor positions to world coordinate using the latest available TF (time = 0)
  // This avoids waiting for a historic transform for the message timestamp and is more real-time.
  if (!armors_msg->armors.empty()) {
    try {
      // lookupTransform with time = 0 returns the latest transform
      geometry_msgs::msg::TransformStamped tf_stamped =
          tf2_buffer_->lookupTransform(target_frame_, armors_msg->header.frame_id, rclcpp::Time(0));
      for (auto & armor : armors_msg->armors) {
        geometry_msgs::msg::PoseStamped ps_in, ps_out;
        ps_in.header.frame_id = armors_msg->header.frame_id;
        ps_in.pose = armor.pose;
        tf2::doTransform(ps_in, ps_out, tf_stamped);
        armor.pose = ps_out.pose;
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_ERROR(get_logger(), "Error while transforming: %s", ex.what());
      return;
    }
  }

  // Filter abnormal armors 过滤异常装甲
  armors_msg->armors.erase(
    std::remove_if(
      armors_msg->armors.begin(), armors_msg->armors.end(),
      [this](const auto_aim_interfaces::msg::Armor & armor) {
        return abs(armor.pose.position.z) > 1.2 ||
               Eigen::Vector2d(armor.pose.position.x, armor.pose.position.y).norm() >
                 max_armor_distance_;
      }),
    armors_msg->armors.end());

  // Init message 初始化本帧要发布的消息
  auto_aim_interfaces::msg::TrackerInfo info_msg;
  auto_aim_interfaces::msg::Target target_msg;
  rclcpp::Time time = armors_msg->header.stamp;
  target_msg.header.stamp = time;
  target_msg.header.frame_id = target_frame_;

  // Update tracker 更新 tracker 状态机 + EKF
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_msg);
    target_msg.tracking = false;
  } else {
    dt_ = (time - last_time_).seconds();
    //RCLCPP_INFO(get_logger(),"dt_ = %lf",dt_);  dt_ is about 0.01
    tracker_->lost_thres = static_cast<int>(lost_time_thres_ / dt_);
    RCLCPP_INFO(get_logger(),"lost_thres = %d",tracker_->lost_thres);

    tracker_->update(armors_msg);

    // Publish Info
    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = tracker_->info_yaw_diff;
    info_msg.position.x = tracker_->measurement(0);
    info_msg.position.y = tracker_->measurement(1);
    info_msg.position.z = tracker_->measurement(2);
    info_msg.yaw = tracker_->measurement(3);
    info_pub_->publish(info_msg);
 
     if (tracker_->tracker_state == Tracker::DETECTING || tracker_->tracker_state == Tracker::LOST||tracker_->tracker_state == Tracker::TEMP_LOST
     ) {
       target_msg.tracking = false;
     } else if (
       tracker_->tracker_state == Tracker::TRACKING//||tracker_->tracker_state == Tracker::TEMP_LOST
       ) {
     target_msg.tracking = true;
     }
      // Fill target message 填充 target_msg（目标状态输出）
      const auto & state = tracker_->target_state;
      target_msg.id = tracker_->tracked_id;
      target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
      target_msg.position.x = state(0);// - tracker_->another_r * cos(state(6));
      //target_msg.position.x = tracker_->getdistance(armors_msg);
      target_msg.velocity.x = state(1);
      target_msg.position.y = state(2);// - tracker_->another_r * cos(state(6));
      target_msg.velocity.y = state(3);
      target_msg.position.z = state(4);
      target_msg.velocity.z = state(5);
      target_msg.yaw = state(6);
      target_msg.v_yaw = state(7);
      // target_msg.yaw =  atan2(tracker_->getposition_y(armors_msg), tracker_->getdistance(armors_msg));
      // target_msg.pitch = atan2(tracker_->getposition_z(armors_msg), tracker_->getdistance(armors_msg));
      if(target_msg.pitch <-1.5)  return;
      target_msg.radius_1 = state(8);
      target_msg.radius_2 = tracker_->another_r;
      target_msg.dz = tracker_->dz;
      target_msg.pitch =0;

      track_point <<-1*state(2), 0.24-state(4), state(0)-0.1;
    }  

  last_time_ = time;
  
  publishDist(target_msg);
  publishTopMode(target_msg);
  publishMarkers(target_msg);
 

  target_pub_->publish(target_msg);
}
// resultimageCallback：把“预测的3D点”投影回 2D 图像（调试）
void ArmorTrackerNode::resultimageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
  auto image = cv_bridge::toCvShare(img_msg, "rgb8")->image;
  
  Eigen::Matrix<double, 3, 4> projection_matrix;
  projection_matrix <<895.39087,   0.     , 368.17385,   0.     ,
                      0.     , 897.96057, 286.93672,   0.     ,
                      0.     ,   0.     ,   1.     ,   0.     ;

  Eigen::Vector2d point2d = projection_point(track_point,projection_matrix);
  //RCLCPP_WARN(get_logger(), "x = %lf,y = %lf", point2d(0),point2d(1));
  cv::circle(image, cv::Point2f(point2d(0),point2d(1)),9,cv::Scalar(255,255,0),2);
  cv::line(image, cv::Point2f(point2d(0),0),cv::Point2f(point2d(0),540), cv::Scalar(0, 255, 0), 2);
  tracker_img_pub_.publish(cv_bridge::CvImage(img_msg->header, "rgb8", image).toImageMsg());

}
Eigen::Vector2d ArmorTrackerNode::projection_point(const Eigen::Vector3d& point3d, const Eigen::Matrix<double, 3, 4>& projection_matrix)
{
  Eigen::Vector4d point3d_homogeneous;
  point3d_homogeneous<< point3d, 1.0;
  double x = projection_matrix(0,0)*point3d_homogeneous(0) + projection_matrix(0,1)*point3d_homogeneous(1) 
              + projection_matrix(0,2)*point3d_homogeneous(2) +projection_matrix(0,3)*point3d_homogeneous(3);
  double y = projection_matrix(1,0)*point3d_homogeneous(0) + projection_matrix(1,1)*point3d_homogeneous(1) 
              + projection_matrix(1,2)*point3d_homogeneous(2) +projection_matrix(1,3)*point3d_homogeneous(3);
  double z = projection_matrix(2,0)*point3d_homogeneous(0) + projection_matrix(2,1)*point3d_homogeneous(1) 
              + projection_matrix(2,2)*point3d_homogeneous(2) +projection_matrix(2,3)*point3d_homogeneous(3);
  //RCLCPP_WARN(get_logger(), "x1 = %lf,y1 = %lf,z1 = %lf", point3d_homogeneous(0),point3d_homogeneous(1),point3d_homogeneous(2));
  //RCLCPP_WARN(get_logger(), "x = %lf,y = %lf,z = %lf", x,y,z);
  x /= z;y /= z;
  
  Eigen::Vector2d point2d(x,y);
  
  return point2d;
}
// Top 模式：识别“高速自旋（小陀螺）”并给出 shoot_mode
void ArmorTrackerNode::handleTop(const auto_aim_interfaces::msg::Target & target_msg)
{
  double v_yaw = target_msg.v_yaw;
  if (target_msg.tracking == true){
    if (fabs(v_yaw) >= v_top) {
      top_count ++ ; 
      
      if (top_count >= top_thres) {
        top_state = 1;
      }
    } else if (fabs(v_yaw) < v_top && top_count >= 0) {
      top_count -- ;
      if (top_count < top_thres){
        top_state = 0;
      }
      if (top_count < 0) {
        top_count = 0;
      }
    }
  } else {

    lost_top_count ++;
    
    if (lost_top_count > 3){
      if (top_count > top_thres){
        last_top = top_count; //record last circle
      }
      
      if(lost_top_count >80){
        lost_top_count = 0;
        top_state = 0;
      }
      top_count = 0;
      
    }

  }
}
void ArmorTrackerNode::publishTopMode(const auto_aim_interfaces::msg::Target & target_msg)
{
  double v_yaw = target_msg.v_yaw;
  double dst = target_msg.position.x;
  double k1 = 0.2;//0.1
  double k2 = 0.2;
  handleTop(target_msg);
  //RCLCPP_WARN(get_logger(), "current_top_count = %d  last_top = %d lost_top_count = %d", top_count,last_top,lost_top_count);
  //RCLCPP_WARN(get_logger(), "current_top_state = %d", top_state);
  //RCLCPP_WARN(get_logger(), "hit_rate = %lf  hit_time = %lf", k1 / dst + k2 / abs(v_yaw), last_top * (k1 /dst + k2 / v_yaw));
  top_msg.top_state = top_state;
  top_msg.last_cycle = last_top;
  top_msg.shoot_mode = 0;
  shoot_thres = top_count;
  if (shoot_thres >= last_top * (k1 /dst + k2 / abs(v_yaw)) //&& top_state == 1 
  && abs(target_msg.pitch) < 0.2
  && abs(target_msg.yaw) < 0.2){
    top_msg.shoot_mode = 1;
  } else {
    top_msg.shoot_mode = 0;
  }
  top_pub_->publish(top_msg);
}

void ArmorTrackerNode::publishDist(const auto_aim_interfaces::msg::Target & target_msg)
{
  double distance = target_msg.position.x;
  dist_msg.dist.push_back(distance);
  if(dist_msg.dist.size()>20){
    for(int i = 0;i<20;i++){
    dist_msg.dist[i] = dist_msg.dist[i+1];
  }
   dist_msg.dist.pop_back();
  }
  
 

  dist_pub_->publish(dist_msg);
}

// publishMarkers：RViz 里显示什么
void ArmorTrackerNode::publishMarkers(auto_aim_interfaces::msg::Target & target_msg)
 {
  position_marker_.header = target_msg.header;
  linear_v_marker_.header = target_msg.header;
  angular_v_marker_.header = target_msg.header;
  trajectory_marker_.header = target_msg.header;
  armor_marker_.header = target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;
  if (target_msg.tracking) {
    double yaw = target_msg.yaw, r1 = target_msg.radius_1, r2 = target_msg.radius_2;
    double xc = target_msg.position.x, yc = target_msg.position.y, za = target_msg.position.z;
    double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;
    double dz = target_msg.dz;

    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = xc;
    position_marker_.pose.position.y = yc;
    position_marker_.pose.position.z = za + dz / 2;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(position_marker_.pose.position);
    geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
    arrow_end.x += vx;
    arrow_end.y += vy;
    arrow_end.z += vz;
    linear_v_marker_.points.emplace_back(arrow_end);

    angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    angular_v_marker_.points.clear();
    angular_v_marker_.points.emplace_back(position_marker_.pose.position);
    arrow_end = position_marker_.pose.position;
    arrow_end.z += target_msg.v_yaw / M_PI;
    angular_v_marker_.points.emplace_back(arrow_end);

    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.scale.y = tracker_->tracked_armor.type == "small" ? 0.135 : 0.23;
    bool is_current_pair = true;
    size_t a_n = target_msg.armors_num;
    geometry_msgs::msg::Point p_a;
    double r = 0;
    // Find the closest armor point to origin (assume camera at origin in target_frame_)
    double best_dist = std::numeric_limits<double>::infinity();
    geometry_msgs::msg::Point best_point;
   // double best_tmp_yaw = 0.0;
    for (size_t i = 0; i < a_n; i++) {
      double tmp_yaw = yaw + i * (2 * M_PI / a_n);
      // Only 4 armors has 2 radius and height
      if (a_n == 4) 
      {
        r = is_current_pair ? r1 : r2;
        p_a.z = za + (is_current_pair ? 0 : dz);
        is_current_pair = !is_current_pair;
      } else 
      {
        r = r1;
        p_a.z = za;
      }
      p_a.x = xc - r * cos(tmp_yaw);
      p_a.y = yc - r * sin(tmp_yaw);

      // compute distance from origin to this armor point
      double dist = std::hypot(std::hypot(p_a.x, p_a.y), p_a.z);
      if (dist < best_dist) 
      {
        best_dist = dist;
        best_point = p_a;
        //best_tmp_yaw = tmp_yaw;
      }

      armor_marker_.id = i;
      armor_marker_.pose.position = p_a;
      tf2::Quaternion q;
      q.setRPY(0, target_msg.id == "outpost" ? -0.26 : 0.26, tmp_yaw);
      armor_marker_.pose.orientation = tf2::toMsg(q);
      marker_array.markers.emplace_back(armor_marker_);
    }

    // 计算最近的装甲点作为瞄准点
    if (best_dist < std::numeric_limits<double>::infinity()) 
    {

      double dist_2d = std::hypot(best_point.y, best_point.x);
      target_msg.position.x = best_point.x;
      target_msg.position.y = best_point.y;
      target_msg.position.z = best_point.z;
      target_msg.yaw =  atan2(best_point.y, dist_2d);
      target_msg.pitch = atan2(best_point.z, dist_2d);
      
      aiming_point_marker_.action = visualization_msgs::msg::Marker::ADD;
      aiming_point_marker_.points.clear();
      geometry_msgs::msg::Point p;
      p.x = target_msg.position.x;
      p.y = target_msg.position.y;
      p.z = target_msg.position.z;
      aiming_point_marker_.points.emplace_back(p);
      marker_array.markers.emplace_back(aiming_point_marker_);
    }
    Eigen::Vector3d target_position(target_msg.position.x, target_msg.position.y, target_msg.position.z);

    if(target_msg.pitch!=0)
    {
      if(double temp_pitch = target_msg.pitch; trajectory_compensator_->compensate(target_position, temp_pitch)) 
      {
        target_msg.pitch = temp_pitch;
      }
    }
    Calculate_yaw = static_cast<float>(target_msg.yaw);
    Calculate_pitch = static_cast<float>(target_msg.pitch);
    // Trajectory
    trajectory_marker_.action = visualization_msgs::msg::Marker::ADD;
    trajectory_marker_.points.clear();
    trajectory_marker_.header.frame_id = "camera_link";
    for (const auto &point : getTrajectory(Calculate_pitch)) 
    {
      geometry_msgs::msg::Point p;
      p.x = point.first;
      p.z = point.second;
      trajectory_marker_.points.emplace_back(p);
    }
    marker_array.markers.emplace_back(trajectory_marker_);

   } 
   else 
   {
    position_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    linear_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    angular_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    target_msg.yaw =  0;
    target_msg.pitch = 0;
    armor_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.emplace_back(armor_marker_);
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_array.markers.emplace_back(angular_v_marker_);
  marker_pub_->publish(marker_array);
}

// 计算弹道曲线（显示作用
std::vector<std::pair<double, double>> ArmorTrackerNode::getTrajectory(float pitch) const noexcept {
  auto trajectory = trajectory_compensator_->getTrajectory(15, pitch);
  // Rotate
  for (auto &p : trajectory) 
  {
    double x = p.first;
    double y = p.second;
    p.first = x * cos(pitch) + y * sin(pitch);
    p.second = -x * sin(pitch) + y * cos(pitch);
  }
  return trajectory;
}

}  // namespace rm_auto_aim


#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorTrackerNode)
