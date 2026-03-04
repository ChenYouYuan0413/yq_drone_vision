#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <chrono>

using namespace std::chrono_literals;

class VideoPublisher : public rclcpp::Node
{
public:
  VideoPublisher()
  : Node("video_publisher")
  {
    // 创建发布器
    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/image", 10);
    camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/camera_info", 10);
    
    // 确定文件路径
    video_path_ = "/app/vision_ws/src/rm_video_test/data/video.mp4";
    yaml_path_ = "/app/vision_ws/src/rm_video_test/config/camera_info.yaml";
    
    // 检查文件存在性
    if (!std::filesystem::exists(video_path_)) {
      RCLCPP_FATAL(this->get_logger(), "视频文件不存在: %s", video_path_.c_str());
      rclcpp::shutdown();
      return;
    }
    if (!std::filesystem::exists(yaml_path_)) {
      RCLCPP_FATAL(this->get_logger(), "标定文件不存在: %s", yaml_path_.c_str());
      rclcpp::shutdown();
      return;
    }
    
    // 加载相机标定信息
    try {
      camera_info_ = parse_camera_info();
      RCLCPP_INFO(this->get_logger(), "成功加载相机标定参数");
    } catch (const std::exception & e) {
      RCLCPP_FATAL(this->get_logger(), "标定文件解析失败: %s", e.what());
      rclcpp::shutdown();
      return;
    }
    
    // 打开视频文件
    capture_.open(video_path_.string());
    if (!capture_.isOpened()) {
      RCLCPP_FATAL(this->get_logger(), "无法打开视频文件: %s", video_path_.c_str());
      rclcpp::shutdown();
      return;
    }
    
    // 获取视频帧率
    double fps = capture_.get(cv::CAP_PROP_FPS);
    if (fps <= 0) fps = 30.0; // 默认值
    fps = 20.0; // 强制设置为40 FPS
    // 启动定时器发布帧
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000 / fps)),
      std::bind(&VideoPublisher::publish_frame, this));
    
    RCLCPP_INFO(this->get_logger(), "视频发布器已启动 %.2f FPS", fps);
  }

private:
    sensor_msgs::msg::CameraInfo parse_camera_info()
    {
        sensor_msgs::msg::CameraInfo info;
        try {
            YAML::Node config = YAML::LoadFile(yaml_path_.string());
            
            info.width = config["image_width"].as<int>();
            info.height = config["image_height"].as<int>();
            info.header.frame_id = config["camera_name"].as<std::string>();
            info.distortion_model = config["distortion_model"].as<std::string>();
            
            // 解析相机矩阵 (3x3)
            auto cam_matrix = config["camera_matrix"];
            std::vector<double> k_data = cam_matrix["data"].as<std::vector<double>>();
            if (k_data.size() != 9) throw std::runtime_error("无效的相机矩阵数据");
            std::copy(k_data.begin(), k_data.end(), info.k.begin());
            
            // 解析畸变系数 (1x5)
            auto dist_coeffs = config["distortion_coefficients"];
            std::vector<double> d_data = dist_coeffs["data"].as<std::vector<double>>();
            if (d_data.size() != 5) throw std::runtime_error("无效的畸变参数");
            info.d = d_data;
            
            // 解析矫正矩阵 (3x3)
            auto rect_matrix = config["rectification_matrix"];
            std::vector<double> r_data = rect_matrix["data"].as<std::vector<double>>();
            if (r_data.size() != 9) throw std::runtime_error("无效的矫正矩阵");
            std::copy(r_data.begin(), r_data.end(), info.r.begin());
            
            // 解析投影矩阵 (3x4)
            auto proj_matrix = config["projection_matrix"];
            std::vector<double> p_data = proj_matrix["data"].as<std::vector<double>>();
            if (p_data.size() != 12) throw std::runtime_error("无效的投影矩阵");
            std::copy(p_data.begin(), p_data.end(), info.p.begin());
            
        } catch (const YAML::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "YAML解析错误: %s", e.what());
            throw;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "标定文件解析错误: %s", e.what());
            throw;
        }
        
        return info;
    }

  void publish_frame()
  {
    cv::Mat frame;
    capture_ >> frame;
    
    // 如果视频结束则重置
    if (frame.empty()) {
      capture_.set(cv::CAP_PROP_POS_FRAMES, 0);
      capture_ >> frame;
      if (frame.empty()) {
        RCLCPP_ERROR(this->get_logger(), "无法重置视频流");
        return;
      }
    }
    
    // 更新时间戳
    auto stamp = this->now();
    camera_info_.header.stamp = stamp;
    
    // 转换并发布图像
    auto img_msg = cv_bridge::CvImage(
      std_msgs::msg::Header(), "rgb8", frame).toImageMsg();
    img_msg->header.stamp = stamp;
    img_msg->header.frame_id = camera_info_.header.frame_id;
    
    image_pub_->publish(*img_msg);
    camera_info_pub_->publish(camera_info_);
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  
  cv::VideoCapture capture_;
  sensor_msgs::msg::CameraInfo camera_info_;
  std::filesystem::path video_path_;
  std::filesystem::path yaml_path_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VideoPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}