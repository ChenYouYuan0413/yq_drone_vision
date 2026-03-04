// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <chrono>
#include <sstream>
#include <iomanip>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"

#include <cmath>

namespace {
// 不依赖 M_PI，避免某些编译器没定义(编译时常量)
constexpr double kPi = 3.14159265358979323846;
}  // namespace

namespace rm_serial_driver {
    RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions &options)
            : Node("rm_serial_driver", options),
              owned_ctx_{new IoContext(2)},
              serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)} {
        RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

        getParams();

        // TF broadcaster
        timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        
        // Create Publisher
        latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/aiming_point", 10);

        // Detect parameter client
        detector_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "armor_detector");

        // Tracker reset service client
        reset_tracker_client_ = this->create_client<std_srvs::srv::Trigger>("/tracker/reset");

        try {
            serial_driver_->init_port(device_name_, *device_config_);
            if (!serial_driver_->port()->is_open()) {
                serial_driver_->port()->open();
                receive_thread_ = std::thread(&RMSerialDriver::receiveData, this);
            }
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(
                    get_logger(), "Error creating serial port: %s - %s", device_name_.c_str(), ex.what());
            throw ex;
        }

        aiming_point_.header.frame_id = "odom";
        aiming_point_.ns = "aiming_point";
        aiming_point_.type = visualization_msgs::msg::Marker::SPHERE;
        aiming_point_.action = visualization_msgs::msg::Marker::ADD;
        aiming_point_.scale.x = aiming_point_.scale.y = aiming_point_.scale.z = 0.12;
        aiming_point_.color.r = 1.0;
        aiming_point_.color.g = 1.0;
        aiming_point_.color.b = 1.0;
        aiming_point_.color.a = 1.0;
        aiming_point_.lifetime = rclcpp::Duration::from_seconds(0.1);

        // Create Subscription
        target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
                "/tracker/target", rclcpp::SensorDataQoS(),
                std::bind(&RMSerialDriver::sendData, this, std::placeholders::_1));
        top_sub_ = this->create_subscription<auto_aim_interfaces::msg::Top>(
            "/tracker/top", rclcpp::SensorDataQoS(),
            std::bind(&RMSerialDriver::getTopMsg, this, std::placeholders::_1));
        dist_sub_ = this->create_subscription<auto_aim_interfaces::msg::Dist>(
            "/tracker/dist", rclcpp::SensorDataQoS(),
            std::bind(&RMSerialDriver::getDistMsg, this, std::placeholders::_1));
    }

    RMSerialDriver::~RMSerialDriver() {
        if (receive_thread_.joinable()) {
            receive_thread_.join();
        }

        if (serial_driver_->port()->is_open()) {
            serial_driver_->port()->close();
        }

        if (owned_ctx_) {
            owned_ctx_->waitForExit();
        }
    }

    void RMSerialDriver::receiveData() 
    {
        // RCLCPP_INFO(get_logger(), "receiveData entered");  // 线程一进来就打印一次
        std::vector <uint8_t> header(1);
        std::vector <uint8_t> data;
        data.reserve(sizeof(ReceivePacket));
        
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());//cyy_edit
        while (rclcpp::ok()) 
        {
            try {
                // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "waiting serial..."); // 每秒提示一次
                serial_driver_->port()->receive(header);
                // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "header=%02X", header[0]);

                if (header[0] == 0xA5) 
                {
                    data.resize(sizeof(ReceivePacket) - 1);
                    serial_driver_->port()->receive(data);

                    data.insert(data.begin(), header[0]);
                    // 计算校验和（跳过 header，累加到最后两字节之前）并打印接收的校验字段，便于调试
                    
                        // uint32_t len = static_cast<uint32_t>(data.size());
                        // if (len <= 2) {
                        //     RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Received too few bytes for checksum: %u", len);
                        //     continue;
                        // }
                        // uint16_t sum = 0;
                        // for (uint32_t i = 1; i < len - 2; ++i) {
                        //     sum += data[i];
                        // }
                        // uint16_t received_checksum = (static_cast<uint16_t>(data[len - 2]) << 8) | data[len - 1];

                        // std::ostringstream oss;
                        // oss << "Checksum computed=0x" << std::hex << std::setw(4) << std::setfill('0') << (sum & 0xFFFF)
                        //     << " received=0x" << std::hex << std::setw(4) << std::setfill('0') << (received_checksum & 0xFFFF)
                        //     << " bytes:";
                        // oss << std::hex << std::setfill('0');
                        // for (size_t i = 0; i < data.size(); ++i) {
                        //     oss << ' ' << std::setw(2) << (static_cast<int>(data[i]) & 0xFF);
                        // }

                        // if (sum != received_checksum) {
                        //     RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "%s", oss.str().c_str());
                        //     continue;
                        // }
                    if(crc16::checksum(data.data(), static_cast<uint32_t>(data.size())) != 0){
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Checksum error");
                        continue;
                    }
                    ReceivePacket packet = fromVector(data);

                    // RCLCPP_INFO(get_logger(),"[RECV] pitch:%f,yaw:%f,roll:%f,reset:%d,color:%d",packet.pitch,packet.yaw,packet.roll,packet.reset_tracker,packet.detect_color);

                    // cyy_edit 
                    float yaw_chassis = packet.yaw_motor_angle * kPi / 180.0;
                    float pitch_chassis = packet.pitch_motor_angle * kPi / 180.0;
                    pitch_orin = packet.pitch;
                    yaw_orin = packet.yaw;

                    // 发布 odom -> gimbal_link 的旋转变换，使用从电控收到的 roll/pitch/yaw（角度制）
                    geometry_msgs::msg::TransformStamped t_gimbal;
                    timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
                    t_gimbal.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
                    t_gimbal.header.frame_id = "world"; //  无人机水平坐标系
                    t_gimbal.child_frame_id = "odom"; // 无人机固连坐标系
                    t_gimbal.transform.translation.x = 0.0;
                    t_gimbal.transform.translation.y = 0.0;
                    t_gimbal.transform.translation.z = 0.0;
                    tf2::Quaternion q_g;
                    // packet.roll/pitch/yaw 为角度，转换为弧度再设置为 RPY
                    double roll_rad = static_cast<double>(packet.roll) * kPi / 180.0;
                    double pitch_rad = static_cast<double>(packet.pitch) * kPi / 180.0 - pitch_chassis;
                    double yaw_rad = (static_cast<double>(packet.yaw) * kPi / 180.0 - yaw_chassis);
                    q_g.setRPY(roll_rad, pitch_rad, yaw_rad);
                    t_gimbal.transform.rotation = tf2::toMsg(q_g);
                    tf_broadcaster_->sendTransform(t_gimbal);

                    geometry_msgs::msg::TransformStamped t;
                    t.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
                    t.header.frame_id = "gimbal_link";
                    t.child_frame_id = "camera_link";
                    t.transform.translation.x = 0.11;
                    t.transform.translation.y = 0;
                    t.transform.translation.z = 0;
                    tf2::Quaternion q;
                    q.setRPY(0, pitch_chassis, yaw_chassis);
                    t.transform.rotation = tf2::toMsg(q);
                    tf_broadcaster_->sendTransform(t);
                }
                else
                {
                    // RCLCPP_WARN_THROTTLE(
                    //         get_logger(), *get_clock(), 20, "Invalid header received: %02X", header[0]);
                    continue;
                }

            } catch (const std::exception &ex) {
                RCLCPP_ERROR_THROTTLE(
                        get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
                reopenPort();
            }
        }
    }
    
    void RMSerialDriver::getTopMsg(const auto_aim_interfaces::msg::Top::SharedPtr msg){
        shoot_mode = msg->shoot_mode;
        top = msg->top_state;
    }
    void RMSerialDriver::getDistMsg(const auto_aim_interfaces::msg::Dist::SharedPtr msg)
    {
        double min_flag = 9999;
        double max_flag = 0;
        double sum=0.0;
        for(int i = 0;i<20;i++){
            sum+=msg->dist[i];
            if(msg->dist[i]<min_flag&&msg->dist[i]>0.01){
                min_flag = msg->dist[i];
            }
            if(msg->dist[i]>max_flag){
                max_flag = msg->dist[i];
            }
        }
        average_dist = sum/20;
        min_dist = min_flag;
        max_dist = max_flag;
    }
    void RMSerialDriver::sendData(const auto_aim_interfaces::msg::Target::SharedPtr msg) 
    {
        // 定义静态的id与uint8_t的映射关系表
        const static std::map <std::string, uint8_t> id_unit8_map{
                {"",        0},
                {"outpost", 0},
                {"1",       1},
                {"1",       1},
                {"2",       2},
                {"3",       3},
                {"4",       4},
                {"5",       5},
                {"guard",   6},
                {"base",    7}};

        try {
            // 构造发送包
            SendPacket packet;
            packet.tracking = msg->tracking;
            packet.id = id_unit8_map.at(msg->id);
            packet.armors_num = msg->armors_num;
		    // packet.pitch = msg->pitch*1000;
            // packet.yaw = (msg->yaw)*1000;

            //绝对目标 = 当前云台角 + 视觉增量
            float yaw_cmd = msg->yaw * 180 / kPi ;
            float pitch_cmd = msg->pitch * 180/kPi;

            //发送直接控制电机的数据
            packet.pitch = -pitch_cmd * 1000;
            packet.yaw = yaw_cmd * 1000;
            if(!msg->tracking){
                packet.shoot_mode = 0;
            }
            if(msg->position.x < average_dist){
                packet.shoot_mode = 1;
            }else{
                packet.shoot_mode = 0;
            }
            
            //double vyaw = msg->v_yaw;
            // RCLCPP_INFO(get_logger(),"[SEND] min_dist = %lf max_dist= %lf average_dist =- %lf",min_dist,max_dist,average_dist);
            // RCLCPP_INFO(get_logger(),"[SEND] pitch = %lf yaw= %lf shoot_mode = %d tracking = %d",yaw_cmd * 180.0 / kPi,pitch_cmd * 180.0 / kPi,packet.shoot_mode,msg->tracking);

            // 计算并添加CRC16校验码
            // crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
            //printf("%d",msg->tracking);
            // 将发送包转换为字节流
            std::vector <uint8_t> data = toVector(packet);

            // 计算并写入简单校验和（跳过 header，累加到最后两字节之前），高字节放在 len-2，低字节放在 len-1
       
            uint32_t len = static_cast<uint32_t>(data.size());
            uint16_t sum = 0;
            for (uint32_t i = 1; i < len - 2; ++i) {
                sum += data[i];
            }
            data[len - 2] = static_cast<uint8_t>((sum >> 8) & 0xFF);
            data[len - 1] = static_cast<uint8_t>(sum & 0xFF);
                

            // 将字节流发送到串口
            serial_driver_->port()->send(data);
            // 计算并发布延迟时间
            std_msgs::msg::Float64 latency;
            latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
            RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
            latency_pub_->publish(latency);

        } catch (const std::exception &ex) {
            // 发生异常时记录错误日志并重新打开串口
            RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
            reopenPort();
        }
    }
    
    void RMSerialDriver::getParams() 
    {
        using FlowControl = drivers::serial_driver::FlowControl;
        using Parity = drivers::serial_driver::Parity;
        using StopBits = drivers::serial_driver::StopBits;

        uint32_t baud_rate{};
        auto fc = FlowControl::NONE;
        auto pt = Parity::NONE;
        auto sb = StopBits::ONE;

        try {
            device_name_ = declare_parameter<std::string>("device_name", "");
        } catch (rclcpp::ParameterTypeException &ex) {
            RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
            throw ex;
        }

        try {
            baud_rate = declare_parameter<int>("baud_rate", 0);
        } catch (rclcpp::ParameterTypeException &ex) {
            RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
            throw ex;
        }

        try {
            const auto fc_string = declare_parameter<std::string>("flow_control", "");

            if (fc_string == "none") {
                fc = FlowControl::NONE;
            } else if (fc_string == "hardware") {
                fc = FlowControl::HARDWARE;
            } else if (fc_string == "software") {
                fc = FlowControl::SOFTWARE;
            } else {
                throw std::invalid_argument{
                        "The flow_control parameter must be one of: none, software, or hardware."};
            }
        } catch (rclcpp::ParameterTypeException &ex) {
            RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
            throw ex;
        }

        try {
            const auto pt_string = declare_parameter<std::string>("parity", "");

            if (pt_string == "none") {
                pt = Parity::NONE;
            } else if (pt_string == "odd") {
                pt = Parity::ODD;
            } else if (pt_string == "even") {
                pt = Parity::EVEN;
            } else {
                throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
            }
        } catch (rclcpp::ParameterTypeException &ex) {
            RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
            throw ex;
        }

        try {
            const auto sb_string = declare_parameter<std::string>("stop_bits", "");

            if (sb_string == "1" || sb_string == "1.0") {
                sb = StopBits::ONE;
            } else if (sb_string == "1.5") {
                sb = StopBits::ONE_POINT_FIVE;
            } else if (sb_string == "2" || sb_string == "2.0") {
                sb = StopBits::TWO;
            } else {
                throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
            }
        } catch (rclcpp::ParameterTypeException &ex) {
            RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
            throw ex;
        }

        device_config_ =
                std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);
    }

    void RMSerialDriver::reopenPort() {
        RCLCPP_WARN(get_logger(), "Attempting to reopen port");
        try { 
            if (serial_driver_->port()->is_open()) {
                serial_driver_->port()->close();
            }
            serial_driver_->port()->open();
            RCLCPP_INFO(get_logger(), "Successfully reopened port");
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
            if (rclcpp::ok()) {
                rclcpp::sleep_for(std::chrono::seconds(1));
                reopenPort();
            }
        }
    }

    void RMSerialDriver::setParam(const rclcpp::Parameter &param) {
        if (!detector_param_client_->service_is_ready()) {
            RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
            return;
        }

        if (
                !set_param_future_.valid() ||
                set_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            RCLCPP_INFO(get_logger(), "Setting detect_color to %ld...", param.as_int());
            set_param_future_ = detector_param_client_->set_parameters(
                    {param}, [this, param](const ResultFuturePtr &results) {
                        for (const auto &result: results.get()) {
                            if (!result.successful) {
                                RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
                                return;
                            }
                        }
                        RCLCPP_INFO(get_logger(), "Successfully set detect_color to %ld!", param.as_int());
                        initial_set_param_ = true;
                    });
        }
    }

    void RMSerialDriver::resetTracker() 
    {
        if (!reset_tracker_client_->service_is_ready()) {
            RCLCPP_WARN(get_logger(), "Service not ready, skipping tracker reset");
            return;
        }

        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
        reset_tracker_client_->async_send_request(request);
        RCLCPP_INFO(get_logger(), "Reset tracker!");
    }

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
