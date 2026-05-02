#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include <serial/serial.h>
#include <string>
#include <vector>
#include <sstream>

using namespace std;

class UARTNode : public rclcpp::Node
{
public:
    UARTNode() : Node("uart_node")
    {
        // 从参数获取串口配置，默认 /dev/ttyUSB1 (避免与雷达冲突)
        std::string port = declare_parameter("port", "/dev/ttyUSB1");
        int baudrate = declare_parameter("baudrate", 115200);
        
        ser_.setPort(port);
        ser_.setBaudrate(baudrate);
        serial::Timeout to = serial::Timeout::simpleTimeout(100);
        ser_.setTimeout(to);
        
        RCLCPP_INFO(this->get_logger(), "配置串口: %s %d", port.c_str(), baudrate);
        
        try {
            ser_.open();
            if (!ser_.isOpen()) {
                RCLCPP_ERROR(this->get_logger(), "串口打开失败!");
                throw std::runtime_error("Serial port open failed");
            }
            RCLCPP_INFO(this->get_logger(), "串口打开成功: /dev/ttyUSB0 115200");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "串口异常: %s", e.what());
            throw;
        }

        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom/raw", 10);  // 原始odom，给EKF融合
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&UARTNode::cmdVelCallback, this, std::placeholders::_1));
        
        // 订阅灭火控制指令
        extinguish_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/fire_bot/extinguish", 10, 
            std::bind(&UARTNode::extinguishCallback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(std::chrono::milliseconds(10),
            std::bind(&UARTNode::readSerial, this));
    }

private:
    serial::Serial ser_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr extinguish_sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    bool is_extinguishing_ = false;

    void readSerial()
    {
        if (!ser_.available()) return;
        
        string data = ser_.readline();

        // ===================== 回显打印 =====================
        RCLCPP_INFO(this->get_logger(), "【接收】%s", data.c_str());

        if (data.rfind("CARTO,", 0) != 0) return;

        vector<double> vals;
        stringstream ss(data);
        string token;
        
        getline(ss, token, ',');
        
        while (getline(ss, token, ',')) {
            try {
                vals.push_back(stod(token));
            } catch (...) {
                RCLCPP_WARN(this->get_logger(), "数据转换失败: %s", token.c_str());
                return;
            }
        }

        if (vals.size() < 12) return;

        double x    = vals[0];
        double y    = vals[1];
        double th   = vals[2];
        double vx   = vals[3];
        double vy   = vals[4];
        double w    = vals[5];
        double ax   = vals[6];
        double ay   = vals[7];
        double az   = vals[8];
        double wx   = vals[9];
        double wy   = vals[10];
        double wz   = vals[11];

        // ===================== 解析数据回显 =====================
        RCLCPP_INFO(this->get_logger(), 
            "解析 -> x:%.2f y:%.2f th:%.2f | vx:%.2f vy:%.2f w:%.2f",
            x, y, th, vx, vy, w);

        auto now = this->now();

        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = now;
        imu_msg.header.frame_id = "imu_link";
        imu_msg.angular_velocity.x = wx;
        imu_msg.angular_velocity.y = wy;
        imu_msg.angular_velocity.z = wz;
        imu_msg.linear_acceleration.x = ax;
        imu_msg.linear_acceleration.y = ay;
        imu_msg.linear_acceleration.z = az;



        //imu的协方差矩阵
        imu_msg.angular_velocity_covariance[0] = 0.01;
        imu_msg.angular_velocity_covariance[4] = 0.01;
        imu_msg.angular_velocity_covariance[8] = 0.01;

        imu_msg.linear_acceleration_covariance[0] = 0.01;
        imu_msg.linear_acceleration_covariance[4] = 0.01;
        imu_msg.linear_acceleration_covariance[8] = 0.01;

        tf2::Quaternion q;
        q.setRPY(0, 0, th);

        imu_msg.orientation.x = q.x();
        imu_msg.orientation.y = q.y();
        imu_msg.orientation.z = q.z();
        imu_msg.orientation.w = q.w();

        imu_msg.orientation_covariance[0] = 0.01;
        imu_msg.orientation_covariance[4] = 0.01;
        imu_msg.orientation_covariance[8] = 0.01;

        imu_pub_->publish(imu_msg);   

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_footprint";
        odom_msg.pose.pose.position.x = x;
        odom_msg.pose.pose.position.y = y;

 
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();

        odom_msg.twist.twist.linear.x = vx;
        odom_msg.twist.twist.linear.y = vy;
        odom_msg.twist.twist.angular.z = w;
        odom_pub_->publish(odom_msg);

        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = now;
        tf.header.frame_id = "odom";
        tf.child_frame_id = "base_footprint";
        tf.transform.translation.x = x;
        tf.transform.translation.y = y;
        tf.transform.rotation.x = q.x();
        tf.transform.rotation.y = q.y();
        tf.transform.rotation.z = q.z();
        tf.transform.rotation.w = q.w();
        tf_broadcaster_->sendTransform(tf);
    }

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        uint8_t buf[15];
        buf[0] = 0xAA;
        buf[1] = 0x55;
        
        float vx = msg->linear.x;
        float vy = msg->linear.y;
        float wz = msg->angular.z;
        
        memcpy(&buf[2], &vx, 4);
        memcpy(&buf[6], &vy, 4);
        memcpy(&buf[10], &wz, 4);
        
        uint8_t checksum = 0;
        for (int i = 0; i < 14; i++) checksum += buf[i];
        buf[14] = checksum;
        
        ser_.write(buf, 15);

        // ===================== 下发指令回显 =====================
        RCLCPP_INFO(this->get_logger(), "【下发】vx:%.2f vy:%.2f wz:%.2f", vx, vy, wz);
    }
    
    void extinguishCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        is_extinguishing_ = msg->data;
        
        // 发送灭火控制指令到STM32
        uint8_t buf[6];
        buf[0] = 0xBB;  // 帧头1
        buf[1] = 0x66;  // 帧头2
        buf[2] = 0x01;  // 命令类型：灭火控制
        buf[3] = is_extinguishing_ ? 0x01 : 0x00;  // 0x01=开始灭火, 0x00=停止
        buf[4] = 0x00;  // 保留
        
        uint8_t checksum = 0;
        for (int i = 0; i < 5; i++) checksum += buf[i];
        buf[5] = checksum;
        
        ser_.write(buf, 6);
        
        RCLCPP_INFO(this->get_logger(), "【灭火控制】%s", 
                    is_extinguishing_ ? "开始灭火" : "停止灭火");
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UARTNode>());
    rclcpp::shutdown();
    return 0;
}
