#ifndef FIRE_BOT_STATE_MACHINE_H
#define FIRE_BOT_STATE_MACHINE_H

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "fire_bot/fire_detection_types.h"

namespace fire_bot {

// 前向声明
class FireBotController;

// 状态机类
class FireBotStateMachine {
public:
    FireBotStateMachine(rclcpp::Node::SharedPtr node, 
                        std::shared_ptr<FireBotController> controller);
    
    // 状态转换
    void transitionTo(FireBotState new_state);
    FireBotState getCurrentState() const { return current_state_; }
    
    // 状态处理
    void update();
    
    // 事件处理
    void onFireDetected(const FireTarget& target);
    void onFireLost();
    void onGoalReached();
    void onObstacleDetected();
    void onEmergency();
    
private:
    // 各状态处理函数
    void handleIdle();
    void handleSearching();
    void handleApproaching();
    void handleAiming();
    void handleExtinguishing();
    void handleReturning();
    void handleEmergency();
    
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<FireBotController> controller_;
    FireBotState current_state_;
    FireBotState previous_state_;
    
    // 状态相关数据
    rclcpp::Time state_entry_time_;
    FireTarget current_target_;
    bool has_target_;
    int fire_lost_count_;
    
    // 参数
    double approach_distance_;      // 接近火焰的目标距离
    double extinguish_distance_;    // 灭火距离
    double search_timeout_;         // 搜索超时时间
    int max_fire_lost_count_;       // 火焰丢失最大计数
};

// 主控制器类
class FireBotController : public rclcpp::Node {
public:
    FireBotController();
    
    // 动作接口
    void moveToGoal(const geometry_msgs::msg::Pose& goal);
    void stop();
    void startExtinguishing();
    void stopExtinguishing();
    void returnToBase();
    
    // 查询接口
    bool isGoalReached() const;
    double getDistanceToFire() const;
    geometry_msgs::msg::Pose getCurrentPose() const;
    geometry_msgs::msg::PoseStamped getCurrentGoal() const { return current_goal_; }
    
    // 速度发布接口（供状态机使用）
    void publishCmdVel(const geometry_msgs::msg::Twist& cmd);
    
    // 状态机友元
    friend class FireBotStateMachine;

private:
    // 回调函数
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void fireTargetCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void fireDistanceCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void detectedObstaclesCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void triggerCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void timerCallback();
    
    // 发布当前状态
    void publishState();
    void publishVisualization();
    
    // 状态机
    std::unique_ptr<FireBotStateMachine> state_machine_;
    
    // ROS接口
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr state_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr extinguish_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr trigger_plan_pub_;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr fire_target_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr fire_distance_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacles_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr trigger_sub_;
    
    rclcpp::TimerBase::SharedPtr timer_;
    
    // TF
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // 数据
    nav_msgs::msg::Odometry current_odom_;
    geometry_msgs::msg::PointStamped current_fire_target_;  // 相机坐标系
    geometry_msgs::msg::Point current_fire_target_map_;      // map坐标系下的火焰位置
    float current_fire_distance_;
    bool has_fire_target_;
    bool has_fire_target_map_;
    bool is_extinguishing_;
    geometry_msgs::msg::Pose home_pose_;
    bool has_home_pose_;
    geometry_msgs::msg::PoseStamped current_goal_;  // 当前导航目标点
    bool has_current_goal_;                          // 是否有当前目标
    rclcpp::Time last_fire_detection_time_;          // 最后一次检测到火焰的时间
    double fire_lost_timeout_;                       // 火焰丢失超时时间(秒)
    
    // 参数
    double goal_tolerance_;
    double linear_speed_;
    double angular_speed_;
    std::string camera_frame_;
    std::string depth_frame_;
    std::string map_frame_;
};

} // namespace fire_bot

#endif // FIRE_BOT_STATE_MACHINE_H
