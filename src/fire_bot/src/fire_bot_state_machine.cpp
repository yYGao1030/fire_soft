/**
 * @file fire_bot_state_machine.cpp
 * @brief 灭火车状态机实现
 */

#include "fire_bot/fire_bot_state_machine.h"
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>

namespace fire_bot {

// FireBotStateMachine 实现
FireBotStateMachine::FireBotStateMachine(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<FireBotController> controller)
    : node_(node)
    , controller_(controller)
    , current_state_(FireBotState::IDLE)
    , previous_state_(FireBotState::IDLE)
    , has_target_(false)
    , fire_lost_count_(0)
{
    // 加载参数
    approach_distance_ = node_->declare_parameter("approach_distance", 1.5);  // 接近距离1.5米
    extinguish_distance_ = node_->declare_parameter("extinguish_distance", 0.8);  // 灭火距离0.8米
    search_timeout_ = node_->declare_parameter("search_timeout", 30.0);  // 搜索超时30秒
    max_fire_lost_count_ = node_->declare_parameter("max_fire_lost_count", 10);  // 最大丢失计数
    
    state_entry_time_ = node_->now();
    
    RCLCPP_INFO(node_->get_logger(), "状态机初始化完成");
    RCLCPP_INFO(node_->get_logger(), "接近距离: %.2fm, 灭火距离: %.2fm",
                approach_distance_, extinguish_distance_);
}

void FireBotStateMachine::transitionTo(FireBotState new_state)
{
    if (new_state != current_state_) {
        previous_state_ = current_state_;
        current_state_ = new_state;
        state_entry_time_ = node_->now();
        
        RCLCPP_INFO(node_->get_logger(), "状态转换: %s -> %s",
                    stateToString(previous_state_).c_str(),
                    stateToString(current_state_).c_str());
        
        // 状态进入时的初始化
        switch (new_state) {
            case FireBotState::IDLE:
                controller_->stop();
                controller_->stopExtinguishing();
                break;
            case FireBotState::SEARCHING:
                fire_lost_count_ = 0;
                has_target_ = false;
                break;
            case FireBotState::APPROACHING:
                if (has_target_) {
                    // 计算火焰前方 approach_distance_ 的位置作为导航目标
                    geometry_msgs::msg::Pose target_pose;
                    geometry_msgs::msg::Pose current_pose = controller_->getCurrentPose();
                    
                    // current_target_.world_x/y 已在 fireTargetCallback() 中转换为 map 坐标系
                    double fire_x = current_target_.world_x;
                    double fire_y = current_target_.world_y;
                    
                    // 计算从机器人到火焰的向量
                    double dx = fire_x - current_pose.position.x;
                    double dy = fire_y - current_pose.position.y;
                    double dist_to_fire = std::sqrt(dx*dx + dy*dy);
                    
                    if (dist_to_fire > approach_distance_) {
                        // 设置目标点为火焰前方 approach_distance_ 处
                        double scale = (dist_to_fire - approach_distance_) / dist_to_fire;
                        target_pose.position.x = current_pose.position.x + dx * scale;
                        target_pose.position.y = current_pose.position.y + dy * scale;
                    } else {
                        // 已经很近了，设置目标点为当前位置附近（用于瞄准）
                        target_pose.position.x = current_pose.position.x;
                        target_pose.position.y = current_pose.position.y;
                    }
                    
                    // 设置朝向火焰
                    double yaw_to_fire = std::atan2(
                        fire_y - target_pose.position.y, 
                        fire_x - target_pose.position.x);
                    tf2::Quaternion q;
                    q.setRPY(0, 0, yaw_to_fire);
                    target_pose.orientation.x = q.x();
                    target_pose.orientation.y = q.y();
                    target_pose.orientation.z = q.z();
                    target_pose.orientation.w = q.w();
                    
                    controller_->moveToGoal(target_pose);
                }
                break;
            case FireBotState::AIMING:
                controller_->stop();
                break;
            case FireBotState::EXTINGUISHING:
                controller_->startExtinguishing();
                break;
            case FireBotState::RETURNING:
                controller_->stopExtinguishing();
                controller_->returnToBase();
                break;
            case FireBotState::EMERGENCY:
                controller_->stop();
                controller_->stopExtinguishing();
                break;
        }
    }
}

void FireBotStateMachine::update()
{
    switch (current_state_) {
        case FireBotState::IDLE:
            handleIdle();
            break;
        case FireBotState::SEARCHING:
            handleSearching();
            break;
        case FireBotState::APPROACHING:
            handleApproaching();
            break;
        case FireBotState::AIMING:
            handleAiming();
            break;
        case FireBotState::EXTINGUISHING:
            handleExtinguishing();
            break;
        case FireBotState::RETURNING:
            handleReturning();
            break;
        case FireBotState::EMERGENCY:
            handleEmergency();
            break;
    }
}

void FireBotStateMachine::onFireDetected(const FireTarget& target)
{
    current_target_ = target;
    has_target_ = true;
    fire_lost_count_ = 0;
    
    // 根据当前状态决定如何响应
    switch (current_state_) {
        case FireBotState::IDLE:
            // 从空闲状态开始搜索
            transitionTo(FireBotState::SEARCHING);
            break;
        case FireBotState::SEARCHING:
            // 搜索中检测到火焰，开始接近
            transitionTo(FireBotState::APPROACHING);
            break;
        case FireBotState::APPROACHING:
            // 接近中持续更新目标
            if (target.distance < extinguish_distance_) {
                transitionTo(FireBotState::AIMING);
            }
            break;
        case FireBotState::AIMING:
            // 瞄准中，如果距离合适开始灭火
            if (target.distance < extinguish_distance_) {
                transitionTo(FireBotState::EXTINGUISHING);
            }
            break;
        case FireBotState::EXTINGUISHING:
            // 灭火中持续跟踪
            if (target.distance > approach_distance_) {
                // 火焰移动太远，重新接近
                transitionTo(FireBotState::APPROACHING);
            }
            break;
        default:
            break;
    }
}

void FireBotStateMachine::onFireLost()
{
    fire_lost_count_++;
    
    if (fire_lost_count_ > max_fire_lost_count_) {
        has_target_ = false;
        
        switch (current_state_) {
            case FireBotState::APPROACHING:
            case FireBotState::AIMING:
                // 丢失目标，返回搜索
                transitionTo(FireBotState::SEARCHING);
                break;
            case FireBotState::EXTINGUISHING:
                // 灭火中丢失，可能已扑灭，返回
                transitionTo(FireBotState::RETURNING);
                break;
            default:
                break;
        }
    }
}

void FireBotStateMachine::onGoalReached()
{
    switch (current_state_) {
        case FireBotState::APPROACHING:
            if (has_target_ && current_target_.distance < extinguish_distance_) {
                transitionTo(FireBotState::AIMING);
            }
            break;
        case FireBotState::RETURNING:
            transitionTo(FireBotState::IDLE);
            break;
        default:
            break;
    }
}

void FireBotStateMachine::onObstacleDetected()
{
    // 障碍物处理，可能需要重新规划路径
    if (current_state_ == FireBotState::APPROACHING) {
        // 重新触发规划 - 使用当前火焰目标位置而非当前位置
        if (has_target_) {
            // 重新计算并发布目标点
            geometry_msgs::msg::Pose target_pose;
            geometry_msgs::msg::Pose current_pose = controller_->getCurrentPose();
            
            // 使用 current_target_ 中的位置信息
            double fire_x = current_target_.world_x;
            double fire_y = current_target_.world_y;
            
            // 计算从机器人到火焰的向量
            double dx = fire_x - current_pose.position.x;
            double dy = fire_y - current_pose.position.y;
            double dist_to_fire = std::sqrt(dx*dx + dy*dy);
            
            if (dist_to_fire > controller_->goal_tolerance_) {
                // 设置目标点为火焰前方 approach_distance_ 处
                double approach_distance = 1.5;  // 可以从参数获取
                double scale = (dist_to_fire - approach_distance) / dist_to_fire;
                target_pose.position.x = current_pose.position.x + dx * scale;
                target_pose.position.y = current_pose.position.y + dy * scale;
            } else {
                target_pose.position.x = fire_x;
                target_pose.position.y = fire_y;
            }
            
            // 设置朝向火焰
            double yaw_to_fire = std::atan2(fire_y - target_pose.position.y, 
                                             fire_x - target_pose.position.x);
            tf2::Quaternion q;
            q.setRPY(0, 0, yaw_to_fire);
            target_pose.orientation.x = q.x();
            target_pose.orientation.y = q.y();
            target_pose.orientation.z = q.z();
            target_pose.orientation.w = q.w();
            
            controller_->moveToGoal(target_pose);
            RCLCPP_INFO(controller_->get_logger(), "障碍物检测：重新规划路径到火焰");
        }
    }
}

void FireBotStateMachine::onEmergency()
{
    transitionTo(FireBotState::EMERGENCY);
}

// 各状态处理函数
void FireBotStateMachine::handleIdle()
{
    // 空闲状态等待指令
    // 可以通过外部触发开始搜索
}

void FireBotStateMachine::handleSearching()
{
    // 搜索状态：旋转寻找火焰
    auto elapsed = (node_->now() - state_entry_time_).seconds();
    
    if (elapsed > search_timeout_) {
        RCLCPP_WARN(node_->get_logger(), "搜索超时，返回空闲状态");
        transitionTo(FireBotState::IDLE);
        return;
    }
    
    // 发布旋转命令搜索火焰
    geometry_msgs::msg::Twist cmd_vel;
    cmd_vel.angular.z = 0.5;  // 旋转搜索
    controller_->publishCmdVel(cmd_vel);
}

void FireBotStateMachine::handleApproaching()
{
    if (!has_target_) {
        transitionTo(FireBotState::SEARCHING);
        return;
    }
    
    // 检查是否到达目标距离
    double distance = controller_->getDistanceToFire();
    
    if (distance < extinguish_distance_) {
        transitionTo(FireBotState::AIMING);
    } else if (controller_->isGoalReached()) {
        // 导航目标到达但距离还不够近，需要更精确的定位
        // 可能需要视觉伺服
    }
}

void FireBotStateMachine::handleAiming()
{
    if (!has_target_) {
        transitionTo(FireBotState::SEARCHING);
        return;
    }
    
    // 瞄准火焰中心
    double distance = controller_->getDistanceToFire();
    
    if (distance < extinguish_distance_) {
        // 瞄准完成，开始灭火
        transitionTo(FireBotState::EXTINGUISHING);
    } else if (distance > approach_distance_) {
        // 距离变远，重新接近
        transitionTo(FireBotState::APPROACHING);
    }
}

void FireBotStateMachine::handleExtinguishing()
{
    if (!has_target_) {
        // 火焰丢失，可能已扑灭
        RCLCPP_INFO(node_->get_logger(), "火焰消失，假设已扑灭");
        transitionTo(FireBotState::RETURNING);
        return;
    }
    
    // 检查灭火持续时间
    double distance = controller_->getDistanceToFire();
    
    // 如果火焰还很近，继续灭火
    if (distance > approach_distance_) {
        // 火焰移动了，重新接近
        transitionTo(FireBotState::APPROACHING);
    }
}

void FireBotStateMachine::handleReturning()
{
    if (controller_->isGoalReached()) {
        RCLCPP_INFO(node_->get_logger(), "已返回起点");
        transitionTo(FireBotState::IDLE);
    }
}

void FireBotStateMachine::handleEmergency()
{
    // 紧急状态，等待人工干预
    controller_->stop();
    controller_->stopExtinguishing();
}

// FireBotController 实现
FireBotController::FireBotController()
    : Node("fire_bot_controller")
    , current_fire_distance_(0.0)
    , has_fire_target_(false)
    , is_extinguishing_(false)
    , has_home_pose_(false)
    , has_current_goal_(false)
    , has_fire_target_map_(false)
    , goal_tolerance_(0.1)
    , linear_speed_(0.3)
    , angular_speed_(0.5)
    , camera_frame_("camera_link")
    , map_frame_("map")
{
    // 声明参数
    goal_tolerance_ = declare_parameter("goal_tolerance", 0.1);
    linear_speed_ = declare_parameter("linear_speed", 0.3);
    angular_speed_ = declare_parameter("angular_speed", 0.5);
    camera_frame_ = declare_parameter("camera_frame", "camera_color_optical_frame");
    depth_frame_ = declare_parameter("depth_frame", "camera_depth_optical_frame");
    map_frame_ = declare_parameter("map_frame", "map");
    fire_lost_timeout_ = declare_parameter("fire_lost_timeout", 3.0);  // 3秒未检测到火焰认为丢失
    
    // 初始化火焰检测时间戳
    last_fire_detection_time_ = now();
    
    // 创建发布者
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
    state_pub_ = create_publisher<std_msgs::msg::Int32>("/fire_bot/state", 10);
    extinguish_pub_ = create_publisher<std_msgs::msg::Bool>("/fire_bot/extinguish", 10);
    viz_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/fire_bot/visualization", 10);
    trigger_plan_pub_ = create_publisher<std_msgs::msg::Bool>("/trigger_plan", 10);
    
    // 创建订阅者
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, 
        std::bind(&FireBotController::odomCallback, this, std::placeholders::_1));
    fire_target_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/fire_detection/fire_position", 10,
        std::bind(&FireBotController::fireTargetCallback, this, std::placeholders::_1));
    fire_distance_sub_ = create_subscription<std_msgs::msg::Float32>(
        "/fire_detection/distance", 10,
        std::bind(&FireBotController::fireDistanceCallback, this, std::placeholders::_1));
    obstacles_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/detected_obstacles", 10,
        std::bind(&FireBotController::detectedObstaclesCallback, this, std::placeholders::_1));
    trigger_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/fire_bot/trigger", 10,
        std::bind(&FireBotController::triggerCallback, this, std::placeholders::_1));
    
    // 初始化TF
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    // 创建状态机
    state_machine_ = std::make_unique<FireBotStateMachine>(
        std::static_pointer_cast<rclcpp::Node>(shared_from_this()),
        std::shared_ptr<FireBotController>(this, [](FireBotController*){}));
    
    // 创建定时器
    timer_ = create_wall_timer(std::chrono::milliseconds(100),
        std::bind(&FireBotController::timerCallback, this));
    
    RCLCPP_INFO(get_logger(), "========================================");
    RCLCPP_INFO(get_logger(), "灭火车控制器已启动");
    RCLCPP_INFO(get_logger(), "========================================");
}

void FireBotController::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    current_odom_ = *msg;
    
    // 记录起点作为返航点
    if (!has_home_pose_) {
        home_pose_ = msg->pose.pose;
        has_home_pose_ = true;
        RCLCPP_INFO(get_logger(), "设置返航点: (%.2f, %.2f)", home_pose_.position.x, home_pose_.position.y);
    }
}

void FireBotController::fireTargetCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
    current_fire_target_ = *msg;
    has_fire_target_ = true;
    last_fire_detection_time_ = now();  // 更新火焰检测时间戳
    
    // 将相机坐标系下的火焰位置转换到 map 坐标系
    try {
        geometry_msgs::msg::PoseStamped camera_pose, map_pose;
        camera_pose.header = msg->header;
        camera_pose.pose.position = msg->point;
        camera_pose.pose.orientation.w = 1.0;
        
        tf_buffer_->transform(camera_pose, map_pose, map_frame_);
        current_fire_target_map_ = map_pose.pose.position;
        has_fire_target_map_ = true;
        
        RCLCPP_INFO(get_logger(), "火焰位置转换: camera(%.2f,%.2f,%.2f) -> map(%.2f,%.2f,%.2f)",
                    msg->point.x, msg->point.y, msg->point.z,
                    current_fire_target_map_.x, current_fire_target_map_.y, current_fire_target_map_.z);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(get_logger(), "TF转换失败: %s", ex.what());
        has_fire_target_map_ = false;
    }
    
    // 转换为FireTarget并通知状态机（使用map坐标系）
    FireTarget target;
    if (has_fire_target_map_) {
        target.world_x = current_fire_target_map_.x;
        target.world_y = current_fire_target_map_.y;
        target.world_z = current_fire_target_map_.z;
    } else {
        // TF转换失败，使用原始数据（假设已是map坐标系）
        target.world_x = msg->point.x;
        target.world_y = msg->point.y;
        target.world_z = msg->point.z;
    }
    target.distance = current_fire_distance_;
    target.confidence = 0.9;
    target.is_valid = true;
    
    state_machine_->onFireDetected(target);
}

void FireBotController::fireDistanceCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
    current_fire_distance_ = msg->data;
}

void FireBotController::detectedObstaclesCallback(const sensor_msgs::msg::PointCloud2::SharedPtr /*msg*/)
{
    // 障碍物检测回调，可以触发重新规划
    if (state_machine_->getCurrentState() == FireBotState::APPROACHING) {
        state_machine_->onObstacleDetected();
    }
}

void FireBotController::triggerCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    if (msg->data) {
        RCLCPP_INFO(get_logger(), "收到触发信号，开始搜索火焰");
        state_machine_->transitionTo(FireBotState::SEARCHING);
    } else {
        RCLCPP_INFO(get_logger(), "收到停止信号");
        state_machine_->transitionTo(FireBotState::IDLE);
    }
}

void FireBotController::timerCallback()
{
    // 检查火焰丢失超时
    FireBotState current_state = state_machine_->getCurrentState();
    if (current_state == FireBotState::APPROACHING ||
        current_state == FireBotState::AIMING ||
        current_state == FireBotState::EXTINGUISHING) {
        double time_since_last_detection = (now() - last_fire_detection_time_).seconds();
        if (time_since_last_detection > fire_lost_timeout_) {
            RCLCPP_WARN(get_logger(), "火焰丢失超时 (%.1f秒)，触发 onFireLost()", time_since_last_detection);
            state_machine_->onFireLost();
            last_fire_detection_time_ = now();  // 重置时间戳，避免重复触发
        }
    }
    
    // 更新状态机
    state_machine_->update();
    
    // 发布当前状态
    publishState();
    publishVisualization();
}

void FireBotController::publishState()
{
    std_msgs::msg::Int32 state_msg;
    state_msg.data = static_cast<int>(state_machine_->getCurrentState());
    state_pub_->publish(state_msg);
}

void FireBotController::publishVisualization()
{
    visualization_msgs::msg::MarkerArray markers;
    
    // 创建状态文本标记
    visualization_msgs::msg::Marker state_marker;
    state_marker.header.frame_id = "base_link";
    state_marker.header.stamp = now();
    state_marker.ns = "state";
    state_marker.id = 0;
    state_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    state_marker.action = visualization_msgs::msg::Marker::ADD;
    state_marker.pose.position.x = 0;
    state_marker.pose.position.y = 0;
    state_marker.pose.position.z = 1.0;
    state_marker.scale.z = 0.2;
    state_marker.color.r = 1.0;
    state_marker.color.g = 1.0;
    state_marker.color.b = 1.0;
    state_marker.color.a = 1.0;
    state_marker.text = "State: " + stateToString(state_machine_->getCurrentState());
    
    markers.markers.push_back(state_marker);
    viz_pub_->publish(markers);
}

void FireBotController::moveToGoal(const geometry_msgs::msg::Pose& goal)
{
    geometry_msgs::msg::PoseStamped goal_msg;
    goal_msg.header.frame_id = map_frame_;
    goal_msg.header.stamp = now();
    goal_msg.pose = goal;
    
    // 保存当前目标点，供 isGoalReached() 使用
    current_goal_ = goal_msg;
    has_current_goal_ = true;
    
    goal_pub_->publish(goal_msg);
    
    // 触发规划
    std_msgs::msg::Bool trigger;
    trigger.data = true;
    trigger_plan_pub_->publish(trigger);
    
    RCLCPP_INFO(get_logger(), "发布导航目标: (%.2f, %.2f)", goal_msg.pose.position.x, goal_msg.pose.position.y);
}

void FireBotController::publishCmdVel(const geometry_msgs::msg::Twist& cmd)
{
    cmd_vel_pub_->publish(cmd);
}

void FireBotController::stop()
{
    geometry_msgs::msg::Twist cmd_vel;
    cmd_vel.linear.x = 0;
    cmd_vel.angular.z = 0;
    cmd_vel_pub_->publish(cmd_vel);
}

void FireBotController::startExtinguishing()
{
    if (!is_extinguishing_) {
        std_msgs::msg::Bool msg;
        msg.data = true;
        extinguish_pub_->publish(msg);
        is_extinguishing_ = true;
        RCLCPP_INFO(get_logger(), "开始灭火");
    }
}

void FireBotController::stopExtinguishing()
{
    if (is_extinguishing_) {
        std_msgs::msg::Bool msg;
        msg.data = false;
        extinguish_pub_->publish(msg);
        is_extinguishing_ = false;
        RCLCPP_INFO(get_logger(), "停止灭火");
    }
}

void FireBotController::returnToBase()
{
    if (has_home_pose_) {
        moveToGoal(home_pose_);
        RCLCPP_INFO(get_logger(), "开始返航");
    } else {
        RCLCPP_WARN(get_logger(), "没有设置返航点");
    }
}

bool FireBotController::isGoalReached() const
{
    // 检查是否到达当前目标点（如果不是返航，则检查 current_goal_）
    if (has_current_goal_) {
        double dx = current_odom_.pose.pose.position.x - current_goal_.pose.position.x;
        double dy = current_odom_.pose.pose.position.y - current_goal_.pose.position.y;
        double dist = std::sqrt(dx*dx + dy*dy);
        return dist < goal_tolerance_;
    }
    // 如果没有当前目标点，检查是否到达返航点（兼容 RETURNING 状态）
    if (has_home_pose_) {
        double dx = current_odom_.pose.pose.position.x - home_pose_.position.x;
        double dy = current_odom_.pose.pose.position.y - home_pose_.position.y;
        double dist = std::sqrt(dx*dx + dy*dy);
        return dist < goal_tolerance_;
    }
    return false;
}

double FireBotController::getDistanceToFire() const
{
    return current_fire_distance_;
}

geometry_msgs::msg::Pose FireBotController::getCurrentPose() const
{
    return current_odom_.pose.pose;
}

} // namespace fire_bot

// 主函数
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<fire_bot::FireBotController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
