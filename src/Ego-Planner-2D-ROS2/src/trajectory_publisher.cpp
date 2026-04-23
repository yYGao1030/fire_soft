/*
 * @Function: Ego Planner + RViz Interactive Input (Global Path + Obstacles)
 * @Create by: juchunyu@qq.com
 * @Date: 2025-11-01 18:58:01
 */
#include "trajectory_obstacles_publisher.h"
#include <tf2/utils.h>
#include "geometry_msgs/msg/quaternion.hpp"  // 确保包含四元数消息类型

TrajectoryAndObstaclesPublisher::TrajectoryAndObstaclesPublisher()
    : Node("ego_planner_interactive_node"),
      has_valid_global_path_(false),
      has_obstacles_(false),
      should_plan_(false),
      needs_replan_(false),
      has_goal_(false)
{
    // 声明并加载参数
    this->declare_parameter("max_vel", 0.5);
    this->declare_parameter("max_acc", 1.0);
    this->declare_parameter("robot_radius", 0.3);
    this->declare_parameter("lookahead_distance", 0.5);
    this->declare_parameter("enable_tracking", true);

    max_vel_ = this->get_parameter("max_vel").as_double();
    max_acc_ = this->get_parameter("max_acc").as_double();
    robot_radius_ = this->get_parameter("robot_radius").as_double();
    lookahead_distance_ = this->get_parameter("lookahead_distance").as_double();
    enable_tracking_ = this->get_parameter("enable_tracking").as_bool();

    RCLCPP_INFO(this->get_logger(), "参数加载: max_vel=%.2f, max_acc=%.2f, robot_radius=%.2f",
                max_vel_, max_acc_, robot_radius_);
    RCLCPP_INFO(this->get_logger(), "轨迹跟踪: lookahead=%.2f, enable=%s",
                lookahead_distance_, enable_tracking_ ? "true" : "false");
    // 1. 创建发布者（可视化用）
    global_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("visual_global_path", 10);
    // a_star_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("visual_astar_path", 10);
    a_star_path_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("trajectories", 10);
    local_traj_pub_ = this->create_publisher<nav_msgs::msg::Path>("visual_local_trajectory", 10);
    obs_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("visual_obstacles", 10);
    obs_local_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("visual_local_obstacles", 10);

    // 速度控制发布者 - 发布给小车
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // 2. 创建订阅者（接收RViz下发的数据）
    // 全局路径输入方式1：直接发布Path消息
    // rviz_global_path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    //     "/rviz_input_global_path",
    //     10,
    //     std::bind(&TrajectoryAndObstaclesPublisher::rviz_global_path_callback, this, std::placeholders::_1)
    // );

    goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::goal_pose_callback, this, std::placeholders::_1)
    );

    // 订阅里程计数据 - 实时更新当前位姿
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::odom_callback, this, std::placeholders::_1)
    );

    // 订阅动态障碍物检测（来自视觉/红外火焰检测节点）
    detected_obstacles_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/detected_obstacles",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::detected_obstacles_callback, this, std::placeholders::_1)
    );

    // 订阅激光雷达数据 - 实时检测环境障碍物
    laser_scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::laser_scan_callback, this, std::placeholders::_1)
    );

    // // 障碍物输入方式1：发布PointCloud2消息
    // rviz_obstacles_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    //     "/rviz_input_obstacles",
    //     10,
    //     std::bind(&TrajectoryAndObstaclesPublisher::rviz_obstacles_callback, this, std::placeholders::_1)
    // );

    // 路径添加：使用Publish Point工具逐个添加
    rviz_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::rviz_point_callback, this, std::placeholders::_1)
    );

    // 障碍物输入方式3：使用2D Pose Estimate工具添加
    pose_estimate_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::pose_estimate_callback, this, std::placeholders::_1)
    );

    // 3. 触发规划的话题
    trigger_plan_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/trigger_plan",
        10,
        std::bind(&TrajectoryAndObstaclesPublisher::trigger_plan_callback, this, std::placeholders::_1)
    );

    // 4. 初始化Ego Planner基础配置
    init_ego_planner_base();

    // 5. 定时器：5Hz触发规划与发布
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
        std::bind(&TrajectoryAndObstaclesPublisher::publish_and_plan, this)
    );

    RCLCPP_INFO(this->get_logger(), "========================================");
    RCLCPP_INFO(this->get_logger(), "Ego Planner 2D - 消防灭火自主导航系统");
    RCLCPP_INFO(this->get_logger(), "========================================");
    RCLCPP_INFO(this->get_logger(), "=== 实时数据订阅 ===");
    RCLCPP_INFO(this->get_logger(), "- /odom                 : 机器人实时位姿");
    RCLCPP_INFO(this->get_logger(), "- /scan                 : 激光雷达障碍物检测");
    RCLCPP_INFO(this->get_logger(), "- /detected_obstacles   : 视觉/红外火焰检测");
    RCLCPP_INFO(this->get_logger(), "");
    RCLCPP_INFO(this->get_logger(), "=== 使用步骤 ===");
    RCLCPP_INFO(this->get_logger(), "1. 设置起点：使用2D Pose Estimate工具点击地图");
    RCLCPP_INFO(this->get_logger(), "2. 设置终点：使用2D Nav Goal工具点击地图（火源位置）");
    RCLCPP_INFO(this->get_logger(), "3. 手动添加障碍物：使用Publish Point工具点击地图");
    RCLCPP_INFO(this->get_logger(), "4. 触发规划：ros2 topic pub /trigger_plan std_msgs/Bool \"{data: true}\"");
    RCLCPP_INFO(this->get_logger(), "5. 停止规划：ros2 topic pub /trigger_plan std_msgs/Bool \"{data: false}\"");
    RCLCPP_INFO(this->get_logger(), "");
    RCLCPP_INFO(this->get_logger(), "=== RViz2显示话题 ===");
    RCLCPP_INFO(this->get_logger(), "- /visual_global_path    : 全局路径");
    RCLCPP_INFO(this->get_logger(), "- /visual_local_trajectory : 局部规划轨迹");
    RCLCPP_INFO(this->get_logger(), "- /visual_obstacles      : 障碍物");
    RCLCPP_INFO(this->get_logger(), "- /visual_local_obstacles : 膨胀后障碍物");
    RCLCPP_INFO(this->get_logger(), "- /trajectories          : A*搜索路径");
    RCLCPP_INFO(this->get_logger(), "- /cmd_vel               : 速度控制输出");
    RCLCPP_INFO(this->get_logger(), "========================================");
}

// 初始化Ego Planner基础参数
void TrajectoryAndObstaclesPublisher::init_ego_planner_base()
{
    ego_planner_ = std::make_shared<PlannerInterface>();
    ego_planner_->initParam(max_vel_, max_acc_, max_jerk_);
    ego_planner_->initEsdfMap(
        map_x_size_, map_y_size_, map_z_size_,
        map_resolution_, map_origin_, map_inflate_value_
    );
}

// 统一添加障碍物函数
void TrajectoryAndObstaclesPublisher::add_obstacle_at_position(double x, double y)
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    ObstacleInfo obs;
    obs.x = x;
    obs.y = y;
    obs.z = 0.0;
    
    obstacles_.push_back(obs);
    has_obstacles_ = true;
    
    // 如果有障碍物更新且正在规划中，则标记需要重新规划
    if (should_plan_) {
        needs_replan_ = true;
        RCLCPP_INFO(this->get_logger(), "障碍物更新，已标记需要重新规划");
    }
    
    RCLCPP_INFO(this->get_logger(), "添加障碍物: (%.2f, %.2f), 总障碍物数量: %zu", 
                x, y, obstacles_.size());
}

// 里程计回调函数 - 实时更新当前位姿
void TrajectoryAndObstaclesPublisher::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // 更新位置
    cur_pose_.x = msg->pose.pose.position.x;
    cur_pose_.y = msg->pose.pose.position.y;
    cur_pose_.z = 0;
    
    // 计算偏航角
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    cur_pose_.z = tf2::getYaw(q);
}

// 动态障碍物检测回调 - 来自视觉/红外检测节点
void TrajectoryAndObstaclesPublisher::detected_obstacles_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // 将检测到的障碍物（如火焰、烟雾区域）添加到障碍物列表
    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    
    int added_count = 0;
    for (size_t i = 0; i < msg->width * msg->height; ++i, ++iter_x, ++iter_y) {
        float x = *iter_x;
        float y = *iter_y;
        
        // 检查是否已存在相同位置的障碍物（去重）
        bool exists = false;
        for (const auto& obs : obstacles_) {
            double dist = std::sqrt(std::pow(obs.x - x, 2) + std::pow(obs.y - y, 2));
            if (dist < 0.2) {  // 20cm内认为是同一个障碍物
                exists = true;
                break;
            }
        }
        
        if (!exists) {
            ObstacleInfo obs;
            obs.x = x;
            obs.y = y;
            obs.z = 0.0;
            obstacles_.push_back(obs);
            added_count++;
        }
    }
    
    if (added_count > 0) {
        has_obstacles_ = true;
        if (should_plan_) {
            needs_replan_ = true;
        }
        RCLCPP_INFO(this->get_logger(), "检测到 %d 个新障碍物（火焰/危险区域），总障碍物: %zu", 
                   added_count, obstacles_.size());
    }
}

// 激光雷达回调 - 实时检测环境障碍物
void TrajectoryAndObstaclesPublisher::laser_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // 激光雷达数据转换为障碍物点
    // 注意：这里使用临时列表，定期清理旧障碍物
    static std::vector<ObstacleInfo> laser_obstacles;
    laser_obstacles.clear();
    
    float angle = msg->angle_min;
    for (size_t i = 0; i < msg->ranges.size(); ++i, angle += msg->angle_increment) {
        float range = msg->ranges[i];
        
        // 过滤无效数据
        if (range < msg->range_min || range > msg->range_max || std::isinf(range) || std::isnan(range)) {
            continue;
        }
        
        // 只检测近距离障碍物（5米内）
        if (range > 5.0) {
            continue;
        }
        
        // 转换为笛卡尔坐标
        float x = range * std::cos(angle);
        float y = range * std::sin(angle);
        
        // 转换到map坐标系（基于当前位姿）
        float map_x = cur_pose_.x + x * std::cos(cur_pose_.z) - y * std::sin(cur_pose_.z);
        float map_y = cur_pose_.y + x * std::sin(cur_pose_.z) + y * std::cos(cur_pose_.z);
        
        ObstacleInfo obs;
        obs.x = map_x;
        obs.y = map_y;
        obs.z = 0.0;
        laser_obstacles.push_back(obs);
    }
    
    // 更新障碍物列表（保留手动添加的，添加激光雷达检测的）
    // 策略：移除旧的激光雷达障碍物，添加新的
    if (!laser_obstacles.empty()) {
        // 标记需要重新规划
        has_obstacles_ = true;
        
        // 这里简化处理：直接合并到主障碍物列表
        // 实际应用中可能需要更复杂的障碍物管理策略
        for (const auto& obs : laser_obstacles) {
            // 检查是否已存在
            bool exists = false;
            for (const auto& existing : obstacles_) {
                double dist = std::sqrt(std::pow(existing.x - obs.x, 2) + std::pow(existing.y - obs.y, 2));
                if (dist < 0.15) {
                    exists = true;
                    break;
                }
            }
            if (!exists && obstacles_.size() < 500) {  // 限制最大障碍物数量
                obstacles_.push_back(obs);
            }
        }
        
        if (should_plan_ && !laser_obstacles.empty()) {
            needs_replan_ = true;
        }
    }
}

// 2D Pose Estimate回调函数 - 设置起点
void TrajectoryAndObstaclesPublisher::pose_estimate_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    // 更新机器人初始位姿
    cur_pose_.x = msg->pose.pose.position.x;
    cur_pose_.y = msg->pose.pose.position.y;
    cur_pose_.z = 0;

    // 计算偏航角
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    cur_pose_.z = tf2::getYaw(q);

    RCLCPP_INFO(this->get_logger(), "起点已设置: (%.2f, %.2f, %.2f)", cur_pose_.x, cur_pose_.y, cur_pose_.z);

    // 如果已有目标点，生成路径
    if (has_goal_) {
        geometry_msgs::msg::PoseStamped start_msg, goal_msg;
        start_msg.pose.position.x = cur_pose_.x;
        start_msg.pose.position.y = cur_pose_.y;
        goal_msg.pose.position.x = goal_pose_.x;
        goal_msg.pose.position.y = goal_pose_.y;
        generate_straight_path(start_msg, goal_msg);
        has_valid_global_path_ = true;
        RCLCPP_INFO(this->get_logger(), "起点和目标点都已设置，路径已生成!");

        if (should_plan_) {
            needs_replan_ = true;
        }
    }
}

// 触发规划话题回调
void TrajectoryAndObstaclesPublisher::trigger_plan_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (msg->data) {
        if (has_valid_global_path_) {
            should_plan_ = true;
            needs_replan_ = true;
            RCLCPP_INFO(this->get_logger(), "规划已触发! 路径点: %zu, 障碍物: %zu",
                       global_plan_traj_.size(), obstacles_.size());
        } else {
            RCLCPP_WARN(this->get_logger(), "无法触发规划: 没有有效的全局路径!");
        }
    } else {
        should_plan_ = false;
        needs_replan_ = false;
        RCLCPP_INFO(this->get_logger(), "规划已停止.");
    }
}

// 处理2D Nav Goal - 设置目标点
void TrajectoryAndObstaclesPublisher::goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    goal_pose_.x = msg->pose.position.x;
    goal_pose_.y = msg->pose.position.y;
    goal_pose_.z = 0.0;
    has_goal_ = true;

    // 如果已有起点，生成直线路径
    if (cur_pose_.x != 0 || cur_pose_.y != 0) {
        geometry_msgs::msg::PoseStamped start_msg;
        start_msg.pose.position.x = cur_pose_.x;
        start_msg.pose.position.y = cur_pose_.y;
        generate_straight_path(start_msg, *msg);
        has_valid_global_path_ = true;
        RCLCPP_INFO(this->get_logger(), "目标点已设置 (%.2f, %.2f)，路径已生成!",
                   goal_pose_.x, goal_pose_.y);

        // 如果正在规划中，标记需要重新规划
        if (should_plan_) {
            needs_replan_ = true;
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "目标点已设置，但缺少起点! 请使用2D Pose Estimate设置起点。");
    }
}

// 生成直线路径
void TrajectoryAndObstaclesPublisher::generate_straight_path(const geometry_msgs::msg::PoseStamped& start, 
                                                           const geometry_msgs::msg::PoseStamped& goal)
{
    global_plan_traj_.clear();

    // 计算路径点数量（每0.1米一个点）
    double dx = goal.pose.position.x - start.pose.position.x;
    double dy = goal.pose.position.y - start.pose.position.y;
    double distance = std::sqrt(dx*dx + dy*dy);
    int num_points = std::max(2, static_cast<int>(distance / 0.1));

    // 生成直线路径点
    for (int i = 0; i < num_points; ++i) {
        double ratio = static_cast<double>(i) / (num_points - 1);
        PathPoint point;
        point.x = start.pose.position.x + ratio * dx;
        point.y = start.pose.position.y + ratio * dy;
        point.z = 0.0;
        global_plan_traj_.push_back(point);
    }
}

// // 处理Publish Point点击 - 添加障碍物
void TrajectoryAndObstaclesPublisher::rviz_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
    add_obstacle_at_position(msg->point.x, msg->point.y);
}

// 原有的全局路径回调
void TrajectoryAndObstaclesPublisher::rviz_global_path_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    if (msg->poses.empty())
    {
        RCLCPP_WARN(this->get_logger(), "从RViz接收到空的全局路径!");
        has_valid_global_path_ = false;
        return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    global_plan_traj_.clear();
    for (const auto& pose_stamped : msg->poses)
    {
        PathPoint path_point;
        path_point.x = pose_stamped.pose.position.x;
        path_point.y = pose_stamped.pose.position.y;
        path_point.z = pose_stamped.pose.position.z;
        global_plan_traj_.push_back(path_point);
    }

    has_valid_global_path_ = true;
    
    // 如果有路径更新且正在规划中，则标记需要重新规划
    if (should_plan_) {
        needs_replan_ = true;
        RCLCPP_INFO(this->get_logger(), "路径更新，已标记需要重新规划");
    }
    
    RCLCPP_INFO(this->get_logger(), "从RViz接收到全局路径 (大小: %zu)", global_plan_traj_.size());
}

// 核心逻辑：检查数据更新→触发规划→发布结果
void TrajectoryAndObstaclesPublisher::publish_and_plan()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    // 如果有全局路径且应该规划，并且需要重新规划，则进行规划
    if (needs_replan_ )//&& has_valid_global_path_ && needs_replan_)
    {
        a_star_pathes_.clear();
        // 设置全局路径
        if (!global_plan_traj_.empty())
        {
            std::vector<PathPoint> global_plan_traj_temp;


            discretize_trajectory(global_plan_traj_, global_plan_traj_temp, 0.1);
             
            float mindist = 100000000;
            int minddex = 0;
            for(int i = 0; i < global_plan_traj_temp.size();i++)
            {
                double dist =  distance(global_plan_traj_temp[i], cur_pose_); 
                if(dist < mindist)
                {
                    mindist = dist;
                    minddex = i;
                } 
  
            }

            std::vector<PathPoint> global_plan_traj_after;
            global_plan_traj_after.push_back(cur_pose_);
            for(int i = minddex; i < global_plan_traj_temp.size();i++)
            {
                global_plan_traj_after.push_back(global_plan_traj_temp[i]);
            }
            discretize_trajectory(global_plan_traj_after, global_plan_traj_temp, 0.1);

            ego_planner_->setPathPoint(global_plan_traj_temp);
        }
        // std::cout << "cur_pose_x =" << cur_pose_.x << "cur_pose_y =" << cur_pose_.y << std::endl;
        if(!flag_)
        {
            // only call once
            ego_planner_->setGridMap(cur_pose_);
            flag_ = true;
        }
        ego_planner_->setCurrentVehiclePos(cur_pose_);
        // 设置障碍物
        ego_planner_->setObstacles(obstacles_);

        // 触发Ego Planner规划
        ego_planner_->makePlan();

        ego_planner_->getAStarPath(a_star_pathes_);

        if (has_obstacles_) {
            RCLCPP_INFO(this->get_logger(), "规划完成! 包含障碍物避让. 路径点: %zu, 障碍物: %zu", 
                       global_plan_traj_.size(), obstacles_.size());
        } else {
            RCLCPP_INFO(this->get_logger(), "规划完成! 无障碍物. 路径点: %zu", 
                       global_plan_traj_.size());
        }
        
        // 规划完成后，重置重新规划标志，但保持 should_plan_ 为 true
        // 这样下次有数据更新时可以自动重新规划
        // needs_replan_ = false;
        needs_replan_ = false;

        // 重置轨迹跟踪索引
        current_traj_index_ = 0;

    }

    // 发布所有可视化数据（无论是否更新，保持实时显示）
    publish_global_path();
    publish_planned_trajectory();
    publish_cmd_vel();  // 发布速度控制指令
    publish_obstacles();
    publish_a_star_path();
    publish_local_obstacles();
}

// 发布可视化全局路径
void TrajectoryAndObstaclesPublisher::publish_global_path()
{
    // if (global_plan_traj_.empty()) return;

    nav_msgs::msg::Path visual_path;
    visual_path.header.stamp = this->now();
    visual_path.header.frame_id = "map";

    for (const auto& path_point : global_plan_traj_)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = visual_path.header;
        pose.pose.position.x = path_point.x;
        pose.pose.position.y = path_point.y;
        pose.pose.position.z = path_point.z;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, 0.0);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();

        visual_path.poses.push_back(pose);
    }

    global_path_pub_->publish(visual_path);
}

void TrajectoryAndObstaclesPublisher::publish_a_star_path()
{
    // 如果没有路径数据，直接返回
    if (a_star_pathes_.empty())
    {
      RCLCPP_WARN(this->get_logger(), "a_star_pathes_ is empty, no trajectories to publish.");
      return;
    }

    // 创建一个MarkerArray消息
    visualization_msgs::msg::MarkerArray marker_array_msg;

    // 遍历 a_star_pathes_ 中的每一条路径
    for (size_t i = 0; i < a_star_pathes_.size(); ++i)
    {
      const std::vector<Eigen::Vector2d>& current_path = a_star_pathes_[i];

      // 1. 创建一个Marker对象
      visualization_msgs::msg::Marker marker;

      // 2. 设置Marker的基本信息
      marker.header.frame_id = "map"; // 非常重要！指定轨迹所在的坐标系
      marker.header.stamp = this->get_clock()->now();
      marker.ns = "a_star_paths"; // 命名空间，用于分组管理Marker
      marker.id = i;              // 每条路径必须有唯一的ID
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP; // 类型为线串
      marker.action = visualization_msgs::msg::Marker::ADD;      // 动作是添加

      // 3. 设置线的视觉属性
      marker.scale.x = 0.1; // 线宽为0.1米

      // 设置颜色（RGBA格式），每条路径可以设置不同的颜色
      marker.color.r = 1.0 - (i * 0.3); // 红色分量
      marker.color.g = 0.2;             // 绿色分量
      marker.color.b = 0.2 + (i * 0.3); // 蓝色分量
      marker.color.a = 1.0;             // 透明度（1.0为完全不透明）

      // 4. 填充路径点
      for (const auto& eigen_point : current_path)
      {
        geometry_msgs::msg::Point ros_point;
        ros_point.x = eigen_point.x();
        ros_point.y = eigen_point.y();
        ros_point.z = 0.0; // 2D轨迹，z轴设为0

        marker.points.push_back(ros_point);
      }

      // 5. 将当前路径的Marker添加到MarkerArray中
      marker_array_msg.markers.push_back(marker);
    }

    // 6. 发布MarkerArray消息
    a_star_path_pub_->publish(marker_array_msg);
    // RCLCPP_INFO(this->get_logger(), "a_star_path_pub_ Published %zu trajectories.", a_star_pathes_.size());

}

// 发布Ego Planner规划后的局部轨迹
void TrajectoryAndObstaclesPublisher::publish_planned_trajectory()
{
    planned_traj.clear();
    ego_planner_->getLocalPlanTrajResults(planned_traj);

    // if (planned_traj.empty()) return;

    nav_msgs::msg::Path visual_traj;
    visual_traj.header.stamp = this->now();
    visual_traj.header.frame_id = "map";

    for (size_t i = 0; i < planned_traj.size(); ++i)
    {
        // std::cout << "[publish_planned_trajectory] x = " << planned_traj[i].x << " y =" << planned_traj[i].y << std::endl;
        geometry_msgs::msg::PoseStamped pose;
        pose.header = visual_traj.header;
        pose.pose.position.x = planned_traj[i].x;
        pose.pose.position.y = planned_traj[i].y;
        pose.pose.position.z = planned_traj[i].z;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, 0.0);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();

        visual_traj.poses.push_back(pose);
    }

    local_traj_pub_->publish(visual_traj);
}

// 发布可视化障碍物
void TrajectoryAndObstaclesPublisher::publish_obstacles()
{
    // if (obstacles_.empty()) return;

    sensor_msgs::msg::PointCloud2 visual_obs;
    visual_obs.header.stamp = this->now();
    visual_obs.header.frame_id = "map";
    visual_obs.width = obstacles_.size();
    visual_obs.height = 1;
    visual_obs.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(visual_obs);
    modifier.setPointCloud2FieldsByString(1, "xyz");

    sensor_msgs::PointCloud2Iterator<float> iter_x(visual_obs, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(visual_obs, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(visual_obs, "z");

    for (const auto& obs : obstacles_)
    {
        *iter_x = static_cast<float>(obs.x);
        *iter_y = static_cast<float>(obs.y);
        *iter_z = 0.0f;
        ++iter_x;
        ++iter_y;
        ++iter_z;
    }

    obs_pub_->publish(visual_obs);
}

void TrajectoryAndObstaclesPublisher::publish_local_obstacles()
{
    std::vector<ObstacleInfo> obstacles;
    ego_planner_->getObstacles(obstacles);

    if (obstacles.empty()) return;

    sensor_msgs::msg::PointCloud2 visual_obs;
    visual_obs.header.stamp = this->now();
    visual_obs.header.frame_id = "map";

    // 正确设置点云大小
    visual_obs.height = 1;
    visual_obs.width = obstacles.size();
    visual_obs.is_dense = true;

    // 为点云分配字段
    sensor_msgs::PointCloud2Modifier modifier(visual_obs);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(obstacles.size());   // 关键！分配空间

    // 创建迭代器
    sensor_msgs::PointCloud2Iterator<float> iter_x(visual_obs, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(visual_obs, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(visual_obs, "z");

    for (const auto& obs : obstacles)
    {
        *iter_x = static_cast<float>(obs.x);
        *iter_y = static_cast<float>(obs.y);
        *iter_z = 0.0f;

        ++iter_x;
        ++iter_y;
        ++iter_z;
    }

    obs_local_pub_->publish(visual_obs);
}

// 计算两点之间的欧氏距离（单位：米）
double TrajectoryAndObstaclesPublisher::distance(const PathPoint& p1, const PathPoint& p2) {
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    return std::sqrt(dx*dx + dy*dy);
}

/**
 * 将轨迹离散为均匀间隔的点（间隔10cm）
 * @param original_trajectory 原始轨迹（由多个顶点组成的折线）
 * @param discrete_trajectory 输出的离散轨迹
 * @param interval 间隔距离（单位：米，默认0.1米即10cm）
 */
void TrajectoryAndObstaclesPublisher::discretize_trajectory(const std::vector<PathPoint>& original_trajectory,
                                                            std::vector<PathPoint>& discrete_trajectory,
                                                            double interval) {
    if (original_trajectory.size() < 2) {
        std::cerr << "原始轨迹至少需要2个点！" << std::endl;
        return;
    }

    discrete_trajectory.clear();
    // 添加轨迹起点
    // discrete_trajectory.push_back(cur_pose_);
    discrete_trajectory.push_back(original_trajectory[0]);

    // 遍历原始轨迹的每一段线段
    for (size_t i = 0; i < original_trajectory.size() - 1; ++i) {
        const PathPoint& start = original_trajectory[i];
        const PathPoint& end = original_trajectory[i+1];
        double seg_length = distance(start, end);  // 线段总长度

        if (seg_length < 1e-6) {  // 跳过长度接近0的线段（避免除零）
            continue;
        }

        // 计算当前线段需要插入的点数（不含起点，含终点）
        int num_points = static_cast<int>(seg_length / interval);
        // 最后一个点到终点的距离（避免累积误差）
        double last_interval = seg_length - num_points * interval;

        // 生成线段上的离散点
        for (int j = 1; j <= num_points; ++j) {
            double ratio;
            if (j < num_points) {
                // 前num_points-1个点：按均匀间隔计算
                ratio = (j * interval) / seg_length;
            } else {
                // 最后一个点：直接对齐到线段终点（避免累积误差）
                ratio = 1.0;
            }

            // 线性插值计算点坐标
            PathPoint p;
            p.x = start.x + ratio * (end.x - start.x);
            p.y = start.y + ratio * (end.y - start.y);
            discrete_trajectory.push_back(p);
        }
    }
}

// 发布速度控制指令 - 纯跟踪算法
void TrajectoryAndObstaclesPublisher::publish_cmd_vel()
{
    if (!enable_tracking_ || planned_traj.empty() || !should_plan_) {
        return;
    }

    // 找到距离当前位置最近的轨迹点
    double min_dist = std::numeric_limits<double>::max();
    int closest_idx = current_traj_index_;

    for (int i = current_traj_index_; i < static_cast<int>(planned_traj.size()); ++i) {
        double dx = planned_traj[i].x - cur_pose_.x;
        double dy = planned_traj[i].y - cur_pose_.y;
        double dist = std::sqrt(dx*dx + dy*dy);
        if (dist < min_dist) {
            min_dist = dist;
            closest_idx = i;
        }
    }

    // 前视点索引
    int lookahead_idx = closest_idx + static_cast<int>(lookahead_distance_ / 0.1);
    if (lookahead_idx >= static_cast<int>(planned_traj.size())) {
        lookahead_idx = planned_traj.size() - 1;
    }

    // 更新当前跟踪索引
    current_traj_index_ = closest_idx;

    // 计算到前视点的角度
    double dx = planned_traj[lookahead_idx].x - cur_pose_.x;
    double dy = planned_traj[lookahead_idx].y - cur_pose_.y;
    double target_angle = std::atan2(dy, dx);

    // 计算角度误差
    double angle_error = target_angle - cur_pose_.z;
    // 归一化到 [-pi, pi]
    while (angle_error > M_PI) angle_error -= 2*M_PI;
    while (angle_error < -M_PI) angle_error += 2*M_PI;

    // 计算距离
    double distance = std::sqrt(dx*dx + dy*dy);

    // 计算线速度和角速度
    geometry_msgs::msg::Twist cmd_vel;

    // 如果到达终点
    if (closest_idx >= static_cast<int>(planned_traj.size()) - 5) {
        if (distance < 0.1) {
            // 到达终点，停止
            cmd_vel.linear.x = 0.0;
            cmd_vel.angular.z = 0.0;
            RCLCPP_INFO(this->get_logger(), "到达终点!");
        } else {
            // 接近终点，减速
            cmd_vel.linear.x = std::min(0.1, max_vel_ * 0.3);
            cmd_vel.angular.z = std::max(-1.0, std::min(1.0, 2.0 * angle_error));
        }
    } else {
        // 正常跟踪
        // 根据角度误差调整速度
        double v = max_vel_;
        if (std::abs(angle_error) > 0.5) {
            v = max_vel_ * 0.5;  // 大角度时减速
        } else if (std::abs(angle_error) > 0.3) {
            v = max_vel_ * 0.7;
        }

        cmd_vel.linear.x = v;
        cmd_vel.angular.z = std::max(-1.5, std::min(1.5, 2.5 * angle_error));
    }

    cmd_vel_pub_->publish(cmd_vel);

    // 每50次打印一次日志
    static int log_counter = 0;
    if (++log_counter % 50 == 0) {
        RCLCPP_INFO(this->get_logger(),
            "跟踪: idx=%d/%zu, dist=%.2f, angle_err=%.2f, v=%.2f, w=%.2f",
            closest_idx, planned_traj.size(), distance, angle_error,
            cmd_vel.linear.x, cmd_vel.angular.z);
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TrajectoryAndObstaclesPublisher>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
