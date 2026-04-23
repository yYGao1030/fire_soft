/**
 * @file yolo_fire_detector_node.cpp
 * @brief YOLOv8火焰检测节点 - C++ ONNX推理版本
 * @description 使用OpenCV DNN模块进行YOLOv8 ONNX模型推理，检测火焰并计算3D位置
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/float32.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <mutex>

#include "fire_bot/fire_detection_types.h"

using namespace fire_bot;

class YoloFireDetectorNode : public rclcpp::Node
{
public:
    YoloFireDetectorNode() : Node("yolo_fire_detector_node")
    {
        // 声明参数
        this->declare_parameter("model_path", "/home/gyy/car_ws/src/fire_bot/models/fire_detection.onnx");
        this->declare_parameter("conf_threshold", 0.5);
        this->declare_parameter("nms_threshold", 0.4);
        this->declare_parameter("input_width", 640);
        this->declare_parameter("input_height", 640);
        this->declare_parameter("fire_class_id", 0);  // 0为火焰类别
        this->declare_parameter("camera_topic", "/camera/image_raw");
        this->declare_parameter("camera_info_topic", "/camera/camera_info");
        this->declare_parameter("use_cuda", false);
        this->declare_parameter("camera_fx", 600.0);  // 默认相机内参
        this->declare_parameter("camera_fy", 600.0);
        this->declare_parameter("camera_cx", 320.0);
        this->declare_parameter("camera_cy", 240.0);
        this->declare_parameter("fire_real_width", 0.3);  // 火焰实际宽度（米），用于距离估计
        this->declare_parameter("publish_visualization", true);
        this->declare_parameter("use_depth", true);  // 使用深度相机
        this->declare_parameter("depth_topic", "/camera/depth/image_raw");
        this->declare_parameter("camera_frame", "camera_color_optical_frame");

        // 加载参数
        model_path_ = this->get_parameter("model_path").as_string();
        conf_threshold_ = this->get_parameter("conf_threshold").as_double();
        nms_threshold_ = this->get_parameter("nms_threshold").as_double();
        input_width_ = this->get_parameter("input_width").as_int();
        input_height_ = this->get_parameter("input_height").as_int();
        fire_class_id_ = this->get_parameter("fire_class_id").as_int();
        use_cuda_ = this->get_parameter("use_cuda").as_bool();
        camera_fx_ = this->get_parameter("camera_fx").as_double();
        camera_fy_ = this->get_parameter("camera_fy").as_double();
        camera_cx_ = this->get_parameter("camera_cx").as_double();
        camera_cy_ = this->get_parameter("camera_cy").as_double();
        fire_real_width_ = this->get_parameter("fire_real_width").as_double();
        publish_visualization_ = this->get_parameter("publish_visualization").as_bool();
        use_depth_ = this->get_parameter("use_depth").as_bool();
        depth_topic_ = this->get_parameter("depth_topic").as_string();
        camera_frame_ = this->get_parameter("camera_frame").as_string();

        // 初始化ONNX模型
        if (!initializeModel()) {
            RCLCPP_ERROR(this->get_logger(), "模型初始化失败，节点将退出");
            rclcpp::shutdown();
            return;
        }

        // 创建发布者
        fire_position_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/detected_obstacles", 10);
        fire_target_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
            "/fire_target_position", 10);
        fire_distance_pub_ = this->create_publisher<std_msgs::msg::Float32>(
            "/fire_distance", 10);
        detection_viz_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            "/fire_detection/visualization", 10);
        fire_markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/fire_detection/markers", 10);

        // 创建订阅者
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            this->get_parameter("camera_topic").as_string(),
            rclcpp::SensorDataQoS(),
            std::bind(&YoloFireDetectorNode::imageCallback, this, std::placeholders::_1));

        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            this->get_parameter("camera_info_topic").as_string(),
            10,
            std::bind(&YoloFireDetectorNode::cameraInfoCallback, this, std::placeholders::_1));

        // 订阅深度图像（如果使用深度相机）
        if (use_depth_) {
            depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                depth_topic_,
                rclcpp::SensorDataQoS(),
                std::bind(&YoloFireDetectorNode::depthCallback, this, std::placeholders::_1));
        }

        // 初始化TF
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "YOLOv8火焰检测节点已启动");
        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "模型路径: %s", model_path_.c_str());
        RCLCPP_INFO(this->get_logger(), "置信度阈值: %.2f", conf_threshold_);
        RCLCPP_INFO(this->get_logger(), "NMS阈值: %.2f", nms_threshold_);
        RCLCPP_INFO(this->get_logger(), "输入尺寸: %dx%d", input_width_, input_height_);
        RCLCPP_INFO(this->get_logger(), "火焰类别ID: %d", fire_class_id_);
        RCLCPP_INFO(this->get_logger(), "CUDA加速: %s", use_cuda_ ? "启用" : "禁用");
        RCLCPP_INFO(this->get_logger(), "使用深度相机: %s", use_depth_ ? "是" : "否");
        RCLCPP_INFO(this->get_logger(), "相机坐标系: %s", camera_frame_.c_str());
        RCLCPP_INFO(this->get_logger(), "========================================");
    }

private:
    // ONNX模型相关
    cv::dnn::Net net_;
    std::string model_path_;
    double conf_threshold_;
    double nms_threshold_;
    int input_width_;
    int input_height_;
    int fire_class_id_;
    bool use_cuda_;
    bool model_initialized_ = false;

    // 相机参数
    double camera_fx_, camera_fy_, camera_cx_, camera_cy_;
    double fire_real_width_;
    bool has_camera_info_ = false;
    
    // 深度相机参数
    bool use_depth_ = true;
    std::string depth_topic_;
    std::string camera_frame_;
    cv::Mat current_depth_image_;
    bool has_depth_image_ = false;
    std::mutex depth_mutex_;

    // 可视化
    bool publish_visualization_;

    // ROS发布者
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fire_position_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr fire_target_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr fire_distance_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr detection_viz_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr fire_markers_pub_;

    // ROS订阅者
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

    // TF
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // 初始化ONNX模型
    bool initializeModel()
    {
        try {
            // 加载ONNX模型
            net_ = cv::dnn::readNetFromONNX(model_path_);
            
            if (net_.empty()) {
                RCLCPP_ERROR(this->get_logger(), "无法加载模型: %s", model_path_.c_str());
                return false;
            }

            // 设置计算后端
            if (use_cuda_) {
                net_.setPreferableBackend(cv::dnn::DNN_BACKEND_CUDA);
                net_.setPreferableTarget(cv::dnn::DNN_TARGET_CUDA);
                RCLCPP_INFO(this->get_logger(), "使用CUDA后端");
            } else {
                net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
                net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
                RCLCPP_INFO(this->get_logger(), "使用CPU后端");
            }

            model_initialized_ = true;
            return true;

        } catch (const cv::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "OpenCV异常: %s", e.what());
            return false;
        }
    }

    // 相机内参回调
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        if (!has_camera_info_) {
            camera_fx_ = msg->k[0];
            camera_fy_ = msg->k[4];
            camera_cx_ = msg->k[2];
            camera_cy_ = msg->k[5];
            has_camera_info_ = true;
            RCLCPP_INFO(this->get_logger(), "收到相机内参: fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f",
                       camera_fx_, camera_fy_, camera_cx_, camera_cy_);
        }
    }

    // 深度图像回调
    void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            std::lock_guard<std::mutex> lock(depth_mutex_);
            cv_bridge::CvImagePtr cv_ptr;
            
            // 处理不同编码的深度图像
            if (msg->encoding == "16UC1" || msg->encoding == "mono16") {
                cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
            } else if (msg->encoding == "32FC1") {
                cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1);
            } else {
                cv_ptr = cv_bridge::toCvCopy(msg);
            }
            
            current_depth_image_ = cv_ptr->image.clone();
            has_depth_image_ = true;
        } catch (const cv::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "深度图像处理异常: %s", e.what());
        }
    }

    // 图像回调 - 主检测逻辑
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        if (!model_initialized_) {
            return;
        }

        try {
            // 转换为OpenCV格式
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            cv::Mat frame = cv_ptr->image;
            int orig_width = frame.cols;
            int orig_height = frame.rows;

            // 预处理图像
            cv::Mat blob = cv::dnn::blobFromImage(frame, 1.0/255.0, 
                                                  cv::Size(input_width_, input_height_),
                                                  cv::Scalar(0, 0, 0), true, false);

            // 推理
            net_.setInput(blob);
            std::vector<cv::Mat> outputs;
            net_.forward(outputs, net_.getUnconnectedOutLayersNames());

            // 解析检测结果
            std::vector<FireDetection> detections = parseDetections(outputs, orig_width, orig_height);

            // 应用NMS
            std::vector<FireDetection> filtered_detections = applyNMS(detections);

            // 计算3D位置
            std::vector<FireTarget> fire_targets;
            for (const auto& det : filtered_detections) {
                FireTarget target = calculateFirePosition(det, orig_width, orig_height);
                if (target.is_valid) {
                    fire_targets.push_back(target);
                }
            }

            // 发布结果
            if (!fire_targets.empty()) {
                publishFireTargets(fire_targets, msg->header);
            }

            // 发布可视化
            if (publish_visualization_) {
                cv::Mat viz_frame = drawDetections(frame, filtered_detections, fire_targets);
                sensor_msgs::msg::Image::SharedPtr viz_msg = 
                    cv_bridge::CvImage(msg->header, "bgr8", viz_frame).toImageMsg();
                detection_viz_pub_->publish(*viz_msg);
            }

        } catch (const cv::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "图像处理异常: %s", e.what());
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "异常: %s", e.what());
        }
    }

    // 解析YOLOv8输出
    std::vector<FireDetection> parseDetections(const std::vector<cv::Mat>& outputs, 
                                                int img_width, int img_height)
    {
        std::vector<FireDetection> detections;

        if (outputs.empty()) {
            return detections;
        }

        // YOLOv8输出格式: [num_predictions, 5 + num_classes]
        // 其中5 = cx, cy, w, h, confidence
        cv::Mat output = outputs[0];
        
        // 处理输出维度
        cv::Mat det_output;
        if (output.dims == 3) {
            det_output = output.reshape(1, output.size[1]);
        } else {
            det_output = output;
        }

        int num_classes = det_output.cols - 5;

        for (int i = 0; i < det_output.rows; ++i) {
            float cx = det_output.at<float>(i, 0);
            float cy = det_output.at<float>(i, 1);
            float w = det_output.at<float>(i, 2);
            float h = det_output.at<float>(i, 3);
            float conf = det_output.at<float>(i, 4);

            // 找到最大类别置信度
            float max_class_conf = 0;
            int class_id = -1;
            for (int c = 0; c < num_classes; ++c) {
                float class_conf = det_output.at<float>(i, 5 + c);
                if (class_conf > max_class_conf) {
                    max_class_conf = class_conf;
                    class_id = c;
                }
            }

            // 只保留火焰类别且置信度足够高的检测结果
            if (class_id == fire_class_id_ && conf > conf_threshold_) {
                FireDetection det;
                det.x = cx;
                det.y = cy;
                det.width = w;
                det.height = h;
                det.confidence = conf;
                det.class_id = class_id;
                detections.push_back(det);
            }
        }

        return detections;
    }

    // 应用非极大值抑制(NMS)
    std::vector<FireDetection> applyNMS(const std::vector<FireDetection>& detections)
    {
        std::vector<FireDetection> result;
        
        if (detections.empty()) {
            return result;
        }

        // 按置信度排序
        std::vector<size_t> indices(detections.size());
        std::iota(indices.begin(), indices.end(), 0);
        std::sort(indices.begin(), indices.end(), 
                  [&detections](size_t a, size_t b) {
                      return detections[a].confidence > detections[b].confidence;
                  });

        std::vector<bool> suppressed(detections.size(), false);

        for (size_t i = 0; i < indices.size(); ++i) {
            size_t idx = indices[i];
            if (suppressed[idx]) continue;

            result.push_back(detections[idx]);

            // 计算与其他框的IoU
            for (size_t j = i + 1; j < indices.size(); ++j) {
                size_t other_idx = indices[j];
                if (suppressed[other_idx]) continue;

                float iou = calculateIoU(detections[idx], detections[other_idx]);
                if (iou > nms_threshold_) {
                    suppressed[other_idx] = true;
                }
            }
        }

        return result;
    }

    // 计算两个检测框的IoU
    float calculateIoU(const FireDetection& a, const FireDetection& b)
    {
        float x1 = std::max(a.x - a.width/2, b.x - b.width/2);
        float y1 = std::max(a.y - a.height/2, b.y - b.height/2);
        float x2 = std::min(a.x + a.width/2, b.x + b.width/2);
        float y2 = std::min(a.y + a.height/2, b.y + b.height/2);

        float intersection = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
        float area_a = a.width * a.height;
        float area_b = b.width * b.height;
        float union_area = area_a + area_b - intersection;

        return union_area > 0 ? intersection / union_area : 0;
    }

    // 计算火焰的3D位置
    FireTarget calculateFirePosition(const FireDetection& det, int img_width, int img_height)
    {
        FireTarget target;
        target.image_x = det.x;
        target.image_y = det.y;
        target.confidence = det.confidence;

        // 将归一化坐标转换为像素坐标
        float pixel_x = det.x;
        float pixel_y = det.y;
        float pixel_width = det.width;

        float distance = 0.0f;
        bool use_depth_value = false;

        // 优先使用深度相机获取距离
        if (use_depth_ && has_depth_image_) {
            std::lock_guard<std::mutex> lock(depth_mutex_);
            
            // 将检测框中心坐标映射到深度图像坐标
            int depth_x = static_cast<int>(pixel_x);
            int depth_y = static_cast<int>(pixel_y);
            
            // 确保坐标在有效范围内
            if (depth_x >= 0 && depth_x < current_depth_image_.cols &&
                depth_y >= 0 && depth_y < current_depth_image_.rows) {
                
                // 获取深度值
                float depth_value = 0.0f;
                if (current_depth_image_.type() == CV_16UC1) {
                    // 16位深度图像，单位通常是毫米
                    uint16_t depth_mm = current_depth_image_.at<uint16_t>(depth_y, depth_x);
                    if (depth_mm > 0) {
                        depth_value = depth_mm / 1000.0f;  // 转换为米
                    }
                } else if (current_depth_image_.type() == CV_32FC1) {
                    // 32位浮点深度图像，单位是米
                    depth_value = current_depth_image_.at<float>(depth_y, depth_x);
                }
                
                // 检查深度值是否有效
                if (depth_value > 0.1f && depth_value < 10.0f) {
                    distance = depth_value;
                    use_depth_value = true;
                    RCLCPP_DEBUG(this->get_logger(), "使用深度值: %.2f米 at (%d, %d)", 
                                distance, depth_x, depth_y);
                }
            }
        }

        // 如果深度值无效，使用基于火焰宽度的估计
        if (!use_depth_value) {
            distance = (camera_fx_ * fire_real_width_) / pixel_width;
            RCLCPP_DEBUG(this->get_logger(), "使用宽度估计距离: %.2f米", distance);
        }

        // 计算相对于相机的3D坐标
        // X = (u - cx) * Z / fx
        // Y = (v - cy) * Z / fy
        float X = (pixel_x - camera_cx_) * distance / camera_fx_;
        float Y = (pixel_y - camera_cy_) * distance / camera_fy_;
        float Z = distance;

        target.world_x = X;
        target.world_y = Y;
        target.world_z = Z;
        target.distance = distance;
        target.is_valid = true;

        return target;
    }

    // 绘制检测结果
    cv::Mat drawDetections(const cv::Mat& frame, 
                           const std::vector<FireDetection>& detections,
                           const std::vector<FireTarget>& targets)
    {
        cv::Mat result = frame.clone();

        for (size_t i = 0; i < detections.size() && i < targets.size(); ++i) {
            const auto& det = detections[i];
            const auto& target = targets[i];

            // 计算矩形框坐标
            int x1 = static_cast<int>(det.x - det.width/2);
            int y1 = static_cast<int>(det.y - det.height/2);
            int x2 = static_cast<int>(det.x + det.width/2);
            int y2 = static_cast<int>(det.y + det.height/2);

            // 绘制矩形框
            cv::rectangle(result, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(0, 0, 255), 2);

            // 绘制标签
            std::string label = cv::format("Fire: %.2f | Dist: %.2fm", det.confidence, target.distance);
            int baseline;
            cv::Size label_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 2, &baseline);
            cv::rectangle(result, 
                         cv::Point(x1, y1 - label_size.height - 10),
                         cv::Point(x1 + label_size.width, y1),
                         cv::Scalar(0, 0, 255), cv::FILLED);
            cv::putText(result, label, cv::Point(x1, y1 - 5),
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);

            // 绘制中心点
            cv::circle(result, cv::Point(static_cast<int>(det.x), static_cast<int>(det.y)), 
                      5, cv::Scalar(0, 255, 0), -1);
        }

        // 绘制状态信息
        std::string info = cv::format("Detected: %zu fires", detections.size());
        cv::putText(result, info, cv::Point(10, 30),
                   cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);

        return result;
    }

    // 发布火焰目标
    void publishFireTargets(const std::vector<FireTarget>& targets, 
                           const std_msgs::msg::Header& header)
    {
        // 1. 发布PointCloud2格式的障碍物（供Ego-Planner使用）
        sensor_msgs::msg::PointCloud2 cloud_msg;
        cloud_msg.header = header;
        cloud_msg.header.frame_id = camera_frame_;  // 使用配置的相机坐标系
        cloud_msg.height = 1;
        cloud_msg.width = targets.size();
        cloud_msg.is_dense = true;

        sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(targets.size());

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");

        // 找到最近的火焰
        float min_distance = std::numeric_limits<float>::max();
        geometry_msgs::msg::PointStamped nearest_fire;
        nearest_fire.header = header;
        nearest_fire.header.frame_id = camera_frame_;

        for (const auto& target : targets) {
            *iter_x = target.world_x;
            *iter_y = target.world_y;
            *iter_z = target.world_z;
            ++iter_x; ++iter_y; ++iter_z;

            if (target.distance < min_distance) {
                min_distance = target.distance;
                nearest_fire.point.x = target.world_x;
                nearest_fire.point.y = target.world_y;
                nearest_fire.point.z = target.world_z;
            }
        }

        fire_position_pub_->publish(cloud_msg);
        fire_target_pub_->publish(nearest_fire);

        // 发布距离
        std_msgs::msg::Float32 distance_msg;
        distance_msg.data = min_distance;
        fire_distance_pub_->publish(distance_msg);

        // 发布可视化标记
        publishFireMarkers(targets, header);

        RCLCPP_INFO(this->get_logger(), "检测到 %zu 个火焰，最近距离: %.2f米", 
                   targets.size(), min_distance);
    }

    // 发布可视化标记
    void publishFireMarkers(const std::vector<FireTarget>& targets,
                           const std_msgs::msg::Header& header)
    {
        visualization_msgs::msg::MarkerArray marker_array;

        for (size_t i = 0; i < targets.size(); ++i) {
            const auto& target = targets[i];

            // 创建火焰标记
            visualization_msgs::msg::Marker marker;
            marker.header = header;
            marker.header.frame_id = camera_frame_;
            marker.ns = "fire_detection";
            marker.id = i;
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.position.x = target.world_x;
            marker.pose.position.y = target.world_y;
            marker.pose.position.z = target.world_z;
            marker.scale.x = 0.2;
            marker.scale.y = 0.2;
            marker.scale.z = 0.2;
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;
            marker.color.a = 0.8;
            marker.lifetime = rclcpp::Duration::from_seconds(0.5);

            marker_array.markers.push_back(marker);

            // 添加文字标记显示距离
            visualization_msgs::msg::Marker text_marker;
            text_marker.header = header;
            text_marker.header.frame_id = camera_frame_;
            text_marker.ns = "fire_distance";
            text_marker.id = i + 1000;
            text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            text_marker.action = visualization_msgs::msg::Marker::ADD;
            text_marker.pose.position.x = target.world_x;
            text_marker.pose.position.y = target.world_y;
            text_marker.pose.position.z = target.world_z + 0.3;
            text_marker.scale.z = 0.1;
            text_marker.color.r = 1.0;
            text_marker.color.g = 1.0;
            text_marker.color.b = 1.0;
            text_marker.color.a = 1.0;
            text_marker.text = cv::format("%.2fm", target.distance);
            text_marker.lifetime = rclcpp::Duration::from_seconds(0.5);

            marker_array.markers.push_back(text_marker);
        }

        fire_markers_pub_->publish(marker_array);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<YoloFireDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
