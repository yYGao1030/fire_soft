/***
 * YOLOv8 火焰检测节点 (C++版，使用 LibTorch)
 * 需要 best.torchscript.pt 模型（TorchScript 格式）
 * 订阅: /camera/color/image_raw (奥比中光彩色图)
 * 发布: /fire_detection/fire_position (火焰像素坐标)
 *       /fire_detection/distance (火焰距离，基于深度图)
 *       /fire_detection/has_target (是否检测到)
 *       /fire_detection/visualization (可视化)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <torch/script.h>
#include <torch/torch.h>
#include <memory>
#include <vector>
#include <string>
#include <mutex>
#include <algorithm>
#include <numeric>
#include <functional>

using namespace std::placeholders;

class YoloFireDetector : public rclcpp::Node {
public:
    YoloFireDetector() : Node("yolo_fire_detector"), device_(torch::kCPU) {
        // 声明参数
        this->declare_parameter("model_path", "/home/gyy/car_ws/src/fire_bot/models/best.torchscript.pt");
        this->declare_parameter("conf_threshold", 0.25);
        this->declare_parameter("iou_threshold", 0.45);
        this->declare_parameter("camera_topic", "/camera/color/image_raw");
        this->declare_parameter("depth_topic", "/camera/depth/image_raw");
        this->declare_parameter("publish_visualization", true);
        this->declare_parameter("use_depth", true);
        this->declare_parameter("img_size", 640);

        model_path_ = this->get_parameter("model_path").as_string();
        conf_threshold_ = this->get_parameter("conf_threshold").as_double();
        iou_threshold_ = this->get_parameter("iou_threshold").as_double();
        camera_topic_ = this->get_parameter("camera_topic").as_string();
        depth_topic_ = this->get_parameter("depth_topic").as_string();
        publish_vis_ = this->get_parameter("publish_visualization").as_bool();
        use_depth_ = this->get_parameter("use_depth").as_bool();
        img_size_ = this->get_parameter("img_size").as_int();

        // 加载 TorchScript 模型
        RCLCPP_INFO(this->get_logger(), "加载模型: %s", model_path_.c_str());
        try {
            model_ = torch::jit::load(model_path_, device_);
            model_.eval();
            RCLCPP_INFO(this->get_logger(), "✅ LibTorch 模型加载成功");
        } catch (const c10::Error& e) {
            RCLCPP_ERROR(this->get_logger(), "❌ 模型加载失败: %s", e.what());
            throw e;
        }

        // 订阅彩色图像
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            camera_topic_, 10,
            std::bind(&YoloFireDetector::imageCallback, this, _1)
        );

        // 订阅深度图像
        if (use_depth_) {
            depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                depth_topic_, 10,
                std::bind(&YoloFireDetector::depthCallback, this, _1)
            );
        }

        // 发布检测结果
        fire_position_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
            "/fire_detection/fire_position", 10
        );
        distance_pub_ = this->create_publisher<std_msgs::msg::Float32>(
            "/fire_detection/distance", 10
        );
        has_target_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/fire_detection/has_target", 10
        );
        if (publish_vis_) {
            vis_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
                "/fire_detection/visualization", 10
            );
        }

        RCLCPP_INFO(this->get_logger(), "YOLOv8 火焰检测节点已启动 (LibTorch C++)");
    }

private:
    void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(depth_mutex_);
        try {
            if (msg->encoding == "16UC1" || msg->encoding == "mono16") {
                latest_depth_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO16)->image;
            } else if (msg->encoding == "32FC1") {
                latest_depth_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
            } else {
                // 尝试直接使用 PASSTHROUGH（如果不支持则使用原始编码）
                latest_depth_ = cv_bridge::toCvCopy(msg)->image;
            }
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_DEBUG(this->get_logger(), "深度图转换失败: %s", e.what());
        }
    }

    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge异常: %s", e.what());
            return;
        }

        cv::Mat frame = cv_ptr->image;

        // YOLOv8 推理
        auto detections = detect(frame);

        // 处理检测结果
        processDetections(frame, detections, msg->header);

        // 发布可视化
        if (publish_vis_ && !frame.empty()) {
            auto vis_msg = cv_bridge::CvImage(
                msg->header, sensor_msgs::image_encodings::BGR8, frame
            ).toImageMsg();
            vis_pub_->publish(*vis_msg);
        }
    }

    std::vector<std::vector<float>> detect(const cv::Mat& frame) {
        // 预处理
        cv::Mat rgb, resized;
        cv::cvtColor(frame, rgb, cv::COLOR_BGR2RGB);
        cv::resize(rgb, resized, cv::Size(img_size_, img_size_));

        // 转 torch tensor [1, 3, H, W]
        torch::Tensor tensor = torch::from_blob(
            resized.data, {1, resized.rows, resized.cols, 3}, torch::kUInt8
        ).to(device_);
        tensor = tensor.permute({0, 3, 1, 2});  // NHWC -> NCHW
        tensor = tensor.to(torch::kFloat32).div(255.0);  // 归一化

        // 推理
        std::vector<torch::jit::IValue> inputs = {tensor};
        auto output = model_.forward(inputs).toTensor();

        // 后处理
        return postprocess(output, frame.cols, frame.rows);
    }

    std::vector<std::vector<float>> postprocess(const torch::Tensor& output,
                                                int orig_w, int orig_h) {
        std::vector<std::vector<float>> detections;

        auto output_cpu = output.cpu();
        float* data = output_cpu.data_ptr<float>();

        int rows = output_cpu.size(1);  // num_classes + 4
        int cols = output_cpu.size(2);  // num_boxes

        // 计算缩放
        float scale = std::max((float)orig_w, (float)orig_h) / (float)img_size_;
        float pad_w = ((float)img_size_ - (float)orig_w / scale) / 2.0f;
        float pad_h = ((float)img_size_ - (float)orig_h / scale) / 2.0f;

        for (int j = 0; j < cols; j++) {
            float max_conf = 0.0f;

            // 找最大置信度
            for (int i = 4; i < rows; i++) {
                float conf = data[i * cols + j];
                if (conf > max_conf) {
                    max_conf = conf;
                }
            }

            if (max_conf > conf_threshold_) {
                float cx = data[0 * cols + j];
                float cy = data[1 * cols + j];
                float w = data[2 * cols + j];
                float h = data[3 * cols + j];

                // 还原到原图坐标
                cx = (cx - pad_w) * scale;
                cy = (cy - pad_h) * scale;
                w = w * scale;
                h = h * scale;

                float x1 = cx - w / 2.0f;
                float y1 = cy - h / 2.0f;
                float x2 = cx + w / 2.0f;
                float y2 = cy + h / 2.0f;

                detections.push_back({x1, y1, x2, y2, max_conf, 0.0f});
            }
        }

        return nms(detections, iou_threshold_);
    }

    std::vector<std::vector<float>> nms(const std::vector<std::vector<float>>& detections,
                                        float iou_thresh) {
        if (detections.empty()) return {};

        std::vector<int> indices(detections.size());
        std::iota(indices.begin(), indices.end(), 0);
        std::sort(indices.begin(), indices.end(),
            [&](int a, int b) { return detections[a][4] > detections[b][4]; });

        std::vector<bool> keep(detections.size(), true);
        std::vector<std::vector<float>> result;

        for (size_t i = 0; i < indices.size(); i++) {
            if (!keep[indices[i]]) continue;
            result.push_back(detections[indices[i]]);

            for (size_t j = i + 1; j < indices.size(); j++) {
                if (!keep[indices[j]]) continue;
                if (computeIoU(detections[indices[i]], detections[indices[j]]) > iou_thresh) {
                    keep[indices[j]] = false;
                }
            }
        }
        return result;
    }

    float computeIoU(const std::vector<float>& box1, const std::vector<float>& box2) {
        float x1 = std::max(box1[0], box2[0]);
        float y1 = std::max(box1[1], box2[1]);
        float x2 = std::min(box1[2], box2[2]);
        float y2 = std::min(box1[3], box2[3]);

        float inter = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
        float area1 = (box1[2] - box1[0]) * (box1[3] - box1[1]);
        float area2 = (box2[2] - box2[0]) * (box2[3] - box2[1]);

        return inter / (area1 + area2 - inter + 1e-6f);
    }

    void processDetections(cv::Mat& frame,
                          const std::vector<std::vector<float>>& detections,
                          const std_msgs::msg::Header& header) {
        bool has_target = !detections.empty();
        float best_conf = 0.0f;
        std::vector<float> best_det;

        for (const auto& det : detections) {
            if (det[4] > best_conf) {
                best_conf = det[4];
                best_det = det;
            }
        }

        if (has_target && !best_det.empty()) {
            float cx = (best_det[0] + best_det[2]) / 2.0f;
            float cy = (best_det[1] + best_det[3]) / 2.0f;

            float distance = 5.0f;
            if (use_depth_) {
                distance = getDepthAt(cx, cy);
                if (distance <= 0) distance = 5.0f;
            }

            // 发布火焰位置
            geometry_msgs::msg::PointStamped pos_msg;
            pos_msg.header = header;
            pos_msg.point.x = cx;
            pos_msg.point.y = cy;
            pos_msg.point.z = 0.0;
            fire_position_pub_->publish(pos_msg);

            // 发布距离
            std_msgs::msg::Float32 dist_msg;
            dist_msg.data = distance;
            distance_pub_->publish(dist_msg);

            RCLCPP_DEBUG(this->get_logger(),
                "检测到火焰: 中心(%.0f,%.0f) 距离:%.2fm 置信度:%.2f",
                cx, cy, distance, best_conf);

            // 绘制检测结果
            if (publish_vis_) {
                cv::rectangle(frame,
                    cv::Point((int)best_det[0], (int)best_det[1]),
                    cv::Point((int)best_det[2], (int)best_det[3]),
                    cv::Scalar(0, 0, 255), 2
                );
                cv::circle(frame, cv::Point((int)cx, (int)cy), 5, cv::Scalar(0, 255, 0), -1);
                char label[64];
                snprintf(label, sizeof(label), "Fire %.0f%% %.2fm", best_conf * 100, distance);
                cv::putText(frame, label,
                    cv::Point((int)best_det[0], (int)best_det[1] - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2
                );
            }
        }

        // 发布检测状态
        std_msgs::msg::Bool status_msg;
        status_msg.data = has_target;
        has_target_pub_->publish(status_msg);
    }

    float getDepthAt(float x, float y) {
        std::lock_guard<std::mutex> lock(depth_mutex_);
        if (latest_depth_.empty()) return -1.0f;

        int h = latest_depth_.rows;
        int w = latest_depth_.cols;
        int ix = std::clamp((int)x, 0, w - 1);
        int iy = std::clamp((int)y, 0, h - 1);

        // 取周围区域的中值深度
        int x1 = std::max(0, ix - 2);
        int x2 = std::min(w, ix + 3);
        int y1 = std::max(0, iy - 2);
        int y2 = std::min(h, iy + 3);

        std::vector<float> depths;
        for (int dy = y1; dy < y2; dy++) {
            for (int dx = x1; dx < x2; dx++) {
                uint16_t d = latest_depth_.at<uint16_t>(dy, dx);
                if (d > 0) {
                    depths.push_back(d / 1000.0f);  // 毫米转米
                }
            }
        }

        if (!depths.empty()) {
            std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
            return depths[depths.size() / 2];
        }
        return -1.0f;
    }

    // 参数
    std::string model_path_;
    std::string camera_topic_;
    std::string depth_topic_;
    double conf_threshold_;
    double iou_threshold_;
    bool publish_vis_;
    bool use_depth_;
    int img_size_;

    // LibTorch
    torch::jit::script::Module model_;
    torch::Device device_;

    // ROS 接口
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr fire_position_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr distance_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr has_target_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr vis_pub_;

    // 深度图缓存
    cv::Mat latest_depth_;
    std::mutex depth_mutex_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<YoloFireDetector>());
    rclcpp::shutdown();
    return 0;
}
