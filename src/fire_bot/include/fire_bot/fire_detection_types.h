#ifndef FIRE_DETECTION_TYPES_H
#define FIRE_DETECTION_TYPES_H

#include <vector>
#include <string>

namespace fire_bot {

// 火焰检测结果结构体
struct FireDetection {
    float x;           // 图像中火焰中心x坐标（像素）
    float y;           // 图像中火焰中心y坐标（像素）
    float width;       // 检测框宽度（像素）
    float height;      // 检测框高度（像素）
    float confidence;  // 置信度
    int class_id;      // 类别ID（0=火焰）
};

// 3D空间中的火焰目标
struct FireTarget {
    float image_x;     // 图像坐标x
    float image_y;     // 图像坐标y
    float world_x;     // 世界坐标x（相对于相机）
    float world_y;     // 世界坐标y（相对于相机）
    float world_z;     // 世界坐标z（相对于相机）
    float distance;    // 距离（米）
    float confidence;  // 置信度
    bool is_valid;     // 是否有效
};

// 灭火车状态枚举
enum class FireBotState {
    IDLE = 0,           // 空闲状态
    SEARCHING = 1,      // 搜索火焰
    APPROACHING = 2,    // 接近火焰
    AIMING = 3,         // 瞄准火焰
    EXTINGUISHING = 4,  // 灭火中
    RETURNING = 5,      // 返回
    EMERGENCY = 6       // 紧急状态
};

// 状态转换为字符串
inline std::string stateToString(FireBotState state) {
    switch (state) {
        case FireBotState::IDLE: return "IDLE";
        case FireBotState::SEARCHING: return "SEARCHING";
        case FireBotState::APPROACHING: return "APPROACHING";
        case FireBotState::AIMING: return "AIMING";
        case FireBotState::EXTINGUISHING: return "EXTINGUISHING";
        case FireBotState::RETURNING: return "RETURNING";
        case FireBotState::EMERGENCY: return "EMERGENCY";
        default: return "UNKNOWN";
    }
}

} // namespace fire_bot

#endif // FIRE_DETECTION_TYPES_H
