#pragma once

#include <opencv2/opencv.hpp>
#include <chrono>

namespace module_detector {

// 颜色枚举
enum class ModuleColor {
    RED = 0,
    BLUE = 1
};

// 灯条结构体
struct LightBar {
    cv::RotatedRect rect;       // 灯条的旋转矩形
    cv::Point2f top;            // 灯条顶端点
    cv::Point2f bottom;         // 灯条底端点
    float length = 0.0f;        // 灯条长度（像素）
    float width = 0.0f;         // 灯条宽度（像素）
    float angle = 0.0f;         // 灯条倾斜角度（度，竖直为0）
    cv::Point2f center;         // 灯条中心点
    
    LightBar() = default;
    LightBar(const cv::RotatedRect& r);
};

// 装甲板结构体
struct ModulePlate {
    LightBar left_light;        // 左灯条
    LightBar right_light;       // 右灯条
    cv::Point2f center;         // 装甲板中心
    float width = 0.0f;         // 装甲板宽度（两灯条中心距离）
    float height = 0.0f;        // 装甲板高度（灯条平均长度）
    float angle = 0.0f;         // 装甲板整体倾斜角
    std::vector<cv::Point2f> vertices;  // 四个顶点
    float confidence = 0.0f;    // 置信度
};

// 装甲板检测参数
struct ModuleDetectionParams {
    // 颜色过滤参数
    ModuleColor target_color = ModuleColor::RED;
    int color_threshold = 40;           // 颜色差异阈值
    int brightness_threshold = 150;     // 亮度阈值
    
    // 灯条几何参数（像素）
    float min_lightbar_length = 10.0f;  // 最小灯条长度
    float max_lightbar_length = 300.0f; // 最大灯条长度
    float min_lightbar_width = 2.0f;    // 最小灯条宽度
    float max_lightbar_width = 50.0f;   // 最大灯条宽度
    float min_lightbar_ratio = 1.5f;    // 最小长宽比
    float max_lightbar_ratio = 15.0f;   // 最大长宽比
    float max_lightbar_angle = 75.0f;   // 最大倾斜角（度）
    
    // 装甲板匹配参数
    float min_module_width = 30.0f;      // 最小装甲板宽度（灯条间距）
    float max_module_width = 400.0f;     // 最大装甲板宽度
    float min_module_ratio = 0.5f;       // 最小宽高比
    float max_module_ratio = 5.0f;       // 最大宽高比
    float max_angle_diff = 10.0f;       // 两灯条最大角度差（度）
    float max_length_ratio = 2.0f;      // 两灯条最大长度比
    float max_x_diff_ratio = 1.5f;      // X方向最大偏移比例（相对于灯条长度）
    
    // 实际尺寸参数（mm）
    float real_lightbar_length = 50.0f; // 实际灯条长度
    float real_module_width = 135.0f;    // 实际装甲板宽度（大装甲板）
};

// 检测结果
struct DetectionResult {
    bool detected = false;
    cv::Point2f center;
    float radius = 0.0f;            // 保留兼容（使用装甲板宽度/2）
    float diameter_pixels = 0.0f;   // 保留兼容（使用装甲板宽度）
    float confidence = 0.0f;
    std::chrono::system_clock::time_point timestamp;
    
    // 装甲板特有信息
    ModulePlate module;
    std::vector<LightBar> light_bars;   // 检测到的所有灯条
};

// 相机参数
struct CameraParams {
    float fx = 1330.649408921195f;  // 焦距 x (像素)
    float fy = 1332.3006999890033f; // 焦距 y (像素)
    float cx = 627.2791611048931f;  // 主点 x (像素)
    float cy = 533.2806702069377f;  // 主点 y (像素)
};

// 控制输出
struct ControlOutput {
    float yaw_error = 0.0f;    // 弧度，正数表示目标在中心右侧
    float pitch_error = 0.0f;  // 弧度，正数表示目标在中心上方
    float distance = 0.0f;     // 毫米
    bool valid = false;
};

// 滤波器参数
struct FilterParams {
    bool enabled = false;
    float process_noise = 0.01f;
    float measurement_noise = 0.1f;
    float initial_estimate_error = 1.0f;
    int max_predict_frames = 10;        // 最大预测帧数
    int max_lost_frames = 15;           // 最大允许丢失帧数（丢失后重置）
    float velocity_decay = 0.95f;       // 速度衰减因子
    float prediction_smoothing = 0.7f;  // 预测状态下的控制平滑因子
};

// 串口参数
struct SerialParams {
    std::string port = "/dev/ttyUSB0";
    int baud_rate = 115200;
};

// 偏差补偿参数
struct CompensationParams {
    bool enabled = false;
    float min_angle = 0.1f;        // 最小触发角度（度）
    float max_angle = 1.0f;        // 最大触发角度（度）
    int consecutive_frames = 15;   // 连续触发帧数
    float forced_angle = 1.0f;     // 强制设置的角度（度）
};

}  // namespace module_detector
