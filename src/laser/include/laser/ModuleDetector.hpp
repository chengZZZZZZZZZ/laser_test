#pragma once

#include <opencv2/opencv.hpp>
#include <memory>
#include "types.hpp"

namespace module_detector {

class ModuleDetector {
public:
    ModuleDetector();
    
    // 主检测函数
    DetectionResult detect(const cv::Mat& image);
    
    // 计算控制输出
    ControlOutput calculateControlOutput(const DetectionResult& detection);
    
    // 从YAML更新参数
    void updateParamsFromYaml(const std::string& yaml_path);
    
    // 检查参数是否有效
    bool isParamsValid() const { return is_params_valid_; }
    
    // 公有参数成员，便于外部获取配置
    ModuleDetectionParams detection_params_;
    FilterParams filter_params_;
    SerialParams serial_params_;
    CompensationParams compensation_params_;
    
private:
    // 预处理图像 - 颜色过滤
    cv::Mat preprocessImage(const cv::Mat& image);
    
    // 检测灯条
    std::vector<LightBar> findLightBars(const cv::Mat& binary_image);
    
    // 匹配灯条形成检测模块
    std::vector<ModulePlate> matchModules(const std::vector<LightBar>& light_bars);
    
    // 选择最佳检测模块
    ModulePlate selectBestModule(const std::vector<ModulePlate>& modules);
    
    // 验证灯条
    bool validateLightBar(const LightBar& light_bar);
    
    // 验证检测模块
    bool validateModule(const ModulePlate& module);
    
    // 计算检测模块置信度
    float calculateModuleConfidence(const ModulePlate& module);
    
    CameraParams camera_params_;
    
    // 图像尺寸
    cv::Size image_size_;
    
    // 参数有效性标志
    bool is_params_valid_ = false;
    
    // 调试选项
    bool debug_show_binary_ = false;
    bool debug_show_lightbars_ = false;
    bool debug_show_module_ = false;
};

}  // namespace module_detector
