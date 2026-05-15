#include "laser/ModuleDetector.hpp"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace module_detector {

// LightBar 构造函数实现
LightBar::LightBar(const cv::RotatedRect& r) : rect(r) {
    cv::Point2f pts[4];
    rect.points(pts);
    
    // 根据旋转矩形确定顶端和底端
    center = rect.center;
    
    // 确定长边和短边
    if (rect.size.width > rect.size.height) {
        length = rect.size.width;
        width = rect.size.height;
        // 角度调整
        angle = rect.angle + 90.0f;
    } else {
        length = rect.size.height;
        width = rect.size.width;
        angle = rect.angle;
    }
    
    // 归一化角度到 [-90, 90]
    while (angle > 90.0f) angle -= 180.0f;
    while (angle < -90.0f) angle += 180.0f;
    
    // 根据角度计算顶端和底端点
    float rad = angle * CV_PI / 180.0f;
    float half_len = length / 2.0f;
    top = cv::Point2f(center.x - half_len * sin(rad), center.y - half_len * cos(rad));
    bottom = cv::Point2f(center.x + half_len * sin(rad), center.y + half_len * cos(rad));
    
    // 确保top在上方
    if (top.y > bottom.y) {
        std::swap(top, bottom);
    }
}

ModuleDetector::ModuleDetector() {
    // 默认相机参数
    camera_params_.fx = 1330.649408921195f;
    camera_params_.fy = 1332.3006999890033f;
    camera_params_.cx = 627.2791611048931f;
    camera_params_.cy = 533.2806702069377f;
    
    is_params_valid_ = true;  // 构造函数中使用默认参数，初始有效
}

cv::Mat ModuleDetector::preprocessImage(const cv::Mat& image) {
    std::vector<cv::Mat> channels;
    cv::split(image, channels);
    
    cv::Mat blue_channel = channels[0];
    cv::Mat green_channel = channels[1];
    cv::Mat red_channel = channels[2];
    
    cv::Mat color_diff;
    cv::Mat brightness;
    
    // 根据目标颜色进行颜色过滤
    if (detection_params_.target_color == ModuleColor::RED) {
        // 红色目标：红色通道 - 蓝色通道
        cv::subtract(red_channel, blue_channel, color_diff, cv::noArray(), CV_8U);
    } else {
        // 蓝色目标：蓝色通道 - 红色通道
        cv::subtract(blue_channel, red_channel, color_diff, cv::noArray(), CV_8U);
    }
    
    // 高亮区域提取（灯条发光）
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::threshold(gray, brightness, detection_params_.brightness_threshold, 255, cv::THRESH_BINARY);
    // if (debug_show_binary_) {
    //     cv::imshow("gray", gray);
    //     cv::waitKey(1);
    // }

    // 颜色差异二值化
    cv::Mat color_binary;
    cv::threshold(color_diff, color_binary, detection_params_.color_threshold, 255, cv::THRESH_BINARY);
    // if (debug_show_binary_) {
    //     cv::imshow("color_binary", color_binary);
    //     cv::waitKey(1);
    // }

    // 结合颜色和亮度
    cv::Mat binary;
    cv::bitwise_and(color_binary, brightness, binary);
    //   if (debug_show_binary_) {
    //     cv::imshow("Binary1111", binary);
    //     cv::waitKey(1);
    // }

    // 形态学操作 - 去噪和连接
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(binary, binary, cv::MORPH_OPEN, kernel);
    cv::dilate(binary, binary, kernel, cv::Point(-1, -1), 1);
    
    if (debug_show_binary_) {
        cv::imshow("Binary", binary);
        cv::waitKey(1);
    }
    
    return binary;
}

std::vector<LightBar> ModuleDetector::findLightBars(const cv::Mat& binary_image) {
    std::vector<LightBar> light_bars;
    
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary_image.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    
    for (const auto& contour : contours) {
        // 至少需要5个点来拟合旋转矩形
        if (contour.size() < 5) continue;
        cv::RotatedRect rect = cv::minAreaRect(contour);

        LightBar light_bar(rect);
        // std::<< "light_bar| w: " << light_bar.width
        //   << " l: " << light_bar.length
        //   << " angle: " << light_bar.angle << std::endl;
        // 验证灯条
        if (validateLightBar(light_bar)) {
            light_bars.push_back(light_bar);
        }
    }
    
    // 按X坐标排序（从左到右）
    std::sort(light_bars.begin(), light_bars.end(),
              [](const LightBar& a, const LightBar& b) {
                  return a.center.x < b.center.x;
              });
    
    return light_bars;
}

bool ModuleDetector::validateLightBar(const LightBar& light_bar) {
    // 长度检查
    if (light_bar.length < detection_params_.min_lightbar_length ||
        light_bar.length > detection_params_.max_lightbar_length) {
        // std::cout << "Length valid_false ";
        return false;
    }
    
    // 宽度检查
    if (light_bar.width < detection_params_.min_lightbar_width ||
        light_bar.width > detection_params_.max_lightbar_width) {
        // std::cout << "width valid_false ";
        return false;
    }
    
    // 长宽比检查
    float ratio = light_bar.length / light_bar.width;
    if (ratio < detection_params_.min_lightbar_ratio ||
        ratio > detection_params_.max_lightbar_ratio) {
        // std::cout << "Length/width valid_false ";
        return false;
    }
    
    // 角度检查
    if (std::abs(light_bar.angle) > detection_params_.max_lightbar_angle) {
        // std::cout << "angle valid_false ";
        return false;
    }
    // std::cout << "light_bar true ";
    return true;
}

std::vector<ModulePlate> ModuleDetector::matchModules(const std::vector<LightBar>& light_bars) {
    std::vector<ModulePlate> modules;
    
    // 对每对灯条尝试匹配
    for (size_t i = 0; i < light_bars.size(); ++i) {
        for (size_t j = i + 1; j < light_bars.size(); ++j) {
            const LightBar& left = light_bars[i];
            const LightBar& right = light_bars[j];
            
            ModulePlate module;
            module.left_light = left;
            module.right_light = right;
            
            // 计算检测模块中心
            module.center = (left.center + right.center) * 0.5f;
            
            // 计算检测模块尺寸
            module.width = cv::norm(right.center - left.center);
            module.height = (left.length + right.length) / 2.0f;
            
            // 计算检测模块角度
            cv::Point2f diff = right.center - left.center;
            module.angle = std::atan2(diff.y, diff.x) * 180.0f / CV_PI;
            
            // 计算四个顶点
            module.vertices.resize(4);
            module.vertices[0] = left.top;      // 左上
            module.vertices[1] = right.top;     // 右上
            module.vertices[2] = right.bottom;  // 右下
            module.vertices[3] = left.bottom;   // 左下
            
            // 验证检测模块
            if (validateModule(module)) {
                module.confidence = calculateModuleConfidence(module);
                modules.push_back(module);
            }
        }
    }
    
    return modules;
}

bool ModuleDetector::validateModule(const ModulePlate& module) {    //校验模块
    // 检测模块宽度检查
    if (module.width < detection_params_.min_module_width ||
        module.width > detection_params_.max_module_width) {
        // std::cout << "width false ";
        return false;

    }
    
    // 宽高比检查
    float ratio = module.width / module.height;
    if (ratio < detection_params_.min_module_ratio ||
        ratio > detection_params_.max_module_ratio) {
        // std::cout << "width/height false ";            
        return false;

    }
    
    // 两灯条角度差检查
    float angle_diff = std::abs(module.left_light.angle - module.right_light.angle);
    if (angle_diff > detection_params_.max_angle_diff) {
        // std::cout << "angle_diff false ";
        return false;
        
    }
    
    // 两灯条长度比检查
    float len_left = module.left_light.length;
    float len_right = module.right_light.length;
    float length_ratio = std::max(len_left, len_right) / std::min(len_left, len_right);
    if (length_ratio > detection_params_.max_length_ratio) {
        // std::cout << "left_right_ratio false ";
        return false;


    }
    
    // // X方向偏移检查（两灯条中心的X坐标差异）
    // float x_diff = std::abs(module.left_light.center.x - module.right_light.center.x);
    // float avg_length = (len_left + len_right) / 2.0f;
    // if (x_diff > avg_length * detection_params_.max_x_diff_ratio) {
    //     std::cout << "center_x false ";
    //     return false;
        
    // }
    return true;
}

float ModuleDetector::calculateModuleConfidence(const ModulePlate& module) {
    float confidence = 0.0f;
    
    // 1. 角度一致性得分 (0-0.3)
    float angle_diff = std::abs(module.left_light.angle - module.right_light.angle);
    float angle_score = 1.0f - angle_diff / detection_params_.max_angle_diff;
    confidence += angle_score * 0.3f;
    
    // 2. 长度一致性得分 (0-0.3)
    float len_left = module.left_light.length;
    float len_right = module.right_light.length;
    float length_ratio = std::min(len_left, len_right) / std::max(len_left, len_right);
    confidence += length_ratio * 0.3f;
    
    // 3. X方向对齐得分 (0-0.2)
    float x_diff = std::abs(module.left_light.center.x - module.right_light.center.x);
    float avg_length = (len_left + len_right) / 2.0f;
    float x_score = 1.0f - x_diff / (avg_length * detection_params_.max_x_diff_ratio);
    confidence += std::max(0.0f, x_score) * 0.2f;
    
    // 4. 宽高比得分 (0-0.2)
    float ratio = module.width / module.height;
    // 理想比例约为2.7（大检测模块）或1.2（小检测模块）
    float ideal_ratio = 2.0f;  // 假设大检测模块
    float ratio_score = 1.0f - std::abs(ratio - ideal_ratio) / ideal_ratio;
    confidence += std::max(0.0f, ratio_score) * 0.2f;
    
    return std::min(1.0f, std::max(0.0f, confidence));
}

ModulePlate ModuleDetector::selectBestModule(const std::vector<ModulePlate>& modules) {
    if (modules.empty()) {
        return ModulePlate();
    }
    
    // 选择置信度最高的检测模块
    auto best = std::max_element(modules.begin(), modules.end(),
                                  [](const ModulePlate& a, const ModulePlate& b) {
                                      return a.confidence < b.confidence;
                                  });
    
    return *best;
}

DetectionResult ModuleDetector::detect(const cv::Mat& image) {  //检测
    DetectionResult result;
    
    if (!is_params_valid_) {
        static bool warned = false;
        if (!warned) {
            std::cerr << "ModuleDetector: 参数无效，停止检测！" << std::endl;
            warned = true;
        }
        return result;
    }//参数检验
    
    image_size_ = image.size();
    
    // 预处理
    cv::Mat binary = preprocessImage(image);//二值化
    
    // 查找灯条
    std::vector<LightBar> light_bars = findLightBars(binary);
    result.light_bars = light_bars;
    
    // 匹配检测模块
    std::vector<ModulePlate> modules = matchModules(light_bars);
    
    if (!modules.empty()) {
        // 选择最佳检测模块
        ModulePlate best_module = selectBestModule(modules);
        
        // if (best_module.confidence > 0.3f) {  // 最小置信度阈值 原默认0.3f
            result.detected = true;
            result.center = best_module.center;
            result.module = best_module;
            result.radius = best_module.width / 2.0f;  
            result.diameter_pixels = best_module.width;
            result.confidence = best_module.confidence;
            result.timestamp = std::chrono::system_clock::now();
        // }
    }
    
    return result;
}

ControlOutput ModuleDetector::calculateControlOutput(const DetectionResult& detection) {    //计算
    ControlOutput output;
    
    if (!detection.detected) {
        output.valid = false;
        std::cout << "未检测到检测模块" << std::endl;
        return output;
    }
    
    // 计算像素误差
    float dx_pixel = detection.center.x - camera_params_.cx;
    float dy_pixel = detection.center.y - camera_params_.cy;
    
    // 计算角度误差（弧度）
    output.yaw_error = atan2f(dx_pixel, camera_params_.fx);
    output.pitch_error = atan2f(dy_pixel, camera_params_.fy);
    
    // 计算距离（使用检测模块宽度）
    if (detection.diameter_pixels > 0) {
        float focal_length = (camera_params_.fx + camera_params_.fy) / 2.0f;
        output.distance = (detection_params_.real_module_width * focal_length) / detection.diameter_pixels;
    }

    output.valid = true;
    return output;
}

void ModuleDetector::updateParamsFromYaml(const std::string& yaml_path) {   //传参
    try {
        YAML::Node config = YAML::LoadFile(yaml_path);
        
        // 目标颜色
        if (config["target_color"]) {
            std::string color = config["target_color"].as<std::string>();
            if (color == "blue") {
                detection_params_.target_color = ModuleColor::BLUE;
            } else {
                detection_params_.target_color = ModuleColor::RED;
            }
        }
        
        // 颜色过滤参数
        if (config["color_filter"]) {
            auto cf = config["color_filter"];
            if (cf["color_threshold"]) {
                detection_params_.color_threshold = cf["color_threshold"].as<int>();
            }
            if (cf["brightness_threshold"]) {
                detection_params_.brightness_threshold = cf["brightness_threshold"].as<int>();
            }
        }
        
        // 灯条参数
        if (config["lightbar"]) {
            auto lb = config["lightbar"];
            if (lb["min_length"]) detection_params_.min_lightbar_length = lb["min_length"].as<float>();
            if (lb["max_length"]) detection_params_.max_lightbar_length = lb["max_length"].as<float>();
            if (lb["min_width"]) detection_params_.min_lightbar_width = lb["min_width"].as<float>();
            if (lb["max_width"]) detection_params_.max_lightbar_width = lb["max_width"].as<float>();
            if (lb["min_ratio"]) detection_params_.min_lightbar_ratio = lb["min_ratio"].as<float>();
            if (lb["max_ratio"]) detection_params_.max_lightbar_ratio = lb["max_ratio"].as<float>();
            if (lb["max_angle"]) detection_params_.max_lightbar_angle = lb["max_angle"].as<float>();
        }
        
        // 检测模块参数
        if (config["module"]) {
            auto module = config["module"];
            if (module["min_width"]) detection_params_.min_module_width = module["min_width"].as<float>();
            if (module["max_width"]) detection_params_.max_module_width = module["max_width"].as<float>();
            if (module["min_ratio"]) detection_params_.min_module_ratio = module["min_ratio"].as<float>();
            if (module["max_ratio"]) detection_params_.max_module_ratio = module["max_ratio"].as<float>();
            if (module["max_angle_diff"]) detection_params_.max_angle_diff = module["max_angle_diff"].as<float>();
            if (module["max_length_ratio"]) detection_params_.max_length_ratio = module["max_length_ratio"].as<float>();
            if (module["max_x_diff_ratio"]) detection_params_.max_x_diff_ratio = module["max_x_diff_ratio"].as<float>();
        }
        
        // 实际尺寸
        if (config["real_size"]) {
            auto rs = config["real_size"];
            if (rs["lightbar_length"]) detection_params_.real_lightbar_length = rs["lightbar_length"].as<float>();
            if (rs["module_width"]) detection_params_.real_module_width = rs["module_width"].as<float>();
        }
        
        // 相机参数
        if (config["camera"]) {
            auto camera = config["camera"];
            if (camera["fx"]) camera_params_.fx = camera["fx"].as<float>();
            if (camera["fy"]) camera_params_.fy = camera["fy"].as<float>();
            if (camera["cx"]) camera_params_.cx = camera["cx"].as<float>();
            if (camera["cy"]) camera_params_.cy = camera["cy"].as<float>();
        }
        
        // 其他参数
        if (config["filter_params"]) {
            auto filter = config["filter_params"];
            if (filter["enabled"]) filter_params_.enabled = filter["enabled"].as<bool>();
            if (filter["process_noise"]) filter_params_.process_noise = filter["process_noise"].as<float>();
            if (filter["measurement_noise"]) filter_params_.measurement_noise = filter["measurement_noise"].as<float>();
            if (filter["initial_estimate_error"]) filter_params_.initial_estimate_error = filter["initial_estimate_error"].as<float>();
            if (filter["max_lost_frames"]) filter_params_.max_lost_frames = filter["max_lost_frames"].as<int>();
            if (filter["prediction_smoothing"]) filter_params_.prediction_smoothing = filter["prediction_smoothing"].as<float>();
        }

        if (config["serial"]) {
            auto serial = config["serial"];
            if (serial["port"]) serial_params_.port = serial["port"].as<std::string>();
            if (serial["baudrate"]) serial_params_.baud_rate = serial["baudrate"].as<int>();
        }

        if (config["compensation"]) {
            auto comp = config["compensation"];
            if (comp["enabled"]) compensation_params_.enabled = comp["enabled"].as<bool>();
            if (comp["min_angle"]) compensation_params_.min_angle = comp["min_angle"].as<float>();
            if (comp["max_angle"]) compensation_params_.max_angle = comp["max_angle"].as<float>();
            if (comp["consecutive_frames"]) compensation_params_.consecutive_frames = comp["consecutive_frames"].as<int>();
            if (comp["forced_angle"]) compensation_params_.forced_angle = comp["forced_angle"].as<float>();
        }

        // 调试选项
        if (config["debug"]) {
            auto dbg = config["debug"];
            if (dbg["show_binary"]) debug_show_binary_ = dbg["show_binary"].as<bool>();
            if (dbg["show_lightbars"]) debug_show_lightbars_ = dbg["show_lightbars"].as<bool>();
            if (dbg["show_module"]) debug_show_module_ = dbg["show_module"].as<bool>();
        }
        
        std::cout << "检测模块检测参数已从配置文件加载: " << yaml_path << std::endl;
        std::cout << "  目标颜色: " << (detection_params_.target_color == ModuleColor::RED ? "红色" : "蓝色") << std::endl;
        
        is_params_valid_ = true;
        
    } catch (const YAML::Exception& e) {
        std::cerr << "加载YAML配置文件错误: " << e.what() << std::endl;
        is_params_valid_ = false;
    }
}

}  // namespace module_detector
