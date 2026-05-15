#pragma once

#include <opencv2/opencv.hpp>
#include "types.hpp"

namespace module_detector {

class KalmanFilter {
public:
    KalmanFilter(const FilterParams& params);
    
    // 初始化滤波器
    void init(const cv::Point2f& initial_position);
    
    // 预测和更新
    cv::Point2f predict();
    cv::Point2f update(const cv::Point2f& measurement);
    
    // 重置滤波器
    void reset();
    
    // 检查是否初始化
    bool isInitialized() const { return initialized_; }
    
    // 检查是否丢失太长时间
    bool isLostTooLong() const { return lost_frames_ > max_lost_frames_; }
    
    // 获取丢失帧数
    int getLostFrames() const { return lost_frames_; }
    
private:
    cv::KalmanFilter kf_;
    FilterParams params_;
    bool initialized_;
    double last_timestamp_;
    int lost_frames_;       // 连续丢失检测的帧数
    int max_lost_frames_;   // 最大允许的预测帧数
    
    void setupKalmanFilter();
};

}  // namespace module_detector