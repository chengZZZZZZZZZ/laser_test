#include "laser/KalmanFilter.hpp"
#include <iostream>

namespace module_detector {

KalmanFilter::KalmanFilter(const FilterParams& params)
    : params_(params), initialized_(false), last_timestamp_(0),
      lost_frames_(0), max_lost_frames_(params.max_lost_frames) {
    // 状态：x, y, vx, vy (位置、速度)
    kf_ = cv::KalmanFilter(4, 2, 0);
    setupKalmanFilter();
}

void KalmanFilter::setupKalmanFilter() {
    
    // 转移矩阵 (状态转移) - 匀加速模型
    kf_.transitionMatrix = (cv::Mat_<float>(4, 4) <<
        1, 0, 1, 0,
        0, 1, 0, 1,
        0, 0, 1, 0,
        0, 0, 0, 1);
    
    // 测量矩阵 - 只能测量位置
    kf_.measurementMatrix = (cv::Mat_<float>(2, 4) <<
        1, 0, 0, 0,
        0, 1, 0, 0);
    
    // 过程噪声协方差
    cv::setIdentity(kf_.processNoiseCov, cv::Scalar::all(params_.process_noise));
    
    // 测量噪声协方差
    cv::setIdentity(kf_.measurementNoiseCov, cv::Scalar::all(params_.measurement_noise));
    
    // 后验误差协方差
    cv::setIdentity(kf_.errorCovPost, cv::Scalar::all(params_.initial_estimate_error));
    
    // 先验误差协方差
    cv::setIdentity(kf_.errorCovPre, cv::Scalar::all(params_.initial_estimate_error));
}

void KalmanFilter::init(const cv::Point2f& initial_position) {
    setupKalmanFilter();
    
    // 初始状态：位置为测量值，速度为0
    kf_.statePost.at<float>(0) = initial_position.x;
    kf_.statePost.at<float>(1) = initial_position.y;
    kf_.statePost.at<float>(2) = 0;  // vx
    kf_.statePost.at<float>(3) = 0;  // vy
    
    initialized_ = true;
    lost_frames_ = 0;
    last_timestamp_ = cv::getTickCount() / cv::getTickFrequency();
    
}

cv::Point2f KalmanFilter::predict() {
    if (!initialized_) {
        return cv::Point2f(0, 0);
    }
    
    lost_frames_++;
    
        // 更新时间间隔
    double current_time = cv::getTickCount() / cv::getTickFrequency();
    double dt = current_time - last_timestamp_;
    last_timestamp_ = current_time;
    
    // 如果时间间隔异常，使用默认值
    if (dt <= 0 || dt > 1.0) {
        dt = 1.0 / 30.0;  // 假设30Hz
    }
    
    // 更新转移矩阵中的时间参数
    kf_.transitionMatrix.at<float>(0, 2) = dt;
    kf_.transitionMatrix.at<float>(1, 3) = dt;
    
    cv::Mat prediction = kf_.predict();
    cv::Point2f pred_point(prediction.at<float>(0), prediction.at<float>(1));
    
    // 限制预测范围，防止发散到图像外
    if (pred_point.x < 0) pred_point.x = 0;
    if (pred_point.y < 0) pred_point.y = 0;
    // 假设图像最大尺寸为1920x1080
    if (pred_point.x > 1920) pred_point.x = 1920;
    if (pred_point.y > 1080) pred_point.y = 1080;
    
    return pred_point;
}

cv::Point2f KalmanFilter::update(const cv::Point2f& measurement) {
    if (!initialized_) {
        init(measurement);
        return measurement;
    }
    
    last_timestamp_ = cv::getTickCount() / cv::getTickFrequency();
    // 重置丢失帧计数器
    lost_frames_ = 0;
    
    // 重置过程噪声到初始值
    setupKalmanFilter();
    
    cv::Mat measurement_mat(2, 1, CV_32F);
    measurement_mat.at<float>(0) = measurement.x;
    measurement_mat.at<float>(1) = measurement.y;
    
    cv::Mat estimated = kf_.correct(measurement_mat);
    cv::Point2f filtered_point(estimated.at<float>(0), estimated.at<float>(1));
    
    return filtered_point;
}

void KalmanFilter::reset() {
    initialized_ = false;
    lost_frames_ = 0;
    setupKalmanFilter();
    
    std::cout << "Kalman filter reset" << std::endl;
}

}  // namespace module_detector