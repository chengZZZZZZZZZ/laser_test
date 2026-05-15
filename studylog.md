相机图像
   ↓
ModuleDetector::detect()
   ↓
DetectionResult（检测结果）
   ↓
检测到目标，使用卡尔曼滤波器预测
KalmanFilter（平滑/预测）
   ↓
计算控制量
ModuleDetector::calculateControlOutput()
   ↓
最终控制量（发给云台/串口）
old_gimbal_->send_delta_angle(delta_yaw_deg, delta_pitch_deg);
   ↓
调试图像输出




