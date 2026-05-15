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

’‘’
学习流程
原代码为激光追踪雷达站，使用长焦镜头
source install/setup.bash
ros2 run video_detector_node //视频调试
修改完善了video_detector_node，参考main.cpp更改了部分bug，终于成功跑通
在ModuleDetetor模块中增加了小部分的灯条校验日志，方便调试，后又因为每帧都报刷屏注释掉,之后调试可以再取消注释

ros2 launch laser detector.launch.py //实机调试 并非run laser detector_node，被坑了，白跑一天半
调试过程中发现画面过亮，修改曝光
原代码识别远处物体，装甲板，灯条验证中的最大长度，最大宽度等设置过小，导致无法识别近处目标，修改参数解决
distance识别偏小，可能是换镜头内参没改导致，估计还是电机转的慢掩盖了问题，
‘’‘