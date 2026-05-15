#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <image_transport/image_transport.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "laser/ModuleDetector.hpp"
#include "laser/KalmanFilter.hpp"
#include "laser/types.hpp"
#include "old_gimbal.hpp"

class ModuleDetectionNode : public rclcpp::Node {
public:
    ModuleDetectionNode() : Node("module_detection_node") {
        // 声明参数
        this->declare_parameter("config_path", "");
        this->declare_parameter("publish_debug_image", true);
        
        // 获取参数
        std::string config_path = this->get_parameter("config_path").as_string();
        bool publish_debug = this->get_parameter("publish_debug_image").as_bool();
        
        // 如果config_path为空，使用默认路径
        if (config_path.empty()) {
            std::string package_path = ament_index_cpp::get_package_share_directory("laser");
            std::cout << "config_path为空，使用默认路径 ";
            config_path = package_path + "/config/detector_params.yaml";
        }
        
        // 初始化组件并加载配置文件
        detector_ = std::make_unique<module_detector::ModuleDetector>();
        detector_->updateParamsFromYaml(config_path);
        
        // 直接访问加载后的参数成员变量
        auto& filter_params = detector_->filter_params_;
        auto& serial_params = detector_->serial_params_;
        
        // 初始化卡尔曼滤波器
        if (filter_params.enabled) {
            kalman_filter_ = std::make_unique<module_detector::KalmanFilter>(filter_params);
            RCLCPP_INFO(this->get_logger(), "Kalman filter enabled and initialized from config");
        } else {
            RCLCPP_INFO(this->get_logger(), "Kalman filter disabled by config");
        }
        
        // 初始化串口通信
        try {
            // 使用加载的配置文件初始化 OldGimbal
            std::cout << "初始化串口通信 ";
            old_gimbal_ = std::make_unique<io::OldGimbal>(config_path);
            RCLCPP_INFO(this->get_logger(), "OldGimbal initialized with port: %s, baudrate: %d", 
                        serial_params.port.c_str(), serial_params.baud_rate);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize OldGimbal: %s", e.what());
            old_gimbal_ = nullptr;
        }
        
        // 创建图像订阅器
        image_sub_ = image_transport::create_subscription(
            this,
            "/camera/image_raw",
            std::bind(&ModuleDetectionNode::imageCallback, this, std::placeholders::_1),//订阅话题 /camera/image_raw，接收相机图像数据，并在收到数据时调用 imageCallback 处理。
            "raw",
            rmw_qos_profile_sensor_data
        );
        
        // 创建调试图像发布器
        if (publish_debug) {
            debug_pub_ = image_transport::create_publisher(this, "/debug/image");
            RCLCPP_INFO(this->get_logger(), "debug image started");
        }
      
        
        // 创建控制输出发布器
        control_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
            "/control_output", 10
        );
        
        RCLCPP_INFO(this->get_logger(), "Module detection node started");
    }
    
private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {////////////////////////////////////////////主函数
        cv::Mat frame;
        try {
        // 转换图像
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");//将 ROS 图像消息转换成 OpenCV 可操作的 cv::Mat 格式。
        cv::Mat image = cv_ptr->image;//从 CvImagePtr 获取 OpenCV 图像对象，方便进一步处理。
        // 检测装甲板
        auto detection = detector_->detect(image);
        
        // 标志是否使用滤波预测
        bool use_prediction = false;
        
        // 如果检测到目标
        if (detection.detected) {
            if (detector_->filter_params_.enabled) {
                if (!kalman_filter_ || !kalman_filter_->isInitialized()) {
                    // 重新初始化一个新的卡尔曼滤波器实例
                    kalman_filter_ = std::make_unique<module_detector::KalmanFilter>(detector_->filter_params_);
                    kalman_filter_->init(detection.center);
                    RCLCPP_INFO(this->get_logger(), "Kalman filter re-initialized with new detection");
                } else {
                    if (detection.center.x >= 0 && detection.center.x < image.cols &&
                        detection.center.y >= 0 && detection.center.y < image.rows) {
                        // 使用当前检测值进行更新，并使用滤波结果
                        auto filtered_pos = kalman_filter_->update(detection.center);
                        detection.center = filtered_pos;
                        RCLCPP_DEBUG(this->get_logger(), "Kalman filter updated with measurement");
                    }
                }
            }
        } else {
            // 未检测到目标，尝试使用卡尔曼滤波预测
            if (kalman_filter_ && kalman_filter_->isInitialized()) {
                if (!kalman_filter_->isLostTooLong()) {
                    // 在允许范围内使用预测值维持跟踪
                    auto predicted_pos = kalman_filter_->predict();
                    if (predicted_pos.x >= 0 && predicted_pos.x < image.cols &&
                        predicted_pos.y >= 0 && predicted_pos.y < image.rows) {
                        detection.center = predicted_pos;
                        detection.detected = true;  // 标记为使用预测值
                        use_prediction = true;
                        RCLCPP_DEBUG(this->get_logger(), "Using Kalman prediction (lost %d frames)", 
                                    kalman_filter_->getLostFrames());
                    }
                } else {
                    // 超过阈值，完全关闭卡尔曼滤波器实例
                    kalman_filter_.reset();
                    RCLCPP_WARN(this->get_logger(), "Kalman filter closed due to exceeding max lost frames threshold");
                }
            }
        }
        
        // 计算控制输出
        auto control = detector_->calculateControlOutput(detection);
        
        // 偏差补偿逻辑
        if (detector_->compensation_params_.enabled && control.valid) {
            auto& comp_params = detector_->compensation_params_;
            float yaw_deg = std::abs(control.yaw_error * 180.0f / M_PI);
            float pitch_deg = std::abs(control.pitch_error * 180.0f / M_PI);

            // Yaw 补偿判断
            if (yaw_deg >= comp_params.min_angle && yaw_deg <= comp_params.max_angle) {
                yaw_compensation_count_++;
            } else {
                yaw_compensation_count_ = 0;
            }

            if (yaw_compensation_count_ >= comp_params.consecutive_frames) {
                float sign = (control.yaw_error >= 0) ? 1.0f : -1.0f;
                control.yaw_error = sign * (comp_params.forced_angle * M_PI / 180.0f);
                RCLCPP_DEBUG(this->get_logger(), "Yaw compensation triggered: forcing to %.2f deg", comp_params.forced_angle);
            }

            // Pitch 补偿判断
            if (pitch_deg >= comp_params.min_angle && pitch_deg <= comp_params.max_angle) {
                pitch_compensation_count_++;
            } else {
                pitch_compensation_count_ = 0;
            }

            if (pitch_compensation_count_ >= comp_params.consecutive_frames) {
                float sign = (control.pitch_error >= 0) ? 1.0f : -1.0f;
                control.pitch_error = sign * (comp_params.forced_angle * M_PI / 180.0f);
                RCLCPP_DEBUG(this->get_logger(), "Pitch compensation triggered: forcing to %.2f deg", comp_params.forced_angle);
            }
        } else {
            yaw_compensation_count_ = 0;
            pitch_compensation_count_ = 0;
        }
        
       
        if (use_prediction) {
            // 可以在这里减小控制量
            control.valid = true;  // 仍然有效，但可以调整控制量
        }
        
        // 通过 OldGimbal 发送控制指令
        if (old_gimbal_ && control.valid) {
            float yaw_error = control.yaw_error;
            float pitch_error = control.pitch_error;
            

            if (use_prediction) {
                // 预测状态下，使用配置的平滑因子减小控制量突变
                static float prev_yaw = 0, prev_pitch = 0;
                float alpha = detector_->filter_params_.prediction_smoothing;
                yaw_error = alpha * prev_yaw + (1.0f - alpha) * control.yaw_error;
                pitch_error = alpha * prev_pitch + (1.0f - alpha) * control.pitch_error;
                prev_yaw = yaw_error;
                prev_pitch = pitch_error;
            }
            
            // 弧度转换为度
            float delta_yaw_deg = yaw_error * 180.0f / M_PI;
            float delta_pitch_deg = -pitch_error * 180.0f / M_PI;
            
            // 发送角度增量
            old_gimbal_->send_delta_angle(delta_yaw_deg, delta_pitch_deg);
            
            if (use_prediction) {
                RCLCPP_INFO(this->get_logger(), "Control from prediction: yaw=%.2f°, pitch=%.2f°", 
                           delta_yaw_deg, delta_pitch_deg);
            }
        } else if (old_gimbal_) {
            old_gimbal_->send_delta_angle(0, 0);
        }
        
        // 发布调试控制输出
        publishControlOutput(control);
        
        // 发布调试图像
        // if (debug_pub_.getNumSubscribers() > 0) {
            cv::Mat debug_image = image.clone();
            drawDebugInfo(debug_image, detection, control, use_prediction);
            publishDebugImage(debug_image, msg->header);
            cv::imshow("debug_image", debug_image);
            cv::waitKey(1);
        // }

        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
    }

    void publishControlOutput(const module_detector::ControlOutput& control) {
        auto msg = std_msgs::msg::Float32MultiArray();
        msg.data = {
            control.yaw_error,
            control.pitch_error,
            control.distance,
            control.valid ? 1.0f : 0.0f
        };
        control_pub_->publish(msg);
    }

    void drawDebugInfo(cv::Mat& image, 
        const module_detector::DetectionResult& detection,
        const module_detector::ControlOutput& control,
        bool use_prediction = false) {
        // 绘制图像中心
        cv::circle(image, cv::Point(image.cols/2, image.rows/2), 
                5, cv::Scalar(255, 0, 0), 2);
        
        // 绘制所有检测到的灯条
        for (const auto& lb : detection.light_bars) {
            cv::Point2f pts[4];
            lb.rect.points(pts);
            for (int i = 0; i < 4; ++i) {
                cv::line(image, pts[i], pts[(i+1)%4], cv::Scalar(0, 255, 0), 1);
            }
        }
        
        // 如果检测到装甲板或使用预测
        if (detection.detected) {
            // 选择颜色：预测用黄色，实际检测用绿色
            cv::Scalar module_color = use_prediction ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 255, 0);
            cv::Scalar center_color = use_prediction ? cv::Scalar(0, 200, 255) : cv::Scalar(0, 0, 255);
            
            // 绘制装甲板四边形
            if (!detection.module.vertices.empty()) {
                std::vector<cv::Point> vertices_int;
                for (const auto& v : detection.module.vertices) {
                    vertices_int.push_back(cv::Point(static_cast<int>(v.x), static_cast<int>(v.y)));
                }
                cv::polylines(image, vertices_int, true, module_color, 2);
            }
            
            // 绘制装甲板中心
            cv::circle(image, detection.center, 5, center_color, -1);
            
            // 绘制误差线
            cv::line(image, cv::Point(image.cols/2, image.rows/2),
                    detection.center, cv::Scalar(0, 255, 255), 2);
            
            // 显示信息
            std::stringstream ss;
            int y_offset = 30;
            
            if (use_prediction) {
                cv::putText(image, "PREDICTION", cv::Point(10, y_offset),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
                y_offset += 30;
            }
            
            ss << "Yaw: " << std::fixed << std::setprecision(3) 
            << control.yaw_error * 180.0 / M_PI << " deg";
            cv::putText(image, ss.str(), cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
            y_offset += 30;
            
            ss.str("");
            ss << "Pitch: " << std::fixed << std::setprecision(3)
            << control.pitch_error * 180.0 / M_PI << " deg";
            cv::putText(image, ss.str(), cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
            y_offset += 30;
            
            ss.str("");
            ss << "Distance: " << std::fixed << std::setprecision(1)
            << control.distance << " mm";
            cv::putText(image, ss.str(), cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
            y_offset += 30;
            
            ss.str("");
            ss << "Confidence: " << std::fixed << std::setprecision(2)
            << detection.confidence;
            cv::putText(image, ss.str(), cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
            y_offset += 30;
            
            ss.str("");
            ss << "LightBars: " << detection.light_bars.size();
            cv::putText(image, ss.str(), cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
        } else {
            cv::putText(image, "No module detected", cv::Point(10, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);
            
            // 显示检测到的灯条数量
            std::stringstream ss;
            ss << "LightBars: " << detection.light_bars.size();
            cv::putText(image, ss.str(), cv::Point(10, 60),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
        }
    }
    
    void publishDebugImage(const cv::Mat& image, const std_msgs::msg::Header& header) {
        cv_bridge::CvImage debug_msg(header, "bgr8", image);
        debug_pub_.publish(debug_msg.toImageMsg());
    }
    
private:
    std::unique_ptr<module_detector::ModuleDetector> detector_;
    std::unique_ptr<module_detector::KalmanFilter> kalman_filter_;
    std::unique_ptr<io::OldGimbal> old_gimbal_;
    
    // 补偿计数器
    int yaw_compensation_count_ = 0;
    int pitch_compensation_count_ = 0;
    
    image_transport::Subscriber image_sub_;
    image_transport::Publisher debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr control_pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ModuleDetectionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
