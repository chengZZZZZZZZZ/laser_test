#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/opencv.hpp>
#include "laser/ModuleDetector.hpp"
#include "draw_tools.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

using std::placeholders::_1;

class VideoDetectorNode : public rclcpp::Node {
public:
    VideoDetectorNode() : Node("video_detector_node") {
        this->declare_parameter("video_path", "/home/ubuntu/laser_countermeasure_ws-main/src/video/test.mp4");//绝对路径
        video_path_ = this->get_parameter("video_path").as_string();

        if (video_path_.empty()) {
            RCLCPP_INFO(this->get_logger(), "Opening camera 0");
            cap_.open(0);
        } else {
            RCLCPP_INFO(this->get_logger(), "Opening video: %s", video_path_.c_str());
            cap_.open(video_path_);
        }

        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open video source");
            throw std::runtime_error("Failed to open video source");
        }

        image_pub_ = image_transport::create_publisher(this, "video_detector/image_raw");

        detector_ = std::make_unique<module_detector::ModuleDetector>();
        
        // 加载配置文件（参考 main.cpp）
        try {
            std::string package_path = ament_index_cpp::get_package_share_directory("laser");
            std::string config_path = package_path + "/config/detector_params.yaml";
            detector_->updateParamsFromYaml(config_path);
            RCLCPP_INFO(this->get_logger(), "Loaded config from: %s", config_path.c_str());
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load config: %s", e.what());
        }

        // 定时器频率约为 30Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(33), std::bind(&VideoDetectorNode::onTimer, this));
    }

private:
    void onTimer() {////////////////////////////////////////////
        cv::Mat frame;
        if (!cap_.read(frame)) {
            RCLCPP_WARN(this->get_logger(), "Failed to read frame or end of video");
            return;
        }

        auto result = detector_->detect(frame);
        
        // 绘制十字准星（参考 main.cpp）
        cv::circle(frame, cv::Point(frame.cols/2, frame.rows/2), 5, cv::Scalar(255, 0, 0), 2);

        if (result.detected) {
            // 绘制装甲板四边形
            utils::draw_quadrangle(frame, result.module.vertices, cv::Scalar(0, 255, 0), 2);
            
            // 绘制中心点（红色圆点），确保坐标转换为整数
            cv::circle(frame, 
                       cv::Point(static_cast<int>(result.center.x), static_cast<int>(result.center.y)), 
                       5, cv::Scalar(0, 0, 255), -1);
            
            // 绘制误差线
            cv::line(frame, cv::Point(frame.cols/2, frame.rows/2),
                    result.center, cv::Scalar(0, 255, 255), 2);
            
            // 显示信息
            std::stringstream ss;
            int y_offset = 30;
            
            // ss.str("");
            // ss << "Confidence: " << std::fixed << std::setprecision(2)
            // << result.confidence;
            // cv::putText(frame, ss.str(), cv::Point(10, y_offset),
            //         cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
            // y_offset += 30;
            
            ss.str("");
            ss << "LightBars: " << result.light_bars.size();
            cv::putText(frame, ss.str(), cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
        } else {
            // 参考 main.cpp，如果没有检测到目标，绘制提示文字
            cv::putText(frame, "No module detected", cv::Point(10, 30),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);
            // 显示检测到的灯条数量            
            std::stringstream ss;
            ss << "LightBars: " << result.light_bars.size();
            cv::putText(frame, ss.str(), cv::Point(10, 60),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
                        
        }

        // 发布图像
        std_msgs::msg::Header header;
        header.stamp = this->now();
        auto img_msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
        cv::imshow("Frame", frame);
        cv::waitKey(1);  // 处理窗口的刷新
        image_pub_.publish(img_msg);
    }

    std::string video_path_;
    cv::VideoCapture cap_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<module_detector::ModuleDetector> detector_;
    image_transport::Publisher image_pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VideoDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
