#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <string>
#include <fstream>
#include <iomanip>  // for std::setprecision
#include <filesystem>

class CalibrationNode : public rclcpp::Node
{
public:
    CalibrationNode()
        : Node("calibration_node")
    {
        // 棋盘格内角点数量 (列 x 行)
        board_size_ = cv::Size(11, 8);
        square_size_ = 0.03; // 单位：米（根据标定板实际调整）

        // 准备世界坐标系下的对象点（Z=0）
        objp_.resize(board_size_.width * board_size_.height);
        for (int i = 0; i < board_size_.height; ++i) {
            for (int j = 0; j < board_size_.width; ++j) {
                objp_[i * board_size_.width + j] =
                    cv::Point3f(j * square_size_, i * square_size_, 0.0f);
            }
        }

        // 订阅图像话题（默认来自 hik_camera）
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "image_raw", 10,
            std::bind(&CalibrationNode::imageCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Calibration node started. Move a chessboard in front of the camera.");
    }

private:
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
            cv::Mat gray;
            cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);

            std::vector<cv::Point2f> corners;
            bool found = cv::findChessboardCorners(
                gray, board_size_, corners,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);

            if (found) {
                cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                    cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001));

                cv::drawChessboardCorners(gray, board_size_, corners, found);
                cv::imshow("Calibration View - Press ESC to skip", gray);
                int key = cv::waitKey(1);
                if (key == 27) return; // ESC 跳过当前帧

                img_points_.push_back(corners);
                obj_points_.push_back(objp_);

                RCLCPP_INFO(this->get_logger(), "Captured %zu images.", img_points_.size());

                // 当收集到足够图像时进行标定
                if (img_points_.size() >= 30) {
                    cv::Mat camera_matrix, dist_coeffs;
                    std::vector<cv::Mat> rvecs, tvecs;

                    cv::Size image_size = gray.size();
                    double rms = cv::calibrateCamera(
                        obj_points_, img_points_, image_size,
                        camera_matrix, dist_coeffs, rvecs, tvecs,
                        cv::CALIB_FIX_ASPECT_RATIO);

                    RCLCPP_INFO(this->get_logger(), "Calibration complete! RMS error: %.4f", rms);
                    RCLCPP_INFO(this->get_logger(), "Camera Matrix:\n%g %g %g\n%g %g %g\n%g %g %g",
                        camera_matrix.at<double>(0,0), camera_matrix.at<double>(0,1), camera_matrix.at<double>(0,2),
                        camera_matrix.at<double>(1,0), camera_matrix.at<double>(1,1), camera_matrix.at<double>(1,2),
                        camera_matrix.at<double>(2,0), camera_matrix.at<double>(2,1), camera_matrix.at<double>(2,2));
                    RCLCPP_INFO(this->get_logger(), "Distortion Coefficients:\n%g %g %g %g %g",
                        dist_coeffs.at<double>(0), dist_coeffs.at<double>(1),
                        dist_coeffs.at<double>(2), dist_coeffs.at<double>(3),
                        dist_coeffs.at<double>(4));

                    // === 计算并保存结果 ===
                    saveCalibration(camera_matrix, dist_coeffs, image_size);
                    cv::destroyAllWindows();
                    rclcpp::shutdown();
                }
            } else {
                cv::imshow("Calibration View - No chessboard detected", gray);
                cv::waitKey(1);
            }
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
    }

    void saveCalibration(const cv::Mat& camera_matrix,
                        const cv::Mat& dist_coeffs,
                        const cv::Size& image_size)
    {
        // === 构造矩阵 ===
        std::vector<double> R = {1.0, 0.0, 0.0,
                                0.0, 1.0, 0.0,
                                0.0, 0.0, 1.0};

        double fx = camera_matrix.at<double>(0, 0);
        double fy = camera_matrix.at<double>(1, 1);
        double cx = camera_matrix.at<double>(0, 2);
        double cy = camera_matrix.at<double>(1, 2);
        std::vector<double> P = {fx, 0.0, cx, 0.0,
                                0.0, fy, cy, 0.0,
                                0.0, 0.0, 1.0, 0.0};

        const std::string package_share_dir =
            ament_index_cpp::get_package_share_directory("hik_calibration");
        const std::filesystem::path ws_path = std::filesystem::path(package_share_dir)
            .parent_path().parent_path().parent_path().parent_path();

        // Save to the camera package that actually loads camera_info.yaml.
        std::filesystem::path src_config_dir =
            ws_path / "src" / "ros2_hik_camera" / "config";
        std::filesystem::create_directories(src_config_dir);
        std::string path = (src_config_dir / "camera_info.yaml").string();


        // === 写入 YAML ===
        std::ofstream ofs(path);
        ofs << std::fixed << std::setprecision(6);
        ofs << "image_width: " << image_size.width << "\n";
        ofs << "image_height: " << image_size.height << "\n";
        ofs << "camera_name: \"narrow_stereo\"\n";
        ofs << "camera_matrix:\n";
        ofs << "  rows: 3\n";
        ofs << "  cols: 3\n";
        ofs << "  data: ["
            << camera_matrix.at<double>(0,0) << ", " << camera_matrix.at<double>(0,1) << ", " << camera_matrix.at<double>(0,2) << ", "
            << camera_matrix.at<double>(1,0) << ", " << camera_matrix.at<double>(1,1) << ", " << camera_matrix.at<double>(1,2) << ", "
            << camera_matrix.at<double>(2,0) << ", " << camera_matrix.at<double>(2,1) << ", " << camera_matrix.at<double>(2,2) << "]\n";
        ofs << "distortion_model: \"plumb_bob\"\n";
        ofs << "distortion_coefficients:\n";
        ofs << "  rows: 1\n";
        ofs << "  cols: 5\n";
        ofs << "  data: ["
            << dist_coeffs.at<double>(0) << ", "
            << dist_coeffs.at<double>(1) << ", "
            << dist_coeffs.at<double>(2) << ", "
            << dist_coeffs.at<double>(3) << ", "
            << dist_coeffs.at<double>(4) << "]\n";
        ofs << "rectification_matrix:\n";
        ofs << "  rows: 3\n";
        ofs << "  cols: 3\n";
        ofs << "  data: ["
            << R[0] << ", " << R[1] << ", " << R[2] << ", "
            << R[3] << ", " << R[4] << ", " << R[5] << ", "
            << R[6] << ", " << R[7] << ", " << R[8] << "]\n";
        ofs << "projection_matrix:\n";
        ofs << "  rows: 3\n";
        ofs << "  cols: 4\n";
        ofs << "  data: ["
            << P[0] << ", " << P[1] << ", " << P[2] << ", " << P[3] << ", "
            << P[4] << ", " << P[5] << ", " << P[6] << ", " << P[7] << ", "
            << P[8] << ", " << P[9] << ", " << P[10] << ", " << P[11] << "]\n";
        ofs.close();

        RCLCPP_INFO(this->get_logger(), "✅ Calibration saved to: %s", path.c_str());

        // Keep the currently installed camera package in sync so the next launch
        // uses the new calibration even before another build/install cycle.
        try {
            const std::filesystem::path installed_path =
                std::filesystem::path(
                    ament_index_cpp::get_package_share_directory("hik_camera")) /
                "config" / "camera_info.yaml";
            std::filesystem::copy_file(
                path, installed_path, std::filesystem::copy_options::overwrite_existing);
            RCLCPP_INFO(
                this->get_logger(), "✅ Installed camera info updated: %s",
                installed_path.c_str());
        } catch (const std::exception& e) {
            RCLCPP_WARN(
                this->get_logger(), "Could not update installed camera info: %s", e.what());
        }
    }


    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    cv::Size board_size_;
    double square_size_;
    std::vector<cv::Point3f> objp_;
    std::vector<std::vector<cv::Point3f>> obj_points_;
    std::vector<std::vector<cv::Point2f>> img_points_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CalibrationNode>());
    rclcpp::shutdown();
    return 0;
}
