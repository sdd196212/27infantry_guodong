// pnp_solver.h
#pragma once

#include <opencv2/opencv.hpp>
#include <array>

class PnPSolver {
public:
    /**
     * @brief 构造函数，传入相机内参（3x3 矩阵，行优先）
     */
    explicit PnPSolver(const std::array<double, 9>& camera_matrix);

    /**
     * @brief 使用 solvePnP 计算装甲板位姿
     * @param image_points 图像上的4个角点（顺序：左下、左上、右上、右下）
     * @param is_large 是否为大装甲板
     * @param rvec 输出旋转向量
     * @param tvec 输出平移向量（单位：米）
     * @return 是否成功
     */
    bool solvePnP(const std::vector<cv::Point2f>& image_points,
                  bool is_large,
                  cv::Mat& rvec,
                  cv::Mat& tvec) const;

private:
    cv::Mat camera_matrix_;
    std::vector<cv::Point3f> small_armor_points_;  // 单位：米
    std::vector<cv::Point3f> large_armor_points_;  // 单位：米
};