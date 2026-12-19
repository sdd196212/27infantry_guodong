// pnp_solver.cpp
#include "pnp_solver.hpp"
#include <opencv2/calib3d.hpp>

// 装甲板物理尺寸（毫米）
constexpr double SMALL_ARMOR_WIDTH_MM  = 135.0;
constexpr double SMALL_ARMOR_HEIGHT_MM = 56.0;
constexpr double LARGE_ARMOR_WIDTH_MM  = 230.0;
constexpr double LARGE_ARMOR_HEIGHT_MM = 56.0;

static std::vector<cv::Point3f> createArmor3DPoints(double w_mm, double h_mm)
{
  const float hw = static_cast<float>(w_mm * 0.5 / 1000.0);
  const float hh = static_cast<float>(h_mm * 0.5 / 1000.0);

  // 顺序：左上、左下、右下、右上  (LU, LD, RD, RU)
  return {
    cv::Point3f(-hw, -hh, 0.0f),  // LU (左上: X负，Y负)
    cv::Point3f(-hw,  hh, 0.0f),  // LD (左下: X负，Y正)
    cv::Point3f( hw,  hh, 0.0f),  // RD (右下: X正，Y正)
    cv::Point3f( hw, -hh, 0.0f)   // RU (右上: X正，Y负)
  };
}

PnPSolver::PnPSolver(const std::array<double, 9>& camera_matrix)
: camera_matrix_(cv::Mat(3, 3, CV_64F,
                         const_cast<double*>(camera_matrix.data())).clone()),
  small_armor_points_(createArmor3DPoints(SMALL_ARMOR_WIDTH_MM, SMALL_ARMOR_HEIGHT_MM)),
  large_armor_points_(createArmor3DPoints(LARGE_ARMOR_WIDTH_MM, LARGE_ARMOR_HEIGHT_MM))
{}

bool PnPSolver::solvePnP(const std::vector<cv::Point2f>& image_points,
                         bool is_large,
                         cv::Mat& rvec,
                         cv::Mat& tvec) const
{
  if (image_points.size() != 4) return false;

  const auto& obj_pts = is_large ? large_armor_points_ : small_armor_points_;

  std::vector<cv::Mat> rvecs, tvecs;
  std::vector<double> reproj_err;

  const int solutions = cv::solvePnPGeneric(
    obj_pts, image_points,
    camera_matrix_, cv::noArray(),
    rvecs, tvecs,
    false,
    cv::SOLVEPNP_IPPE,
    cv::noArray(), cv::noArray(), reproj_err);

  if (solutions <= 0) return false;

  // 选：tvec.z>0 且 reproj error 最小
  int best = -1;
  double best_err = 1e100;

  for (int i = 0; i < solutions; ++i) {
    const double z = tvecs[i].at<double>(2);
    const double err = (reproj_err.size() == (size_t)solutions) ? reproj_err[i] : 0.0;
    if (z > 0 && err < best_err) { best_err = err; best = i; }
  }

  // 如果都不满足 z>0，就退而求其次选误差最小
  if (best < 0) {
    for (int i = 0; i < solutions; ++i) {
      const double err = (reproj_err.size() == (size_t)solutions) ? reproj_err[i] : 0.0;
      if (err < best_err) { best_err = err; best = i; }
    }
  }

  if (best < 0) return false;

  rvec = rvecs[best].clone();
  tvec = tvecs[best].clone();
  return true;
}
