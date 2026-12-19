
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
namespace cv {
struct Mat { int cols=1280,rows=1024;double u=0,v=0; };
const int ROTATE_180=1;
void rotate(const Mat& source,Mat& output,int code) {
    if(code!=ROTATE_180) std::abort();
    double u=source.cols-1-source.u,v=source.rows-1-source.v;
    output.u=u;output.v=v;
}
}
template<class... T>void log_noop(T&&...) {}
#define RCLCPP_INFO(...) log_noop(__VA_ARGS__)
class CalibrationReceiver {public:void updateCameraMatrix(const std::array<double,9>&) {}};
class ArmorDetectorNode {
public:
    bool rotate_image_180_=false;
    int image_width_=0,image_height_=0;
    std::array<double,9> base_camera_matrix_={1333.380609,0,626.209941,0,1333.380609,462.227595,0,0,1};
    std::array<double,9> camera_matrix_=base_camera_matrix_;
    std::unique_ptr<CalibrationReceiver> detector_{new CalibrationReceiver};
    int get_logger() {return 0;}
    void update_camera_matrix_for_image_orientation(int width,int height);
    void process_orientation(cv::Mat& bgr_frame) {
  if (bgr_frame.cols != image_width_ || bgr_frame.rows != image_height_) {
    update_camera_matrix_for_image_orientation(bgr_frame.cols, bgr_frame.rows);
  }
  if (rotate_image_180_) {
    cv::rotate(bgr_frame, bgr_frame, cv::ROTATE_180);
  }

  }
};
void ArmorDetectorNode::update_camera_matrix_for_image_orientation(
  int width, int height)
{
  image_width_ = width;
  image_height_ = height;

  std::array<double, 9> updated = base_camera_matrix_;
  if (rotate_image_180_) {
    updated[2] = static_cast<double>(width - 1) - updated[2];
    updated[5] = static_cast<double>(height - 1) - updated[5];
  }
  if (updated == camera_matrix_) return;

  camera_matrix_ = updated;
  if (detector_) detector_->updateCameraMatrix(camera_matrix_);
  RCLCPP_INFO(
    this->get_logger(),
    "Image rotation %s: %dx%d, camera cx=%.2f cy=%.2f",
    rotate_image_180_ ? "enabled" : "disabled",
    width, height, camera_matrix_[2], camera_matrix_[5]);
}

static std::array<double,3> rotate_rpy(std::array<double,3> p,double r,double pitch,double y) {
    std::array<double,3> q={p[0],std::cos(r)*p[1]-std::sin(r)*p[2],std::sin(r)*p[1]+std::cos(r)*p[2]};
    std::array<double,3> v={std::cos(pitch)*q[0]+std::sin(pitch)*q[2],q[1],-std::sin(pitch)*q[0]+std::cos(pitch)*q[2]};
    return {std::cos(y)*v[0]-std::sin(y)*v[1],std::sin(y)*v[0]+std::cos(y)*v[1],v[2]};
}
int main(int argc,char** argv) {
    if(argc!=8)return 2;
    ArmorDetectorNode detector;detector.rotate_image_180_=std::atoi(argv[1])!=0;
    std::array<double,3> first{};std::array<double,9> calibration{};
    // Native off-center pixel fixture, positive optical x/right and y/down.
    for(int frame=0;frame<2;++frame) {
        cv::Mat image;image.u=726.209941;image.v=542.227595;
        detector.process_orientation(image);
        auto k=detector.camera_matrix_;
        std::array<double,3> point={(image.u-k[2])*3/k[0],(image.v-k[5])*3/k[4],3};
        point=rotate_rpy(point,std::atof(argv[2]),std::atof(argv[3]),std::atof(argv[4]));
        point=rotate_rpy(point,std::atof(argv[5]),std::atof(argv[6]),std::atof(argv[7]));
        if(frame==0) {first=point;calibration=k;}
        else if(point!=first || k!=calibration) {
            std::printf("FAIL: repeated image frame changed camera calibration\n");return 1;
        }
    }
    // The previous working rotate180 + roll-pi pair maps native right/down rays
    // to negative yaw/pitch. The lower's confirmed signs are tied to this pair.
    const double yaw=std::atan2(first[1],first[0]);
    const double pitch=std::atan2(first[2],std::hypot(first[0],first[1]));
    std::printf("rotation=%d: yaw delta=%.4fdeg pitch delta=%.4fdeg\n",detector.rotate_image_180_,yaw*180/3.14159265358979323846,pitch*180/3.14159265358979323846);
    if(yaw>=0 || pitch>=0) {
        std::printf("FAIL: camera error directions flipped from the working upper/lower contract\n");return 1;
    }
    std::printf("PASS: real detector orientation + URDF retains working feedback signs\n");
}
