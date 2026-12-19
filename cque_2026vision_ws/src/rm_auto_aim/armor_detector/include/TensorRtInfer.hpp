#pragma once
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <string>
#include <vector>
#include <iostream>
#include <opencv2/opencv.hpp>

// ---------------------------------------------------------------------------
// TensorRT Logger
// ---------------------------------------------------------------------------
class Logger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override {
        if (severity <= Severity::kWARNING)
            std::cout << "[TensorRT] " << msg << std::endl;
    }
};

extern Logger gLogger;  // defined once in TensorRtInfer.cpp

// ---------------------------------------------------------------------------
// Detection result
// ---------------------------------------------------------------------------
struct Object {
    cv::Rect_<float> rect;      // bounding box in original image pixels (computed from keypoints)
    float landmarks[8]{};       // 4 keypoints × (x, y) in original image pixels
                                //   order: 左上(LU), 左下(LD), 右下(RD), 右上(RU)
    
    float prob  = 0.0f;         // final confidence = obj_conf × cls_score
    int   color = -1;           // 0 = Red,  1 = Blue,  2 = Gray,  3 = Purple
    int   label = -1;           // armor class ID:
                                //   0: G (哨兵)
                                //   1-5: 1~5号步兵
                                //   6: O (前哨站)
                                //   7: Bs (基地小装甲)
                                //   8: Bb (基地大装甲)
    
    float length = 0.0f;        // max edge length (computed from keypoints)
    float width  = 0.0f;        // min edge length (computed from keypoints)
    float ratio  = 0.0f;        // aspect ratio = length / width
};

// ---------------------------------------------------------------------------
// TensorRtInfer  (TensorRT 10 API)
//
// YOLO11-pose I/O:
//   Input  "images"  float32 (1, 3, 640, 640)  RGB, letterbox 114
//   Output "output0" float32 (1, 37, 8400)
//
// Output layout (channel-major):
//   [0:4]    bbox cx, cy, w, h in 640 letterbox pixels
//   [4:25]   21 class scores
//   [25:37]  4 keypoints: (x, y, v) x 4, absolute 640 letterbox pixels
//
// Keypoint order: LU -> LD -> RD -> RU (left-top, left-bottom, right-bottom, right-top)
//
// 21 classes: class = color * 7 + vehicle
//   color:   0 Red, 1 Blue, 2 Gray
//   vehicle: 0 G, 1..4, 5 O, 6 base
//
// Internal CQUE label:
//   0 G, 1..4, 6 O, 8 Bb (base is mapped to 8 so is_large works)
// ---------------------------------------------------------------------------
class TensorRtInfer {
public:
    static constexpr int IMAGE_WIDTH  = 640;
    static constexpr int IMAGE_HEIGHT = 640;

    explicit TensorRtInfer(const std::string& engine_file_path);
    ~TensorRtInfer();

    // Run full pipeline: preprocess → enqueueV3 → postprocess
    // detect_color: 0=red only, 1=blue only, -1=all colors (filters Gray/Purple)
    void infer(const cv::Mat& img_bgr, int detect_color = -1);

    const std::vector<Object>& getObjects() const { return objects_; }

    // Optional: adjust detection thresholds
    void setProbThreshold(float thresh) { prob_threshold_ = thresh; }
    void setNmsThreshold(float thresh)  { nms_threshold_  = thresh; }
    void setROI(bool enable, int x, int y, int width, int height);

private:
    // TensorRT 10 objects
    nvinfer1::IRuntime*          runtime_ = nullptr;
    nvinfer1::ICudaEngine*       engine_  = nullptr;
    nvinfer1::IExecutionContext* context_ = nullptr;
    cudaStream_t                 stream_  = nullptr;

    // Pinned host memory (fast async DMA)
    float* host_input_  = nullptr;   // [1 × 3 × H × W]  NCHW float32
    float* host_output_ = nullptr;   // [1 × box_dim × num_boxes] channel-major (YOLO11)

    // GPU memory (addresses registered via setTensorAddress)
    void* gpu_input_  = nullptr;
    void* gpu_output_ = nullptr;

    // Output tensor dimensions (read from engine at construction)
    int num_boxes_ = 0;   // 8400 for YOLO11 pose
    int box_dim_   = 0;   // 37 for YOLO11 pose: 4 bbox + 21 cls + 12 kpt

    // Letterbox parameters (YOLO11: RGB + 640x640 + pad 114)
    float scale_ = 1.0f;
    float pad_x_ = 0.0f;
    float pad_y_ = 0.0f;
    cv::Mat resized_buffer_;
    cv::Mat canvas_buffer_;
    cv::Mat input_blob_;
    bool use_roi_ = false;
    cv::Rect roi_;
    int roi_offset_x_ = 0;
    int roi_offset_y_ = 0;

    std::string output_name_ = "output0";

    // Detection thresholds (default values, can be adjusted)
    float prob_threshold_ = 0.50f;   
    float nms_threshold_  = 0.45f;

    std::vector<Object> objects_;
    std::vector<Object> proposals_;
    std::vector<cv::Rect> nms_boxes_;
    std::vector<float> nms_scores_;

    void preprocess(const cv::Mat& img_bgr, int detect_color);
    void postprocess(int orig_w, int orig_h, int detect_color);
};
