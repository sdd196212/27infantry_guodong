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
// Verified engine I/O (polygraphy inspect):
//   Input  "images"  float32  (1, 3, 640, 640)  - BGR CHW normalized [0,1]
//   Output "output"  float32  (1, 25200, 22)
//
// Output tensor layout per anchor (box_dim = 22):
//   [0-7]   8 keypoint coords  (x₀,y₀, x₁,y₁, x₂,y₂, x₃,y₃)
//           顺序: 左上(LU) → 左下(LD) → 右下(RD) → 右上(RU)
//           坐标系: 640×640 网格的绝对像素坐标
//   [8]     obj_conf           目标存在置信度 (需 Sigmoid 激活)
//   [9-12]  color_scores       颜色得分 [Red, Blue, Gray, Purple] (需 Sigmoid)
//   [13-21] class_scores       类别得分 [G, 1, 2, 3, 4, 5, O, Bs, Bb] (需 Sigmoid)
//
// 颜色映射:
//   0 = Red,  1 = Blue,  2 = Gray,  3 = Purple
//   (Gray 和 Purple 会被过滤掉)
//
// 类别映射:
//   0: G  (哨兵)
//   1: 1  (1号步兵)
//   2: 2  (2号步兵)
//   3: 3  (3号步兵)
//   4: 4  (4号步兵)
//   5: 5  (5号步兵)
//   6: O  (前哨站)
//   7: Bs (基地小装甲)
//   8: Bb (基地大装甲)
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

private:
    // TensorRT 10 objects
    nvinfer1::IRuntime*          runtime_ = nullptr;
    nvinfer1::ICudaEngine*       engine_  = nullptr;
    nvinfer1::IExecutionContext* context_ = nullptr;
    cudaStream_t                 stream_  = nullptr;

    // Pinned host memory (fast async DMA)
    float* host_input_  = nullptr;   // [1 × 3 × H × W]  NCHW float32
    float* host_output_ = nullptr;   // [1 × num_boxes × box_dim] float32

    // GPU memory (addresses registered via setTensorAddress)
    void* gpu_input_  = nullptr;
    void* gpu_output_ = nullptr;

    // Output tensor dimensions (read from engine at construction)
    int num_boxes_ = 0;   // 25200 (typical for 640×640 input)
    int box_dim_   = 0;   // 22

    // Detection thresholds (default values, can be adjusted)
    float prob_threshold_ = 0.50f;   
    float nms_threshold_  = 0.45f;

    std::vector<Object> objects_;

    void preprocess(const cv::Mat& img_bgr);
    void postprocess(int orig_w, int orig_h, int detect_color);
};