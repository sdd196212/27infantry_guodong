#include "TensorRtInfer.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <cuda_runtime.h>
#include <NvInfer.h>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

// Logger instance (one definition here, extern declaration in .hpp)
Logger gLogger;

// ---------------------------------------------------------------------------
// Helper: Sigmoid activation
// ---------------------------------------------------------------------------
static inline float sigmoid(float x) {
    x = std::clamp(x, -88.72f, 88.72f);
    return 1.0f / (1.0f + std::exp(-x));
}

// ---------------------------------------------------------------------------
// Helper: read engine file into byte buffer
// ---------------------------------------------------------------------------
static std::vector<char> readEngineFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) throw std::runtime_error("Cannot open engine file: " + path);
    std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);
    std::vector<char> buf(size);
    if (!file.read(buf.data(), size))
        throw std::runtime_error("Failed to read engine file: " + path);
    return buf;
}

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------
TensorRtInfer::TensorRtInfer(const std::string& engine_file_path) {
    // ── Runtime ──
    runtime_ = nvinfer1::createInferRuntime(gLogger);
    if (!runtime_) throw std::runtime_error("Failed to create TensorRT runtime");

    // ── Deserialize engine ──
    auto engine_data = readEngineFile(engine_file_path);
    engine_ = runtime_->deserializeCudaEngine(engine_data.data(), engine_data.size());
    if (!engine_) throw std::runtime_error("Failed to deserialize CUDA engine");

    // ── Execution context ──
    context_ = engine_->createExecutionContext();
    if (!context_) throw std::runtime_error("Failed to create execution context");

    // ── CUDA stream ──
    if (cudaStreamCreate(&stream_) != cudaSuccess)
        throw std::runtime_error("Failed to create CUDA stream");

    // ── TensorRT 10: enumerate I/O tensors by name ──
    // polygraphy confirmed:  input="images"  output="output"
    const int num_io = engine_->getNbIOTensors();
    std::cout << "[TensorRtInfer] Engine has " << num_io << " I/O tensors:" << std::endl;
    for (int i = 0; i < num_io; ++i) {
        const char* name = engine_->getIOTensorName(i);
        auto mode = engine_->getTensorIOMode(name);
        auto dims = engine_->getTensorShape(name);
        std::cout << "  [" << i << "] \"" << name << "\"  "
                  << (mode == nvinfer1::TensorIOMode::kINPUT ? "INPUT" : "OUTPUT")
                  << "  shape=(";
        for (int d = 0; d < dims.nbDims; ++d)
            std::cout << dims.d[d] << (d + 1 < dims.nbDims ? "," : "");
        std::cout << ")" << std::endl;
    }

    // ── Parse output dimensions ──
    // Engine output: "output"  shape=(1, 25200, 22)
    //   d[0] = batch   = 1       (we always run batch=1)
    //   d[1] = num_boxes = 25200
    //   d[2] = box_dim   = 22
    {
        nvinfer1::Dims out_dims = engine_->getTensorShape("output");
        if (out_dims.nbDims == 3) {
            num_boxes_ = out_dims.d[1];
            box_dim_   = out_dims.d[2];
        } else if (out_dims.nbDims == 2) {
            num_boxes_ = out_dims.d[0];
            box_dim_   = out_dims.d[1];
        } else {
            throw std::runtime_error("Unexpected output tensor rank (expected 2 or 3)");
        }
    }
    std::cout << "[TensorRtInfer] num_boxes=" << num_boxes_
              << "  box_dim=" << box_dim_ << std::endl;

    // ── Allocate pinned host memory ──
    const size_t input_bytes  = 1ULL * 3 * IMAGE_HEIGHT * IMAGE_WIDTH * sizeof(float);
    const size_t output_bytes = 1ULL * num_boxes_ * box_dim_ * sizeof(float);

    if (cudaMallocHost(reinterpret_cast<void**>(&host_input_),  input_bytes)  != cudaSuccess)
        throw std::runtime_error("cudaMallocHost failed for host_input_");
    if (cudaMallocHost(reinterpret_cast<void**>(&host_output_), output_bytes) != cudaSuccess)
        throw std::runtime_error("cudaMallocHost failed for host_output_");

    // ── Allocate GPU memory ──
    if (cudaMalloc(&gpu_input_,  input_bytes)  != cudaSuccess)
        throw std::runtime_error("cudaMalloc failed for gpu_input_");
    if (cudaMalloc(&gpu_output_, output_bytes) != cudaSuccess)
        throw std::runtime_error("cudaMalloc failed for gpu_output_");

    // ── TRT 10: bind GPU buffers to tensor names ──
    // This replaces the old executeV2(void** buffers) pattern entirely.
    if (!context_->setTensorAddress("images", gpu_input_))
        throw std::runtime_error("setTensorAddress failed for 'images'");
    if (!context_->setTensorAddress("output", gpu_output_))
        throw std::runtime_error("setTensorAddress failed for 'output'");

    std::cout << "[TensorRtInfer] Initialized successfully." << std::endl;
}

// ---------------------------------------------------------------------------
// Preprocess: BGR HWC uint8  →  BGR CHW float32 normalized [0, 1]
// NOTE: 模型输入要求 BGR，不转 RGB
// ---------------------------------------------------------------------------
void TensorRtInfer::preprocess(const cv::Mat& img_bgr) {
    cv::Mat resized;
    cv::resize(img_bgr, resized, cv::Size(IMAGE_WIDTH, IMAGE_HEIGHT));

    // 保持 BGR，不转换为 RGB
    cv::Mat flt;
    resized.convertTo(flt, CV_32FC3, 1.0 / 255.0);

    // HWC → CHW
    float* dst = host_input_;
    for (int c = 0; c < 3; ++c) {
        for (int h = 0; h < IMAGE_HEIGHT; ++h) {
            const float* row = flt.ptr<float>(h);
            for (int w = 0; w < IMAGE_WIDTH; ++w) {
                dst[c * IMAGE_HEIGHT * IMAGE_WIDTH + h * IMAGE_WIDTH + w] = row[w * 3 + c];
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Inference
// ---------------------------------------------------------------------------
void TensorRtInfer::infer(const cv::Mat& img_bgr, int detect_color) {
    objects_.clear();
    if (img_bgr.empty()) return;

    const int orig_w = img_bgr.cols;
    const int orig_h = img_bgr.rows;

    preprocess(img_bgr);

    const size_t input_bytes  = 1ULL * 3 * IMAGE_HEIGHT * IMAGE_WIDTH * sizeof(float);
    const size_t output_bytes = 1ULL * num_boxes_ * box_dim_ * sizeof(float);

    // H2D
    if (cudaMemcpyAsync(gpu_input_, host_input_, input_bytes,
                        cudaMemcpyHostToDevice, stream_) != cudaSuccess)
        throw std::runtime_error("cudaMemcpyAsync H2D failed");

    // ── TRT 10: enqueueV3 (async inference, tensor addresses already set) ──
    if (!context_->enqueueV3(stream_))
        throw std::runtime_error("TensorRT enqueueV3 failed");

    // D2H
    if (cudaMemcpyAsync(host_output_, gpu_output_, output_bytes,
                        cudaMemcpyDeviceToHost, stream_) != cudaSuccess)
        throw std::runtime_error("cudaMemcpyAsync D2H failed");

    if (cudaStreamSynchronize(stream_) != cudaSuccess)
        throw std::runtime_error("cudaStreamSynchronize failed");

    postprocess(orig_w, orig_h, detect_color);
}

// ---------------------------------------------------------------------------
// Postprocess: 解析 YOLOv5 + MobileNetV3 输出

// 输出张量布局（每目标 22 维 float32）：
//   [0-7]   : 8 个关键点坐标（x₀,y₀,x₁,y₁,x₂,y₂,x₃,y₃）
//             顺序：左上 → 左下 → 右下 → 右上
//             坐标系：640×640 网格的绝对像素坐标
//   [8]     : 目标存在置信度（需 Sigmoid 激活）
//   [9-12]  : 颜色得分 [Red, Blue, Gray, Purple]（需 Sigmoid）
//   [13-21] : 类别得分 [G, 1, 2, 3, 4, 5, O, Bs, Bb]（需 Sigmoid）

// 兵种映射：
//   0: G（哨兵）
//   1-5: 1~5号步兵
//   6: O（前哨站）
//   7: Bs（基地小装甲）
//   8: Bb（基地大装甲）
// ---------------------------------------------------------------------------
void TensorRtInfer::postprocess(int orig_w, int orig_h, int detect_color) {
    constexpr float conf_threshold = 0.50f;
    constexpr float nms_threshold  = 0.45f;

    if (box_dim_ != 22) {
        std::cerr << "[TensorRtInfer] WARNING: box_dim=" << box_dim_
                  << " expected=22. Output layout mismatch!" << std::endl;
    }

    // 640 网格 → 原图的缩放比例
    const float scale_x = static_cast<float>(orig_w) / IMAGE_WIDTH;
    const float scale_y = static_cast<float>(orig_h) / IMAGE_HEIGHT;

    std::vector<Object> proposals;
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;

    for (int i = 0; i < num_boxes_; ++i) {
        const float* d = host_output_ + i * box_dim_;

        // ===== 1. 目标置信度（需要 Sigmoid） =====
        float obj_conf = sigmoid(d[8]);
        if (obj_conf < conf_threshold) continue;

        // ===== 2. 提取 640 网格空间的关键点 =====
        float lm640[8];
        for (int k = 0; k < 8; ++k) {
            lm640[k] = d[k];
        }

        // ===== 3. 颜色分支 [9-12]: Red, Blue, Gray, Purple =====
        int best_color = 0;
        float max_color_score = sigmoid(d[9]);
        for (int c = 1; c < 4; ++c) {
            float s = sigmoid(d[9 + c]);
            if (s > max_color_score) {
                max_color_score = s;
                best_color = c;
            }
        }
        
        // 过滤 Gray(2) 和 Purple(3)
        if (best_color == 2 || best_color == 3) continue;
        
        // 颜色过滤
        if (detect_color >= 0 && best_color != detect_color) continue;

        // ===== 4. 类别分支 [13-21]: G, 1, 2, 3, 4, 5, O, Bs, Bb =====
        int best_class = 0;
        float max_cls_score = sigmoid(d[13]);
        for (int c = 1; c < 9; ++c) {
            float s = sigmoid(d[13 + c]);
            if (s > max_cls_score) {
                max_cls_score = s;
                best_class = c;
            }
        }

        // ===== 5. 总置信度 =====
        float total_conf = obj_conf * max_cls_score;
        if (total_conf < conf_threshold) continue;

        Object obj;
        obj.prob  = total_conf;
        obj.color = best_color;
        obj.label = best_class;

        // ===== 6. 关键点映射到原图坐标 =====
        for (int p = 0; p < 4; ++p) {
            float x640 = lm640[2 * p + 0];
            float y640 = lm640[2 * p + 1];

            float x = x640 * scale_x;
            float y = y640 * scale_y;

            x = std::clamp(x, 0.0f, static_cast<float>(orig_w - 1));
            y = std::clamp(y, 0.0f, static_cast<float>(orig_h - 1));

            obj.landmarks[2 * p + 0] = x;
            obj.landmarks[2 * p + 1] = y;
        }

        // ===== 7. 从关键点计算边界框 =====
        float xs[4] = {obj.landmarks[0], obj.landmarks[2],
                       obj.landmarks[4], obj.landmarks[6]};
        float ys[4] = {obj.landmarks[1], obj.landmarks[3],
                       obj.landmarks[5], obj.landmarks[7]};

        float min_x = *std::min_element(xs, xs + 4);
        float max_x = *std::max_element(xs, xs + 4);
        float min_y = *std::min_element(ys, ys + 4);
        float max_y = *std::max_element(ys, ys + 4);

        obj.rect = cv::Rect_<float>(min_x, min_y,
                                    max_x - min_x, max_y - min_y);

        // ===== 8. 计算长宽比 =====
        cv::Point2f p0(obj.landmarks[0], obj.landmarks[1]);
        cv::Point2f p1(obj.landmarks[2], obj.landmarks[3]);
        cv::Point2f p2(obj.landmarks[4], obj.landmarks[5]);
        cv::Point2f p3(obj.landmarks[6], obj.landmarks[7]);

        float top_len    = cv::norm(p0 - p3);
        float bottom_len = cv::norm(p1 - p2);
        float left_len   = cv::norm(p0 - p1);
        float right_len  = cv::norm(p3 - p2);

        obj.length = std::max({top_len, bottom_len, left_len, right_len});
        obj.width  = std::min({top_len, bottom_len, left_len, right_len});
        obj.ratio  = (obj.width > 1e-6f) ? obj.length / obj.width : 0.0f;

        proposals.push_back(obj);
        boxes.emplace_back(obj.rect);
        scores.push_back(total_conf);
    }

    // ===== 9. NMS 非极大值抑制 =====
    std::vector<int> indices;
    if (!boxes.empty()) {
        cv::dnn::NMSBoxes(boxes, scores,
                          conf_threshold, nms_threshold, indices);
    }

    for (int idx : indices) {
        objects_.push_back(proposals[idx]);
    }
}


// void TensorRtInfer::postprocess(int orig_w, int orig_h, int detect_color) {
//     constexpr float conf_threshold = 0.50f;
//     constexpr float nms_threshold  = 0.45f;

//     std::cout << "\n========== POSTPROCESS DEBUG ==========" << std::endl;
//     std::cout << "原图尺寸: " << orig_w << "x" << orig_h << std::endl;
//     std::cout << "检测颜色过滤: " << detect_color << " (-1=全部, 0=红, 1=蓝)" << std::endl;
//     std::cout << "置信度阈值: " << conf_threshold << std::endl;
//     std::cout << "处理的检测框数量: " << num_boxes_ << std::endl;

//     if (box_dim_ != 22) {
//         std::cerr << "[TensorRtInfer] WARNING: box_dim=" << box_dim_
//                   << " expected=22. Output layout mismatch!" << std::endl;
//     }

//     const float scale_x = static_cast<float>(orig_w) / IMAGE_WIDTH;
//     const float scale_y = static_cast<float>(orig_h) / IMAGE_HEIGHT;

//     std::cout << "缩放比例: scale_x=" << scale_x << ", scale_y=" << scale_y << std::endl;

//     std::vector<Object> proposals;
//     std::vector<cv::Rect> boxes;
//     std::vector<float> scores;

//     int total_candidates = 0;
//     int passed_obj_conf = 0;
//     int passed_color = 0;
//     int passed_final_conf = 0;

//     // ===== 添加前10个框的详细输出 =====
//     std::cout << "\n前10个检测框的原始数据:" << std::endl;
//     for (int i = 0; i < std::min(10, num_boxes_); ++i) {
//         const float* d = host_output_ + i * box_dim_;
        
//         float obj_conf_raw = d[8];
//         float obj_conf = sigmoid(d[8]);
        
//         std::cout << "框[" << i << "] obj_conf_raw=" << obj_conf_raw 
//                   << " sigmoid=" << obj_conf;
        
//         if (obj_conf >= 0.1f) {  // 降低阈值看看有没有检测
//             std::cout << " ✓ (关键点: ";
//             for (int k = 0; k < 4; ++k) {
//                 std::cout << "(" << d[2*k] << "," << d[2*k+1] << ") ";
//             }
//             std::cout << ")";
//         }
//         std::cout << std::endl;
//     }

//     for (int i = 0; i < num_boxes_; ++i) {
//         const float* d = host_output_ + i * box_dim_;
//         total_candidates++;

//         // ===== 1. 目标置信度 =====
//         float obj_conf = sigmoid(d[8]);
        
//         // 🔍 降低阈值进行调试
//         if (obj_conf < 0.1f) continue;  // 先用0.1看看有多少候选
//         passed_obj_conf++;

//         // ===== 2. 提取关键点 =====
//         float lm640[8];
//         for (int k = 0; k < 8; ++k) {
//             lm640[k] = d[k];
//         }

//         // ===== 3. 颜色分支 =====
//         int best_color = 0;
//         float max_color_score = sigmoid(d[9]);
//         for (int c = 1; c < 4; ++c) {
//             float s = sigmoid(d[9 + c]);
//             if (s > max_color_score) {
//                 max_color_score = s;
//                 best_color = c;
//             }
//         }
        
//         // 过滤 Gray(2) 和 Purple(3)
//         if (best_color == 2 || best_color == 3) continue;
        
//         // 颜色过滤
//         if (detect_color >= 0 && best_color != detect_color) continue;
//         passed_color++;

//         // ===== 4. 类别分支 =====
//         int best_class = 0;
//         float max_cls_score = sigmoid(d[13]);
//         for (int c = 1; c < 9; ++c) {
//             float s = sigmoid(d[13 + c]);
//             if (s > max_cls_score) {
//                 max_cls_score = s;
//                 best_class = c;
//             }
//         }

//         // ===== 5. 总置信度 =====
//         float total_conf = obj_conf * max_cls_score;
        
//         // 🔍 调试输出 - 打印前20个通过初筛的
//         if (passed_final_conf < 20) {
//             std::cout << "候选[" << i << "] obj=" << obj_conf 
//                       << " color=" << best_color << "(" << max_color_score << ")"
//                       << " class=" << best_class << "(" << max_cls_score << ")"
//                       << " total=" << total_conf << std::endl;
//         }
        
//         if (total_conf < conf_threshold) continue;
//         passed_final_conf++;

//         Object obj;
//         obj.prob  = total_conf;
//         obj.color = best_color;
//         obj.label = best_class;

//         // ===== 6. 关键点映射 =====
//         for (int p = 0; p < 4; ++p) {
//             float x640 = lm640[2 * p + 0];
//             float y640 = lm640[2 * p + 1];

//             float x = x640 * scale_x;
//             float y = y640 * scale_y;

//             x = std::clamp(x, 0.0f, static_cast<float>(orig_w - 1));
//             y = std::clamp(y, 0.0f, static_cast<float>(orig_h - 1));

//             obj.landmarks[2 * p + 0] = x;
//             obj.landmarks[2 * p + 1] = y;
//         }

//         // ===== 7. 边界框 =====
//         float xs[4] = {obj.landmarks[0], obj.landmarks[2],
//                        obj.landmarks[4], obj.landmarks[6]};
//         float ys[4] = {obj.landmarks[1], obj.landmarks[3],
//                        obj.landmarks[5], obj.landmarks[7]};

//         float min_x = *std::min_element(xs, xs + 4);
//         float max_x = *std::max_element(xs, xs + 4);
//         float min_y = *std::min_element(ys, ys + 4);
//         float max_y = *std::max_element(ys, ys + 4);

//         obj.rect = cv::Rect_<float>(min_x, min_y,
//                                     max_x - min_x, max_y - min_y);

//         // ===== 8. 长宽比 =====
//         cv::Point2f p0(obj.landmarks[0], obj.landmarks[1]);
//         cv::Point2f p1(obj.landmarks[2], obj.landmarks[3]);
//         cv::Point2f p2(obj.landmarks[4], obj.landmarks[5]);
//         cv::Point2f p3(obj.landmarks[6], obj.landmarks[7]);

//         float top_len    = cv::norm(p0 - p3);
//         float bottom_len = cv::norm(p1 - p2);
//         float left_len   = cv::norm(p0 - p1);
//         float right_len  = cv::norm(p3 - p2);

//         obj.length = std::max({top_len, bottom_len, left_len, right_len});
//         obj.width  = std::min({top_len, bottom_len, left_len, right_len});
//         obj.ratio  = (obj.width > 1e-6f) ? obj.length / obj.width : 0.0f;

//         proposals.push_back(obj);
//         boxes.emplace_back(obj.rect);
//         scores.push_back(total_conf);
//     }

//     std::cout << "\n过滤统计:" << std::endl;
//     std::cout << "  总候选数: " << total_candidates << std::endl;
//     std::cout << "  通过目标置信度(>0.1): " << passed_obj_conf << std::endl;
//     std::cout << "  通过颜色过滤: " << passed_color << std::endl;
//     std::cout << "  通过最终置信度(>=" << conf_threshold << "): " << passed_final_conf << std::endl;
//     std::cout << "  NMS前候选数: " << proposals.size() << std::endl;

//     // ===== 9. NMS =====
//     std::vector<int> indices;
//     if (!boxes.empty()) {
//         cv::dnn::NMSBoxes(boxes, scores,
//                           conf_threshold, nms_threshold, indices);
//     }

//     for (int idx : indices) {
//         objects_.push_back(proposals[idx]);
//     }

//     std::cout << "  NMS后最终检测数: " << objects_.size() << std::endl;
    
//     // 输出最终检测结果
//     for (size_t i = 0; i < objects_.size(); ++i) {
//         const auto& obj = objects_[i];
//         std::cout << "  检测[" << i << "] 颜色=" << obj.color 
//                   << " 类别=" << obj.label 
//                   << " 置信度=" << obj.prob
//                   << " bbox=(" << obj.rect.x << "," << obj.rect.y 
//                   << "," << obj.rect.width << "," << obj.rect.height << ")"
//                   << std::endl;
//     }
//     std::cout << "======================================\n" << std::endl;
// }





// ---------------------------------------------------------------------------
// Destructor
// ---------------------------------------------------------------------------
TensorRtInfer::~TensorRtInfer() {
    if (host_input_)  { cudaFreeHost(host_input_);  host_input_  = nullptr; }
    if (host_output_) { cudaFreeHost(host_output_); host_output_ = nullptr; }
    if (gpu_input_)   { cudaFree(gpu_input_);        gpu_input_   = nullptr; }
    if (gpu_output_)  { cudaFree(gpu_output_);       gpu_output_  = nullptr; }
    if (context_)     { delete context_;             context_     = nullptr; }
    if (engine_)      { delete engine_;              engine_      = nullptr; }
    if (runtime_)     { delete runtime_;             runtime_     = nullptr; }
    if (stream_)      { cudaStreamDestroy(stream_);  stream_      = nullptr; }
}