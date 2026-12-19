#include "TensorRtInfer.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cuda_runtime.h>
#include <NvInfer.h>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

// Logger instance (one definition here, extern declaration in .hpp)
Logger gLogger;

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
    if (cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking) != cudaSuccess)
        throw std::runtime_error("Failed to create CUDA stream");

    // ── TensorRT 10: enumerate I/O tensors by name ──
    // YOLO11 pose export: input="images"  output="output0"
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
        if (mode == nvinfer1::TensorIOMode::kOUTPUT)
            output_name_ = name;
    }

    // ── Parse output dimensions ──
    // YOLO11 pose: (1, 37, 8400)
    //   37 = 4 bbox + 21 classes + 4 keypoints * (x,y,v)
    //   8400 = 80*80 + 40*40 + 20*20 anchors
    {
        nvinfer1::Dims out_dims = engine_->getTensorShape(output_name_.c_str());
        if (out_dims.nbDims == 3 && out_dims.d[1] == 37 && out_dims.d[2] == 8400) {
            box_dim_ = out_dims.d[1];
            num_boxes_ = out_dims.d[2];
        } else if (out_dims.nbDims == 3 && out_dims.d[1] == 8400 && out_dims.d[2] == 37) {
            throw std::runtime_error(
                "YOLO11 output is [1,8400,37]; re-export with output [1,37,8400]");
        }
    }
    std::cout << "[TensorRtInfer] num_boxes=" << num_boxes_
              << "  box_dim=" << box_dim_ << std::endl;
    if (box_dim_ != 37 || num_boxes_ != 8400) {
        throw std::runtime_error(
                  "Unsupported YOLO11 pose output: expected [1,37,8400]");
    }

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
    if (!context_->setTensorAddress(output_name_.c_str(), gpu_output_))
        throw std::runtime_error("setTensorAddress failed for output tensor");

    std::cout << "[TensorRtInfer] Initialized successfully." << std::endl;
}

// ---------------------------------------------------------------------------
// Preprocess: BGR HWC uint8 -> RGB letterbox 640 -> CHW float32 [0,1]
// YOLO11 was trained with RGB + letterbox(114), not BGR direct resize.
// ---------------------------------------------------------------------------
void TensorRtInfer::preprocess(const cv::Mat& img_bgr, int detect_color) {
    cv::Mat input_img = img_bgr;
    roi_offset_x_ = 0;
    roi_offset_y_ = 0;
    if (use_roi_) {
        cv::Rect roi = roi_;
        if (roi.width < 0) roi.width = img_bgr.cols;
        if (roi.height < 0) roi.height = img_bgr.rows;
        roi &= cv::Rect(0, 0, img_bgr.cols, img_bgr.rows);
        if (roi.width > 0 && roi.height > 0) {
            input_img = img_bgr(roi);
            roi_offset_x_ = roi.x;
            roi_offset_y_ = roi.y;
        }
    }

    const int w = input_img.cols;
    const int h = input_img.rows;
    scale_ = std::min(static_cast<float>(IMAGE_WIDTH) / w,
                      static_cast<float>(IMAGE_HEIGHT) / h);

    const int new_w = static_cast<int>(std::round(w * scale_));
    const int new_h = static_cast<int>(std::round(h * scale_));
    const int pad_x = (IMAGE_WIDTH - new_w) / 2;
    const int pad_y = (IMAGE_HEIGHT - new_h) / 2;
    pad_x_ = static_cast<float>(pad_x);
    pad_y_ = static_cast<float>(pad_y);

    cv::resize(input_img, resized_buffer_, cv::Size(new_w, new_h));

    // BGR image: channel 2 is red. Enhance only when detecting red targets.
    if (detect_color == 0) {
        constexpr double red_gain = 2.00;
        std::vector<cv::Mat> bgr_channels;
        cv::split(resized_buffer_, bgr_channels);
        cv::Mat enhanced_red;
        bgr_channels[2].convertTo(enhanced_red, CV_8U, red_gain, 0.0);
        bgr_channels[2] = enhanced_red;
        cv::merge(bgr_channels, resized_buffer_);
    }

    if (canvas_buffer_.rows != IMAGE_HEIGHT ||
        canvas_buffer_.cols != IMAGE_WIDTH ||
        canvas_buffer_.type() != CV_8UC3) {
        canvas_buffer_.create(IMAGE_HEIGHT, IMAGE_WIDTH, CV_8UC3);
    }
    canvas_buffer_.setTo(cv::Scalar(114, 114, 114));
    resized_buffer_.copyTo(
        canvas_buffer_(cv::Rect(pad_x, pad_y, new_w, new_h)));

    // Fast HWC BGR u8 -> NCHW RGB float32 blob.
    cv::dnn::blobFromImage(
        canvas_buffer_, input_blob_, 1.0 / 255.0,
        cv::Size(IMAGE_WIDTH, IMAGE_HEIGHT), cv::Scalar(),
        true, false, CV_32F);
    std::memcpy(
        host_input_, input_blob_.ptr<float>(),
        1ULL * 3 * IMAGE_HEIGHT * IMAGE_WIDTH * sizeof(float));
}

void TensorRtInfer::setROI(bool enable, int x, int y, int width, int height) {
    use_roi_ = enable;
    roi_ = cv::Rect(x, y, width, height);
}

// ---------------------------------------------------------------------------
// Inference
// ---------------------------------------------------------------------------
void TensorRtInfer::infer(const cv::Mat& img_bgr, int detect_color) {
    objects_.clear();
    if (img_bgr.empty()) return;

    const int orig_w = img_bgr.cols;
    const int orig_h = img_bgr.rows;

    preprocess(img_bgr, detect_color);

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
// Postprocess: decode YOLO11 pose output [1, 37, 8400]
//
// Output layout (channel-major):
//   [0:4]    bbox cx, cy, w, h in 640x640 letterbox pixels
//   [4:25]   21 class scores (already sigmoid)
//   [25:37]  4 keypoints * (x, y, v), absolute 640 letterbox pixels
//
// Class mapping (21 classes):
//   class = color * 7 + vehicle
//   color:   0 Red, 1 Blue, 2 Gray
//   vehicle: 0 sentry, 1..4, 5 outpost, 6 base
//
// CQUE internal IDs:
//   0 G, 1..4, 6 O, 8 Bb (base -> 8 so is_large works)
// ---------------------------------------------------------------------------
void TensorRtInfer::postprocess(int orig_w, int orig_h, int detect_color) {
    const float conf_threshold = prob_threshold_;
    const float nms_threshold  = nms_threshold_;
    constexpr int class_count = 21;

    if (box_dim_ != 37 || num_boxes_ != 8400) {
        std::cerr << "[TensorRtInfer] ERROR: expected [1,37,8400], got box_dim="
                  << box_dim_ << " num_boxes=" << num_boxes_ << std::endl;
        return;
    }

    auto at = [&](int anchor, int channel) -> float {
        return host_output_[channel * num_boxes_ + anchor];
    };

    proposals_.clear();
    nms_boxes_.clear();
    nms_scores_.clear();
    proposals_.reserve(64);
    nms_boxes_.reserve(64);
    nms_scores_.reserve(64);

    for (int i = 0; i < num_boxes_; ++i) {
        // ===== 1. 21-class score (no separate objectness) =====
        int best_class = 0;
        float best_score = at(i, 4);
        for (int c = 1; c < class_count; ++c) {
            float s = at(i, 4 + c);
            if (s > best_score) {
                best_score = s;
                best_class = c;
            }
        }
        if (best_score < conf_threshold) continue;

        // ===== 2. keypoints [25:37] =====
        float lm640[8];
        bool visible = true;
        for (int p = 0; p < 4; ++p) {
            lm640[2 * p + 0] = at(i, 25 + 3 * p + 0);
            lm640[2 * p + 1] = at(i, 25 + 3 * p + 1);
            if (at(i, 25 + 3 * p + 2) < 0.5f) visible = false;
        }
        if (!visible) continue;

        // ===== 3. split class into color + vehicle =====
        const int color   = best_class / 7;
        const int vehicle = best_class % 7;
        if (detect_color >= 0 && color != detect_color) continue;

        int label;
        if (vehicle <= 4) label = vehicle;
        else if (vehicle == 5) label = 6;  // outpost
        else label = 8;                    // base -> Bb

        Object obj;
        obj.prob  = best_score;
        obj.color = color;
        obj.label = label;

        // ===== 4. letterbox 640 -> original image =====
        for (int p = 0; p < 4; ++p) {
            float x = (lm640[2 * p + 0] - pad_x_) / scale_ + roi_offset_x_;
            float y = (lm640[2 * p + 1] - pad_y_) / scale_ + roi_offset_y_;
            x = std::clamp(x, 0.0f, static_cast<float>(orig_w - 1));
            y = std::clamp(y, 0.0f, static_cast<float>(orig_h - 1));
            obj.landmarks[2 * p + 0] = x;
            obj.landmarks[2 * p + 1] = y;
        }

        // ===== 5. bbox from 4 points =====
        float xs[4] = {obj.landmarks[0], obj.landmarks[2],
                       obj.landmarks[4], obj.landmarks[6]};
        float ys[4] = {obj.landmarks[1], obj.landmarks[3],
                       obj.landmarks[5], obj.landmarks[7]};
        float min_x = *std::min_element(xs, xs + 4);
        float max_x = *std::max_element(xs, xs + 4);
        float min_y = *std::min_element(ys, ys + 4);
        float max_y = *std::max_element(ys, ys + 4);
        obj.rect = cv::Rect_<float>(min_x, min_y, max_x - min_x, max_y - min_y);

        // ===== 6. edge lengths =====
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

        proposals_.push_back(std::move(obj));
        nms_boxes_.emplace_back(proposals_.back().rect);
        nms_scores_.push_back(best_score);
    }

    // ===== 7. NMS =====
    std::vector<int> indices;
    if (!nms_boxes_.empty()) {
        cv::dnn::NMSBoxes(
            nms_boxes_, nms_scores_, conf_threshold, nms_threshold, indices);
    }
    objects_.reserve(objects_.size() + indices.size());
    for (int idx : indices) objects_.push_back(std::move(proposals_[idx]));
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
