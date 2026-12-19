# CQUE-RMvision2026

---

## 🖥️ 设备与环境

### 硬件设备
- **主机**：Intel NUC 雷神 i7-13600H / 16GB RAM / 1TB SSD（集成显卡）
- **摄像头**：海康威视 MV-CA013-A0UC

### 软件环境
- **操作系统**：Ubuntu 22.04 LTS
- **OpenCV**：4.13.0-dev
- **OpenVINO**：2024.0.0（安装流程见下文）

---

##  1. 自瞄检测识别系统架构

### 1.1 `hik_camera` ROS 包
- 功能：实时采集海康相机图像并发布到 `/image_raw`
- **输出格式**：`rgb8`（RGB, uint8, HWC）

---

### 1.2 `hk_calibration`
- 功能：订阅 `/image_raw`，用于相机标定（内参/畸变校正）

---

### 1.3 目标检测模型（YOLO11 + MobileNetV3）

#### 输入要求
- **尺寸**：`[1, 3, 640, 640]`（NCHW）
- **颜色通道**：**BGR**
- **数据类型**：float16，归一化至 `[0, 1]`

#### 输出说明（每目标 22 维 float32）
| 索引 | 含义 |
|------|------|
| 0–7  | 8 个关键点坐标（x₀,y₀,x₁,y₁,x₂,y₂,x₃,y₃）<br>顺序：左上 → 左下 → 右下 → 右上（绝对像素坐标） |
| 8    | 目标存在置信度（需 Sigmoid 激活） |
| 9–12 | 颜色得分：Red, Blue, Gray, Purple（需 Sigmoid） |
| 13–21| 类别得分：G, 1, 2, 3, 4, 5, O, Bs, Bb（需 Sigmoid） |

> **兵种映射**：
> - `0`: G（哨兵）  
> - `1–5`: 1~5号步兵  
> - `6`: O（前哨站）  
> - `7`: Bs（基地小装甲）  
> - `8`: Bb（基地大装甲）

#### 推理性能
- 后端：OpenVINO + Intel GPU
- 帧率：**稳定 ≥100 FPS**（纯推理）

---

### 1.4 `OpenVINO 推理模块：OpenvinoInfer`

#### 概述
轻量级 C++ 封装类，加载 OpenVINO IR 模型（`.xml` + `.bin`），自动完成预处理、推理与后处理。

#### 核心功能

✅ **自动预处理**
- 输入：`cv::Mat`（HWC, `CV_8UC3`, **RGB**，来自 `hik_camera`）
- 自动转换为 **BGR**
- 归一化：`/255.0` → `[0, 1]`
- 尺寸缩放：→ `640×640`
- 布局转换：HWC → NCHW（由 OpenVINO 预处理器完成）

✅ **高效推理**
- 支持设备：`"CPU"` / `"GPU"`
- 使用同步推理接口

✅ **后处理与过滤**
- Sigmoid 激活输出
- 置信度阈值：`0.65`
- **颜色过滤**：仅保留红（`color=0`）或蓝（`color=1`），跳过灰/紫
- **类别识别**：9 类兵种（G, 1–5, O, Bs, Bb）
- **NMS**：IoU 阈值 `0.45`，使用 `cv::dnn::NMSBoxes`

✅ **结构化输出（每个目标）**
- `label`：类别 ID（0=G, 1=1, ..., 8=Bb）
- `color`：**敌方装甲板颜色**（0=Red, 1=Blue）
- `prob`：综合置信度（`obj_conf × cls_conf`）
- `landmarks[8]`：8 点坐标（左上、左下、右下、右上）
- `rect`：外接矩形（`cv::Rect_<float>`）
- `length`, `width`, `ratio`：几何属性（用于后续筛选）

#### 使用示例
```cpp
auto infer = std::make_unique<OpenvinoInfer>(
    "/path/to/model.xml",
    "/path/to/model.bin",
    "GPU"  // 或 "CPU"
);

---




## 1.4detector_node 订阅imge/raw的图像调用ir模型进行识别，将识别结果发布到/detected/image

## 1.5track_node 订阅detected/image 的识别信息 进行目标追踪

##1.5solve_pnp 订阅detected/image的识别信息 输入四个2D点 image_armor_points.emplace_back(armor.left_light.bottom);  // [0]
image_armor_points.emplace_back(armor.left_light.top);     // [1]
image_armor_points.emplace_back(armor.right_light.top);    // [2]
image_armor_points.emplace_back(armor.right_light.bottom); // [3]
进行单目测距离，发布距离信息




使用指南：  

1、海康相机低曝光、高增益，光圈最大处往下拧一点  

2、烧饼使用模型时建议把置信度调高，避免误识别  

3、误识别一般只是闪过一帧，自瞄有连续三帧识别才锁敌的话问题不大   






**激活nuc上的gpu**  
```python  
mkdir neo  
cd neo  

wget https://github.com/intel/intel-graphics-compiler/releases/download/igc-1.0.13463.18/intel-igc-core_1.0.13463.18_amd64.deb  
wget https://github.com/intel/intel-graphics-compiler/releases/download/igc-1.0.13463.18/intel-igc-opencl_1.0.13463.18_amd64.deb  
wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-level-zero-gpu-dbgsym_1.3.25812.14_amd64.ddeb  
wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-level-zero-gpu_1.3.25812.14_amd64.deb  
wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-opencl-icd-dbgsym_23.09.25812.14_amd64.ddeb  
wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-opencl-icd_23.09.25812.14_amd64.deb  
wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/libigdgmm12_22.3.0_amd64.deb  
wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/ww09.sum  

sha256sum -c ww09.sum  
sudo dpkg -i *.deb  
```


**安装Openvino24**  
Step 1: Download the GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB. You can also use the following command  
```python
wget https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB  
```  
Step 2: Add this key to the system keyring
```python
sudo apt-key add GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB  
```  
Step 3: Add the repository via the following command
Ubuntu 22  
```python
echo "deb https://apt.repos.intel.com/openvino/2024 ubuntu22 main" | sudo tee /etc/apt/sources.list.d/intel-openvino-2024.list  
``` 
Step 4: Update the list of packages via the update command  
```python
sudo apt update  
```  
Step 5: Verify that the APT repository is properly set up. Run the apt-cache command to see a list of all available OpenVINO packages and components  
```python
apt-cache search openvino
```
Step 6: Install OpenVINO Runtime
```python
sudo apt install openvino-2024.0.0
```  


2024南部分区赛深圳大学VS哈尔滨工业大学（深圳）效果视频：  

链接：https://pan.baidu.com/s/1hkM0rZQneXRZiHC24oldig?pwd=RP24
提取码：RP24    

全国赛效果也挺好的，哨兵没看到误识别



rm_serial_driver
插入usb转ttl 终端输入 lsusb 能看到ch341 但是ls /dev/tty* 没有显示ttyUSB
可能是brltty（brltty是一个为盲人提供盲文终端支持的后台服务）抢占了usb串口设备
卸载brltty
sudo apt remove britty-setup
重新插拔usb转ttl模块

onnx2engine
trtexec --onnx=/path/to/your/model.onnx --saveEngine=/path/to/your/model.engine
trtexec --onnx=model.onnx --saveEngine=model.engine --fp16

