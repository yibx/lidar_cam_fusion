# lidar_cam_fusion

激光雷达 + 相机融合防碰撞程序。雷达走 **UDP 原始数据包**，相机走 **RTSP 视频流**，
按 `database / config / device / infer / channel / manager / publish` 七层拆分，相机链与雷达链各自独立成模块，
融合与告警是第三个模块，应用层只负责装配和生命周期。

程序内不存在任何模拟数据：没有假点云、没有假图像、没有假检测框，也没有"无模型时的替代检测"。
某个传感器不可用时只做**实测能力范围内的降级**。

## 1. 分层约定

| 层 | 职责 | 禁止做的事 |
| --- | --- | --- |
| `database` | 纯数据类型 + 少量不变式（`valid()`、`iou()`） | 读配置、开设备、起线程 |
| `config` | 一个模块的全部参数，含 JSON 解析与合法性校验 | 持有运行时状态 |
| `device` | 硬件链路：RTSP 会话、UDP 收包、协议解码、断线重连、时间戳 | 排队、推理、画图 |
| `infer` | 算法：TensorRT 推理、点云分割聚类、跟踪、投影、告警判决 | 开设备、起线程、写文件 |
| `channel` | 线程间唯一交接点，有界容量 + 丢旧策略 + 丢帧计数 | 解析数据、做业务判断 |
| `manager` | 起停线程、把 device→channel→infer→publish 串起来、周期状态输出 | 直接解包、直接画图 |
| `publish` | 结果的对外出口：订阅分发、告警落日志、可视化/存盘 | 反向调用上层 |

依赖方向只能自上而下（`manager → publish/infer/channel/device/config/database`），
CMake 里每个模块是一个独立 target，越界依赖会直接链接失败。

## 2. 目录结构

```
main.cpp                    参数 → 配置 → 日志 → 信号 → Application::run()
app/                        装配三个 manager，按顺序起停，1 Hz 状态输出
  app_config.h/.cpp         一份 JSON 拆成三段配置 + 命令行覆盖 + 全局校验
  application.h/.cpp        生命周期

common/infrastructure/      跨模块基础设施
  log / time_util / bounded_queue / metrics / signal_handler

camera/                     相机链（7 层，各自一目录）
  database/                 CameraFrame、Detection2D、CameraResult
  config/                   CameraConfig（RTSP、引擎、阈值、标签表）
  device/                   CameraDevice（RTSP 会话、超时、指数退避重连）
  infer/                    YoloEngine（TRT 张量）、CameraInfer（letterbox/NMS）、preprocess.cu
  channel/                  CameraChannel
  manager/                  CameraManager（采集线程 + 推理线程）
  publish/                  CameraPublisher

lidar/                      雷达链（7 层，各自一目录）
  database/                 LidarFrame、TrackedObject、LidarResult
  config/                   LidarConfig（端口、仰角表、ROI、分割、聚类、跟踪）
  device/                   VelodyneDecoder（包→点）、LidarDevice（socket、拼圈）
  infer/                    CloudProcessor（ROI/地面/降采样/聚类/OBB）、Tracker（EKF+匈牙利）、LidarInfer
  channel/                  LidarChannel
  manager/                  LidarManager（收包线程 + 推理线程）
  publish/                  LidarPublisher

fusion/                     融合与告警（同样七层）
  database/                 FusionObject、FusionResult、AlarmEvent、PipelineMode
  config/                   FusionConfig（配对容差、内参/外参、告警阈值、可视化）
  infer/                    Projection（8 角点投影）、FusionInfer（三种输入组合）、AlarmFilter（迟滞锁存）
  channel/                  PairChannel（按时间戳配对 + 单传感器降级）
  manager/                  ModeController（健康判定→模式）、FusionManager（线程与编排）
  publish/                  AlarmPublisher、VisualPublisher（图像叠加 / BEV）

tests/logic_selftest.cpp    无硬件自检（35 项）
config/fusion.json          唯一配置文件
weights/README.md           engine 导出说明
```

## 3. 数据流与线程

```
                    ┌──────────── camera/device ────────────┐
RTSP ──────────────►│ CameraDevice::grab  (重连/时间戳)     │
                    └──────────────┬───────────────────────┘
                                   ▼  camera/channel（有界，丢旧）
                    ┌──────────── camera/manager ───────────┐
                    │ capture thread → infer thread         │
                    │  camera/infer: letterbox → TRT → NMS  │
                    └──────────────┬───────────────────────┘
                                   ▼  camera/publish（订阅分发 + 最新快照）
UDP:2368 ──────────► lidar/device ──► lidar/channel ──► lidar/manager ──► lidar/infer ──► lidar/publish
                     (解码+拼圈)       (有界)          (收包+推理线程)    (聚类+跟踪)
                                                              │
                          fusion/channel: PairChannel ◄────────┘
                                   ▼
                    fusion/manager（单线程）：配对 → 融合/降级 → 告警判决 → 发布
```

线程共 5 条：相机采集、相机推理、雷达收包、雷达推理、融合。主线程 1 Hz 打印状态并等待 SIGINT/SIGTERM。

## 4. 依赖与构建

| 组件 | 版本要求 | 说明 |
| --- | --- | --- |
| OS | Ubuntu 20.04 / 22.04，或 JetPack 5 / 6 | 20.04 自带的 OpenCV 4.2 / PCL 1.10 也能编译 |
| CUDA | ≥ 11.4 | TensorRT 8.5/8.6 的官方二进制是 CUDA 11.8 构建，见 4.1 |
| TensorRT | **≥ 8.5（必需）** | 代码用 `enqueueV3` / `setTensorAddress`，低于 8.5 直接 `#error` |
| OpenCV | ≥ 4.2（建议 4.5+） | 4.5 起才有 RTSP 打开/读取超时属性；4.2 自动降级为不设超时并打 WARN，见 4.2 |
| PCL | ≥ 1.10 | `common io filters segmentation search` |
| Eigen3 | ≥ 3.3 | `find_package` 失败时会回退 `find_path`，仍找不到才 FATAL |
| nlohmann_json | **无需安装** | 已内置 `third_party/nlohmann/json.hpp`（3.11.3）；系统装了包则优先用系统的 |

```bash
sudo apt install build-essential cmake libeigen3-dev libpcl-dev libopencv-dev
# nlohmann-json3-dev 可装可不装，CMake 找不到时会自动用工程内置的单头文件
```

```bash
mkdir -p build && cd build
cmake .. -DTENSORRT_ROOT=/path/to/TensorRT       # 或 export TENSORRT_ROOT
make -j$(nproc)
```

之前若报 `Could not find a package configuration file provided by "nlohmann_json"`，那是因为旧版 CMakeLists 把它当成了必需包；现在 `find_package(nlohmann_json QUIET)` 找不到就创建 vendored 的 `INTERFACE` target 顶上去，控制台会打印 `nlohmann_json package not found, using third_party/nlohmann/json.hpp`，属正常信息。

### 4.1 TensorRT 8.5 / 8.6 的获取

官方 tar 已经不再提供不带 token 的公开直链（8.5.x 的 CDN 路径现在直接 404），按下面三条路线选一条：

**路线 A：8.6.1.6 + CUDA 11.8（推荐，链接实测可达）**

```bash
wget -c "https://developer.nvidia.com/downloads/compute/machine-learning/tensorrt/secure/8.6.1/tars/TensorRT-8.6.1.6.Linux.x86_64-gnu.cuda-11.8.tar.gz"
tar -xf TensorRT-8.6.1.6.Linux.x86_64-gnu.cuda-11.8.tar.gz -C ~/
export TENSORRT_ROOT=$HOME/TensorRT-8.6.1.6
export LD_LIBRARY_PATH=$TENSORRT_ROOT/lib:$LD_LIBRARY_PATH
$TENSORRT_ROOT/bin/trtexec --version          # 期望输出 TensorRT v8.6.1
```

- 该链接会 302 跳转到 `developer.download.nvidia.com` 并附带临时 token，`wget`/`curl` 默认跟随；若返回 403，改用浏览器直接下载同一链接。
- 目标机若装的是 CUDA 12，把文件名里的 `cuda-11.8` 换成 `cuda-12.0`，同一个版本号即可。
- 解压后 `lib/` 下有 `libnvinfer.so`、`libnvinfer_plugin.so` 等；CMake 找不到软链时会自动挑 `libnvinfer.so.*` 中带版本号的那个，不必手动建链。

**路线 B：8.5.x（只能走官网账号下载）**

TensorRT 8.5 GA（2023 年 8 月）已 EOL，公开 CDN 直链已下线。流程是：登录 <https://developer.nvidia.com/nvidia-tensorrt-8x-download> → 在 TensorRT 8.5.x 那一栏下载 `TensorRT-8.5.x.x.Linux.x86_64-gnu.cuda-11.8.tar.gz`（需要 NVIDIA Developer 账号，注册免费）。解压后的目录结构与 8.6 一致，同样 `export TENSORRT_ROOT=...` 即可，本工程在 8.5.3 上可直接编译运行。

**路线 C：不想碰依赖版本就用容器**

```bash
docker run --gpus all -it --rm -v $PWD:/ws -w /ws nvcr.io/nvidia/tensorrt:23.01-py3 bash
```

容器内已带匹配好的 CUDA + cuDNN + TensorRT（8.5 / 8.6 对应不同 tag，tag 与版本对照看 NGC 的 TensorRT 镜像页），`NvInfer.h` 与 `libnvinfer.so` 都在标准路径，`cmake ..` 不加 `-DTENSORRT_ROOT` 也能找到。Jetson 侧则直接用 JetPack 自带的 `/usr/src/tensorrt`（JetPack 5.1 是 TRT 8.5.2），无需下载。

**CUDA 11.5 与 TRT 8.5/8.6 的匹配（你当前环境的关键点）**

- TensorRT 8.5/8.6 官方只发布 **CUDA 11.8** 和 **12.x** 构建，没有 11.5 版本。
- 现在机器是 CUDA 11.5.119，只有两条路：
  1. 补装 CUDA 11.8 运行时（`sudo apt install cuda-cudart-11-8 libcudnn8`，驱动 ≥ 520.61.05），11.5 保留给别的项目，编译时 `-DTENSORRT_ROOT` 指到 8.6.1.6；
  2. 系统不动，全部在 `nvcr.io/nvidia/tensorrt` 容器里编译运行。
- 直接用 11.5 的 runtime 加载 8.6 的 `libnvinfer`，会在 `createInferRuntime` 或首次 `enqueueV3` 处报 CUDA driver / runtime 版本不匹配，这是必踩的坑，不是本工程的问题。

### 4.2 三个容易踩的编译问题

**PCL 点容器类型不匹配**

```text
lidar_device.cpp:105:24: error: cannot convert 'std::vector<pcl::PointXYZ>'
to 'std::vector<pcl::PointXYZ, Eigen::aligned_allocator<pcl::PointXYZ> >&'
```

PCL 1.11 起 `PointCloud<>::points` 的容器类型是 `std::vector<PointT, Eigen::aligned_allocator<PointT>>`（PCL 内部用 `VectorType` 表示），和裸 `std::vector<PointT>` 是**不同类型**，不能直接 `swap`。工程里已经用 `lcf::lidar::PointVector = Cloud::VectorType` 统一定义，`VelodyneDecoder::decode`、`LidarDevice::pending_`、自检代码全部用这个别名，因此不会出现该错误。自己往 `cloud->points` 塞数据时也别写成 `std::vector<PointT>`。

**TensorRT 头文件刷出上百条 deprecated 警告**

`IPluginV2`、`IGpuAllocator::free`、`IExecutionContext::destroy` 这些是 TRT 8.5 自己标记弃用的接口，不是工程代码的问题。CMake 已把 TensorRT / CUDA 的 include 目录标成 `SYSTEM`，`-Wall -Wextra` 只针对本工程代码，这些警告不会再出现。手动编译时对应加 `-isystem $TENSORRT_ROOT/include`。

**`trtexec` 报 libcudnn.so.8 找不到**

TensorRT tar 不自带 cuDNN，需要单独装 8.6.0（CUDA 11.x 版）。装完 `sudo ldconfig`，用 `ldconfig -p | grep libcudnn` 确认。

### 4.3 OpenCV 4.2（Ubuntu 20.04 默认版）说明

`cv::CAP_PROP_OPEN_TIMEOUT_MSEC` / `READ_TIMEOUT_MSEC` 是 OpenCV 4.5 才引入的属性。`camera/device/camera_device.cpp` 用 `CV_VERSION` 宏做条件编译：4.5 及以上才设置这两个属性，4.2 走 `#else` 分支并在日志里提示 "OpenCV 4.2.0 has no stream timeout properties"，其余逻辑（TCP 传输、重连退避）完全一致。因此 20.04 不升级 OpenCV 也能跑，只是卡流时依赖 `read_timeout` 之外的重连机制。

Jetson 建议显式指定架构，避免编译无关 kernel：

```bash
cmake .. -DCMAKE_CUDA_ARCHITECTURES=87           # Orin；Xavier 用 72
```

产物：`lidar_cam_fusion`，以及开启 `-DBUILD_TESTS=ON` 时的 `logic_selftest`。

## 5. 运行

```bash
./lidar_cam_fusion                                   # 用 config/fusion.json 的默认路径
./lidar_cam_fusion -c /etc/fusion.json
./lidar_cam_fusion --lidar-only                      # 只有雷达的部署
./lidar_cam_fusion --camera-only                     # 只有相机的部署
```

`--lidar-only` / `--camera-only` 只是把对应模块的 `enabled` 置 false，配置校验、模式机、可视化仍然一致。

## 6. 配置要点

| 段 | 关键项 | 说明 |
| --- | --- | --- |
| `lidar` | `port` / `bind_ip` | Velodyne 默认 2368，目的地址通常 192.168.1.201 |
| | `vertical_angles_deg` | 16 个通道仰角，默认 VLP-16 表；换雷达头只改这里 |
| | `roi_*` | 雷达系裁剪框（x 前、y 左、z 上） |
| | `ground_*` | 地面分割：垂直平面模型 + 轴向容差，抗墙面误判 |
| | `cluster_*` | 聚类半径随点数自适应，`cluster_density_reference` 是参考密度 |
| | `latency_ms` | 半圈时间戳的补偿量，见第 7 节 |
| `camera` | `rtsp_url` / `rtsp_transport` | `tcp` 抗丢包（默认），`udp` 时延更低；日志中凭据自动打码 |
| | `open_timeout_ms` / `read_timeout_ms` | 打开超时与读超时，避免卡死在无流状态 |
| | `engine_path` / `class_names` | 模型与标签表；标签也可用 `label_file` 提供 |
| | `latency_ms` | 采集到时间戳的补偿量 |
| `fusion` | `time_tolerance` | 配对容差，默认 0.08 s |
| | `iou_threshold` | 3D 投影框与 2D 框的匹配门限 |
| | `alarm_distance` / `alarm_reset_distance` | 告警与复位距离，后者必须更大（迟滞） |
| | `camera_matrix` / `lidar_to_camera` | 9 个内参与 16 个外参，行优先 |
| | `sensor_timeout_sec` / `warmup_sec` | 健康判定超时与启动观察窗 |
| | `save_interval` / `save_directory` | >0 时每 N 帧落一张标注图 |

坐标系：雷达系 x 前、y 左、z 上；相机系 x 右、y 下、z 前。默认 `lidar_to_camera` 即 `[[0,-1,0,0],[0,0,-1,0],[1,0,0,0],[0,0,0,1]]`。

## 7. 时间同步与现场标定

所有时间戳都打在 `steady_clock` 上，不受 NTP 校时跳变影响；两个采集链各自有固定延迟，需要标定：

1. 让目标以已知速度横穿视场，观察融合画面里 3D 框与 2D 框的错位方向；
2. 框**超前**于图像 → 该传感器时间戳偏早，调大对应 `latency_ms`；
3. 反复到运动过程中两框始终贴合（残差小于一帧）为止，写回配置；
4. 雷达时间戳取整圈中点，因此 `lidar.latency_ms` 不应设成整圈时长。

## 8. 模式与告警

模式由 `fusion/manager/ModeController` 决定，健康判据是"已启用且在 `sensor_timeout_sec` 内有过结果"：

| 模式 | 条件 | 行为 |
| --- | --- | --- |
| `warmup` | 启动后 `warmup_sec` 内 | 只统计，不输出 |
| `fusion` | 两路健康 | 时间配对 + 投影 IoU 匹配 + 真实距离 |
| `lidar_only` | 相机不健康 | 雷达检测跟踪 + 真实测距，可视化切 BEV 俯视图 |
| `camera_only` | 雷达不健康 | YOLO + 针孔估距，框占画面过高时改报"过近"而非假距离 |
| 保持 | 两路都不健康 | 保持上一模式，不抖动 |

告警对每个稳定身份（雷达为 track id，相机单模式为帧间 IoU 继承的负 id）：

1. 进入 `alarm_distance` → 触发一次；
2. 停留在区内不重复；
3. 超过 `alarm_reset_distance` → 复位；
4. 再次进入才产生下一次；
5. 目标消失超过 `alarm_stale_sec` 后清理状态。

## 9. 自检

```bash
cmake .. -DBUILD_TESTS=ON && make -j$(nproc) && ./logic_selftest
```

覆盖：匈牙利关联（方阵/长阵）、Velodyne 包解码（方位/仰角/坐标符号/坏包拒绝）、跟踪速度收敛与 id 分配、
配对容差与降级、单目测距、告警锁存与复位、模式机切换。全部不需要相机、雷达与 GPU。

## 10. 扩展点

| 需求 | 改动位置 |
| --- | --- |
| 换雷达型号（不同包结构） | 只改 `lidar/device/VelodyneDecoder`：把 UDP 包拆成 `(方位, 仰角, 距离)` 塞进 `points`，拼圈/时间戳/后续链路不动 |
| 换相机或改编码 | 只改 `camera/device/CameraDevice`（协议与重连），上面各层只认 `CameraFrame` |
| 换检测模型 | 只改 `camera/infer/YoloEngine` 的 I/O 张量假设与 `CameraInfer::decode`（支持 `[1,4+C,N]` 与 `[1,N,4+C]` 两种布局） |
| 告警接入 PLC / 蜂鸣器 / HTTP | 在 `fusion/publish/AlarmPublisher::subscribe` 挂处理器，业务层不动 |
| 增加第二路相机 | 复制 `camera/` 为一组实例，`Application` 里多建一个 manager，融合层按 `id` 区分 |

## 11. 上线检查清单

- [ ] 三种部署（融合 / 纯雷达 / 纯相机）分别启动，日志里的模式与实际接线一致
- [ ] 拔网线、关相机，确认立即降级、进程不退出、恢复后自动回到 `fusion`
- [ ] 同一目标接近只报一次警；离开复位后再进入可再次报警
- [ ] `camera_matrix`、`lidar_to_camera` 现场标定，静止目标 3D 框与图像框贴合
- [ ] 按第 7 节标定两路 `latency_ms`，运动目标两框不脱开
- [ ] `camera: queue drop`、`lidar: drop`、`pair drop` 长期为 0（非 0 说明处理跟不上）
- [ ] 72 小时压测，观察 RSS 与显存是否平稳
