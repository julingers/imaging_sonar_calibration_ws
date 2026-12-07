# Imaging Sonar Calibration

相机与成像声呐外参标定的 ROS 1 catkin 工作空间。此仓库根目录就是工作空间，项目包通过 Git 子模块管理。

## 目录

```text
.
├── Dockerfile                       # 固定 ROS Noetic / amd64 基础镜像
├── README.md
├── LICENSE.txt
└── src/
    ├── imaging_sonar_calibration/    # 独立 Git 子模块
    │   ├── scripts/                  # bag 转换与 GUI
    │   ├── src/                      # 标定算法
    │   ├── config/                   # 相机内参
    │   ├── notebooks/                # 原作者分析示例
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   └── setup.py
    └── third_party/
        ├── charuco_utils/
        ├── apl_msgs/
        └── marine_acoustic_msgs/
```

`src/imaging_sonar_calibration` 是独立仓库，父仓库只记录它的固定提交。`third_party` 的三个依赖包仍直接由父仓库管理。`build/`、`devel/`、`install/`、bag、标注、日志均不提交 Git。

首次获取完整工作空间：

```bash
git clone --recurse-submodules git@github.com:julingers/imaging_sonar_calibration_ws.git
```

已 clone 的工作空间执行 `git submodule update --init --recursive`。切换父仓库提交后也执行该命令，将子模块切换到对应版本。

修改项目包时，先在 `src/imaging_sonar_calibration` 中提交并推送，再回到工作空间根目录执行 `git add src/imaging_sonar_calibration`，提交并推送更新后的子模块引用。

## 构建：已有 Ubuntu 20.04 / ROS Noetic 环境

在 `jl_amd64` 内也可按以下步骤执行。使用系统 Python 3，不使用 Conda 或 pip OpenCV。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake \
  python3-cycler python3-matplotlib python3-numpy python3-opencv \
  python3-pyqt5 python3-scipy python3-yaml \
  ros-noetic-cv-bridge ros-noetic-genmypy ros-noetic-image-geometry \
  ros-noetic-rosbag-migration-rule ros-noetic-tf

# 将路径换成实际 clone 的目录；容器内示例：
cd /jl/imaging_sonar_calibration_ws
source /opt/ros/noetic/setup.bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -j4
source devel/setup.bash
```

root 用户执行时去掉 `sudo`。每个新终端需要重新 source 当前工作空间的 `devel/setup.bash`。如需检查声明的依赖，可运行 `rosdep check --from-paths src --ignore-src --rosdistro noetic`。

## 构建：独立 Docker 环境

基础镜像固定为官方 ROS Noetic / Ubuntu 20.04 的 linux/amd64 摘要，避免标签漂移。

```bash
docker build -t imaging-sonar-calibration:reproducible .
docker run --rm -it \
  -v /你的数据目录:/data \
  -v /你的输出目录:/results \
  imaging-sonar-calibration:reproducible
```

镜像入口会加载编译好的工作空间。Docker 构建需要访问 Docker Hub 和 Ubuntu/ROS apt 源；系统包通过这些源安装，并非离线或逐字节锁定的系统镜像。交互式 GUI 还需配置主机 X11 授权；离屏验证可设置 `QT_QPA_PLATFORM=offscreen`。

## 生成 GUI bag

先构建并加载环境，再运行：

```bash
rosrun imaging_sonar_calibration prepare_gui_bags.py \
  /你的原始bag目录 \
  --camera-info "$(rospack find imaging_sonar_calibration)/config/camera_640x480_underwater.yaml" \
  --output-dir /你的新bag输出目录 \
  --slop-ms 35
```

也可传入一个或多个 `.bag` 文件。默认输入话题为 `/usb_cam/image_raw` 和 `/sonar_oculus_node/ping`，可通过 `--camera-topic`、`--ping-topic` 修改。输入目录只搜索当前层的 `.bag`，不递归。

处理规则：

- 按声呐时间顺序，为每帧匹配阈值内最近且未使用的相机帧；`35 ms` 是最大允许时间差，不是固定时间偏移。
- 保留原图像像素和两台传感器的 `header.stamp`，填充有效 `CameraInfo`，不预先去畸变。
- 角度为原始 `bearings * pi / 18000`，保留非均匀波束角。距离使用采样中心 `(index + 0.5) * range_resolution`，未做实测距离偏移修正。
- 原始 Oculus 强度按距离×波束解码，再按官方旧版 `SonarImage` 的波束优先顺序序列化。仅支持当前驱动使用的紧密排列单字节强度数据。
- 为适配 GUI 顺序配对，bag 记录时间依次为声呐时间、加 1 ns 的 CameraInfo、加 2 ns 的相机图像；采集时间戳不修改。
- 输出 `*_gui_35ms.bag`（阈值改变时名称相应改变）、配对 CSV 和 `summary.json`。已存在的输出不会覆盖；中断时留下 `.partial.bag`，排查后使用新的输出目录重新运行。

输出话题与 GUI 默认值一致：

```text
/raven/stereo/left/image_raw     sensor_msgs/Image
/raven/stereo/left/camera_info   sensor_msgs/CameraInfo
/raven/oculus/sonar_image        marine_acoustic_msgs/SonarImage
```

`config/camera_640x480_underwater.yaml` 是本次相机在 640×480 下的初步水下内参，训练重投影 RMS 约 1.672 px，并非其他相机的通用配置。更换相机、焦距或分辨率需重新标定。GUI 用原图和 K、D 估计标定板位姿，因此不应在输入已去畸变图像时继续使用原始 D。

## 使用 GUI

```bash
rosrun imaging_sonar_calibration sonar_calibration_gui.py \
  /你的标注输出目录/session01 \
  /你的新bag输出目录/文件名_gui_35ms.bag
```

使用 `Next` / `Next10` 选帧，在 Raw Sonar Image 点击已确定编号的螺栓回波并输入编号，检查投影后点击 `Mark Good`。不同 bag 建议使用不同输出目录；`Prev Good` / `Next Good` 回看已保存帧。标点自动保存，`Mark Good` 还会保存该帧图像和声呐消息，`Print` 导出面板图片。

靶标默认为 DICT_4X4_250、11×8 格、格长 45 mm、标记边长 33.75 mm。螺栓编号和黑格位置在包内 `src/imaging_sonar_calibration/calibration.py` 的 `init_charuco_sonar()` 中定义，必须与实物一致。GUI 解码遵循官方旧消息顺序，并使用真实波束角度绘图。

当前 GUI 逐帧求解外参，尚不包含跨帧、跨 bag 联合优化及最终外参导出。请保存 Good 帧和标注供后续联合求解。

## 固定的第三方源码

| 包 | 上游 | 固定提交 | 本地兼容修改 |
|---|---|---|---|
| charuco_utils | https://gitlab.com/apl-ocean-engineering/camera_calibration/charuco_utils | `52b827e631ed57927748d3e484a87929cf707057` | 补全 ROS 依赖声明和导出 |
| apl_msgs | https://gitlab.com/apl-ocean-engineering/apl_msgs | `5bca5c0d518702ad881f5cf711dee74461619be5` | 无 |
| marine_acoustic_msgs | https://github.com/apl-ocean-engineering/marine_msgs | `88e39b6da082098d70015b504bc58873e2b023b9` | 恢复下述旧版 SonarImage 消息及 CMake 注册 |

`SonarImage.msg` 来自 marine_msgs 提交 `129e1e0f04000397eb91cf812ada04904987ed94` 的 `acoustic_msgs/msg/SonarImage.msg`，保持字段定义，包名为 `marine_acoustic_msgs`。消息 MD5 为 `62647765b51de3c2787ea163fd007d52`。新版上游不再包含此消息，不能直接用上游 main 替换当前兼容包。

保留第三方包的说明和许可证；apl_msgs 的许可证声明见其 package.xml。本项目源自 University of Washington Applied Physics Laboratory 的 imaging_sonar_calibration，许可证见根目录 LICENSE.txt。

验证环境：Ubuntu 20.04、ROS Noetic、Python 3.8；OpenCV `4.2.0+dfsg-5`、SciPy `1.3.3-3build1`、Matplotlib `3.1.2-1ubuntu4`、PyQt5 `5.14.1+dfsg-3build1`。不要直接升级到现代 OpenCV 后继续假定旧版 ChArUco 板约定不变。
