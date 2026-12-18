# patrol-bot-ros2

面向**零 ROS 2 / 无 GPU 最小闭环 → Gazebo Harmonic 3D 仿真 → OriginBot RDK X5 实物真车**三模同构切换的智能巡检与视觉检视机器人工作空间（ROS 2 Jazzy / Humble 双发行版兼容）。

上层 SLAM、Nav2、视觉检测、PD 视觉伺服与巡检任务状态机在三种模式下保持 **0 行改动**，仅通过 Launch 参数与 YAML Profile 切换底层执行与传感后端。

> [!NOTE]
> **仓库定位说明**：本仓库为独立可运行的工程与项目文档导出仓（仅包含 `ros2_ws/`、`project_docs/00`–`04` 与 CI 工作流）。完整的 **47 份 ROS 2 系统课 PDF 逐句精读笔记与原始提取索引** 存放于独立的配套学习归档库中，未随本工程仓库打包（本仓库也不包含任何受版权保护的原始课程 PDF/ZIP 或镜像文件）。

---

## 一、已验证状态与 Honest 目标环境边界

以下指标来自 `2026-12-18` 的实际运行与独立核验日志（详情见 [project_docs/03_仿真运行与联调验证日志.md](project_docs/03_仿真运行与联调验证日志.md)）：

- **纯 Python 无头闭环（零 ROS 2 / 零 OpenCV）**：`python ros2_ws/run_mock_demo.py --json` 在宿主机 Python 3.11.5 与容器 Python 3.12.3 双端通过（`overall_pass: true`、`6/6` 航点、`4/4` 色标、`0` 碰撞、`dist=21.066m`、`home_err=0.208m`）。
- **7 包 `colcon build`（`ros:jazzy-ros-base`）**：PASS（全量 `71.33s`，修复后增量重编 `9.46s`）。
- **单元测试与自定义接口**：`6/6` 自定义 `msg`/`srv`/`action` 通过 `ros2 interface show` 核验；`pytest` **`46 passed in 80.84s`**（`patrol_core` 32 + `patrol_vision` 14），修复后契约复测 `4 passed in 4.99s`。
- **8 节点实时 ROS 2 Jazzy 栈（`ROS_DOMAIN_ID=77`，`use_sim_time:=true`）**：8/8 节点在线、11/11 话题、7/7 TF2 坐标变换、3 个 Service、`/patrol/inspect` Action（空目标拒绝 / 2 航点 35 帧反馈完成 / 取消）、`/cmd_vel` 速度仲裁与 `0.5s` 超时归零、`rosbag2` MCAP 录制（修复前 40 条 / 修复后 60 条）全部通过。
- **缺陷修复**：修复课程原代码 **6 个真实 Bug**，并在多节点实时联调中捕获并修复 **4 项集成缺陷**（`spawn_x/y/yaw` 参数名对齐、`publish_clock` 防死锁透传、`/robot_status` 唯一发布者、`/hardware/set_actuator` 唯一服务端及 `mode`/`waypoints_file` 声明）。
- **待目标环境补充验证（如实说明）**：
  - 直接执行 `bringup.launch.py` 需使用 `ros2_ws/docker/Dockerfile` 的 `--target test` 镜像（裸 `ros:jazzy-ros-base` 缺少 `xacro` 与 `joint_state_publisher`）。
  - Gazebo Harmonic 物理仿真、Nav2、SLAM（Cartographer / `slam_toolbox`）、RViz2、`cv_bridge` 需在 Ubuntu 24.04 / WSL2 Ubuntu 24.04 或 `--target full` 镜像运行。
  - OriginBot RDK X5 真车联调（`mode:=real`）需在真实硬件与 Ubuntu 22.04 + ROS 2 Humble 上位机按 [04_实物硬件迁移指南_OriginBot.md](project_docs/04_实物硬件迁移指南_OriginBot.md) 执行。

---

## 二、目录结构

```text
patrol-bot-ros2/
├── .github/workflows/ci.yml       # Python 3.11/3.12 独立演示 + ROS 2 Jazzy 容器编译与 pytest 矩阵
├── project_docs/                  # 项目设计、环境准备、逐文件教程、验证日志与真车迁移指南（00–04）
│   ├── 00_项目总设计_架构与论文依据.md
│   ├── 01_环境准备与从零搭建步骤.md
│   ├── 02_逐文件代码编写教程.md
│   ├── 03_仿真运行与联调验证日志.md
│   └── 04_实物硬件迁移指南_OriginBot.md
├── ros2_ws/                       # ROS 2 Jazzy / Humble 双版本兼容工作空间（7 个功能包）
│   ├── run_mock_demo.py           # 零 ROS 2 / 零 Gazebo 独立闭环演示入口
│   ├── docker/                    # 多阶段 Dockerfile（test / full）与 docker-compose.yml
│   └── src/
│       ├── patrol_interfaces/     # 自定义 msg (2) / srv (3) / action (1)
│       ├── patrol_description/    # 模块化 URDF/Xacro（wheel_separation=0.1078m）、ros2_control 桩与 RViz2
│       ├── patrol_core/           # 纯 Python 内核 + 6 个 ROS 2 节点 + 8 个单元测试文件
│       ├── patrol_vision/         # 自适应 HSV 色标/巡线 + QR/AprilTag + PD 视觉伺服 + 4 个测试文件
│       ├── patrol_gazebo/         # patrol_office.sdf 室内世界 + 修复版 ros_gz_bridge_patrol.yaml
│       ├── patrol_navigation/     # Cartographer / slam_toolbox + Jazzy/Humble 双版本 Nav2 参数
│       └── patrol_bringup/        # 4 个硬件/仿真 Profile YAML + CycloneDDS + 统一 bringup / rosbag2
├── .gitignore
├── LICENSE                        # 仓库根目录 MIT 许可证（2026 苏炜炜）
└── README.md
```

---

## 三、项目文档导览（`project_docs/00`–`04`）

| 文档 | 内容说明 |
| :--- | :--- |
| [00_项目总设计_架构与论文依据.md](project_docs/00_项目总设计_架构与论文依据.md) | 总体分层架构、Jazzy/Humble 双发行版差异对照、课程 6 个真实 Bug 修复清单与权威论文依据 |
| [01_环境准备与从零搭建步骤.md](project_docs/01_环境准备与从零搭建步骤.md) | 原始开发机与 Docker 实测记录，以及 Ubuntu 原生 / Docker / WSL2 三套搭建手册 |
| [02_逐文件代码编写教程.md](project_docs/02_逐文件代码编写教程.md) | 从空文件夹到 7 个功能包 + Docker 全栈的 Step 0～10 逐文件实现教程 |
| [03_仿真运行与联调验证日志.md](project_docs/03_仿真运行与联调验证日志.md) | `ros:jazzy-ros-base` 容器内 7 包编译、`pytest`、8 节点话题/服务/动作/`rosbag2` MCAP 验证日志 |
| [04_实物硬件迁移指南_OriginBot.md](project_docs/04_实物硬件迁移指南_OriginBot.md) | 从仿真平滑迁移到 OriginBot（RDK X5 + Humble）与通用 `ros2_control` 真车的标定与排障指南 |

---

## 四、快速上手

### 方式 1：零 ROS 2 / 零 Docker 运行纯 Python 闭环演示

仅需安装 `numpy` 的 Python（推荐 Python 3.11+）：

```bash
pip install numpy
python ros2_ws/run_mock_demo.py
# 输出结构化 JSON 报告：
python ros2_ws/run_mock_demo.py --json
```

该演示会依次验证：
1. `patrol_office` 全闭环任务（A* 规划 → 纯跟踪 → 360° 模拟雷达 → 合成相机 → 自适应 HSV 四色标识别 → 驻留巡检 → 返航）。
2. 安全看门狗（`teleop > vision > nav` 优先级仲裁、`0.5s` 超时停车、`0.20m` 前向障碍急停与倒车放行）。
3. PD 视觉伺服（偏心目标收敛至图像中心 + 目标丢失零速保护）。

### 方式 2：Docker `ros:jazzy-ros-base` 编译、`pytest` 与无头联调

```bash
cd ros2_ws
docker compose -f docker/docker-compose.yml run --rm patrol_bot_test bash -lc "
  source /opt/ros/jazzy/setup.bash &&
  colcon build --symlink-install &&
  source install/setup.bash &&
  python3 -m pytest src/patrol_core/test src/patrol_vision/test -v &&
  ros2 launch patrol_bringup bringup.launch.py mode:=mock enable_vision:=true enable_nav:=false
"
```

### 方式 3：完整 Gazebo Harmonic + SLAM / Nav2 仿真

```bash
cd ros2_ws
docker compose -f docker/docker-compose.yml run --rm patrol_bot_full bash -lc "
  source /opt/ros/jazzy/setup.bash &&
  colcon build --symlink-install &&
  source install/setup.bash &&
  ros2 launch patrol_bringup bringup.launch.py mode:=sim enable_slam:=true enable_vision:=true headless:=true use_rviz:=false
"
```

### 方式 4：迁移至 OriginBot RDK X5 实物小车（`mode:=real`）

请先阅读 [04_实物硬件迁移指南_OriginBot.md](project_docs/04_实物硬件迁移指南_OriginBot.md)，修改 `ros2_ws/src/patrol_bringup/config/cyclonedds_profile.xml` 中的网卡名后启动：

```bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/ros2_ws/src/patrol_bringup/config/cyclonedds_profile.xml

# OriginBot 车端：
ros2 launch originbot_bringup originbot.launch.py use_lidar:=true use_imu:=true use_camera:=true
# 上层 0 行改动切换真车 Profile：
ros2 launch patrol_bringup bringup.launch.py mode:=real profile:=real_originbot_x5.yaml distro:=humble enable_vision:=true enable_slam:=true
```

---

## 五、修复的 6 个课程原代码 Bug

| 编号 | 原问题 | 修复位置 |
| :---: | :--- | :--- |
| Bug #1 | `robot.launch.py` 因 `jonit_state_pub` 拼写错误启动双 `robot_state_publisher` | [display.launch.py](ros2_ws/src/patrol_description/launch/display.launch.py) |
| Bug #2 | `trackroad.py` 硬编码图像宽 `320` 且使用 RGB `argmax` | [color_detector.py](ros2_ws/src/patrol_vision/patrol_vision/core/color_detector.py) |
| Bug #3 | `with_odom_2d.lua` 名叫带里程计却设 `use_odometry = false` | [patrol_2d.lua](ros2_ws/src/patrol_navigation/cartographer/patrol_2d.lua) |
| Bug #4 | `ros_gz_bridge_originbot.yaml` 重复 `/clock`、小写 `clock`、缺 `/imu` | [ros_gz_bridge_patrol.yaml](ros2_ws/src/patrol_gazebo/config/ros_gz_bridge_patrol.yaml) |
| Bug #5 | `base_gazebo.xacro` 错把 `wheel_separation` 写成 `0.38 m` | [patrol_bot.urdf.xacro](ros2_ws/src/patrol_description/urdf/patrol_bot.urdf.xacro)（统一 `0.1078 m`） |
| Bug #6 | `originbot_nav2.yaml` 混用 `base_footprint`/`base_link` 且 `robot_radius: 0.22` 偏大 | [nav2_jazzy.yaml](ros2_ws/src/patrol_navigation/nav2/nav2_jazzy.yaml)、[nav2_humble.yaml](ros2_ws/src/patrol_navigation/nav2/nav2_humble.yaml)（统一 `base_footprint` / `0.14 m`） |

---

## 六、许可证与说明

- 本仓库根目录代码与文档遵循 **MIT** 许可证（详见 [LICENSE](LICENSE)，`Copyright (c) 2026 苏炜炜`）。
- 为保持导出后的 ROS 2 功能包元数据与已验证工作空间完全一致，7 个 `ros2_ws/src/*/package.xml` 保留其原有 `<license>Apache-2.0</license>` 声明。
- 本仓库不包含任何外部课程 PDF、ZIP 压缩包或 SD 卡镜像。
