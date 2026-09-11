# Drone Inspection Patrol

基于 ROS 的无人机巡检感知与外参标定工程（C++ / Ceres）。

## 目录结构

```
src/                  # ROS 功能包
  extrinsic_calib/    # 外参标定
  payload/            # 载荷
  planner/            # 规划
  realflight_modules/ # 实飞模块
  uav_simulator/      # 仿真
  user_command/       # 用户指令
  utils/              # 工具
scripts/              # 启动与录制脚本
release/              # 硬件 STEP 模型与衍生设计（体积较大）
files/                # 飞控文档与工具包
misc/                 # 实物照片
```

## 依赖

请通过系统包管理安装，**不要**把源码 vendoring 进仓库：

- ROS（与工程匹配的发行版）
- Ceres Solver
- glog / gflags
- Eigen / PCL / OpenCV（按功能包需要）

Ubuntu 示例：

```bash
sudo apt install libceres-dev libgoogle-glog-dev libeigen3-dev
```

## 脚本

- `scripts/3.sh` / `scripts/3_active.sh` / `scripts/4.sh` — 流程脚本
- `scripts/record_shelves.sh` — 货架录制
- `scripts/home_start_*.sh` — 实飞启动（传感器 / 建图 / 规划 / 起降 / RViz）

使用前请按本机路径修改脚本内的 workspace 与设备节点。

## 注意

- `release/` 含大型 STEP 装配文件（约 170MB），clone 时可按需稀疏检出：

```bash
git clone --filter=blob:none --sparse https://github.com/ZarkKang/drone-inspection-patrol.git
cd drone-inspection-patrol
git sparse-checkout set src scripts
```

- Windows 下若路径过长，请开启 `git config core.longpaths true`。
