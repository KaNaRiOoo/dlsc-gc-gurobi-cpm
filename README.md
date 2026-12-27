# DLSC-GC with CPM Priority

本项目是在原始 **DLSC-GC（Decentralized Linear Safe Corridor with Goal Convergence）** 多智能体轨迹规划项目基础上进行的改进版本。当前工作的主要改动是加入并完善 **CPM 优先级机制**，用于多智能体在拥挤、狭窄及容易发生阻塞的环境中进行优先级协调，并保留 `distance` 优先级作为对照方案。

> 原始规划器来自 [qwerty35/dlsc_gc_planner](https://github.com/qwerty35/dlsc_gc_planner)，原作者版权声明见 [MIT 许可证](dlsc_gc_gurobi/dlsc_gc_planner/LICENSE)。本仓库是独立维护的 Gurobi 与 CPM 改进版。第三方组件的许可范围见[第三方声明](THIRD_PARTY_NOTICES.md)。

> 本仓库是源码快照，仅包含核心算法、ROS 工程文件、任务配置和必要脚本。实验日志以及 CSV、GIF、Excel、PDF 等生成文件未上传。

## 项目内容

```text
.
├── dlsc_gc_gurobi/
│   ├── dlsc_gc_msgs/       # ROS 消息与服务定义
│   └── dlsc_gc_planner/    # DLSC-GC/CPM 规划器、仿真与 launch 文件
└── tools/                  # 实验辅助脚本
```

主要技术包括：

- ROS1/catkin 与 C++17
- DLSC-GC 多智能体轨迹规划
- 基于 Gurobi 的轨迹优化
- PIBT/MAPF 网格路径规划
- OctoMap、DynamicEDT3D 与 PCL 障碍物建模
- CPM 与距离优先级策略
- RViz 可视化及 Monte Carlo/规模扩展实验脚本

## 运行环境

推荐使用项目当前验证环境：

- Ubuntu 20.04
- ROS Noetic
- CMake 3.16 或更高版本
- 支持 C++17 的编译器
- Gurobi Optimizer（当前 `CMakeLists.txt` 默认链接 `gurobi130`）

ROS Melodic/Ubuntu 18.04 也可能可用，但需要自行确认 CMake、编译器和 Gurobi 版本兼容性。

## 1. 安装依赖

先安装 ROS Noetic desktop-full，并安装项目使用的 ROS/系统依赖：

```bash
sudo apt update
sudo apt install \
  ros-noetic-octomap \
  ros-noetic-octomap-msgs \
  ros-noetic-octomap-ros \
  ros-noetic-dynamic-edt-3d \
  ros-noetic-pcl-ros \
  ros-noetic-rosbag \
  libboost-program-options-dev \
  libeigen3-dev
```

然后安装 Gurobi，并确保许可证可用。设置 Gurobi 环境变量；路径需替换为本机实际安装目录：

```bash
export GUROBI_HOME=/opt/gurobi1300/linux64
export PATH="$GUROBI_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$GUROBI_HOME/lib:${LD_LIBRARY_PATH:-}"
```

可以将以上内容写入 `~/.bashrc`。检查安装：

```bash
gurobi_cl --version
test -f "$GUROBI_HOME/include/gurobi_c++.h" && echo "Gurobi headers found"
```

如果安装的不是 Gurobi 13，请将 `dlsc_gc_planner/CMakeLists.txt` 中的 `gurobi130` 改成对应版本的库名后再编译。

## 2. 创建 catkin 工作空间

克隆仓库后，将两个 ROS 包链接到 catkin 工作空间的 `src` 目录：

```bash
git clone https://github.com/KaNaRiOoo/dlsc-gc-gurobi-cpm.git

mkdir -p ~/catkin_ws/src
ln -s "$(pwd)/dlsc-gc-gurobi-cpm/dlsc_gc_gurobi/dlsc_gc_msgs" \
  ~/catkin_ws/src/dlsc_gc_msgs
ln -s "$(pwd)/dlsc-gc-gurobi-cpm/dlsc_gc_gurobi/dlsc_gc_planner" \
  ~/catkin_ws/src/dlsc_gc_planner
```

如果仓库不在当前目录，请把 `$(pwd)/dlsc-gc-gurobi-cpm` 换成仓库的绝对路径。也可以直接把这两个包复制到 `~/catkin_ws/src/`。

安装可由 rosdep 解析的剩余依赖：

```bash
source /opt/ros/noetic/setup.bash
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
```

## 3. 编译

```bash
source /opt/ros/noetic/setup.bash
export GUROBI_HOME=/opt/gurobi1300/linux64
export LD_LIBRARY_PATH="$GUROBI_HOME/lib:${LD_LIBRARY_PATH:-}"

cd ~/catkin_ws
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

确认 ROS 能找到两个包和可执行程序：

```bash
rospack find dlsc_gc_msgs
rospack find dlsc_gc_planner
rosrun dlsc_gc_planner multi_sync_simulator_node --help
```

最后一条命令若没有实现 `--help` 而直接启动节点，可按 `Ctrl+C` 退出；能找到并启动节点即说明构建产物可用。

## 4. 最小运行示例

每次打开新终端都先加载环境：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
export GUROBI_HOME=/opt/gurobi1300/linux64
export LD_LIBRARY_PATH="$GUROBI_HOME/lib:${LD_LIBRARY_PATH:-}"
```

### CPM 优先级方形规模实验

该入口会生成本次任务所需的地图和 mission 文件，适合验证本项目的 CPM 改进：

```bash
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch \
  agents:=20 \
  priority_model:=cpm \
  rviz:=true
```

使用距离优先级进行对照：

```bash
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch \
  agents:=20 \
  priority_model:=distance \
  rviz:=true
```

### 随机封闭迷宫

```bash
roslaunch dlsc_gc_planner simulation_random_closed_special_maze.launch \
  priority_model:=cpm \
  rviz:=true \
  log_vis:=true
```

### 大型封闭迷宫

```bash
roslaunch dlsc_gc_planner simulation_closed_large_maze.launch \
  priority_model:=cpm \
  rviz:=true \
  log_vis:=true
```

启动后可用以下命令确认当前优先级模型：

```bash
rosparam get /multi_sync_simulator_node/priority/model
```

## 5. 重要参数

| 参数 | 含义 |
|---|---|
| `priority_model:=cpm` | 使用本项目改进的 CPM 优先级机制 |
| `priority_model:=distance` | 使用距离优先级基线 |
| `agents:=N` | 部分实验入口中的智能体数量 |
| `rviz:=true/false` | 是否启动 RViz |
| `log_vis:=true/false` | 是否发布可视化消息 |
| `save_result_csv:=true/false` | 是否保存实验结果 |
| `random_seed:=N` | 随机场景种子；固定值便于复现 |

CPM 的进一步参数（如交互距离、退让距离和前向观察距离）位于相应 launch 文件的 `priority/*` 配置中。

## 6. 输出文件

运行结果通常写入：

```text
dlsc_gc_planner/log/
```

随机场景 launch 还会在 `world/` 和 `missions/` 的对应目录生成临时地图或任务文件。仓库的 `.gitignore` 已忽略日志、CSV、GIF、Excel、PDF、ROS 构建目录和 Python 缓存，避免把批量实验结果提交到源码仓库。

由于源码快照没有上传原有 CSV 数据集，直接运行依赖特定 CSV 地图的旧 `simulation.launch` 配置前，需要自行准备对应地图；上面的方形、随机封闭迷宫和大型封闭迷宫入口会调用仓库内脚本生成所需场景，更适合作为首次运行测试。

## 7. 常见问题

### 找不到 `gurobi_c++.h` 或 Gurobi 库

确认 `GUROBI_HOME` 指向包含 `include/` 和 `lib/` 的目录，并确认 `CMakeLists.txt` 中的 Gurobi 库名与已安装版本一致。

### ROS 找不到 `dlsc_gc_planner`

确认两个包位于或链接到 `~/catkin_ws/src/`，重新运行 `catkin_make`，并在当前终端执行：

```bash
source ~/catkin_ws/devel/setup.bash
```

### RViz 没有轨迹显示

运行时设置 `rviz:=true log_vis:=true`。也可以手动打开配置：

```bash
rviz -d "$(rospack find dlsc_gc_planner)/launch/rviz_config/multi_config.rviz"
```

## 上游项目与引用

原始 DLSC-GC 算法与规划器来自 [Jungwon Park 团队的实现](https://github.com/qwerty35/dlsc_gc_planner)。使用原方法开展研究时，请引用原论文：

Jungwon Park, Yunwoo Lee, Inkyu Jang, H. Jin Kim. [Decentralized Trajectory Planning for Quadrotor Swarm in Cluttered Environments with Goal Convergence Guarantee](https://doi.org/10.1177/02783649241312352). *The International Journal of Robotics Research*.

本版本将轨迹和目标优化器适配到 Gurobi，引入 CPM 优先级并保留距离优先级作为对照，增加了迷宫场景生成、Monte Carlo 实验和结果分析脚本。请在报告实验时注明使用的策略、参数和提交版本，以区分本实现与上游结果。

原规划器的版权声明为 **Copyright (c) 2021 Jungwon Park**。原始 [MIT 许可全文](dlsc_gc_gurobi/dlsc_gc_planner/LICENSE) 保留在规划器目录中。消息包来自 [qwerty35/dlsc_gc_msgs](https://github.com/qwerty35/dlsc_gc_msgs)。各组件分别适用其许可条款，详见[第三方声明](THIRD_PARTY_NOTICES.md)。
