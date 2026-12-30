# agri-rover-sim

一个基于 ROS 2 Jazzy (C++17) 的温室垄间巡检小车仿真项目。

平时在 WSL 里跑 3D 仿真调路径跟踪和避障有点重，所以自己用 C++17 写了一套 2D 温室仿真：包含差速底盘、射线追踪激光雷达和垄间避障控制，再配了浏览器监控页和 RViz2 视图，能直接看到小车怎么沿垄走、绕开障碍和扫出异常植株。

![温室巡检实时监控界面](docs/preview.png)

## 项目里有什么

温室按 16.0 m x 10.8 m 划分，中间摆了 3 条 0.8 m 宽的种植垄，留出 4 条 2.1 m 宽的巡检通道和两侧地头掉头区。每条垄两侧各排 8 株监测作物，共 48 株，重置时会按随机种子生成部分缺水和病害异常株。

整个工作空间分成三个 ROS 2 功能包：

- `agri_rover_interfaces` 定义自定义消息、服务和动作，包括单株作物观测、全棚观测图、障碍物列表、小车遥测状态，以及动态管理障碍和按通道巡检的 Action。
- `agri_rover_core` 是 C++17 (`rclcpp` + `ament_cmake`) 核心包。`greenhouse_sim_node` 负责带加速度限幅的差速运动学积分、碰撞处理、360 度 2D 激光雷达 (`/scan`)、TF 广播和 RViz2 Marker；`row_inspector_node` 生成带地头半圆掉头的蛇形航路，用 Pure Pursuit 跟踪路径，并直接根据 `/scan` 判断车宽走廊的净空。前方出现单个障碍箱时，小车会减速往宽的一侧绕过去再并回通道；整条道被堵死则停下并切到 `BLOCKED` 状态，障碍移除后继续巡检。
- `agri_rover_web` 只用 Python 标准库和 `rclpy` 写了一个 HTTP/SSE 桥接节点，不需要额外装 rosbridge 或前端打包工具。没启动 ROS 2 时，直接用浏览器打开 `src/agri_rover_web/web/index.html` 也会切到本地演示模式，方便先看界面和交互。

## 系统数据流

```mermaid
flowchart LR
  Sim["greenhouse_sim_node (C++)"] -->|/odom, /tf, /scan| Ctrl["row_inspector_node (C++)"]
  Sim -->|/agri/crop_map, /agri/obstacles| Ctrl
  Sim -->|/agri/world_markers, /joint_states| RViz["RViz2 + robot_state_publisher"]
  Ctrl -->|/cmd_vel| Sim
  Sim & Ctrl -->|/odom, /scan, /agri/*| Bridge["web_bridge_node (HTTP/SSE)"]
  Bridge <-->|浏览器实时监控与交互| Web["HTML5 Canvas 控制台"]
```

## 快速运行

在 Ubuntu 24.04 + ROS 2 Jazzy 下编译运行（WSL2 实测可用）：

```bash
git clone https://github.com/LettersUnsent/agri-rover-sim.git
cd agri-rover-sim
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

启动仿真和浏览器监控面板：

```bash
ros2 launch agri_rover_core sim_bringup.launch.py
```

启动后在浏览器访问 `http://localhost:8080`。如果本机图形环境可用，想顺带看原生 RViz2 视图和 URDF 小车模型，启动时加上参数即可：

```bash
ros2 launch agri_rover_core sim_bringup.launch.py use_rviz:=true
```

想先看页面效果但手头没有 ROS 2 环境，直接用浏览器打开 [index.html](src/agri_rover_web/web/index.html) 即可进入本地演示模式。

## 交互方式

在浏览器监控页里可以直接和正在运行的 ROS 2 节点交互：

- 在通道空白处点左键放一个临时障碍箱，点已有的障碍箱可以移除，或者点底部“清空障碍”。
- 顶部可以切换自主巡检、手动接管和暂停；手动模式下用 `WASD`、方向键或右下角虚拟摇杆都能遥控小车。
- 底部可以单独派发第 1 到第 4 条通道的巡检任务（底层调用 `/agri/inspect_greenhouse` Action）。
- 鼠标移到已扫描的植株上会显示健康度、基质含水率和冠层温度，悬停右侧异常记录时地图上会同步框出对应植株；右上角支持把当前巡检结果导出为 JSON。

## ROS 2 接口

| 类型 | 名称 | 接口定义 | 说明 |
| --- | --- | --- | --- |
| Topic | `/cmd_vel` | `geometry_msgs/msg/Twist` | 控制器发给底盘的速度指令 |
| Topic | `/odom` | `nav_msgs/msg/Odometry` | 小车实时里程计 |
| Topic | `/scan` | `sensor_msgs/msg/LaserScan` | 180 束 360 度 2D 激光扫描 |
| Topic | `/agri/crop_map` | `agri_rover_interfaces/msg/CropObservationArray` | 全部 48 株作物的当前观测状态 |
| Topic | `/agri/telemetry` | `agri_rover_interfaces/msg/RoverTelemetry` | 运行模式、避障状态、进度与统计 |
| Topic | `/agri/planned_path` | `nav_msgs/msg/Path` | 当前任务的蛇形规划路径 |
| Topic | `/agri/traversed_path` | `nav_msgs/msg/Path` | 小车已行驶轨迹 |
| Service | `/agri/manage_obstacle` | `agri_rover_interfaces/srv/ManageObstacle` | 添加、删除或清空动态障碍 |
| Service | `/agri/set_control_mode` | `agri_rover_interfaces/srv/SetControlMode` | 切换 `AUTO` / `MANUAL` / `PAUSED` / `RESET` |
| Action | `/agri/inspect_greenhouse` | `agri_rover_interfaces/action/InspectGreenhouse` | 全棚或指定单通道巡检，带进度反馈与取消 |

也可以直接用命令行调服务或发 Action：

```bash
# 在通道 2 放一个障碍箱
ros2 service call /agri/manage_obstacle agri_rover_interfaces/srv/ManageObstacle \
  "{action: 0, x: 8.8, y: 4.0, radius: 0.28}"

# 只派车巡检第 3 条通道
ros2 action send_goal /agri/inspect_greenhouse agri_rover_interfaces/action/InspectGreenhouse \
  "{target_aisle: 3, reset_observations: false}" --feedback
```

## 单元测试

核心运动学、激光射线求交、蛇形路径生成以及绕障/堵死停车逻辑都在 `agri_rover_core` 里配了 GoogleTest 用例：

```bash
colcon test --packages-select agri_rover_core
colcon test-result --verbose
```

## 目录结构

```text
agri-rover-sim/
├── docs/
│   └── preview.png
├── src/
│   ├── agri_rover_interfaces/   # 自定义 msg / srv / action
│   ├── agri_rover_core/         # C++17 仿真、规划、避障、URDF、RViz、Launch、GTest
│   └── agri_rover_web/          # 标准库 HTTP/SSE 桥接与 Canvas 监控页
├── .github/workflows/ci.yml     # ROS 2 Jazzy 自动编译与单元测试
└── LICENSE
```

## 许可

MIT License
