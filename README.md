# agri-rover-sim

一个基于 ROS 2 Jazzy (C++17) 的温室巡检与值守机器人仿真项目。

平时在 WSL 里跑大型 3D 物理引擎调导航和调度参数比较吃资源，所以自己用 C++17 写了一套轻量的 2D 温室环境、差速底盘、解析射线激光雷达和网格 A\* 路径规划器，再配了浏览器交互控制台和 RViz2 视图。温室里的作物会随时间蒸腾缺水，病害会向同垄相邻植株蔓延；小车带着电池和水药箱持续值守，遇到异常株会抄近道赶过去喷雾救治，没电或水箱见底就自己回门口补给桩充电加水。

![温室值守与急救仿真实时监控界面](docs/preview.png)

## 里面做了什么

温室尺寸为 16.0 m x 10.8 m，中间排了 3 条 0.8 m 宽的种植垄，留出 4 条 2.1 m 宽的巡检通道、两侧地头掉头区以及左下角入口的充电补给桩。每条垄两侧各 8 株作物，共 48 株。

工作空间分为三个 ROS 2 功能包：

- `agri_rover_interfaces` 定义全部自定义消息、服务和动作，包括作物观测、动态障碍（果筐、巡逻工人、湿滑积水）、温室生态状态、小车续航与遥测，以及世界事件触发服务和按通道巡检 Action。
- `agri_rover_core` 全部用 C++17 (`rclcpp` + `ament_cmake`) 实现。`greenhouse_sim_node` 负责带加速度限幅的差速运动学、碰撞推回、180 束 360 度 2D 激光雷达 (`/scan`)、作物水分蒸腾与病害传播、移动工人巡逻、积水区降速和 90 秒挑战剧本；`row_inspector_node` 负责电量与水箱仿真、2D 占用栅格 A\* 路径规划（带防穿角与视线路径拉直）、Pure Pursuit 跟踪、基于 `/scan` 的车宽走廊局部避障以及三种调度策略。
- `agri_rover_web` 只用 Python 标准库和 `rclpy` 写了一个 HTTP/SSE 桥接节点，省掉 rosbridge 和前端构建依赖。没启动 ROS 2 时，直接用浏览器打开 `src/agri_rover_web/web/index.html` 也会切到本地演示模式，所有互动玩法和挑战模式都能直接玩。

## 可以怎么玩

在浏览器控制台里，可以把这座温室当成一个可随时干扰的实验沙盒：

- 用底部地图工具在通道里放静止果筐、投放沿通道来回走动的巡逻工人、放一块让小车打滑降速的湿滑积水，或者直接点某株作物种下传染病源。点已有的障碍或水洼就能移除。
- 点击“正午热浪”会触发 15 秒高温蒸腾加速，“虫害爆发”会在两条垄同时刷出病害源，“回桩补给”可以主动把小车叫回入口充电加水。
- 右侧可以随时在三种调度策略之间切换，看不同策略面对突发危机时的表现：智能急救会按病害风险、健康度和距离打分后用 A\* 抄近道冲过去救；优先治病会先把传染源全清掉再管缺水株；经典蛇形则按固定顺序逐垄走完。
- 顶部切到“手动”后，可以用 `WASD`、方向键或虚拟摇杆自己开小车，靠近异常植株按空格键喷雾抢救，开回入口 `DOCK` 停稳就会自动充电加水。
- 点击顶部“90s 保卫挑战”会进入限时剧本，90 秒内巡逻工人、双垄虫害、正午热浪和临时果筐会分波出现，中途可以随时换策略或自己接管救场，结束后按综合保活率和扩散情况给出 S / A / B / C 评级。

## 系统数据流

```mermaid
flowchart LR
  Sim["greenhouse_sim_node (C++)"] -->|/odom, /tf, /scan| Ctrl["row_inspector_node (C++)"]
  Sim -->|/agri/crop_map, /agri/obstacles, /agri/world_status| Ctrl
  Sim -->|/agri/world_markers, /joint_states| RViz["RViz2 + robot_state_publisher"]
  Ctrl -->|/cmd_vel, /agri/trigger_event| Sim
  Sim & Ctrl -->|/odom, /scan, /agri/*| Bridge["web_bridge_node (HTTP/SSE)"]
  Bridge <-->|实时画面、导演事件与手动遥控| Web["HTML5 Canvas 控制台"]
```

## 快速运行

在 Ubuntu 24.04 + ROS 2 Jazzy 下编译运行（WSL2 实测通过）：

```bash
git clone https://github.com/LettersUnsent/agri-rover-sim.git
cd agri-rover-sim
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

启动仿真和浏览器监控台：

```bash
ros2 launch agri_rover_core sim_bringup.launch.py
```

打开浏览器访问 `http://localhost:8080`。如果图形环境可用，想同时在 RViz2 里看 URDF 小车模型、补给桩和激光点云，加上参数：

```bash
ros2 launch agri_rover_core sim_bringup.launch.py use_rviz:=true
```

手头没有 ROS 2 环境时，直接用浏览器打开 [index.html](src/agri_rover_web/web/index.html) 即可进入本地演示模式体验全部功能。

## ROS 2 接口

| 类型 | 名称 | 接口定义 | 说明 |
| --- | --- | --- | --- |
| Topic | `/cmd_vel` | `geometry_msgs/msg/Twist` | 控制器发给底盘的速度指令 |
| Topic | `/odom` | `nav_msgs/msg/Odometry` | 小车里程计 |
| Topic | `/scan` | `sensor_msgs/msg/LaserScan` | 180 束 360 度 2D 激光扫描 |
| Topic | `/agri/crop_map` | `agri_rover_interfaces/msg/CropObservationArray` | 全部 48 株作物的实时状态与含水温度 |
| Topic | `/agri/obstacles` | `agri_rover_interfaces/msg/ObstacleArray` | 果筐、巡逻工人和积水区位置与速度 |
| Topic | `/agri/world_status` | `agri_rover_interfaces/msg/WorldStatus` | 热浪、挑战倒计时、扩散与救治统计 |
| Topic | `/agri/telemetry` | `agri_rover_interfaces/msg/RoverTelemetry` | 策略、电量、水箱、状态机与综合遥测 |
| Topic | `/agri/planned_path` | `nav_msgs/msg/Path` | 当前蛇形或 A\* 规划路径 |
| Topic | `/agri/traversed_path` | `nav_msgs/msg/Path` | 小车已行驶轨迹 |
| Service | `/agri/manage_obstacle` | `agri_rover_interfaces/srv/ManageObstacle` | 投放、移除或清空果筐、工人与积水 |
| Service | `/agri/set_control_mode` | `agri_rover_interfaces/srv/SetControlMode` | 切换控制模式与调度策略 |
| Service | `/agri/trigger_event` | `agri_rover_interfaces/srv/TriggerWorldEvent` | 触发种病害、热浪、虫害爆发或 90s 挑战 |
| Action | `/agri/inspect_greenhouse` | `agri_rover_interfaces/action/InspectGreenhouse` | 全棚或指定单通道巡检任务 |

也可以直接从命令行触发事件或切换策略：

```bash
# 在通道 2 投放一名巡逻工人
ros2 service call /agri/manage_obstacle agri_rover_interfaces/srv/ManageObstacle \
  "{action: 0, obstacle_type: 1, x: 10.0, y: 3.95, radius: 0.25}"

# 触发 15 秒正午热浪
ros2 service call /agri/trigger_event agri_rover_interfaces/srv/TriggerWorldEvent \
  "{event_type: 'HEATWAVE'}"

# 切换为优先阻断病害策略
ros2 service call /agri/set_control_mode agri_rover_interfaces/srv/SetControlMode \
  "{mode: '', strategy: 'DISEASE_FIRST'}"
```

## 单元测试

`agri_rover_core` 带有 GoogleTest 单元测试，覆盖差速圆弧积分、2D 射线激光测距（区分果筐/工人与扁平水洼）、病害蔓延与救治、A\* 跨垄无碰撞最短路径、单障碍闭环绕行以及通道堵死安全刹停：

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
│   ├── agri_rover_core/         # C++17 仿真、A* 规划、避障、生态引擎、URDF、RViz、GTest
│   └── agri_rover_web/          # 标准库 HTTP/SSE 桥接与 Canvas 交互控制台
├── .github/workflows/ci.yml     # ROS 2 Jazzy 自动编译与 C++ 单测
└── LICENSE
```

## 许可

MIT License
