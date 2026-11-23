# my_bot — 从零搭一台 ROS 2 差速小车（Gazebo 仿真 → SLAM → Nav2 导航）

一条完整的教学链路：**手写 URDF → ros2_control 差速驱动 → Gazebo 仿真 → 激光雷达 → SLAM 建图 → Nav2 自主导航 → 绕障调参**。
全部在一个自建工作区 `~/car-ws` 里从零写起，不 fork 别人的仓库。

![demo](docs/demo.gif)

> 完整运行视频：[demo_gazebo.mp4](docs/demo_gazebo.mp4) / [demo_rviz.mp4](docs/demo_rviz.mp4)。架构图：[docs/architecture.png](docs/architecture.png)。
>
> 想先看"这个项目是怎么一步步做出来的"：[项目全过程总结](docs/PROJECT_SUMMARY.md)。想看禁区方案的四次尝试：[docs/evolution.md](docs/evolution.md)。

---

## 1. 这个项目做了什么

| 阶段 | 做了什么 | 关键产物 |
|---|---|---|
| 建模 | URDF/xacro 描述车体、两驱动轮、万向轮、雷达、相机；补 collision / inertial / Gazebo 材质与摩擦 | `description/robot.urdf.xacro`（267 行）+ `inertial_macros.xacro` |
| 驱动 | `<ros2_control>` 声明 2 个关节的 velocity 接口 + 6 个 state 接口，`gz_ros2_control` 当硬件，`diff_drive_controller` 出 odom 与 TF | `config/my_controllers.yaml` |
| 仿真 | 自建 8×8 m 世界（四面墙 + 两个箱子 + 一根半径为 0.6 m 的柱子）、`gpu_lidar`、`sensors-system` | `worlds/car_world.sdf`（147 行） |
| 桥接 | 只桥 `/clock` 与 `/scan`，不桥 odom / cmd_vel | `config/gz_bridge.yaml` |
| 建图 | `slam_toolbox` 异步建图 → `map_saver_cli` 存图 | `maps/my_map2.pgm`（7.95 × 8.00 m） |
| 导航 | Nav2 全套 + `amcl` 定位 + 45 行 `cmd_vel` 中转 | `launch/nav2.launch.py`（60 行）+ `config/nav2_params.yaml` |
| 禁区 | 阶段 2/3 用官方 `KeepoutFilter` 复现（单独 launch）；最终方案换成世界里的一根真实柱子 | `launch/nav2_filter.launch.py` + `worlds/car_world.sdf` |
| 插件 | 自己写了一个 keepout costmap 层（能编译、能加载，启用即卡死，已记录） | `src/my_bot_nav2_plugins/` |

## 2. 目录结构

```
~/car-ws/
├── README.md
├── docs/                       # 架构图、演化记录、演示视频
└── src/
    ├── my_bot/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── description/
    │   │   ├── robot.urdf.xacro          # 主文件：8 link / 7 joint
    │   │   └── inertial_macros.xacro     # 三个惯量宏
    │   ├── launch/
    │   │   ├── rsp.launch.py             # 只起 robot_state_publisher
    │   │   ├── launch_sim.launch.py      # 仿真：rsp + gazebo + spawn + 控制器
    │   │   ├── slam.launch.py            # 仿真 + slam_toolbox
    │   │   ├── nav2.launch.py            # 仿真 + 定位 + 导航 + 速度中转
    │   │   └── nav2_filter.launch.py     # 阶段 2/3 复现：导航 + 三个 filter 节点
    │   ├── config/
    │   │   ├── my_controllers.yaml
    │   │   ├── gz_bridge.yaml
    │   │   ├── mapper_params_online_async.yaml
    │   │   └── nav2_params.yaml          # 372 行，只改了 3 类参数
    │   ├── maps/
    │   │   ├── my_map2.pgm / my_map2.yaml
    │   │   └── keepout_mask.pgm / keepout_mask.yaml   # 早期 filter 方案遗留
    │   ├── scripts/cmd_vel_relay.py      # /cmd_vel → /diff_cont/cmd_vel_unstamped
    │   └── worlds/car_world.sdf
    └── my_bot_nav2_plugins/              # 自己写的 costmap 层
```

## 3. 快速开始

```bash
cd ~/car-ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# ① 导航（一键：Gazebo + 定位 + Nav2 + 速度中转）
ros2 launch my_bot nav2.launch.py

# 等日志出现两遍 "Managed nodes are active"（约 20 秒）

# ② 另开终端看 RViz
ros2 run rviz2 rviz2 \
  -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
  --ros-args -p use_sim_time:=true

# ③ 在 RViz 点 "2D Goal Pose"，拖出朝向后松手
```

复现"禁区四阶段"里的阶段 2 / 3（官方 KeepoutFilter 版，需要 params 里挂 `filters`）：

```bash
ros2 launch my_bot nav2_filter.launch.py
```

建图：

```bash
ros2 launch my_bot slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_cont/cmd_vel_unstamped
ros2 run nav2_map_server map_saver_cli -f ~/car-ws/src/my_bot/maps/my_map
```

> **WSLg 必须设 `LIBGL_ALWAYS_SOFTWARE=1`**，否则 Gazebo GUI 会因 Ogre 异常整棵进程树退出（现象是窗口一闪、`create` 超时）。`nav2.launch.py` 里已用 `SetEnvironmentVariable` 写死。

## 4. 关键设计（为什么这么写）

- **轮子碰撞体用圆柱，不用球**：球只有单点接触，原地转向变成打滑，编码器报“转了 90°”而车身没转 → SLAM 出现旋转叠影。换成圆柱后地图一次就对。
- **不桥 `odom` 和 `cmd_vel`**：odom 由差速控制器用轮速算，桥 Gazebo 那份等于伪造；速度指令走 ros2_control 的 velocity 接口，不经话题。判据：ROS 侧自己有的就不桥。
- **`cmd_vel_relay.py` 存在的原因**：Nav2 默认发 `/cmd_vel`，而差速控制器订阅 `/diff_cont/cmd_vel_unstamped`（带命名空间前缀）。用一个 45 行的转发节点接上。
- **nav2_params 只改 3 类**：`set_initial_pose`（省掉手动给初始位姿）、`max_vel_x / max_speed_xy` 0.26→0.3（两者要一起改，DWB 取较小值）、`robot_radius` 0.22→0.25。其余 340 行是官方默认值。
- **禁区最后改成“真的放一根柱子”**：`KeepoutFilter` 写入的是致命格、没有代价梯度，而且执行顺序在 `layers` 之后——`inflation_layer` 早就跑完，膨胀永远作用不到它，于是车只能贴着禁区边缘走。真正有效的做法是让障碍物**存在于世界里**：雷达看见 → `obstacle_layer` 写进两份 costmap → `inflation_layer` 长出梯度 → 规划器和控制器拿到同一份信息。

## 5. 验收数据（都是实测）

| 指标 | 数值 |
|---|---|
| odom vs Gazebo 真值（0.2 m/s 走 3.5 s） | 0.4828 m vs 0.4809 m，误差 **1.9 mm** |
| 地图尺寸 | 7.95 × 8.00 m（房间 8×8 m） |
| 导航目标 (2.5, 2.5) | SUCCEEDED，落点误差 0.20 m（`xy_goal_tolerance: 0.25`） |
| 禁区绕行（filter 方案，r=1.1） | 路径 3.95 m（直线 3.40），最小净空 1.11 m，0 次恢复 |
| **禁区绕行（最终方案：真实柱子 r=0.6）** | 路径 4.50–4.55 m，最小净空 1.27–1.31 m，**0 次恢复**，终点误差 0.20–0.25 m |

![keyframe](docs/keyframe_end.png)

> 关于“看起来没走到终点”：轨迹必须和终点画在**同一个坐标系**里才有可比性。
> `odom` 是轮子积分出来的，`map` 是激光匹配出来的，两者差 0.2–0.3 m 是正常定位误差；
> 早期一版图把 odom 轨迹和 map 目标点画在一起，于是看着“差一截”。现在统一用 map 系，终点落在容差圈内。

## 6. 禁区绕行：四个阶段的演化

从“能绕”到“绕得对”，中间两次彻底失败、一次半成品。完整记录（每个阶段的图片、GIF、录屏）见 **[docs/evolution.md](docs/evolution.md)**。

| 阶段 | 做法 | 结果 | 路径 | 最小净空 | 恢复 |
|---|---|---|---|---|---|
| 1 | 自己写 costmap 层（`KeepOutLayer`） | ❌ 能加载，但一启用整栈停摆 | — | — | — |
| 2 | 官方 `KeepoutFilter`（r=1.1） | ⚠️ 能绕但擦边 | 3.95 m | 1.10 m（=半径） | 0 |
| 3a | 局部代价地图也挂 filter | ❌ 开一半就停死 | 1.84 m | — | 21 |
| 3b | 只挂全局 filter，圈放大到 1.6 | ⚠️ 切内角压进圈里 | 4.58 m | 1.33 m（圈内 0.27 m） | 1 |
| 4 | **世界里放真实圆柱（r=0.6）** | ✅ 稳定绕行 | **4.50–4.55 m** | **1.27–1.31 m** | **0** |

三条结论：

1. 绕行远近的决定顺序：**障碍物尺寸 > 膨胀半径 > 代价缩放**。
2. 没有梯度的致命格 = 贴边或卡死。`KeepoutFilter` 适合“绝对禁区”，不适合“要绕得舒服”。
3. 仿真里“造”一个障碍，比在软件里“标记”一个障碍可靠得多——前者整条链路共享同一份信息，后者总有一环不知道。

## 7. 演示视频

| 文件 | 内容 |
|---|---|
| [docs/demo_gazebo.mp4](docs/demo_gazebo.mp4) | 只录 Gazebo：车从 (0,0) 绕过粉色柱子到 (0,−3.4) |
| [docs/demo_rviz.mp4](docs/demo_rviz.mp4) | 只录 RViz：代价地图、激光点、规划路径、`Feedback: active` |
| [docs/demo.mp4](docs/demo.mp4) | 程序化生成的轨迹动画（map 系，含 0.25 m 容差圈） |

两次录制都是真实运行（Window GDI 逐帧抓取，5 fps 抓 → 15 fps 输出，56 秒）。数据：

| 录制 | 结果 | 用时 | 路径 | 最小净空 | 终点误差 |
|---|---|---|---|---|---|
| Gazebo | SUCCEEDED | 50 s | 4.79 m | 1.32 m | 0.25 m |
| RViz | SUCCEEDED | 52 s | 4.70 m | 1.30 m | 0.23 m |

## 8. 已知问题

1. **自定义 keepout 层启用后整栈停摆**：`my_bot_nav2_plugins/KeepOutLayer` 能编译、能被 pluginlib 加载、能往代价地图写值（日志 `KeepOutLayer(v3) init` + `updateCosts` 正常进出），但一启用 `planner` 与 `controller` 同时无响应；关掉（`enabled: false`）立刻恢复。已排除：写代价的逻辑、`updateBounds` 扩窗、`touch()`、`updateWithMax()`、代价大小、启动延时。**当前配置为 `enabled: false`。**
2. **`local_costmap` 挂 keepout filter 会让 DWB abort**：`No valid trajectories out of 419`。原因是 filter 写入的致命格没有膨胀梯度，控制器认定贴边必撞。
3. **落点 0.2 m 误差**属正常：`general_goal_checker` 的 `xy_goal_tolerance: 0.25`，进圈即判到达。

## 9. 原作者记录

| 周 | 内容 | 状态 |
|---|---|---|
| 0–1 | 环境（WSL2 / Ubuntu 22.04 / Humble） | ✅ |
| 2 | 建模 + ros2_control + 差速驱动 | ✅ |
| 3 | 雷达 → 世界 → SLAM → Nav2 | ✅ |
| 4 | 控制器 A/B + 自定义插件 + 禁区演化 | ⚠️ A/B 数据不可比；插件能加载但启用即卡死；禁区方案已跑通 |
| 5 | 作品化（README / 录屏 / 架构图） | ✅ 本文即此项 |

## 10. 复现所需

```bash
sudo apt install -y \
  ros-humble-desktop ros-humble-gz-ros2-control ros-humble-ros-gz \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-teleop-twist-keyboard ros-humble-xacro
```

系统：Windows 11 + WSL2 + Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress 6.18。
