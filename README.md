# my_bot — ROS 2 差速小车自主导航与自定义 Costmap2D 禁区插件（v2.0）

从零在 `~/car-ws` 搭建的一套完整的 ROS 2 Humble + Gazebo Fortress 差速机器人自主导航工程：
**手写 URDF → `ros2_control` 差速驱动 → 2D 激光雷达仿真 → `slam_toolbox` 建图 → AMCL + Nav2 导航 → 自研双图通用 `KeepOutLayer` C++ 代价地图插件与定量因果验证**。

> **v2.0 里程碑封顶说明（2026-12）**：在 v1.0 实体柱子替代方案的基础上，已彻底定位并根治自研 `my_bot_nav2_plugins/KeepOutLayer` 启用卡死缺陷，移除仿真世界中的实体柱子，完成 **运行期动态改参（零残影）+ 异常拦截 + `reset()` 生命周期安全 + 全局/局部双代价地图跨坐标系（`map → odom`）滚动窗口齐位**，并通过同版本配对实验完成定量闭环验证。

![v5_comparison](docs/keepout_v5_comparison.png)

> v1.0 演示与历史记录：[demo_gazebo.mp4](docs/demo_gazebo.mp4) / [demo_rviz.mp4](docs/demo_rviz.mp4) / [architecture.png](docs/architecture.png) / [PROJECT_SUMMARY.md](docs/PROJECT_SUMMARY.md) / [evolution.md](docs/evolution.md)。

---

## 1. v2.0 核心突破：双图通用自定义禁区层 `KeepOutLayer (v5)`

### 1.1 根因定位与架构演进（`v3 → v4 → v5`）

v1.0 中自定义 `KeepOutLayer` 能编译加载但一启用即引发规划/控制停摆，本阶段排查并重构了四项底层问题：

1. **阻塞根因（`v3` 修复）**：继承 `CostmapLayer` 时基类成员 `current_` 默认为 `false`，Nav2 规划器/控制器门控 `isCurrent()` 持续等待就绪直至超时阻塞；同时避免用 `FREE_SPACE (0)` 误擦静态未知区（`NO_INFORMATION = 255`），并在全局与局部代价地图中均将 `keepout_layer` 置于 `inflation_layer` **之前**，使虚拟禁区自然获得平滑膨胀梯度。
2. **动态改参与生命周期鲁棒性（`v4` 加固）**：补全 `reset()`、`Costmap2D::getMutex()` 线程锁保护、运行期动态参数回调（`enabled / zone_frame / center_x / center_y / radius / keepout_cost`）及非法值拦截（`radius <= 0`、`cost ∉ [1, 254]`）；在 `updateBounds()` 中先执行 `useExtraBounds()` 与上一帧脏区合并再判断 `!enabled_`，彻底消除禁区关闭/移位/缩径后的旧格残影。
3. **跨坐标系与滚动窗口兼容（`v5` 双图通用）**：引入 `zone_frame`（默认 `"map"`），在 `updateBounds()` 中通过 `tf_->transform`（`rclcpp::Time(0)`）将禁区圆心实时变换到当前代价地图坐标系（`map` 或 `odom`），并与窗口求交；在 `updateCosts()` 中使用 `master_grid.worldToMapNoBounds()` 按实时原点直接绘制圆弧并裁切至窗口边界，实现**同一插件同时稳定运行于静态 `global_costmap`（`map`）和 `3 × 3 m` 滚动 `local_costmap`（`odom`）**。

![v5_dual_costmap](docs/keepout_v5_dual_costmap_rviz.png)

*上图为 `KeepOutLayer (v5)` 在 RViz 中的实测效果：倾斜的 `odom` 系局部滚动窗口（3 × 3 m）内圆弧、内切青环与红紫膨胀晕，与 `map` 系全局大圆严丝合缝重合，机器人 DWB 轨迹平滑绕行于膨胀外缘。*

### 1.2 定量验证一：同版本 `v5` 纯软件禁区因果归因对照（无实体柱子）

移除 `car_world.sdf` 中的实体圆柱障碍物，使用同一份 `KeepOutLayer (v5)` 编译产物，从起点 `(0.0, 0.0)` 导航至 `(0.0, -3.4)`（虚拟禁区圆心 `(0.0, -1.8)`、核心半径 `R_zone = 1.00 m`、车体近似半径 `R_bot = 0.25 m`、安全阈值 `1.25 m`、全局膨胀外缘 `1.70 m`），仅切换双图 `keepout_layer.enabled`：

| 组别（同版本 `v5` 二进制） | 双图 `enabled` | 全局禁区致命格数 | 导航结果 / 恢复次数 | 实际路径长 $L$ | 有效耗时 $T$ | 最小中心距 $d_{\min}$ | 最小车体余量 (`d - 1.25`) | 最大横向偏移 `max\|x\|` | 侵入核心/车体样本数 | 终点误差 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`v5_enabled`**（[CSV](docs/keepout_v5_enabled.csv)） | `True` | `1388`（含 1 格边界） | `SUCCEEDED` / `0` | `5.292 m` | `25.30 s` | **`1.531 m`** | **`+0.281 m`** | `1.697 m`（贴合 `1.70 m` 膨胀外缘） | **`0 / 0`** | `0.214 m` |
| **`v5_disabled`**（[CSV](docs/keepout_v5_disabled.csv)） | `False`（运行期动态关闭） | **`0`**（零残影） | `SUCCEEDED` / `0` | `3.352 m` | `17.95 s` | **`0.163 m`** | **`-1.087 m`** | `0.192 m`（直线穿心） | **`156 / 199`** | `0.249 m` |

> **测量口径声明**：轨迹由独立于控制链路的 `20 Hz` 记录脚本监听 AMCL 维护的 `map → base_footprint` TF 变换采集，受粒子滤波定位误差影响属于定位估计值而非 Gazebo 物理真值。

### 1.3 定量验证二：运行期动态改参、非法拦截与 `reset()` 逐格像素检验（`/global_costmap/costmap`, `159×160`, `0.05 m`）

| 测试步骤 | 运行期操作 | 禁区致命格实测数 | 理论面积格数 $\pi r^2 / 0.05^2$ | 旧区残影格数 | 判定 |
| :---: | :--- | :---: | :---: | :---: | :---: |
| 0 | 基线关闭（`enabled=false`） | `0` | `0` | `0` | PASS |
| 1 | 动态开启 `(0.0, -1.8), r=1.0 m` | `1256` | `1256.6` | `0` | PASS |
| 2 | 动态移位 `center_x=1.5` | `1256` | `1256.6` | **`0`** | PASS |
| 3 | 动态缩径 `radius=0.5 m` | `313` | `314.2` | **`0`** | PASS |
| 4 | 非法值注入 `radius=-1.0` | `313`（参数拒绝，地图不变） | `314.2` | `0` | PASS |
| 5 | 调用 `clear_entirely_global_costmap`（触发 `reset()`） | `313`（重置后禁区不丢失） | `314.2` | `0` | PASS |
| 6 | 动态关闭 `enabled=false` | **`0`** | `0` | **`0`** | PASS |

---

## 2. 项目全链路概览（v1.0 基线 + v2.0 升级）

| 模块 | 做了什么 | 关键文件 |
| :--- | :--- | :--- |
| 建模与驱动 | 8 link / 7 joint 差速车（`0.68 kg`，圆柱驱动轮消除打滑）+ `ros2_control` / `diff_drive_controller` | `src/my_bot/description/robot.urdf.xacro`, `config/my_controllers.yaml` |
| 仿真与桥接 | `8 × 8 m` 封闭房间 + 2D `gpu_lidar`（`10 Hz`, `360` 线）；仅桥接 `/clock` 与 `/scan` | `src/my_bot/worlds/car_world.sdf`, `config/gz_bridge.yaml` |
| 建图与定位 | `slam_toolbox` 建图（`my_map2`: `7.95 × 8.00 m`, `0.05 m/格`）+ `AMCL` 定位 | `src/my_bot/maps/my_map2.*`, `launch/slam.launch.py` |
| 导航与中转 | Nav2（NavFn + DWB + BT）+ `/cmd_vel → /diff_cont/cmd_vel_unstamped` 中转 | `src/my_bot/launch/nav2.launch.py`, `config/nav2_params.yaml` |
| 自定义插件 | **双图通用 `KeepOutLayer (v5)`**（同时挂载至 `global_costmap` 与 `local_costmap`，位于 `inflation_layer` 之前） | `src/my_bot_nav2_plugins/` |

### v1.0 底层基线验收数据

| 基线项目 | 实测结果 |
| :--- | :--- |
| 里程计 vs Gazebo 真值（`0.2 m/s` 走 `3.5 s`） | `0.4828 m` vs `0.4809 m`（误差 **`1.9 mm` / `0.4%`**） |
| 静态建图尺寸（`8 × 8 m` 房间） | `7.95 × 8.00 m`（`159 × 160` 格，轮廓无重影） |
| 常规导航目标 `(2.5, 2.5)` | `SUCCEEDED`，终点误差 `0.20 m`（容差 `0.25 m`） |
| v1.0 实体圆柱对照（`r=0.6 m`） | 路径 `4.50–4.55 m`，最小中心距 `1.27–1.31 m`，`0` 次恢复 |

---

## 3. 快速复现（Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress 6.18）

```bash
# 1. 编译工作区
cd ~/car-ws
source /opt/ros/humble/setup.bash
colcon build --packages-select my_bot_nav2_plugins my_bot --symlink-install
source install/setup.bash

# 2. 启动仿真 + AMCL + Nav2（默认全局/局部双图 KeepOutLayer 均已开启）
ros2 launch my_bot nav2.launch.py
# 等待终端出现两遍 "Managed nodes are active"（约 20–25 秒）
```

另开终端查看 RViz 或发送测试目标 / 运行期动态改参：

```bash
cd ~/car-ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 启动 RViz
ros2 run rviz2 rviz2   -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz   --ros-args -p use_sim_time:=true

# 发送绕行测试目标 (0.0, -3.4)
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose   "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: -3.4}, orientation: {w: 1.0}}}}" --feedback

# 运行期动态关闭/移位/改半径示例（零残影）
ros2 param set /global_costmap/global_costmap keepout_layer.enabled false
ros2 param set /local_costmap/local_costmap keepout_layer.enabled false
```

---

## 4. 已知配置说明与工程边界

1. **已记录的 v1.0 遗留参数细节（为保持对比口径一致未改动）**：`nav2_params.yaml` 中 `velocity_smoother.max_velocity` 默认仍为 `0.26 m/s`（低于 DWB 的 `0.30 m/s`），且 `velocity_smoother` / `bt_navigator` 的 `odom_topic` 保留官方默认而非 `/diff_cont/odom`；`controller_manager` 更新率 `30 Hz` 与 `diff_cont.publish_rate: 50 Hz` 存在频率差异。
2. **定位误差边界**：终点 `0.20–0.25 m` 误差符合 `xy_goal_tolerance: 0.25 m`；禁区绕行净空基于 AMCL 估计位姿计算。
3. **依赖安装**：
   ```bash
   sudo apt install -y      ros-humble-desktop ros-humble-gz-ros2-control ros-humble-ros-gz      ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox      ros-humble-teleop-twist-keyboard ros-humble-xacro
   ```
