# 禁区绕行：四个阶段的演化

同一个目标贯穿全程：**在 (0, −1.8) 附近划一块车不许进的地方，让车从 (0, 0) 开到 (0, −3.4) 时必须绕过去。**

四个阶段，两次彻底失败，一次半成品，一次成功。

---

## 阶段一：自己写插件 —— 失败

最初的想法很直接：写一个 costmap 层，在代价地图上把禁区涂成致命格。这也是 Nav2 插件体系的标准做法（`nav2_costmap_2d::Layer` + pluginlib）。

**做到了什么**：代码写完、编译通过、pluginlib 能加载、能把值写进代价地图。

![stage1](stage1_plugin_evidence.png)

日志里每一项都是对的：`Using plugin "keepout_layer"` → 初始化参数 `center(0.00, -1.80) r=0.80 cost=254` → `matchSize` 尺寸对 → `updateBounds` / `updateCosts` 正常进出。

**没做到什么**：一启用，整条导航链就停了。

- 有目标点（`Begin navigating from ...`），但没有 `/plan`、没有 `/cmd_vel`，车一动不动
- `/global_costmap/costmap` 从 1 Hz 掉到 0.5 Hz
- 手动发 `/cmd_vel` 也无效，odom 停在 `-3.8e-10`
- 关掉 `enabled: false`，同一个 `.so` 立刻恢复正常（规划 2.8 s 返回，`planning_time 2 ms`）

排除了五种可能：代价写 0、不扩 `updateBounds`、不调 `updateWithMax`、换 headless 渲染、把启动延时拉长到 40 s——全部一样卡死。

> **这个阶段没有录屏，因为没有轨迹可录**——车从第一步就没动过。
> 也正因为如此，我放弃了这条路，转向官方方案。

**教训**：插件“能加载”和“能用”完全是两件事。加载只是 pluginlib 认出了这个类，能不能在真实的 30 Hz 控制循环里活下来是另一回事。

---

## 阶段二：改用官方 `KeepoutFilter` —— 能绕，但擦边

放弃自写层，改用 Nav2 自带的 `KeepoutFilter`：给一张 mask 图（黑=禁区），配置三个节点（`filter_mask_server` / `costmap_filter_info_server` / `lifecycle_manager`），在代价地图上挂 `filters: ["keepout_filter"]`。

这次确实绕开了。

![stage2](stage2_filter_vertical.png)

![stage2 gif](demo.gif)

**问题在“贴着走”**：最小距离 **1.10 m**，而禁区半径就是 **1.10 m**——车轮正好压在禁区边界上，一毫米富余都没有。

原因在数据流：`KeepoutFilter` 把 mask 里的黑格写成**代价 254（致命格）**，而它是在 `layers` **之后**执行的，`inflation_layer` 早就跑完了。所以这一片格子**没有膨胀梯度**——规划器知道“不能进”，但没有任何“离远一点”的推力。

- 视频：[screen_record.mp4](screen_record.mp4)（filter 方案，43.5 s，419 个采样，7 次恢复，终点距目标 0.21 m）

---

## 阶段三：两种“补救”，两种失败

既然贴边，就换两种方式让它离远点。

### 3a：给局部代价地图也挂 filter → 车开到一半就停死

想法很合理：全局地图负责规划，局部地图负责避障，两边都知道禁区，就不会压上去。

结果：**车开到 (1.3, −1.2) 就停住不动了**，日志刷 `No valid trajectories out of 419!`，21 次恢复后 `ABORTED`。

![3a](stage3a_stop.png)

![3a gif](stage3a_stop.gif)

- 路径只走了 1.84 m（直线 3.40），终点距目标 2.55 m
- 视频：[stage3a_stop_gazebo.mp4](stage3a_stop_gazebo.mp4)

### 3b：只挂全局 filter，把圈放大到 1.6 m → 车切内角，压进圆里

既然局部地图不认禁区，那就让全局的圈大一点，规划时多留余量。

结果：规划确实绕着 1.6 m 的圈走，但**控制器不知道禁区存在**，它会抄近道——实际轨迹离圆心最小只有 **1.33 m**，整整切进圈里 27 cm。

![3b](stage3b_intersect.png)

![3b gif](stage3b_intersect.gif)

- 路径 4.58 m，1 次恢复，勉强到达（终点距目标 0.24 m）
- 视频：[stage3b_intersect_gazebo.mp4](stage3b_intersect_gazebo.mp4)

**两种毛病是同一个根因**：filter 写入的是“没有梯度的致命格”。局部地图拿到它 → 到处都是死路，一步都走不了；只有全局地图拿到它 → 规划绕了、执行不绕。

---

## 阶段四：把障碍物真的放进世界里 —— 成功

不再在代价地图上“画”禁区，而是在 `car_world.sdf` 里放一根真实的圆柱。

```
真实柱子 → 雷达 /scan 看见 → obstacle_layer 写入两份 costmap → inflation_layer 长出梯度
```

这次规划器和控制器拿到的是**同一份、带梯度的**信息。

![stage4](stage7_pillar_r06.png)

![stage4 gif](stage4_final.gif)

最终参数与结果：

| 参数 | 值 | 结果 |
|---|---|---|
| 柱子半径 | 0.6 m | 路径 **4.50–4.55 m**（直线 3.40），绕行 +1.1 m |
| `inflation_radius` | 0.7 m | 最小净空 **1.27–1.31 m**（车体半宽 0.17，安全） |
| `cost_scaling_factor` | 3.0 | 恢复次数 **0**，`No valid trajectories` **0** |

- Gazebo 视角：[demo_gazebo.mp4](demo_gazebo.mp4)（50 s，路径 4.79 m）
- RViz 视角：[demo_rviz.mp4](demo_rviz.mp4)（52 s，路径 4.70 m）

---

## 四轮对比

| 阶段 | 做法 | 结果 | 路径 | 最小净空 | 恢复 |
|---|---|---|---|---|---|
| 1 | 自写 costmap 层 | ❌ 整栈停摆 | — | — | — |
| 2 | 官方 filter（r=1.1） | ⚠️ 能绕但擦边 | 3.95 m | 1.10 m（=半径） | 0 |
| 3a | filter 也挂局部（r=1.1） | ❌ 开一半停死 | 1.84 m | — | 21 |
| 3b | 只挂全局，圈放大（r=1.6） | ⚠️ 切内角压进圈 | 4.58 m | 1.33 m（圈内 0.27 m） | 1 |
| 4 | **真实圆柱（r=0.6）** | ✅ 稳定绕行 | **4.50–4.55 m** | **1.27–1.31 m** | **0** |

## 三条结论

1. **绕行远近的决定顺序：障碍物尺寸 > 膨胀半径 > 代价缩放。** 想让绕行短，先把障碍物改小。
2. **没有梯度的致命格 = 贴边或卡死。** `KeepoutFilter` 适合“绝对禁区”（别开进水池），不适合“要绕得舒服”。
3. **仿真里“造”一个障碍，比在软件里“标记”一个障碍可靠得多。** 前者整条链路（感知 → 代价 → 规划 → 控制）共享同一份信息；后者总有一环不知道。

## 复现

```bash
cd ~/car-ws
colcon build --symlink-install
source install/setup.bash
ros2 launch my_bot nav2.launch.py          # 终端 1
ros2 run rviz2 rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true   # 终端 2
```

在 RViz 里点 `2D Goal Pose`，选 (0, −3.4)。
