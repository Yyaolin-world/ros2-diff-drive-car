# 项目全过程总结：从零搭一台能在仿真里自己绕障碍的车

> 这是一份复盘，不是教程。教程看 [`README.md`](README.md)；演化细节看 [`docs/evolution.md`](docs/evolution.md)。

- 时间：2026 年 11 月，约 5 周业余时间
- 环境：Windows 11 + WSL2（Ubuntu 22.04）+ ROS 2 Humble + Gazebo Fortress 6.18
- 起点：会写 Python，没碰过 ROS，没有机器人硬件
- 终点：一台在 8×8 m 仿真房间里能建图、能定位、能点目标点自主导航、能绕开障碍物的差速小车；代码自己写的，不 fork 模板

---

## 1. 这个项目是什么

一句话：**用「从零搭一台小车」的过程，把 ROS 2 的建模、控制、仿真、感知、定位、导航六块串成一条能跑通的链。**

为什么选这条路，而不是「找个开源项目跑通」：

| 做法 | 得到什么 | 缺什么 |
|---|---|---|
| clone 一个成熟项目跑通 | 快速看到效果，能抄命令 | 不知道自己改了什么、为什么能跑 |
| 从零写（本项目） | 每个文件都是自己写的，坏了知道去哪找 | 慢，会踩很多坑 |

最后的结果是：**车能跑，但最关键的一点不是"能跑"，而是"坏了知道怎么查"**——这个项目的第 4 周几乎全花在这件事上。

最终成果：

![最终轨迹](docs/stage4_final_traj.png)

路径 4.51 m（直线 3.40 m），离柱子中心最近 1.27 m，0 次恢复，终点距目标 0.22 m。

---

## 2. 时间线复盘

| 周 | 目标 | 实际做了什么 | 卡在哪 → 怎么解决 |
|---|---|---|---|
| W0–1 | 装环境、跑通 talker/listener | WSL2 装 Ubuntu 22.04 + Humble（已有的 24.04/Jazzy 保留做双发行版） | ROS GPG key 拉不下来 → 换镜像源 + 代理；`gz sim` 弹不出窗口 → 装 `ros-gz*` 全套 |
| W2 | 从零写 URDF，进 Gazebo | 5 个版本：空包 → 盒子 → 左右轮 → 万向轮 → 雷达/相机；补 collision/inertial/材质 | 模型掉穿地板（只有 visual）；Gazebo 黑屏（OGRE 崩溃）→ `LIBGL_ALWAYS_SOFTWARE=1` |
| W3 | ros2_control 让轮子转 | D1 声明接口 → D2 插件+yaml → D3 桥接 → D4 一键 launch → D5 发速度 | 注释里一个半角冒号让 launch 解析失败；`install(DIRECTORY)` 加文件必须重编 |
| W4 | 雷达 + 世界 + SLAM + Nav2 | `gpu_lidar`、`car_world.sdf`、slam_toolbox 建图、Nav2 导航 | 地图出现 3 个旋转错位副本（轮子碰撞体是球，原地打滑）→ 改圆柱 |
| W5 | 禁区：先写插件，再改方案 | 自定义 costmap 层（失败）→ 官方 KeepoutFilter（能绕但擦边）→ 真实柱子（成功） | 自定义层一启用 planner 就停摆，查了 5 组对照实验后止损 |
| W5+ | 收尾 | README、架构图、演示视频、演化记录、本文 | 录屏：WSLg 抓不到画面 → 改 Windows GDI 逐窗口抓帧 |

### 每周的"如果重来"

- **W0–1**：应该一开始就把 `LIBGL_ALWAYS_SOFTWARE=1` 写进 launch，而不是等到第 3 周黑屏才查。
- **W2**：应该先给每个 link 写 collision，再写 visual——顺序反了会先看到"车穿地板"这种吓人现象。
- **W3**：应该在 D 段开始前就 `git commit` 存档，中间一次回退省了两小时。
- **W4**：建图前应该先 `ros2 tf2_echo odom base_footprint` 确认原地转向 odom 不漂。
- **W5**：写插件前应该先问"这个层和 `Costmap2DROS` 的契约是什么"，而不是照着教程抄。

---

## 3. 系统架构

![架构](docs/architecture.png)

整套东西可以拆成三条链，任何一条断了车都不动，而且**断在哪一条，表象完全不同**：

### 感知链（谁看见世界）

```
Gazebo(物理 1 kHz) --/scan--> ros_gz_bridge --> Nav2(costmap)
                   --/clock-> (所有 use_sim_time 节点的时间源)
```

- 雷达是 `gpu_lidar`，10 Hz，360 线，量程 0.12–12 m。
- 桥接只桥 `/scan` 与 `/clock`：**ROS 侧自己有的就不桥，桥了会有两个源打架**。

### TF 链（谁在哪里）

```
map --(amcl)-- odom --(diff_drive_controller 用轮速积分)-- base_link
                                                        |
                                          (robot_state_publisher 静态 TF)
                                                        v
                                                  base_footprint
```

- `amcl` 用 `base_footprint`（贴地投影），成本地图用 `base_link`（车体中心），两者差 0.033 m（轮半径）。
- `view_frames` 里少任何一节，RViz 就报 `No transform from ... to ...`。

### 控制链（谁让车动）

```
Nav2(controller_server, 20 Hz) --/cmd_vel--> cmd_vel_relay.py
   --> /diff_cont/cmd_vel_unstamped --> diff_drive_controller
   --> 左右轮 velocity 接口 --> gz_ros2_control 插件 --> Gazebo 物理
```

- `relay` 存在的唯一原因：Nav2 默认发 `/cmd_vel`，差速控制器订阅的是带前缀的 `/diff_cont/cmd_vel_unstamped`。
- 速度指令走 `ros2_control` 的**内存接口**，不走 Gazebo 话题——这就是为什么桥接里没有 `cmd_vel`。

---

## 4. 八个关键决策

### ① WSL2 + Humble，而不是原生 Windows 或 Jazzy

- **问题**：Windows 上怎么装 ROS。
- **备选**：原生 Windows 二进制（功能残缺）、WSL2+Jazzy（更新）、WSL2+Humble（更老但教程最全）。
- **选择**：WSL2 + Ubuntu 22.04 + Humble。
- **理由**：参考项目 `articubot_one` 只有 `humble`/`new_gazebo` 分支，没有 jazzy 分支（查了 8 个高仿 fork，全都没有）。用 Jazzy 等于自己做移植。
- **验证**：`ros2 topic list` 与 `gz sim` 都能起；后续所有命令与文档一致，没再撞版本问题。

### ② 从零写包，而不是 fork 模板

- **问题**：用现成模板还是自己写。
- **选择**：自己写 `my_bot`，模板只读不抄。
- **理由**：模板的空分支（`main`）其实只有 3 个文件，`new_gazebo` 分支才完整——照抄会连"哪些是模板的、哪些是我的"都分不清。
- **验证**：`src/my_bot` 268 行 xacro、4 个 launch、4 个 config，**每一行都能说出为什么**。

### ③ 轮子碰撞体用圆柱，不用球

- **问题**：Gazebo 里圆柱轮会"啃"地面（一跳一跳）。
- **备选**：球（接触点单一，不啃地）、圆柱（真实形状）。
- **初选**：球。**后果**：原地转向时球没有侧向摩擦，车打滑 → 编码器报"转了 90°"而车身没动 → odom 假 → SLAM 把三份地图旋转叠在一起。
- **改回**：圆柱。地图立刻正常（7.95×8.00 m，单份）。
- **教训**：**碰撞体形状会反过来污染定位**，不是"难看一点"的问题。

### ④ 不桥 `odom` 和 `cmd_vel`

- **问题**：Gazebo 里有 `/odom`，要不要桥到 ROS。
- **选择**：不桥。
- **理由**：`diff_drive_controller` 用轮速积分算 odom，Gazebo 里那份是"上帝视角真值"——桥过来等于给自己发假数据；`cmd_vel` 走 `ros2_control` 接口，也不经话题。
- **验证**：odom 与 Gazebo 真值差 **1.9 mm / 0.48 m（0.4%）**，说明轮速积分可信，不需要真值。

### ⑤ 用 `cmd_vel_relay`，而不是改控制器的话题名

- **问题**：Nav2 发 `/cmd_vel`，控制器订阅 `/diff_cont/cmd_vel_unstamped`。
- **备选**：改 `diff_drive_controller` 的 `cmd_vel_topic` 参数、写一个 relay 节点。
- **选择**：写 relay（45 行 Python）。
- **理由**：改参数会把"控制器"和"导航"耦合死；relay 是一层可替换的适配器，以后上 `twist_mux` 也方便。
- **验证**：`/cmd_vel` Subscription 1，发 0.15 m/s 20 条，odom 走 0.311 m，Gazebo 走 0.310 m。

### ⑥ 自定义 costmap 层失败后，及时止损

- **问题**：第 4 周的"能力分水岭"是写一个 Nav2 插件。
- **过程**：层写出来了（能编译、能加载、日志显示 `updateCosts IN/OUT`），但一启用，`/compute_path_to_pose` 就不回话。
- **排查**：5 组对照实验（关掉层 / 只写空闲代价 / 不做 bounds 扩张 / 不合并 / 无界面渲染 / 拉长启动时序），**全部只在"层真的执行"时卡死**。
- **决策**：止损，改用官方 `KeepoutFilter`，并把插件保留为"未通过"的记录。
- **理由**：继续查的边际收益很低，而"知道什么时候停"本身就是工程能力。
- **验证**：`src/my_bot_nav2_plugins/README.md` 把这 5 组实验写清楚了，以后可以接着查。

### ⑦ 从 filter 换到"真实障碍物"

- **问题**：`KeepoutFilter` 能规划绕行，但控制器会**切内角**冲进禁区。
- **根因**：filter 是在 `plugins` 全部执行**之后**写代价的，写进去的是致命格、**没有梯度**；而 `inflation_layer` 在它之前已经跑完。控制器看不到"禁区边缘要减速"的暗示。
- **备选**：给 `local_costmap` 也挂 filter（274 次 `No valid trajectories`，更糟）、把禁区涂进地图（AMCL 拿假墙做匹配，定位被拉偏 8 m）。
- **选择**：**在 `car_world.sdf` 里放一根真实圆柱**。
- **理由**：雷达看得见 → `obstacle_layer` 写进两份 costmap → `inflation_layer` 长出梯度 → 规划与控制器看到**同一份信息**。
- **验证**：连续多次 0 恢复，路径 4.50–4.55 m、离柱子中心 1.27–1.31 m。

### ⑧ 柱子尺寸从 1.0 m 收到 0.6 m

- **问题**：第一版柱子 r=1.0 m 时，车绕行 6.3 m（直线只要 3.4 m），看着太夸张。
- **调整**：柱子半径 1.0 → 0.6，global `inflation_radius` 1.6 → 0.7，`cost_scaling_factor` 2.0 → 3.0。
- **结果**：路径 4.50–4.55 m，绕行"刚好够用"。
- **经验公式**：**绕行远近 ≈ 障碍物尺寸 > 膨胀半径 > 代价缩放系数**。想让车绕得紧，先缩小障碍物；障碍物是真实的就改膨胀。

---

## 5. 踩过的坑

### 5.1 环境类（换台机器就会再踩）

| 症状 | 根因 | 判据 / 修法 |
|---|---|---|
| Gazebo 窗口一闪就没，`create` 报 `Timed out when getting world names` | WSLg 下 OGRE 抛 `UnimplementedException: GL3PlusTextureGpu::copyTo`，GUI 线程崩了把整个进程树带走 | `export LIBGL_ALWAYS_SOFTWARE=1`；判据 `ign service -l \| grep -c world`（正常 50+） |
| 雷达有话题没数据 | 世界文件缺 `sensors-system` 插件（`empty.sdf` 就没有） | 自己写 `car_world.sdf`，显式加 Sensors 插件 |
| 节点都在，但话题不更新、服务调用超时 | 反复 `pkill -9` 留下 155 个 `/dev/shm/fastrtps_*`，共享内存端口耗尽 | `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*` + `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` |
| `gz_args` 写绝对路径，Gazebo 去 Fuel 下载然后 `exit 255` | 世界文件靠 `IGN_GAZEBO_RESOURCE_PATH` 解析，只认文件名 | 传 `car_world.sdf`，另设资源路径 |
| 新增 launch/config 文件后 `Package not found` / `file not found` | `install(DIRECTORY)` 在 `--symlink-install` 下是**逐文件**建软链 | 加文件就 `colcon build --symlink-install` |
| `pkill -f "ros2 launch"` 之后出现两套栈、节点重名 | 只杀父进程，子进程变孤儿 | 用 `[i]gn gazebo` 这类字符类 + 逐个 pattern 杀，再 `pgrep` 复核 |

### 5.2 语义类（代码看着没问题）

| 症状 | 根因 | 修法 |
|---|---|---|
| `Unable to parse the value of parameter robot_description as yaml` | xacro 注释里写了 `D1: xxx`——**半角冒号+空格**，launch_ros 会先把展开结果当 YAML 解析 | 注释里别用 `: `，或用 `ParameterValue(..., value_type=str)` |
| 插件怎么都不生效、日志里连名字都没有 | `plugins: [..., " keepout_layer"]`——引号里**多了个前导空格** | 逐个字符看 yaml |
| `plugin does not exist. Declared types are X/Y` | yaml 里写成 `X::Y`，pluginlib 注册名是 `X/Y` | 斜杠 |
| 参数文件整份读空、不报错 | `ros__parameters` 写成一个或三个下划线 | 双下划线 |
| 控制器能起但 odom 比例全错 | `wheel_radius` 填错（静默错误，不报错） | 改大一倍，odom 会多报一倍距离 |

### 5.3 静默失败类（最难查）

- **材质名写错**：Gazebo 不报错，模型直接变灰。材质名必须来自内置库。
- **`<gazebo reference="x">` 名字写错**：URDF→SDF 时 fixed joint 会被折叠（lumping），chassis/caster/laser/camera 全并进 `base_link`，`reference` 再也匹配不上——不报错，只是不生效。
- **`updateBounds` 只缩不扩**：层不会报错，只是永远不写值。
- **滤波/插件加载顺序**：`filters` 在 `plugins` 之后执行，顺序错了"能跑但行为怪"。

---

## 6. 验收数据

| 项目 | 数值 | 怎么测的 |
|---|---|---|
| URDF 规模 | 268 行 xacro，8 link / 7 joint | `check_urdf` + `xacro \| wc -l` |
| 整车质量 | 0.68 kg | 各 link 质量相加 |
| odom 精度 | 1.9 mm / 0.48 m（0.4%） | 发 0.2 m/s 3.5 s，比 `/diff_cont/odom` 与 `ign model -p` |
| 雷达 | 10 Hz，360 线，0.12–12 m | `ros2 topic hz /scan` |
| 地图 | 159×160 @ 0.05 m = 7.95×8.00 m | `map_saver_cli` 输出 |
| 导航落点误差 | 0.20–0.25 m | `xy_goal_tolerance = 0.25`，进圈即算到达 |
| 禁区绕行（stage2，filter 只挂 global） | 4.69 m，min 1.30 m，5 次恢复 | 轨迹 CSV |
| 禁区绕行（stage3a，global+local 都挂） | **ABORTED**，1.84 m，21 次恢复 | 同上 |
| 禁区绕行（stage3b，mask 放大到 1.6） | 4.58 m，min 1.33 m（**进圈 0.27 m**） | 同上 |
| 禁区绕行（stage4，真实柱子 r=0.6） | **4.51 m，min 1.27 m，0 次恢复** | 同上 |

四阶段对比图见图 [`docs/evolution.md`](docs/evolution.md)。

---

## 7. 能力自评

| 标尺 | 分数 | 依据 |
|---|---|---|
| **会跑**：把别人的栈跑起来 | 100% | 导航、建图、遥控全通；环境问题基本能自己解 |
| **会调**：改参数并解释因果 | 80% | 膨胀半径、代价缩放、目标容差、控制器切换都试过并有数据 |
| **会加**：加自己的代码 | 15% | 只有 45 行 `cmd_vel_relay.py` 算"自己的"；插件写了但没跑通 |
| **会讲**：把做过的事讲清楚 | 60% | README + 演化记录 + 架构图 + 视频齐了，但没做过口头讲解 |

**最薄弱的是"会加"**：这一环是「使用者」和「改造者」的分界线。插件失败那件事，技术上的失败其实比成功更有价值——它逼着我把 5 组对照实验做完、把"什么时候止损"想清楚。

---

## 8. 如果重来，我会先做这三件事

1. **先定观测判据，再动手**。这次很多时间花在"看起来不对"上：odom 与目标点差 0.2 m 到底正不正常？如果一开始就写清"odom 与真值差 < 1% 算合格"，就不会反复怀疑。
2. **先留基线，再做优化**。控制器 A/B 那次因为起点不一致，数据全部作废；后来才明白"同一插件 + 两个控制器 + 同一路径"才有意义。
3. **先做最小可跑，再加功能**。D 段一次加了 4 个新文件（yaml、桥接、launch、spawner），出错时不知道是哪一层。如果先跑通"一个终端发速度、车能动"，再加 launch，会快很多。

---

## 9. 文件索引

```
car-ws/
├── README.md                     项目说明：怎么跑、怎么复现、验收数据
├── LICENSE                       MIT
├── src/my_bot/
│   ├── description/
│   │   ├── robot.urdf.xacro      整车模型：8 link / 7 joint / 雷达 / 相机
│   │   └── inertial_macros.xacro 三个惯性计算宏（box/cylinder/sphere）
│   ├── launch/
│   │   ├── rsp.launch.py         只起 robot_state_publisher（看模型用）
│   │   ├── launch_sim.launch.py  仿真总入口：gz + rsp + spawn + 两个 spawner + 桥接
│   │   ├── nav2.launch.py        导航总入口：sim + 定位 + 导航 + relay
│   │   ├── nav2_filter.launch.py 阶段 2/3 复现：导航 + 三个 filter 节点
│   │   └── slam.launch.py        建图入口：sim + slam_toolbox
│   ├── config/
│   │   ├── my_controllers.yaml   控制器参数（轮距 0.297 / 半径 0.033）
│   │   ├── gz_bridge.yaml        只桥 /scan 与 /clock
│   │   ├── nav2_params.yaml      Nav2 参数（从官方复制，只改 3 类）
│   │   └── mapper_params_online_async.yaml  slam_toolbox 参数
│   ├── maps/
│   │   ├── my_map2.pgm/.yaml     建好的地图（7.95×8.00 m）
│   │   └── keepout_mask.pgm/.yaml 阶段 2/3 用的禁区 mask
│   ├── scripts/cmd_vel_relay.py  /cmd_vel → /diff_cont/cmd_vel_unstamped
│   └── worlds/car_world.sdf      8×8 m 房间 + 两个箱子 + 一根柱子
├── src/my_bot_nav2_plugins/      自定义 costmap 层（未通过，见其 README）
└── docs/
    ├── architecture.png          架构图（三条链）
    ├── evolution.md              禁区方案的四个阶段 + 数据 + 复现命令
    ├── PROJECT_SUMMARY.md        本文
    ├── demo_rviz.mp4 / demo_gazebo.mp4  真实录屏（56 s）
    ├── stage1_plugin_evidence.png        插件"能加载但不能用"的日志证据
    ├── stage2_filter_vertical.png        阶段 2：filter 绕行
    ├── stage3a_stop.png/.gif/.mp4        阶段 3a：开一半停住
    ├── stage3b_intersect.png/.gif/.mp4   阶段 3b：切内角压进圈
    └── stage4_final_traj.png/.gif        阶段 4：真实柱子的最终版
```

---

## 附：一句话结论

**这个项目让我从"能跑别人的 demo"走到了"能自己拼一条链、并在坏掉的时候定位到层"——但还没到"能自己写一个跑得通的插件"。差的就是这一步。**
