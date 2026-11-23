# my_bot_nav2_plugins

自己写的第一个 Nav2 插件：一个 `costmap_2d` 层，在代价地图上画一个圆形禁区。

**结论先说：这个插件能编译、能被 pluginlib 加载、能往代价地图写字，但一启用，Nav2 的规划就再也不回话。所以最终方案没有用它**，禁区改用「世界里放一根真实柱子 + 官方 `KeepoutFilter`（阶段 2/3 演示用）」来验证。这个包保留下来，是为了记录过程，以及给以后继续查留一个起点。

## 它想做什么

在已有地图上划出一块「地图上没有、但车不许进」的区域：地毯、拖线板、临时堆的箱子、打烊后的货架区。和直接改地图（涂黑格子）相比，它是**规则**而不是**数据**——可以运行时改参数、可以叠加多层（限速区、单行道、电梯口）。

## 怎么用（如果你想复现）

1. 编译：

```bash
cd ~/car-ws
colcon build --symlink-install --packages-select my_bot_nav2_plugins
source install/setup.bash
```

2. 在 `nav2_params.yaml` 的 `global_costmap` 里挂上这一层（**必须放在 `inflation_layer` 之前**，否则膨胀长不出来）：

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      plugins: ["static_layer", "obstacle_layer", "keepout_layer", "inflation_layer"]
      keepout_layer:
        plugin: "my_bot_nav2_plugins/KeepOutLayer"   # 斜杠，不是 ::
        enabled: True
        center_x: 0.0
        center_y: -1.8
        radius: 1.0
        keepout_cost: 254
```

3. 起仿真与导航，然后发一个目标。你会看到：

- 日志里正常出现 `Using plugin "keepout_layer"`、`KeepOutLayer(v3) init: center(0.00, -1.80) r=0.80 cost=254 enabled=1`、`updateCosts IN/OUT`；
- RViz 里禁区的格子变成致命色；
- 但 `/compute_path_to_pose` 不再返回，`/cmd_vel` 也不再有输出——车不动。

把 `enabled` 改成 `False`，同一个 `.so` 一切正常（2.8 s 出路径，`planning_time 2 ms`）。

## 已经排除的原因

- `updateCosts` 内部逻辑：改成直接 `return` 仍然卡死。
- 写什么代价：`keepout_cost: 0`（只写空闲）仍然卡死。
- `updateBounds`：注释掉 `touch()` 仍卡死。
- 合并方式：注释掉 `updateWithMax()` 仍卡死。
- 无界面渲染：`gz_args: '-s'` 仍然卡死。
- 启动时序：把所有 TimerAction 拉长到 12/18/22/40 s 仍然卡死。
- 契约接口：`isClearable()` 返回 `true` 或 `false` 都一样。

也就是说：只要这一层**真的执行**，planner 就停摆，与它写什么、怎么算窗口、合不合并、有没有界面都无关。怀疑方向是 layer 与 `Costmap2DROS` 之间的某处契约（尺寸/更新周期/锁），但没有继续查下去。

## 最终怎么解决的

不再往代价地图里「画」禁区，而是在 `car_world.sdf` 里放一根**真实的圆柱**（`<model name="pillar">`，半径 0.6 m，位于 `(0, -1.8)`）：

- 雷达看得见 → `obstacle_layer` 写进两份 costmap → `inflation_layer` 长出梯度；
- 规划器与控制器看到的是**同一份信息**，所以不会出现「规划绕行、控制器切内角」的不一致。

连续多次 SUCCEEDED、0 次恢复，路径 4.50–4.55 m（直线 3.40 m），离柱子中心最近 1.27–1.31 m。

## 文件

- `include/my_bot_nav2_plugins/keepout_layer.hpp` — 类声明（继承 `nav2_costmap_2d::CostmapLayer`）
- `src/keepout_layer.cpp` — 实现（`onInitialize` / `updateBounds` / `updateCosts` / `matchSize` / `drawZone`）
- `keepout_layer.xml` — pluginlib 注册（`my_bot_nav2_plugins/KeepOutLayer`）
- `CMakeLists.txt` — 编译共享库并导出插件描述
