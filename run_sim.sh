#!/bin/bash
# ============================================================
#  car-ws 仿真一键启动
#  用法:  bash ~/car-ws/run_sim.sh
#  作用:  Gazebo(带GUI) + robot_state_publisher + 生成 my_bot
#  退出:  Ctrl-C 一次全关
# ============================================================
source /opt/ros/humble/setup.bash
source "$HOME/car-ws/install/setup.bash"

# WSL2 关键变量：不设这个，Gazebo 的 GUI 会崩在 OGRE 的
# UnimplementedException，然后整个 ign gazebo 进程树一起退出
export LIBGL_ALWAYS_SOFTWARE=1

cleanup() {
  trap - EXIT INT TERM
  echo
  echo ">>> 关闭仿真 ..."
  kill 0 2>/dev/null
  pkill -f "ign gazebo" 2>/dev/null
  exit 0
}
trap cleanup EXIT INT TERM

echo "[1/3] 启动 Gazebo (首次启动约 10-15 秒) ..."
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r -v4 empty.sdf" &
GZ=$!

# 等 Gazebo 的世界服务真正就绪，而不是傻等固定秒数
for i in $(seq 1 30); do
  sleep 1
  if ign service -l 2>/dev/null | grep -q "/gazebo/worlds"; then
    echo "      Gazebo 就绪 (${i}s)"
    break
  fi
done

echo "[2/3] 启动 robot_state_publisher ..."
ros2 launch my_bot rsp.launch.py &
RSP=$!
sleep 5

echo "[3/3] 把 my_bot 放进世界 ..."
ros2 run ros_gz_sim create -topic robot_description -name my_bot -z 0.1

# 把镜头对准小车，省得你手滚
sleep 2
ign service -s /gui/move_to \
  --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean \
  --req 'data: "my_bot"' --timeout 4000 >/dev/null 2>&1

echo
echo "=================================================="
echo "  就绪。Gazebo 里应看到橙色车身 + 黑色雷达。"
echo "  按 Ctrl-C 结束全部进程。"
echo "=================================================="
wait
