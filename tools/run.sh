#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/local_setup.bash
if [[ -x tools/.venv/bin/python3 ]]; then
  export VIRTUAL_ENV="$PWD/tools/.venv"
  export PATH="$VIRTUAL_ENV/bin:$PATH"
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/tools/logs/ros}"
sim_pid=
serial_pid=
test_pid=
cleanup() {
  for pid in "$test_pid" "$serial_pid" "$sim_pid"; do
    if [[ -n $pid ]]; then
      kill "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}

# 客户端关掉 SSH 时脚本会先收到 SIGHUP，Ctrl+C 是 SIGINT。先清理子进程再退出，
# 否则 serial_node 会继续占着 /dev/ttyS6。
trap cleanup EXIT
trap 'cleanup; exit 130' INT
trap 'cleanup; exit 143' TERM
trap 'cleanup; exit 129' HUP

start_stm32_sim() {
  coproc STM32_SIM { exec python3 tools/stm32_sim.py --device-only; }
  sim_pid=$STM32_SIM_PID
  if ! read -r -t 5 uart <&"${STM32_SIM[0]}"; then
    echo 'STM32 模拟器未提供串口设备' >&2
    exit 1
  fi
}

if [[ ${1:-} == data_collector ]]; then
  shift
  exec ros2 run tests_pkg data_collector "$@"
fi

if [[ ${1:-} == serial ]]; then
  export ROS_DOMAIN_ID=28 ROS_LOCALHOST_ONLY=1
  namespace="/serial_test_$$"
  uart=${2:-}
  if [[ -z $uart ]]; then
    start_stm32_sim
  fi
  serial_prefix=$(ros2 pkg prefix communication_pkg)
  "$serial_prefix/lib/communication_pkg/serial_node" --ros-args -r "__ns:=$namespace" \
    -p "uart.device:=$uart" &
  serial_pid=$!
  # 测试节点也挂在后台，wait 被信号打断时才能立刻执行 trap 清理。
  # 直接执行包里的可执行文件，ros2 run 会多一层包装进程，杀掉时真正的节点会变成孤儿。
  # 非交互 bash 会把后台命令的 stdin 接到 /dev/null，这里显式继承终端的 stdin，
  # 否则 input() 立刻读到 EOF，测试节点会直接退出。
  tests_prefix=$(ros2 pkg prefix tests_pkg)
  "$tests_prefix/lib/tests_pkg/serial_test_node" --ros-args -r "__ns:=$namespace" <&0 &
  test_pid=$!
  wait "$test_pid"
  exit
fi
extra_args=()
if [[ ${1:-} == track ]]; then
  extra_args=(mode:=track)
  shift
elif [[ ${1:-} == getobj ]]; then
  extra_args=(mode:=getobj)
  shift
fi
for arg in "$@"; do
  if [[ $arg == simulate_uart:=true ]]; then
    export ROS_DOMAIN_ID=27
    start_stm32_sim
    ros2 launch robot_launch robot.launch.py "${extra_args[@]}" "$@" "uart:=$uart"
    exit
  fi
done
exec ros2 launch robot_launch robot.launch.py "${extra_args[@]}" "$@"
