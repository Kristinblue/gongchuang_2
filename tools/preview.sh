#!/usr/bin/env bash
set -euo pipefail

# 允许从任意目录运行，也可以通过 ~/.local/bin 下的软链接运行。
script=$(readlink -f -- "${BASH_SOURCE[0]}")
cd "$(dirname "$script")/.."
unit=gongchuang-preview

case "${1:-start}" in
  ensure-preview)
    if systemctl --user is-active --quiet "$unit.service"; then exit 0; fi
    exec bash "$script" start preview
    ;;
  start-task|reset-task)
    # ROS Humble 的环境脚本会读取尚未设置的变量。
    set +u
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    set -u
    service=/task/start
    if [[ $1 == reset-task ]]; then service=/match/reset; fi
    exec timeout 8s ros2 service call "$service" std_srvs/srv/Trigger '{}'
    ;;
  start-approach|stop-approach)
    if ! systemctl --user is-active --quiet "$unit.service" ||
       [[ $(systemctl --user show "$unit.service" -p Description --value) != 'Gongchuang approach real' ]]; then
      echo '请先启动靠近测试的实车串口模式' >&2
      exit 1
    fi
    set +u
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    set -u
    export ROS_DOMAIN_ID=0
    exec timeout 8s ros2 service call "/approach_test/${1%-approach}" std_srvs/srv/Trigger '{}'
    ;;
  start-getobj|stop-getobj|reset-getobj)
    if ! systemctl --user is-active --quiet "$unit.service" ||
       [[ $(systemctl --user show "$unit.service" -p Description --value) != 'Gongchuang getobj real' ]]; then
      echo '请先启动抓取测试的实车串口模式' >&2
      exit 1
    fi
    set +u
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    set -u
    export ROS_DOMAIN_ID=0
    exec timeout 8s ros2 service call "/getobj_test/${1%-getobj}" std_srvs/srv/Trigger '{}'
    ;;
  start)
    if [[ ! -f install/local_setup.bash ]]; then
      echo "请先运行 bash "$PWD/tools/build.sh"" >&2
      exit 1
    fi
    mode=${2:-preview}
    launch_mode=$mode
    args=(source:=usb camera_fps:=10 camera_fourcc:=YUYV)
    ros_domain=${ROS_DOMAIN_ID:-0}
    description="Gongchuang $mode"
    if [[ $mode == preview || $mode == task || $mode == approach || $mode == getobj ]]; then
      model=$(python3 - install/robot_launch/share/robot_launch/config/robot.yaml <<'PY'
import sys

import yaml

with open(sys.argv[1], encoding='utf-8') as stream:
    settings = yaml.safe_load(stream) or {}
yolo = settings.get('inference_node', {}).get('ros__parameters', {}).get('yolo', {})
print(yolo.get('model_path') or '')
PY
      )
      if [[ -n $model ]]; then
        if [[ $model != /* ]]; then model="$PWD/$model"; fi
        if [[ ! -r $model ]]; then
          echo "无法读取 robot.yaml 配置的模型 $model" >&2
          exit 1
        fi
      else
        model="$PWD/assets/models/train5.rknn"
      fi
    fi
    case "$mode" in
      preview)
        args+=(safety_detector:=true)
        if [[ -r "$model" ]]; then args+=("model:=$model"); fi
        ;;
      camera_test) ;;
      task)
        team=${3:-}
        if [[ $team != red && $team != blue ]]; then
          echo '请选择红方或蓝方' >&2
          exit 2
        fi
        if [[ ! -r "$model" ]]; then
          echo "正式任务需要模型 $model" >&2
          exit 1
        fi
        launch_mode=preview
        args+=("model:=$model" uart:=/dev/ttyS6 "team:=$team" safety_detector:=true)
        description+=" $team"
        ;;
      approach)
        if [[ ${3:-real} != real ]]; then
          echo '用法: preview.sh start approach' >&2
          exit 2
        fi
        if [[ ! -r "$model" ]]; then
          echo "靠近测试需要模型 $model" >&2
          exit 1
        fi
        if [[ ! -c /dev/ttyS6 || ! -r /dev/ttyS6 || ! -w /dev/ttyS6 ]]; then
          echo '无法访问实车串口 /dev/ttyS6' >&2
          exit 1
        fi
        args+=("model:=$model" safety_detector:=true uart:=/dev/ttyS6)
        ros_domain=0
        description+=' real'
        ;;
      getobj)
        if [[ ${3:-real} != real ]]; then
          echo '用法: preview.sh start getobj' >&2
          exit 2
        fi
        if [[ ! -r "$model" ]]; then
          echo "抓取测试需要模型 $model" >&2
          exit 1
        fi
        if [[ ! -c /dev/ttyS6 || ! -r /dev/ttyS6 || ! -w /dev/ttyS6 ]]; then
          echo '无法访问实车串口 /dev/ttyS6' >&2
          exit 1
        fi
        args+=("model:=$model" safety_detector:=true uart:=/dev/ttyS6)
        ros_domain=0
        description+=' real'
        ;;
      *) echo "未知启动模式: $mode" >&2; exit 2 ;;
    esac

    if systemctl --user is-active --quiet "$unit.service"; then
      if [[ $(systemctl --user show "$unit.service" -p Description --value) == "$description" ]]; then
        echo "$mode 已在运行"
        exit 0
      fi
      systemctl --user stop "$unit.service"
    fi
    systemd-run --user --unit="$unit" --collect --description="$description" \
      --working-directory="$PWD" --setenv=OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT=2 \
      --setenv=ROS_DOMAIN_ID="$ros_domain" \
      --setenv=FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/preview_fastdds.xml" \
      /bin/bash "$PWD/tools/run.sh" "mode:=$launch_mode" "${args[@]}"
    ;;
  stop)
    systemctl --user stop "$unit.service"
    ;;
  status)
    systemctl --user status "$unit.service" --no-pager
    ;;
  *)
    echo "用法: bash $script [start [preview|approach|getobj|camera_test|task red|task blue]|start-approach|stop-approach|start-getobj|stop-getobj|reset-getobj|start-task|reset-task|ensure-preview|stop|status]" >&2
    exit 2
    ;;
esac
