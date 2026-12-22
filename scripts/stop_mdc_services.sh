#!/bin/bash

set -u

APP_ROOT="${1:-/opt/usr/uav_ws/uav_deploy}"
STATE_ROOT="/opt/usr/uav_ws/.mdc_launcher/$(basename "$APP_ROOT")"
PID_DIR="$STATE_ROOT/pid"

SERVICES=(
  "planning_base_copyExecutable4"
  "LidarDetectionExecutable1"
  "SomeipEventToMcuServerExe"
  "SomeipEventToMcuClientExe"
)

is_running() {
  local pid="$1"
  [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}

stop_pid_group() {
  local pid="$1"

  if ! is_running "$pid"; then
    return 0
  fi

  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true

  for _ in 1 2 3 4 5; do
    if ! is_running "$pid"; then
      return 0
    fi
    sleep 1
  done

  kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
}

require_root() {
  if [ "$(id -u)" -ne 0 ]; then
    echo "请使用 root 运行，例如: sudo $0"
    exit 1
  fi
}

stop_by_pattern() {
  local service_name="$1"
  local pattern="$2"
  local pid_list
  local pid

  pid_list="$(pgrep -f "$pattern" 2>/dev/null || true)"
  if [ -z "$pid_list" ]; then
    echo "$service_name: 未找到运行中的进程"
    return 0
  fi

  while IFS= read -r pid; do
    [ -z "$pid" ] && continue
    echo "停止 $service_name (PID: $pid)"
    stop_pid_group "$pid"
  done <<< "$pid_list"
}

main() {
  local service_name
  local pid_file
  local pid
  local stopped_any=0

  require_root

  if [ ! -d "$PID_DIR" ]; then
    echo "未找到PID目录，尝试按程序路径回收进程..."
    stop_by_pattern "planning_base_copyExecutable4" "$APP_ROOT/gea/runtime_service/planning_base_copyExecutable4/bin/planning_base_copyExecutable4"
    stop_by_pattern "LidarDetectionExecutable1" "$APP_ROOT/gea/runtime_service/LidarDetectionExecutable1/bin/LidarDetectionExecutable1"
    stop_by_pattern "SomeipEventToMcuServerExe" "$APP_ROOT/gea/runtime_service/SomeipEventToMcuServerExe/bin/SomeipEventToMcuServerExe"
    stop_by_pattern "SomeipEventToMcuClientExe" "$APP_ROOT/gea/runtime_service/SomeipEventToMcuClientExe/bin/SomeipEventToMcuClientExe"
    echo "停止完成。"
    exit 0
  fi

  for service_name in "${SERVICES[@]}"; do
    pid_file="$PID_DIR/$service_name.pid"

    if [ ! -f "$pid_file" ]; then
      echo "$service_name: 未找到PID文件，跳过"
      continue
    fi

    pid="$(cat "$pid_file" 2>/dev/null)"
    if is_running "$pid"; then
      echo "停止 $service_name (PID: $pid)"
      stop_pid_group "$pid"
      stopped_any=1
    else
      echo "$service_name: PID文件已过期，清理中"
    fi

    rm -f "$pid_file"
  done

  if [ "$stopped_any" -eq 0 ]; then
    echo "没有发现正在运行的受管进程。"
  else
    echo "停止完成。"
  fi
}

main "$@"
