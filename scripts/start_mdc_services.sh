#!/bin/bash

set -u

APP_ROOT="${1:-/opt/usr/uav_ws/uav_deploy}"
RUN_DIR="$APP_ROOT/gea/script"
STATE_ROOT="/opt/usr/uav_ws/.mdc_launcher/$(basename "$APP_ROOT")"
PID_DIR="$STATE_ROOT/pid"
LOG_DIR="$STATE_ROOT/log"
LINK_IFACE="${MDC_LINK_IFACE:-eth0.12}"
LINK_ADDR="${MDC_LINK_ADDR:-192.168.16.116/24}"

SERVICES=(
  "SomeipEventToMcuClientExe_run.sh"
  "SomeipEventToMcuServerExe_run.sh"
  "LidarDetectionExecutable1_run.sh"
  "planning_base_copyExecutable4_run.sh"
)

started_pids=()

service_key() {
  local script_name="$1"
  echo "${script_name%_run.sh}"
}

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

cleanup_partial_start() {
  local pid

  if [ "${#started_pids[@]}" -eq 0 ]; then
    return 0
  fi

  echo "检测到部分服务启动失败，开始回收已启动进程..."

  for pid in "${started_pids[@]}"; do
    stop_pid_group "$pid"
  done

  rm -f "$PID_DIR"/*.pid 2>/dev/null || true
}

require_root() {
  if [ "$(id -u)" -ne 0 ]; then
    echo "请使用 root 运行，例如: sudo $0"
    exit 1
  fi
}

check_layout() {
  local script_name

  if [ ! -d "$RUN_DIR" ]; then
    echo "找不到运行目录: $RUN_DIR"
    exit 1
  fi

  for script_name in "${SERVICES[@]}"; do
    if [ ! -x "$RUN_DIR/$script_name" ]; then
      echo "缺少启动脚本: $RUN_DIR/$script_name"
      exit 1
    fi
  done

  mkdir -p "$PID_DIR" "$LOG_DIR"
}

ensure_link_addr() {
  if ! ip link show "$LINK_IFACE" >/dev/null 2>&1; then
    echo "网卡不存在: $LINK_IFACE"
    exit 1
  fi

  if ip addr show dev "$LINK_IFACE" | grep -Fq "inet $LINK_ADDR"; then
    echo "链路地址已存在: $LINK_IFACE -> $LINK_ADDR"
    return 0
  fi

  echo "配置链路地址: ip addr add $LINK_ADDR dev $LINK_IFACE"
  if ! ip addr add "$LINK_ADDR" dev "$LINK_IFACE" 2>/tmp/fz_0409_ip_add.err; then
    if ip addr show dev "$LINK_IFACE" | grep -Fq "inet $LINK_ADDR"; then
      echo "链路地址已可用: $LINK_IFACE -> $LINK_ADDR"
      rm -f /tmp/fz_0409_ip_add.err
      return 0
    fi

    echo "配置链路地址失败:"
    cat /tmp/fz_0409_ip_add.err
    rm -f /tmp/fz_0409_ip_add.err
    exit 1
  fi

  rm -f /tmp/fz_0409_ip_add.err
}

ensure_not_running() {
  local script_name
  local key
  local pid_file
  local pid
  local has_running=0

  for script_name in "${SERVICES[@]}"; do
    key="$(service_key "$script_name")"
    pid_file="$PID_DIR/$key.pid"

    if [ ! -f "$pid_file" ]; then
      continue
    fi

    pid="$(cat "$pid_file" 2>/dev/null)"
    if is_running "$pid"; then
      echo "$key 已在运行 (PID: $pid)"
      has_running=1
    else
      rm -f "$pid_file"
    fi
  done

  if [ "$has_running" -ne 0 ]; then
    echo "请先执行停止脚本，避免重复启动。"
    exit 1
  fi
}

start_one() {
  local script_name="$1"
  local key
  local log_file
  local pid_file
  local pid

  key="$(service_key "$script_name")"
  log_file="$LOG_DIR/$key.log"
  pid_file="$PID_DIR/$key.pid"

  nohup setsid bash -lc "cd \"$RUN_DIR\" && printf '1\n' | ./$script_name" >"$log_file" 2>&1 < /dev/null &
  pid=$!

  echo "$pid" >"$pid_file"
  started_pids+=("$pid")

  sleep 2
  if is_running "$pid"; then
    echo "已启动 $key (PID: $pid)"
    echo "日志: $log_file"
    return 0
  fi

  echo "启动失败: $key"
  echo "最近日志:"
  tail -n 40 "$log_file" 2>/dev/null || true
  rm -f "$pid_file"
  return 1
}

main() {
  local script_name

  require_root
  check_layout
  ensure_link_addr
  ensure_not_running

  trap cleanup_partial_start EXIT

  for script_name in "${SERVICES[@]}"; do
    if ! start_one "$script_name"; then
      exit 1
    fi
    sleep 1
  done

  trap - EXIT

  echo ""
  echo "全部服务已在后台启动。"
  echo "运行目录: $RUN_DIR"
  echo "PID目录: $PID_DIR"
  echo "日志目录: $LOG_DIR"
  echo "停止命令: /opt/usr/uav_ws/stop_uav_deploy.sh $APP_ROOT"
}

main "$@"
