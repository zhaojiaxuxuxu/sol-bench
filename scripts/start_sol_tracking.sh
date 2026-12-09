#!/usr/bin/env bash
# Start the STM32 bridge, one velocity channel and the operator window.
set -eo pipefail
cd "$(dirname -- "$0")/.."
source /opt/ros/humble/setup.bash
if [[ ! -f install/setup.bash ]]; then
    echo "请先编译：colcon build --symlink-install --packages-up-to stm32_driver robstride_driver sol_bench" >&2
    exit 1
fi
source install/setup.bash
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/sol-tracking-$UID.lock"
flock -n 9 || { echo '本机已有一个跟踪启动程序在运行。' >&2; exit 1; }
config="${SOL_CONFIG:-$HOME/.config/sol_bench/sol.ini}"
assist=0
if [[ ${1:-} == --assist ]]; then assist=1; shift; fi
hardware=$(python3 - "$config" "$assist" <<'PY'
import sys
import math
from sol_bench.tracking_model import Settings, read_ini
cfg = Settings.load(sys.argv[1], allow_current=sys.argv[2]=='1')
limit = read_ini(sys.argv[1]).getfloat('assist','max_current_a',fallback=0.) if cfg.channel==3 else 0.
if not math.isfinite(limit) or (cfg.channel==3 and limit<=0):
    sys.exit('请配置实测允许的正电流上限 [assist] max_current_a')
print(cfg.can_interface, cfg.channel, cfg.motor_id, cfg.master_id, limit, sep='\n')
PY
)
mapfile -t hw <<< "$hardware"
iface=${hw[0]}
channel=${hw[1]}
motor_id=${hw[2]}
master_id=${hw[3]}
port="${SOL_PORT:-/dev/ttyACM0}"
for name in stm32_driver/stm_bridge_cpp robstride_driver/robstride_driver_node sol_bench/sol_bench; do
    pkg=${name%/*}
    binary="$(ros2 pkg prefix "$pkg")/lib/$name"
    [[ -x "$binary" ]] || { echo "找不到程序：$binary" >&2; exit 1; }
    case $pkg in
        stm32_driver) bridge="$binary";;
        robstride_driver) driver="$binary";;
        sol_bench) gui="$binary";;
    esac
done
nodes=$(ros2 node list)
export SOL_TRACKING_BINARY="$(ros2 pkg prefix robstride_driver)/lib/robstride_driver/sol_tracking_native"
[[ -x "$SOL_TRACKING_BINARY" ]] || { echo "请重新编译 robstride_driver，缺少 C++ 200 Hz 控制器"; exit 1; }
if grep -Eq '^/(robstride_driver_node|sol_native_tracking|sol_bench_control|sol_bench_observer)$' <<< "$nodes"; then
    echo '请在旧上位机和电机驱动终端按 Ctrl+C，退出后再启动。' >&2
    exit 1
fi
if (( assist )); then
    gui="$(ros2 pkg prefix sol_bench)/lib/sol_bench/phase_assist"
    [[ -x "$gui" ]] || { echo '请重新编译 sol_bench'; exit 1; }
    ros2 pkg prefix ankle_perception >/dev/null
fi
link=$(ip -details link show dev "$iface")
if grep -Eq '<([^>]*,)?UP(,[^>]*)?>' <<< "$link"; then
    grep -Eq 'bitrate 1000000([[:space:]]|$)' <<< "$link" || { echo "$iface 已启用，请核对当前波特率。台架使用 1 Mbit/s。" >&2; exit 1; }
else
    sudo ip link set dev "$iface" type can bitrate 1000000
    sudo ip link set dev "$iface" up
fi
logs=$(mktemp -d "${TMPDIR:-/tmp}/sol-tracking.XXXXXX")
echo "本次驱动日志：$logs"
children=()
cleanup() {
    if (( ${#children[@]} )); then
        kill -TERM "${children[@]}" 2>/dev/null || true
        wait "${children[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if ! grep -qx '/stm32_bridge_node' <<< "$nodes"; then
    echo "自动打开 STM32 数据接收，等待 $port"
    "$bridge" --ros-args -p "port:=$port" >"$logs/stm32.log" 2>&1 &
    children+=("$!")
else
    echo '使用运行中的 STM32 采集节点，窗口将显示实时收包状态。'
fi
if (( assist )) && ! grep -qx '/ankle_perception' <<< "$nodes"; then
    ros2 launch ankle_perception perception_only.launch.py terrain:=flat start_bridge:=false >"$logs/phase.log" 2>&1 &
    children+=("$!")
fi
while true; do
    "$driver" --ros-args -p "can_interface:=$iface" -p "master_id:=$master_id" \
        -p "bench_channel:=$channel" -p "motor_${channel}_id:=$motor_id" \
        -p "max_current:=${hw[4]}" -p enable_on_start:=false -p control_rate_hz:=200.0 -p max_velocity:=0.2 >>"$logs/motor.log" 2>&1 &
    motor_pid=$!
    children+=("$motor_pid")
    status=0
    "$gui" --config "$config" "$@" || status=$?
    if [[ $status -ne 75 ]]; then exit "$status"; fi
    kill -TERM "$motor_pid" 2>/dev/null || true
    wait "$motor_pid" 2>/dev/null || true
    unset 'children[-1]'
    motor_id=$(python3 -c 'import sys; from sol_bench.tracking_model import Settings; print(Settings.load(sys.argv[1]).motor_id)' "$config")
done
