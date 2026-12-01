#!/usr/bin/env bash
# Real-robot localization. `status` reads the sensor and localization state;
# `localize` finds the robot on a saved map and keeps tracking (started by robot/nav.sh).
workflow=robot-localize
source "$(dirname -- "${BASH_SOURCE[0]}")/../shared/lib.sh"
source "$repo/robot/live_env.sh"

usage() {
    cat <<'USAGE'
用法：
  ./g1_slam robot status
      查看雷达、FAST-LIO、定位和运控模式。
  robot/localize.sh localize --map MAP.ply [--search] [--initial X Y Z ROLL PITCH YAW]
      在地图上持续定位，期间保持机器人静止。由 ./g1_slam robot nav 调用。
      默认从地图记录的起点开始：机器人要站在建图时的出发点，朝向相同。
      --search   机器人不在起点时用：在整张地图里搜索位置。迷宫里各处长得一样，搜索不可靠。
      --initial  手动给出初始位姿（米、度），调试用。
USAGE
}

mode=status
case "${1:-}" in
    status|localize) mode=$1; shift ;;
    -h|--help) usage; exit 0 ;;
esac
map= lidar= initial=() search=
while (($#)); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --map) need_args 2 "$#" "$1"; map=$(absolute "$2"); shift 2 ;;
        --search) search=true; shift ;;
        --initial) need_args 7 "$#" "$1"; initial=("$2" "$3" "$4" "$5" "$6" "$7"); shift 7 ;;
        *) usage_error "未知参数 $1" ;;
    esac
done
if [[ "$mode" == localize ]]; then
    [[ -n "$map" ]] || usage_error "localize 需要 --map"
    check_file "$map"
    if ((${#initial[@]})); then
        ((${#initial[@]} == 6)) || usage_error "初值需要六个数"
        values=$("${G1_PYTHON:-python3}" -c 'import math,sys; v=list(map(float,sys.argv[1:])); assert all(map(math.isfinite,v)); print(*(format(x,".9f") for x in v))' "${initial[@]}") ||
            usage_error "初值必须为有限数"
        read -r -a initial <<<"$values"
    fi
else
    [[ -z "$map" ]] && ((${#initial[@]} == 0)) || usage_error "地图和初值用于 localize"
fi
log_session
load_ros 223
require_real_graph
if [[ "$mode" == status ]]; then
    bad=0
    probe lidar --seconds 6 --lidar-topic "$lidar" 2>&1 | tee "$run_dir/lidar.log" || { say "雷达或 IMU 检查失败"; bad=1; }
    probe lio --seconds 6 2>&1 | tee "$run_dir/lio.log" || { say "FAST-LIO 检查失败"; bad=1; }
    probe localized --seconds 6 2>&1 | tee "$run_dir/localization.log" || { say "定位健康或 map → body 检查失败"; bad=1; }
    timeout 8 "$repo/robot/sdk/fsm.sh" get 2>&1 | tee "$run_dir/fsm.log" || { say "运控模式查询失败"; bad=1; }
    ((bad == 0)) || fail "有检查项未通过，见上方输出"
    say "状态检查全部通过"
    exit 0
fi

preflight_processes localization
ros_packages fast_lio livox_ros_driver2 open3d_loc tf2_ros
lock_run "real-lio-$ROS_DOMAIN_ID"
probe free --node global_localization_node --topic /localization_3d_registration_ok ||
    fail "检测到持续配准会话；先结束该会话或运行 status"
ensure_livox "$lidar"
if probe free --topic /Odometry_loc --topic /cloud_registered_body_1; then
    mkdir -p "$run_dir/lio_debug"
    start_bg fast-lio ros2 run fast_lio fastlio_mapping --ros-args \
        --params-file "$repo/packages/fast_lio/config/mid360.yaml" \
        -p use_sim_time:=false -p "common.lid_topic:=$lidar_topic" \
        -p "common.input_roll_180:=${G1_INPUT_ROLL_180:-true}" \
        -p common.check_imu_z_up:=true -p pcd_save.pcd_save_en:=false \
        -p "debug_log_dir:=$run_dir/lio_debug"
fi
wait_ready lio --seconds "${G1_LIO_WAIT_SECONDS:-45}"
if probe tf --target map --frame body --seconds 3; then
    fail "已有 map → body TF；检查是否仍运行静态对齐或旧定位会话"
fi

if ((${#initial[@]} == 0)) && [[ -z "$search" ]]; then
    # The start pose belongs to the map (metadata.json beside it). Maps exported before it was
    # written have the same start: the map's origin is where mapping began.
    metadata="$(dirname -- "$map")/metadata.json"
    values=$(/usr/bin/python3 - "$metadata" <<'START_POSE'
import json, math, sys
from pathlib import Path
path = Path(sys.argv[1])
pose = json.loads(path.read_text()).get('start_pose') if path.is_file() else None
pose = [0.] * 6 if pose is None else [float(value) for value in pose]
assert len(pose) == 6 and all(math.isfinite(value) for value in pose)
print(*pose)
START_POSE
    ) || fail "地图 metadata.json 里的 start_pose 无效"
    read -r -a initial <<<"$values"
    say "从地图记录的起点开始定位：机器人应站在建图时的出发点，朝向相同。"
fi
if ((${#initial[@]} == 0)); then
    initializer="$(ros2 pkg prefix open3d_loc)/lib/open3d_loc/global_initialize"
    [[ -x "$initializer" ]] || fail "缺少自动重定位程序；请先重新构建 open3d_loc"
    say '正在自动检测地图位置与朝向，请保持机器人静止；无需输入初值。'
    /usr/bin/python3 "$repo/robot/capture_global_scans.py" "$run_dir/global-scans" 2>&1 |
        tee "$run_dir/global-capture.log" || fail "自动重定位扫描采集失败；未启动地图定位"
    say '全图搜索与多候选/三组扫描验证中，最长 120 秒。'
    timeout --foreground 120 "$initializer" "$map" \
        "$run_dir/global-scans/scan1.ply" "$run_dir/global-scans/scan2.ply" "$run_dir/global-scans/scan3.ply" \
        "$run_dir/global-initialization.json" 2>&1 | tee "$run_dir/global-search.log" ||
        fail "自动重定位失败、存在位置歧义或搜索超时；查看 global-search.log；未发布候选地图位姿"
    values=$(/usr/bin/python3 - "$run_dir/global-initialization.json" <<'AUTO_INITIAL'
import json,math,sys
result=json.load(open(sys.argv[1]))
values=result['initial']
assert result['accepted'] is True and len(values)==6 and all(math.isfinite(v) for v in values)
print(*values)
AUTO_INITIAL
    ) || fail "自动重定位输出无效"
    read -r -a initial <<<"$values"
    say "自动重定位已通过多组扫描验证，开始持续跟踪。结果记录在 $run_dir/global-initialization.json"
fi

start_bg open3d ros2 launch "$repo/shared/localization.launch.py" \
    "repo:=$repo" "map_ply:=$map" real_robot:=true start_lio:=false use_sim_time:=false \
    "initial_x:=${initial[0]}" "initial_y:=${initial[1]}" "initial_z:=${initial[2]}" \
    "initial_roll:=${initial[3]}" "initial_pitch:=${initial[4]}" "initial_yaw:=${initial[5]}"
if ! probe localized --seconds 75 2>&1 | tee "$run_dir/probe-localized.log"; then
    assert_running
    # The node prints how much of the current scan lies on the map; it must exceed 0.5.
    score=$(grep -o 'eva fitness: [0-9.]*' "$run_dir/open3d.log" | tail -1 | cut -d' ' -f3 || true)
    fail "定位没有成功：当前扫描和地图的吻合度是 ${score:-未知}，要超过 0.5。确认机器人站在建图时的出发点、朝向相同，周围没有人和建图时没有的东西；不在起点时加 --search"
fi
assert_running
say "定位成功，map → body 持续更新。"
session_wait
