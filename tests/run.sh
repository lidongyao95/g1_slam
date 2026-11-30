#!/usr/bin/env bash
# Test entry. `unit` needs no simulator; the others start headless simulations.
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo"
out="$repo/sim/generated/test"

usage() {
    cat <<'EOF'
用法：
  ./g1_slam test                单元测试（不需要仿真器，约 10 秒）
  ./g1_slam test sim [选项]     全部场景测试，多套仿真并行（约 10 分钟）。
                                选项传给批量运行：--jobs N、--only 名称片段、--lite
  ./g1_slam test walk           行走速度扫描：各方向指令速度与实际速度对比（约 7 分钟）
  ./g1_slam test relocalize 地图名     自动重定位检查
  ./g1_slam test localization 地图名   高速行走时的定位误差
场景列表在 tests/scenarios/suite.yaml，结果保存在 sim/generated/batch/。
EOF
}

ros_env() {
    set +u
    source "$repo/shared/env.sh"
    set -u
    export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-74} ROS_LOCALHOST_ONLY=1
}

# Stop a background session and everything it started; do not wait for ever.
stop_session() {
    local pid=$1 waited=0
    kill -TERM -- "-$pid" 2>/dev/null || true
    while kill -0 "$pid" 2>/dev/null && ((waited < 30)); do sleep 1; waited=$((waited + 1)); done
    kill -KILL -- "-$pid" 2>/dev/null || true
}

case "${1:-unit}" in
    -h|--help) usage ;;
    unit)
        ros_env
        /usr/bin/python3 -m pytest "$repo/tests/unit" -q ;;
    sim)
        shift
        exec /usr/bin/python3 "$repo/tests/batch.py" "$repo/tests/scenarios/suite.yaml" "$@" ;;
    relocalize)
        map="$repo/sim/generated/maps/${2:?需要地图名}"
        mkdir -p "$out"
        ros_env
        /usr/bin/python3 "$repo/tests/scenarios/global_initialization.py" --pcd "$map/map.pcd" \
            --binary "$repo/install/open3d_loc/lib/open3d_loc/global_initialize" \
            --out "$(mktemp -d "$out/relocalize.XXXXXX")" ;;
    localization)
        map=${2:?需要地图名}
        mkdir -p "$out"
        log=$(mktemp "$out/localization.XXXXXX.log")
        setsid "$repo/g1_slam" sim nav "$map" --headless >"$log" 2>&1 < <(sleep 900) &
        session=$!
        trap 'stop_session "$session"' EXIT
        waited=0
        until grep -q '定位和导航已就绪' "$log"; do
            kill -0 "$session" 2>/dev/null || { tail -20 "$log"; echo '仿真提前退出'; exit 1; }
            ((waited < 240)) || { tail -20 "$log"; echo '等待仿真就绪超时'; exit 1; }
            sleep 1; waited=$((waited + 1))
        done
        ros_env
        /usr/bin/python3 "$repo/tests/scenarios/localization_speed.py" --output "${log%.log}.json" ;;
    walk)
        mkdir -p "$out"
        ros_env
        export ROS_DOMAIN_ID=${G1_TEST_DOMAIN:-$ROS_DOMAIN_ID}
        setsid "$repo/sim/start.sh" simulator --headless >"$out/walk_simulator.log" 2>&1 &
        simulator=$!
        trap 'stop_session "$simulator"; [[ -z "${controller:-}" ]] || stop_session "$controller"' EXIT
        sleep 6
        setsid "$repo/sim/start.sh" controller >"$out/walk_controller.log" 2>&1 </dev/null &
        controller=$!
        sleep 4
        /usr/bin/python3 "$repo/tests/scenarios/walking_sweep.py" --output "$out/walking_sweep.json" ;;
    *) usage; exit 2 ;;
esac
