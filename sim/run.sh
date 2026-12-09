#!/usr/bin/env bash
# Simulation entry: build a map by walking a scene, or localize and navigate on a saved map.
workflow=sim
source "$(dirname -- "${BASH_SOURCE[0]}")/../shared/lib.sh"
sim="$repo/sim"
maps="$repo/sim/generated/maps"
headless=false
scene= start=() start_yaw=
profile=full
injected=false
goal=() goal_name= obstacle=() test_options=() record= gantry= extra_params= lite= rate=1 actors= detector= truth_objects= title=

usage() {
    cat <<EOF
用法：
  ./g1_slam sim map [地图名] [--scene 场景] [--gantry]
  ./g1_slam sim nav [地图名] [--scene 场景] [--goal X Y | --goal 目标名]
  ./g1_slam sim scenes           列出每个场景可用的目标、人物组和障碍

场景：$(scene_tool list)
      默认 room。地图名默认和场景同名，保存在 sim/generated/maps/ 下。
      目标名、人物组和障碍每个场景各不相同，场景没有的会被拒绝；用 ./g1_slam sim scenes 查看。
没有图形界面时自动以无窗口方式运行，也可以加 --headless 强制无窗口。

map：按住 w/a/s/d 前后左右移动（约 0.5 m/s，自动保持朝向走直线），q/e 转向，松手即停，回车保存。
     同名的旧地图在建图开始时就被删除；想保留就换一个地图名。
     --gantry：不用键盘，由吊架吊着机器人沿场景里的每一条通道走一遍，自动保存。
nav：启动后在 RViz 里用 Nav2 Goal 点目标；--goal 直接发一个目标并等待结果，不写就自己点。

     --lite：用简化仿真代替 MuJoCo。机器人是一个按实测响应跟随速度指令的圆盘，
             没有物理、行走策略、FAST-LIO 和地图定位，启动快、占用小，用来快速试导航逻辑。
             --rate N 让简化仿真以 N 倍速运行。结果要回到完整仿真里确认。

nav 的参数，所有场景都能用：
  --detector             用雷达分辨挡路的是人还是别的东西，行为树据此决定等待还是放弃
  --truth-objects        不用雷达识别，由仿真器直接给出 6 米内的人和其他物体的位置（对照用）
  --record               记录这次运行（和 --goal 一起用），保存在本次日志目录的 frames/ 下。无窗口运行时
                         结束后自动画成视频；开着窗口时不画，结束后手动运行
                         .deps/venv/bin/python sim/recorder.py 日志目录/frames
                         视频从机器人出发前一秒开始
  --title 文字           视频左上角的小标题（默认是场景名和人物组名）
  --profile 名称         导航配置：full（默认：CentringController、完整行为树、近距离保护）
                         或 base（只用真机的基础参数 params.yaml：DWB、0.4 m/s、不横移；
                         行为树、膨胀半径和局部代价地图仍与真机不同）
  --params 文件          再叠加一份 YAML 参数，用来试参数而不改配置文件
  --start X Y            机器人起点（默认用场景的起点）
  --start-yaw RAD        机器人起始朝向
  --cancel-after N       发出 --goal 的目标 N 秒后取消
  --timeout N            等 --goal 的目标完成的最长时间，默认 45 秒；用了 --actors（场景里有人）时默认 150 秒

nav 的参数，只有部分场景支持（./g1_slam sim scenes 列出哪些场景有什么）：
  --actors 名称          场景里加入按脚本站立或走动的人和物体。第一个目标发出时他们开始行动，
                         不管目标来自 --goal 还是 RViz
  --obstacle-after N     发出 --goal 的目标 N 秒后放入障碍
  --obstacle-clear-after N  放入障碍 N 秒后移走
  --moving-obstacle      场景里加一块来回移动的挡板
EOF
}

scene_tool() { (cd "$sim" && /usr/bin/python3 scene_map.py "$@"); }
is_number() { [[ "$1" =~ ^-?[0-9]+(\.[0-9]+)?$ ]]; }

parse_options() {
    local clearing=false
    while (($#)); do
        case "$1" in
            -h|--help) usage; exit 0 ;;
            --headless) headless=true; shift ;;
            --record) record=true; shift ;;
            --gantry) gantry=true; shift ;;
            --lite) lite=true; shift ;;
            --detector) detector=true; shift ;;
            --truth-objects) truth_objects=true; shift ;;
            --title) need_args 2 "$#" "$1"; title=$2; shift 2 ;;
            --actors) need_args 2 "$#" "$1"; actors=$2; shift 2 ;;
            --rate) need_args 2 "$#" "$1"; is_number "$2" || usage_error "--rate 需要数字"; rate=$2; shift 2 ;;
            --scene) need_args 2 "$#" "$1"; scene=$2; shift 2 ;;
            --start)
                need_args 3 "$#" "$1"
                is_number "$2" && is_number "$3" || usage_error "--start 需要两个数字"
                start=("$2" "$3"); shift 3 ;;
            --goal)
                need_args 2 "$#" "$1"
                if is_number "$2"; then
                    need_args 3 "$#" "$1"
                    is_number "$3" || usage_error "--goal 需要两个数字，或一个目标名"
                    goal=(--x "$2" --y "$3"); shift 3
                else
                    goal_name=$2; shift 2
                fi ;;
            --start-yaw) need_args 2 "$#" "$1"; is_number "$2" || usage_error "--start-yaw 需要数字"; start_yaw=$2; shift 2 ;;
            --moving-obstacle) obstacle=(--moving-obstacle); shift ;;
            --profile) need_args 2 "$#" "$1"; profile=$2; shift 2 ;;
            --params) need_args 2 "$#" "$1"; extra_params=$(absolute "$2"); check_file "$extra_params"; shift 2 ;;
            --obstacle-after|--cancel-after|--obstacle-clear-after|--timeout)
                need_args 2 "$#" "$1"
                is_number "$2" || usage_error "$1 需要秒数"
                if [[ "$1" == --obstacle-after ]]; then injected=true; fi
                if [[ "$1" == --obstacle-clear-after ]]; then clearing=true; fi
                test_options+=("$1" "$2"); shift 2 ;;
            *) usage_error "未知参数 $1" ;;
        esac
    done
    if [[ "$stage" == map ]] && { ((${#goal[@]} + ${#obstacle[@]} + ${#test_options[@]})) || [[ -n "$goal_name$record" ]]; }; then
        usage_error "map 只接受 --scene、--gantry 和 --headless"
    fi
    [[ -z "$gantry" || "$stage" == map ]] || usage_error "--gantry 只用于 map"
    [[ -z "$lite" || "$stage" == nav ]] || usage_error "--lite 只用于 nav"
    [[ -z "$lite" || -z "$record$obstacle" ]] || usage_error "--lite 不支持 --record 和 --moving-obstacle"
    ((${#test_options[@]} == 0)) || [[ ${#goal[@]} -ne 0 || -n "$goal_name" ]] || usage_error "障碍和取消参数需要同时给 --goal"
    if "$clearing" && ! "$injected"; then usage_error "--obstacle-clear-after 需要 --obstacle-after"; fi
    [[ -n "${DISPLAY:-}" ]] || headless=true
}

# Decide scene, map directory and start pose once the options are known.
resolve_scene() {
    if [[ -z "$map_name" ]]; then map_name=${scene:-room}; fi
    map_dir="$maps/$map_name"
    if [[ -z "$scene" ]]; then
        if [[ "$stage" == nav && -d "$map_dir" ]]; then scene=$(scene_tool scene "$map_dir"); else scene=room; fi
    fi
    local pose
    pose=$(scene_tool start "$scene") || usage_error "没有场景 ${scene}；可选：$(scene_tool list)"
    read -r scene_x scene_y scene_yaw <<<"$pose"
    # Refuse what this scene does not offer before anything is started.
    local -a wanted=()
    local remark
    [[ -z "$actors" ]] || wanted+=(--actors "$actors")
    [[ -z "$goal_name" ]] || wanted+=(--goal "$goal_name")
    ! "$injected" || wanted+=(--obstacle)
    ((${#obstacle[@]} == 0)) || wanted+=(--moving-obstacle)
    remark=$(scene_tool check "$scene" "${wanted[@]}") || usage_error "$remark"
    [[ -z "$remark" ]] || say "$remark"
    if ((${#start[@]})); then scene_x=${start[0]}; scene_y=${start[1]}; fi
    if [[ -n "$start_yaw" ]]; then scene_yaw=$start_yaw; fi
}

preflight() {
    log_session "$repo/sim/generated/logs"
    export ROS_LOCALHOST_ONLY=1
    load_ros 74
    ros_packages fast_lio open3d_loc
    "$headless" || ros_packages rviz2
    local artifact
    for artifact in .deps/venv/bin/python .deps/controller-build/g1_ctrl .deps/controller-build/libg1_dds_bridge.so .deps/g1-controller/config.yaml; do
        [[ -s "$repo/$artifact" ]] || fail "缺少 ${artifact}；先运行 ./g1_slam setup"
    done
    preflight_processes all
    lock_run "simulation-$ROS_DOMAIN_ID"
    probe free --node g1_mujoco_sensors --node global_localization_node \
        --topic /clock --topic /Odometry_loc --topic /livox/imu --topic /g1_sim/ground_truth \
        --topic /cmd_vel --topic /cmd_vel_nav ||
        fail "已有一轮仿真在运行；先在它的终端按 Ctrl+C"
    nav_graph_empty || fail "已有 Nav2 在运行；先结束上一轮仿真"
}

operator() { /usr/bin/python3 "$sim/operator_cli.py" "$@"; }

start_robot() {
    local -a sim_args=(--scene "$scene" --start-x "$scene_x" --start-y "$scene_y" --start-yaw "$scene_yaw" "${obstacle[@]}")
    if "$headless"; then sim_args+=(--headless); fi
    if [[ -n "$record" ]]; then sim_args+=(--record "$run_dir/frames" --record-title "${title:-$scene${actors:+ · $actors}}"); fi
    if [[ -n "$gantry" ]]; then sim_args+=(--gantry); fi
    if [[ -n "$actors" ]]; then sim_args+=(--actors "$actors"); fi
    # The map's origin in the scene: needed to place people (their script is in scene
    # coordinates) and to draw the planned route, which is in map coordinates, on a video.
    if [[ "$stage" == nav ]]; then sim_args+=(--map-dir "$map_dir"); fi
    if [[ -n "$truth_objects" ]]; then sim_args+=(--truth-objects); fi
    start_bg mujoco "$sim/start.sh" simulator "${sim_args[@]}"
    wait_ready clock --seconds 25
    [[ -z "$gantry" ]] || return 0      # the gantry carries the robot; no walking controller
    start_bg controller "$sim/start.sh" controller
    # Later stages check this lock to know the controller is alive.
    local attempt
    for attempt in {1..100}; do
        if ! flock -n "$repo/.deps/walking-controller-${ROS_DOMAIN_ID}.lock" true; then return 0; fi
        assert_running
        sleep .1
    done
    fail "控制器 10 秒内没有启动，查看 controller.log"
}

stand_up() {
    timeout 35 /usr/bin/python3 "$sim/operator_cli.py" prepare >"$run_dir/prepare.log" 2>&1 ||
        fail "机器人没有站稳，查看 prepare.log 和 controller.log"
}

export_map() {
    /usr/bin/python3 "$repo/shared/map/export_map.py" "$map_dir/map.pcd" --out "$map_dir" "$@" \
        >"$run_dir/export.log" 2>&1 || fail "地图导出失败，查看 export.log"
    check_file "$map_dir/map.ply"
    check_file "$map_dir/map.yaml"
}

run_mapping() {
    local direction duration extra status
    preflight
    rm -rf -- "$map_dir"
    mkdir -p -- "$map_dir"
    start_robot
    [[ -n "$gantry" ]] || stand_up
    start_bg mapping "$sim/start.sh" mapping "rviz:=$rviz" "map_file:=$map_dir/map.pcd" "debug_dir:=$run_dir"
    wait_ready lio --seconds 45
    if [[ -n "$gantry" ]]; then
        say "吊架开始沿场景的每一条通道移动。"
        operator gantry 2>&1 | tee "$run_dir/gantry.log" || fail "吊架没有走完路线，查看 gantry.log 和 mujoco.log"
        assert_running
    elif [[ -t 0 ]]; then
        say "走遍要导航的区域：按住 w/a/s/d 移动，q/e 转向，松手即停，回车保存。"
        operator teleop || fail "键盘控制中断，查看 controller.log"
        assert_running
    else
        # Piped input, used by tests: one "direction seconds" per line, empty line saves.
        while true; do
            while true; do
                if read -r -t 1 direction duration extra; then break; else status=$?; fi
                ((status > 128)) || fail "输入已关闭；用空行结束采集"
                assert_running
            done
            [[ -n "$direction" ]] || break
            duration=${duration:-2}
            [[ "$direction" =~ ^[wasdqe]$ && "$duration" =~ ^([1-9]|[12][0-9]|30)$ && -z "$extra" ]] ||
                fail "输入格式是“方向 秒数”，比如 w 5"
            timeout "$((duration + 8))" /usr/bin/python3 "$sim/operator_cli.py" drive "$direction" --seconds "$duration" \
                >>"$run_dir/drive.log" 2>&1 || fail "行走指令失败，查看 drive.log 和 controller.log"
            assert_running
        done
    fi
    if ! timeout 60 ros2 service call /map_save std_srvs/srv/Trigger '{}' >"$run_dir/map_save.log" 2>&1 ||
        ! grep -Eq 'success=(True|true)|success: (True|true)' "$run_dir/map_save.log"; then
        fail "地图没有保存成功，查看 map_save.log 和 mapping.log"
    fi
    check_file "$map_dir/map.pcd"
    stop_owned
    pids=()
    # The 10 cm mapping voxels give a dense cloud, so walls are kept at their measured
    # thickness. Growing them by a cell (the exporter's default, meant for sparse scans)
    # leaves an 80 cm corridor no wider than the robot.
    # Over a large scene the map's floor comes out bent by more than 10 cm, so the floor is
    # measured place by place.
    export_map --resolution 0.05 --dilate 0 --floor-model local
    scene_tool origin "$scene" "$map_dir" "$scene_x" "$scene_y" "$scene_yaw" ${gantry:+--gantry}
    say "建图完成：$map_dir"
    say "下一步：./g1_slam sim nav $map_name"
}

run_navigation() {
    local initial initial_x initial_y initial_z initial_yaw
    preflight
    [[ -s "$map_dir/map.yaml" && -s "$map_dir/map.ply" ]] ||
        fail "没有地图 ${map_name}；先建图：./g1_slam sim map --scene $scene --gantry"
    if [[ -n "$goal_name" ]]; then
        local xy
        xy=$(scene_tool goal "$scene" "$map_dir" "$goal_name") || fail "场景 $scene 没有目标 $goal_name"
        goal=(--x "${xy% *}" --y "${xy#* }")
    fi
    initial=$(scene_tool initial "$map_dir" "$scene_x" "$scene_y" "$scene_yaw")
    read -r initial_x initial_y initial_z initial_yaw <<<"$initial"
    ros_packages nav2_map_server nav2_planner nav2_controller nav2_behaviors nav2_bt_navigator
    if [[ -n "$lite" ]]; then
        start_bg lite "$sim/start.sh" lite --scene "$scene" --map-dir "$map_dir" \
            --start-x "$scene_x" --start-y "$scene_y" --start-yaw "$scene_yaw" --rate "$rate" ${actors:+--actors "$actors"}
        wait_ready clock --seconds 25
    else
        start_robot
        start_bg localization "$sim/start.sh" localization "map_ply:=$map_dir/map.ply" \
            "initial_x:=$initial_x" "initial_y:=$initial_y" "initial_z:=$initial_z" "initial_yaw:=$initial_yaw"
        wait_ready localized --frame base_footprint --seconds 75
        stand_up
        # Tells people from other things among what the lidar sees and the map does not have.
        [[ -z "$detector" ]] || start_bg detector "$sim/start.sh" detector --map-dir "$map_dir"
    fi
    local profile_arg=()
    [[ "$profile" == base ]] || profile_arg=("profile:=$profile")
    local corridor
    corridor=$(scene_tool corridor "$scene")
    [[ -z "$corridor" ]] || profile_arg+=("corridor_width:=$corridor")
    # A walked map's zero height is where the lidar was when mapping began; tell the costmaps
    # where the floor is. The lightweight simulator's floor is at zero.
    if [[ -z "$lite" ]]; then
        profile_arg+=("ground_z:=$(/usr/bin/python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["floor_z"])' "$map_dir/metadata.json")")
    fi
    [[ -z "$extra_params" ]] || profile_arg+=("extra_params:=$extra_params")
    start_bg nav2 "$sim/start.sh" navigation "map_yaml:=$map_dir/map.yaml" "rviz:=$rviz" "${profile_arg[@]}"
    wait_ready nav --node map_server --node planner_server --node controller_server --node bt_navigator --seconds 60
    timeout 15 /usr/bin/python3 "$sim/operator_cli.py" enable-nav >"$run_dir/nav_enable.log" 2>&1 ||
        fail "导航没有接管机器人，查看 nav_enable.log"
    say "定位和导航已就绪。在 RViz 里用 Nav2 Goal 点目标；Ctrl+C 结束。"
    if ((${#goal[@]})); then
        local status=0
        # Walking round people takes much longer than the empty scene; give such runs more time
        # unless the caller chose a limit.
        if [[ -n "$actors" && " ${test_options[*]} " != *" --timeout "* ]]; then test_options+=(--timeout 150); fi
        /usr/bin/python3 "$repo/tests/scenarios/nav_goal.py" "${goal[@]}" "${test_options[@]}" --keep-nav --map-dir "$map_dir" \
            --output "$run_dir/nav_goal.json" 2>&1 | tee "$run_dir/nav_goal.log" || status=$?
        "$repo/.deps/venv/bin/python" "$repo/tests/scenarios/plot_run.py" "$run_dir/nav_goal.json" "$map_dir" "$run_dir/run.png" \
            >/dev/null 2>"$run_dir/plot.log" || say "没有画出轨迹图，见 plot.log"
        # Draw the video whatever the outcome: a run that ends in giving up is worth watching too.
        if "$headless" && ((status != 0)); then finish_recording; fi
        ((status == 0)) || fail "目标没有按预期完成，查看 nav_goal.log 和 nav_goal.json"
        say "目标完成，结果在 $run_dir/nav_goal.json，轨迹图 $run_dir/run.png"
        if "$headless"; then finish_recording; return; fi
    fi
    session_wait
}

# Stop the simulator so it writes its record of the run, then draw the video from it.
finish_recording() {
    [[ -n "$record" ]] || return 0
    stop_owned
    pids=()
    say "正在根据记录绘制录像"
    "$repo/.deps/venv/bin/python" "$repo/sim/recorder.py" "$run_dir/frames" >"$run_dir/video.log" 2>&1 || say "录像绘制失败，见 video.log"
    "$repo/.deps/venv/bin/python" "$repo/tests/scenarios/plot_run.py" --stills "$run_dir/frames" >>"$run_dir/video.log" 2>&1 || true
    if [[ -s "$run_dir/frames/video.mp4" ]]; then say "录像 $run_dir/frames/video.mp4"; else say "没有生成录像（需要 ffmpeg），截图在 $run_dir/frames/"; fi
}

case "${1:-}" in
    ''|-h|--help) usage; exit 0 ;;
    scenes) scene_tool describe; exit 0 ;;
    map|nav) stage=$1; shift ;;
    *) usage_error "请选择 map、nav 或 scenes" ;;
esac
map_name=
if [[ -n "${1:-}" && "$1" != -* ]]; then map_name=$1; shift; fi
[[ -z "$map_name" || "$map_name" =~ ^[a-zA-Z0-9][a-zA-Z0-9_-]*$ ]] || usage_error "地图名只能用字母、数字、下划线和连字符"
parse_options "$@"
resolve_scene
rviz=true
if "$headless"; then rviz=false; fi
if [[ "$stage" == map ]]; then run_mapping; else run_navigation; fi
