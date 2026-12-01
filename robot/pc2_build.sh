#!/usr/bin/env bash
# Runs on PC2, started by `./g1_slam robot deploy build` from the development computer or by
# `./g1_slam setup` on PC2 itself. The build keeps going if SSH disconnects.
set -euo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo"
builds="${G1_DATA:-$(dirname -- "$repo")/g1_real_data}/records/builds"
verify_install() {
  export ROS_DISTRO=foxy ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=1
  bash shared/self_check.sh robot || return
  set +u
  source shared/env.sh || return
  set -u
  local binary dependencies
  for binary in install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node \
      install/fast_lio/lib/fast_lio/fastlio_mapping \
      install/open3d_loc/lib/open3d_loc/global_localization_node; do
    file "$binary" || return
    file -L "$binary" | grep -q 'ARM aarch64' || { echo "错误：不是 ARM64 程序：$binary"; return 1; }
    dependencies=$(ldd "$binary" 2>&1) || { echo "$dependencies"; return 1; }
    if [[ "$dependencies" == *'not found'* ]]; then
      echo "$dependencies"
      echo "错误：动态库缺失：$binary"
      return 1
    fi
    echo "动态库检查通过：$binary"
  done
}
# The ARM Open3D was installed by hand inside one checkout. A checkout under another name takes a
# copy of it; a link would be removed by the next sync.
adopt_open3d() {
  local config=open3d141/lib/cmake/Open3D/Open3DConfig.cmake candidate found=
  [[ -f .deps/arm-open3d/$config ]] && return 0
  while IFS= read -r candidate; do
    [[ -f "$candidate/$config" ]] && { found=$candidate; break; }
  done < <(find "$HOME" -maxdepth 6 -type d -path '*/.deps/arm-open3d' -not -path "$repo/*" 2>/dev/null)
  if [[ -z "$found" ]]; then
    echo '错误：这台 PC2 上没有 ARM 版 Open3D 0.14.1。'
    echo '在开发电脑上运行 ./g1_slam robot deploy all，它会把预编译包传过来；见 docs/setup.md“全新的 PC2”。'
    return 1
  fi
  echo "本仓库还没有 Open3D，从 $found 拷贝一份。"
  rm -rf .deps/arm-open3d.new
  mkdir -p .deps && cp -a "$found" .deps/arm-open3d.new && mv .deps/arm-open3d.new .deps/arm-open3d
}
if [[ "${1:-}" == --adopt-open3d ]]; then
  adopt_open3d
  exit
fi
if [[ "${1:-}" == --worker ]]; then
  run_dir=$2
  set +e
  result=0
  # A fresh PC2 has no Livox SDK yet; it is compiled here from the synced sources.
  if [[ ! -f .deps/sdk/lib/liblivox_lidar_sdk_shared.so ]]; then
    ROS_DISTRO=foxy G1_BUILD_JOBS=2 bash shared/setup_deps.sh
    result=$?
  fi
  if ((result == 0)); then
    adopt_open3d
    result=$?
  fi
  if ((result == 0)); then
    # Exit code 1 means some libraries Open3D needs are absent; they are downloaded without root.
    bash shared/open3d_probe.sh --quiet "$repo"
    if (($? == 1)); then bash shared/open3d_probe.sh --fix "$repo"; fi
    ROS_DISTRO=foxy G1_BUILD_JOBS=2 bash shared/build_ros.sh
    result=$?
  fi
  if ((result == 0)); then
    bash robot/sdk/build.sh
    result=$?
  fi
  if ((result == 0)); then
    echo '构建通过，开始实机依赖与安装自检。'
    verify_install
    result=$?
  fi
  printf '%s\n' "$result" > "$run_dir/status.tmp"
  mv "$run_dir/status.tmp" "$run_dir/status"
  exit "$result"
fi
[[ $# == 0 ]] || { echo '不支持的构建参数。' >&2; exit 2; }
[[ $(uname -m) == aarch64 && -f /opt/ros/foxy/setup.bash ]] || {
  echo '需要 PC2 ARM64/Foxy 环境。' >&2; exit 1;
}
mkdir -p "$builds"
exec 9>"$builds/pc2-build.lock"
flock -n 9 || { echo '已有 PC2 构建运行；请先查看 records/builds 下最新日志。' >&2; exit 1; }
/usr/bin/python3 shared/processes.py --check --scope all --domain 223
run_dir=$(mktemp -d "$builds/pc2-$(date +%Y%m%d-%H%M%S)-XXXXXX")
nohup bash "$0" --worker "$run_dir" > "$run_dir/build.log" 2>&1 < /dev/null &
pid=$!
printf '%s\n' "$pid" > "$run_dir/pid"
echo "后台构建 PID=${pid}，日志=$run_dir/build.log"
# Check completion every second; report process, byte growth and package state every 25s.
previous=0
next_report=0
while :; do
  if [[ -f "$run_dir/status" ]]; then
    cat "$run_dir/build.log"
    result=$(cat "$run_dir/status")
    echo "构建/自检终态：exit=${result}，证据目录=$run_dir"
    if ((result != 0)); then
      grep -nE 'error:|CMake Error|No rule to make target|undefined reference|Failed|Missing|not found' "$run_dir/build.log" || true
    fi
    exit "$result"
  fi
  if ! kill -0 "$pid" 2>/dev/null; then
    echo '构建进程已退出但未写入终态；查看日志，禁止直接重试。' >&2
    tail -60 "$run_dir/build.log"
    exit 1
  fi
  if ((SECONDS >= next_report)); then
    size=$(stat -c %s "$run_dir/build.log")
    echo "进度：PID=$pid 存活，日志=$size bytes，较上次增加 $((size-previous)) bytes"
    tail -12 "$run_dir/build.log"
    grep -E 'Finished|Failed|Aborted|Summary:' "$run_dir/build.log" || true
    previous=$size
    next_report=$((SECONDS+25))
  fi
  sleep 1
done
