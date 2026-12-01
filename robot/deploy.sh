#!/usr/bin/env bash
# Run on the deployment computer before copying sources or starting PC2 workloads.
set -euo pipefail
case "${1:-check}" in
  -h|--help)
    echo "用法：./g1_slam robot deploy [all|check|sync|build|pack-open3d]"
    echo 'all：  一步完成 sync 和 build。'
    echo 'check：只读检查 PC2 的系统、依赖、正在运行的程序，以及两边代码的差异。'
    echo 'sync： 把本机代码传到 PC2，以本机为准；PC2 上的编译结果和数据不受影响。'
    echo 'build：在 PC2 上编译并检查环境。'
    echo 'pack-open3d：把 PC2 上能用的 Open3D 打成预编译包并发布，供别的 PC2 自动安装；只需做一次。'
    echo 'PC2 的地址和工作目录在 robot/config/pc2.conf。'
    exit 0 ;;
  all) "$0" sync && exec "$0" build ;;
  check|sync|build|pack-open3d) ;;
  *) echo '错误：支持 all、check、sync、build、pack-open3d；用 --help 查看用法。' >&2; exit 2 ;;
esac
action=${1:-check}
[[ $# -le 1 ]] || { echo '错误：参数过多。' >&2; exit 2; }
command -v rsync >/dev/null || { echo "错误：需要 rsync。" >&2; exit 1; }
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# Login address and workspace folder come from robot/config/pc2.conf; the environment overrides it.
config_host=${PC2_HOST:-} config_workspace=${PC2_WORKSPACE:-}
source "$repo/robot/config/pc2.conf"
PC2_HOST=${config_host:-$PC2_HOST}
PC2_WORKSPACE=${config_workspace:-$PC2_WORKSPACE}
[[ "$PC2_WORKSPACE" =~ ^[A-Za-z0-9._/-]+$ && "$PC2_WORKSPACE" != /* ]] ||
  { echo '错误：PC2_WORKSPACE 是 PC2 主目录下的文件夹名，例如 ldy。' >&2; exit 2; }
pc2_ip=${PC2_HOST#*@}
remote_repo="$PC2_WORKSPACE/g1_slam"
command -v ssh >/dev/null || { echo '错误：需要 ssh。' >&2; exit 1; }
log_dir="${G1_SETUP_LOG_DIR:-${TMPDIR:-/tmp}/g1-pc2-setup}"
mkdir -p "$log_dir"
log_file=$(mktemp "$log_dir/check-$(date +%Y%m%d-%H%M%S)-XXXXXX")
echo "第一步：通过有线地址 $PC2_HOST 检查 PC2，代码目录 ~/${remote_repo}。"
echo "日志：$log_file"
if ssh -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 \
  "$PC2_HOST" "bash -s -- '$remote_repo' '$pc2_ip'" <<'REMOTE' 2>&1 | tee -a "$log_file"
set -euo pipefail
dep_repo="$HOME/$1"
pc2_ip=$2
printf '主机：'; hostname
printf '架构：'; uname -m
[[ "$(uname -m)" == aarch64 ]] || { echo '错误：目标不是 ARM64 PC2。'; exit 1; }
ip -4 addr show eth0
ip -4 -o addr show eth0 | awk -v want="$pc2_ip/24" '$4 == want { found=1 } END { exit !found }' || {
  echo '错误：eth0 地址不符合 PC2 有线配置。'; exit 1;
}
. /etc/os-release
printf '系统：%s\n' "$PRETTY_NAME"
[[ "$ID" == ubuntu && "$VERSION_ID" == 20.04 ]] || { echo '错误：目标系统不是 Ubuntu 20.04。'; exit 1; }
[[ -f /opt/ros/foxy/setup.bash ]] || { echo '错误：缺少 ROS 2 Foxy。'; exit 1; }
df -h "$HOME"
echo '有线连接与 PC2 环境身份检查通过。'
echo '当次无线状态（DHCP 地址可能变化）：'
if command -v nmcli >/dev/null; then
  nmcli -f GENERAL.CONNECTION,IP4.ADDRESS,IP4.GATEWAY device show wlan0 || true
  nmcli -f ipv4.method,ipv4.addresses connection show sic-guest || true
fi
ip -4 addr show wlan0 || true
echo '第二步：部署进程与自动重启服务（只读）'
ps -eo user,pid,ppid,args | grep -E '[r]os2|[f]astlio|[l]ivox|[g]lobal_localization|[n]av2|[g]1_|[g]amepad_combo|[r]obot/localize|[r]obot/nav' || true
systemctl show whu_rb.service -p ActiveState -p UnitFileState -p Restart -p ExecStart || true
systemctl list-units --type=service --state=running --no-pager || true
systemctl --user list-units --type=service --state=running --no-pager || true
echo '第三步：源码、依赖与安装产物（存在不代表版本一致）'
/usr/bin/python3 - "$dep_repo" <<'PYREMOTE'
import os
import sys
from pathlib import Path
repo = Path(sys.argv[1])
checks = {
 '源码': ['g1_slam', 'shared/self_check.sh', 'shared/processes.py',
          'packages/fast_lio/package.xml', 'packages/open3d_loc/package.xml',
          '.deps/src/livox_ros_driver2/package.xml', '.deps/src/Livox-SDK2/CMakeLists.txt'],
 '安装产物': ['install/local_setup.bash',
          'install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node',
          'install/fast_lio/lib/fast_lio/fastlio_mapping',
          'install/open3d_loc/lib/open3d_loc/global_localization_node'],
}
missing = []
for group, paths in checks.items():
 print(group + '：')
 for name in paths:
  path = repo / name
  ok = path.is_file()
  if '/lib/' in name:
   ok = ok and os.access(path, os.X_OK)
  print(('  OK ' if ok else '  缺失/不可执行 ') + name)
  if not ok: missing.append(name)
print('本机依赖候选（需结合构建配置核对版本）：')
for pattern in ('.deps/**/liblivox_lidar_sdk_shared.so', '.deps/**/Open3DConfig.cmake'):
 print(' ', pattern, ':', ', '.join(str(p.relative_to(repo)) for p in repo.glob(pattern)) or '未发现本地候选，检查系统安装')
if not repo.is_dir():
 print('待处理：首次部署，需要同步源码并准备 ARM64/Foxy 本机环境。')
elif missing:
 print('待处理：补齐上述源码或本机安装产物，再运行 robot 自检。')
else:
 print('文件完整性检查通过；仍需核对源码差异、动态库与运行自检。')
PYREMOTE
# ldd 只检查本部署二进制；不调用会启动 ROS daemon 或写工作流日志的自检入口。
if [[ -f "$dep_repo/install/local_setup.bash" ]]; then
  set +u
  source /opt/ros/foxy/setup.bash
  source "$dep_repo/install/local_setup.bash"
  set -u
  echo 'ROS 包安装位置（缺失项需补齐或构建）：'
  for package in livox_ros_driver2 fast_lio open3d_loc nav2_map_server nav2_planner; do
    ros2 pkg prefix "$package" || echo "待处理：缺少 ROS 包 $package"
  done
  /usr/bin/python3 -c 'import numpy; from scipy.spatial import cKDTree; import rclpy' || echo '待处理：补齐 Python NumPy/SciPy/rclpy 依赖'
  export LD_LIBRARY_PATH="$dep_repo/.deps/sdk/lib:$dep_repo/.deps/root/usr/lib/aarch64-linux-gnu:$dep_repo/.deps/arm-open3d/runtime/usr/lib/aarch64-linux-gnu:/usr/local/lib:${LD_LIBRARY_PATH:-}"
  for binary in "$dep_repo"/install/{livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node,fast_lio/lib/fast_lio/fastlio_mapping,open3d_loc/lib/open3d_loc/global_localization_node}; do
    if [[ -x "$binary" ]]; then
      echo "动态库：$binary"
      ldd "$binary" || true
    fi
  done
  echo 'Open3D 本地运行库解析（构建前预检）：'
  bash "$dep_repo/shared/open3d_probe.sh" ||
    echo '待处理：Open3D 传递依赖不完整；链接或运行会缺库，按上方提示补齐后再构建'
fi
REMOTE
then
  echo '有线与远端检查完成。' | tee -a "$log_file"
else
  echo '第一步失败：请检查网线、开发机 192.168.123.x/24 地址、SSH 认证及上述设备检查。' | tee -a "$log_file" >&2
  exit 1
fi

if [[ "$action" == build ]]; then
  echo '第四步：PC2 本机构建与自检；不自动同步或重启运行会话。' | tee -a "$log_file"
  ssh -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 \
    "$PC2_HOST" "cd ~/'$remote_repo' && bash robot/pc2_build.sh" \
    2>&1 | tee -a "$log_file"
  exit 0
fi

# The prebuilt ARM Open3D: one archive attached to a GitHub release of this repository, kept in a
# local cache so that it is downloaded once.
source "$repo/robot/config/open3d.conf"
bundle="$repo/.deps/cache/$OPEN3D_BUNDLE"
open3d_config=.deps/arm-open3d/open3d141/lib/cmake/Open3D/Open3DConfig.cmake
sha256_of() {
  if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | cut -d' ' -f1
}
github_slug() {
  local url
  url=$(git -C "$repo" remote get-url origin 2>/dev/null) || return 1
  [[ "$url" =~ github\.com[:/]([^/]+/[^/]+)$ ]] || return 1
  printf '%s\n' "${BASH_REMATCH[1]%.git}"
}
fetch_bundle() {
  if [[ -f "$bundle" && "$(sha256_of "$bundle")" == "$OPEN3D_SHA256" ]]; then return 0; fi
  mkdir -p "$(dirname -- "$bundle")"
  rm -f "$bundle"
  echo "下载 Open3D 预编译包 ${OPEN3D_BUNDLE}（只下载一次）"
  if command -v gh >/dev/null && (cd "$repo" && gh release download "$OPEN3D_RELEASE" -p "$OPEN3D_BUNDLE" -D "$(dirname -- "$bundle")"); then
    :
  else
    local slug
    slug=$(github_slug) || { echo '错误：看不出本仓库的 GitHub 地址（git remote origin）。' >&2; return 1; }
    curl -fL --retry 3 -o "$bundle.part" "https://github.com/$slug/releases/download/$OPEN3D_RELEASE/$OPEN3D_BUNDLE" ||
      { rm -f "$bundle.part"; echo '错误：Open3D 预编译包下载失败；检查网络，私有仓库需要先安装并登录 gh。' >&2; return 1; }
    mv "$bundle.part" "$bundle"
  fi
  [[ "$(sha256_of "$bundle")" == "$OPEN3D_SHA256" ]] ||
    { echo "错误：下载的 Open3D 预编译包校验值不对，已删除；重新运行一次。" >&2; rm -f "$bundle"; return 1; }
}

if [[ "$action" == pack-open3d ]]; then
  echo '第四步：把 PC2 上的 Open3D 打包取回' | tee -a "$log_file"
  ssh -o ConnectTimeout=6 "$PC2_HOST" "cd ~/'$remote_repo' && bash robot/pc2_build.sh --adopt-open3d" ||
    { echo '错误：这台 PC2 上没有可打包的 Open3D。' >&2; exit 1; }
  mkdir -p "$(dirname -- "$bundle")"
  ssh -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 \
    "$PC2_HOST" "tar czf - -C ~/'$remote_repo'/.deps arm-open3d" > "$bundle.part"
  tar tzf "$bundle.part" | grep -x "arm-open3d/${open3d_config#.deps/arm-open3d/}" >/dev/null ||
    { rm -f "$bundle.part"; echo '错误：取回的包不完整。' >&2; exit 1; }
  mv "$bundle.part" "$bundle"
  sum=$(sha256_of "$bundle")
  sed "s/^OPEN3D_SHA256=.*/OPEN3D_SHA256=$sum/" "$repo/robot/config/open3d.conf" > "$repo/robot/config/open3d.conf.new"
  mv "$repo/robot/config/open3d.conf.new" "$repo/robot/config/open3d.conf"
  echo "已打包：${bundle}（$(du -h "$bundle" | cut -f1)），校验值已写入 robot/config/open3d.conf"
  echo '第五步：发布到本仓库的 GitHub Release'
  if command -v gh >/dev/null && (cd "$repo" &&
      { gh release view "$OPEN3D_RELEASE" >/dev/null 2>&1 ||
        gh release create "$OPEN3D_RELEASE" --title '预编译依赖' --notes 'PC2 用的预编译三方库，由 ./g1_slam robot deploy 自动下载。'; } &&
      gh release upload "$OPEN3D_RELEASE" "$bundle" --clobber); then
    echo '已发布。'
  else
    echo "没能自动发布（没有安装 gh 或没有登录）。请在 GitHub 网页上新建标签为 ${OPEN3D_RELEASE} 的 Release，把这个文件作为附件上传："
    echo "  $bundle"
  fi
  echo '最后一步：提交校验值，别的电脑才用得上这个包：'
  echo '  git add robot/config/open3d.conf && git commit -m "Publish the prebuilt ARM Open3D" && git push'
  exit 0
fi

excludes=(
  --exclude='.deps/cache/'
  --exclude='.git/' --exclude='build/' --exclude='install/' --exclude='log/'
  --exclude='.deps/sdk*' --exclude='.deps/root/' --exclude='vendor/'
  --exclude='doc/' --exclude='tmp/' --exclude='.deps/arm-open3d/'
  --exclude='sim/generated/' --exclude='__pycache__/' --exclude='*.pyc'
  --exclude='.deps/dufomap-venv/' --exclude='.deps/offline-venv/' --exclude='.deps/venv/' --exclude='.deps/controller-build/' --exclude='.deps/g1-controller/'
  --exclude='.deps/src/unitree_mujoco/' --exclude='.deps/src/unitree_rl_mjlab/'
)
if [[ "$action" == sync ]]; then
  # PC2 gets a copy without .git and cannot fetch submodules itself, so they must be filled in here.
  submodule_files=(.deps/src/livox_ros_driver2/package_ROS2.xml .deps/src/Livox-SDK2/CMakeLists.txt
    .deps/src/unitree_sdk2/lib/aarch64/libunitree_sdk2.a)
  for file in "${submodule_files[@]}"; do
    [[ -f "$repo/$file" ]] && continue
    echo '本机的子模块源码还没有下载，现在下载（需要能访问 GitHub）。' | tee -a "$log_file"
    git -C "$repo" submodule update --init .deps/src/Livox-SDK2 .deps/src/livox_ros_driver2 .deps/src/unitree_sdk2 ||
      { echo '错误：子模块下载失败；联网后运行 git submodule update --init .deps/src/Livox-SDK2 .deps/src/livox_ros_driver2 .deps/src/unitree_sdk2' >&2; exit 1; }
    break
  done
  for file in "${submodule_files[@]}"; do
    [[ -f "$repo/$file" ]] || { echo "错误：子模块下载后仍缺少 ${file}。" >&2; exit 1; }
  done
  echo '第四步：以本地源码为准同步 PC2（含删除远端多余源码）' | tee -a "$log_file"
  ssh -o ConnectTimeout=6 "$PC2_HOST" "mkdir -p ~/'$remote_repo' ~/'$PC2_WORKSPACE'/g1_real_data"
  # 排除项同时保护接收端；禁止 --delete-excluded，保留 PC2 本机构建与运行数据。
  rsync -aic --delete-delay "${excludes[@]}" \
    -e 'ssh -o LogLevel=ERROR -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2' \
    "$repo/" "$PC2_HOST:$remote_repo/" \
    2>&1 | tee -a "$log_file"
  echo '第五步：校验同步结果' | tee -a "$log_file"
  rsync -ainc --delete "${excludes[@]}" \
    -e 'ssh -o LogLevel=ERROR -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2' \
    "$repo/" "$PC2_HOST:$remote_repo/" \
    > "$log_file.sync-verify" 2>&1
  cat "$log_file.sync-verify" | tee -a "$log_file"
  # 旧源码目录可能仅剩受保护的 build/__pycache__，rsync 会报告无法删除空壳目录。
  # 这些目录保留；任何文件差异或其他诊断仍使校验失败。
  if ! awk '
    /^cannot delete non-empty directory: / { next }
    /^\*deleting .*\/$/ { next }
    NF { bad=1 }
    END { exit bad }
  ' "$log_file.sync-verify"; then
    echo '校验仍有差异或诊断输出，请检查上述清单。' >&2
    exit 1
  fi
  echo "源码同步与内容校验完成。日志：$log_file" | tee -a "$log_file"
  echo '第六步：确认 PC2 上有 Open3D' | tee -a "$log_file"
  if adopted=$(ssh -o ConnectTimeout=6 "$PC2_HOST" "cd ~/'$remote_repo' && bash robot/pc2_build.sh --adopt-open3d" 2>&1); then
    echo "${adopted:-PC2 上已有 Open3D。}" | tee -a "$log_file"
  elif [[ -z "$OPEN3D_SHA256" ]]; then
    echo '错误：PC2 上没有 Open3D，预编译包也还没有发布过。' >&2
    echo '在一台装好的 PC2 上运行一次 ./g1_slam robot deploy pack-open3d 发布它。' >&2
    exit 1
  else
    fetch_bundle
    echo '把 Open3D 预编译包传到 PC2 并解开' | tee -a "$log_file"
    ssh -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 "$PC2_HOST" \
      "set -e; cd ~/'$remote_repo'; mkdir -p .deps; rm -rf .deps/arm-open3d.new; mkdir .deps/arm-open3d.new
       tar xzf - -C .deps/arm-open3d.new; rm -rf .deps/arm-open3d
       mv .deps/arm-open3d.new/arm-open3d .deps/arm-open3d; rmdir .deps/arm-open3d.new; test -f $open3d_config" < "$bundle"
    echo 'Open3D 已装到 PC2。' | tee -a "$log_file"
  fi
  echo '未重建 install，也未停止或重启现有进程；运行中的程序可能仍使用旧版本。'
  exit 0
fi
echo '第四步：反向源码差异（PC2 → Mac，dry-run；不写入源码）' | tee -a "$log_file"
# -c 比较内容，避免只因跨机时间戳不同而误报；无 --delete。
if rsync -ainc -e 'ssh -o LogLevel=ERROR -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2' \
  "${excludes[@]}" "$PC2_HOST:$remote_repo/" "$repo/" \
  2>&1 | tee "$log_file.reverse-diff" | tee -a "$log_file"; then
  if [[ -s "$log_file.reverse-diff" ]]; then
    echo '待处理：审阅反向差异，保留现场改动并合并后，再预览正向同步；不能据此自动判定哪端更新。'
  else
    echo '反向检查未发现差异；此检查不列出仅存在于 Mac 的文件，正向同步前仍需 dry-run。'
  fi
else
  echo '源码差异检查失败：若远端仓库尚不存在，按首次部署流程准备目录和同步；否则检查权限/传输错误。' >&2
  exit 1
fi
printf '检查完成。日志：%s\n差异清单：%s.reverse-diff\n' "$log_file" "$log_file"
echo '按报告处理进程冲突、依赖缺失与源码差异，再决定同步/构建；本次没有执行清理、同步或构建。'
