#!/usr/bin/env bash
# Before anything is downloaded or compiled, name every missing system package at once.
#
# A server that "already has ROS" usually has only part of the list in docs/setup.md. Without
# this check each gap surfaces as a separate failure deep in the build (no venv, no PCLConfig.cmake,
# no pcl_conversions.h, no scipy), one rerun of ./g1_slam setup apart.
#
# Only what the simulation build and the unit tests are known to need is checked, by the file
# each package provides, so packages unpacked by shared/overlay.sh count as installed.
# G1_SKIP_SYSTEM_CHECK=1 skips the check.
set -euo pipefail

[[ "${G1_SKIP_SYSTEM_CHECK:-0}" != 1 ]] || exit 0
distro=${ROS_DISTRO:-humble}
ros="/opt/ros/$distro"
if [[ ! -f "$ros/setup.bash" ]]; then
    echo "没有找到 ROS 2 Humble（$ros/setup.bash）。先按 docs/setup.md 第 1 步安装系统依赖。" >&2
    exit 1
fi
[[ "$distro" == humble ]] || exit 0

missing=() reasons=()
need() {    # need PACKAGE REASON TEST...
    local package=$1 reason=$2
    shift 2
    if ! "$@" >/dev/null 2>&1; then missing+=("$package"); reasons+=("$reason"); fi
}
has_file() { compgen -G "$1"; }
imports() { /usr/bin/python3 -c "import $1"; }
venv_tool() { /usr/bin/python3 -c 'import ensurepip' || command -v uv; }
ros_share() { [[ -d "$ros/share/$1" ]]; }

need build-essential                    '编译器'                          command -v g++
need cmake                              '编译'                            command -v cmake
need git                                '下载第三方源码'                  command -v git
need python3-colcon-common-extensions   '编译 ROS 包'                     command -v colcon
need python3-venv                       '建 MuJoCo 的 Python 环境'        venv_tool
need python3-numpy                      '地图导出和测试'                  imports numpy
need python3-scipy                      '障碍识别和单元测试'              imports scipy.ndimage
need python3-opencv                     '地图导出'                        imports cv2
need python3-pytest                     './g1_slam test'                  imports pytest
need libpcl-dev                         'PCLConfig.cmake，编译雷达驱动'   has_file '/usr/lib/*/cmake/pcl/PCLConfig.cmake'
need libeigen3-dev                      '编译 FAST-LIO'                   has_file '/usr/include/eigen3/Eigen/Core'
need libyaml-cpp-dev                    '编译行走控制器'                  has_file '/usr/include/yaml-cpp/yaml.h'
need libfmt-dev                         '编译行走控制器'                  has_file '/usr/include/fmt/format.h'
need libboost-all-dev                   '编译行走控制器和定位'            has_file '/usr/include/boost/version.hpp'
need "ros-$distro-pcl-conversions"      'pcl_conversions.h，编译雷达驱动' ros_share pcl_conversions
need "ros-$distro-rmw-fastrtps-cpp"     'ROS 通信'                        ros_share rmw_fastrtps_cpp
need "ros-$distro-navigation2"          '导航'                            ros_share nav2_bt_navigator

if ((${#missing[@]} == 0)); then
    echo "系统依赖检查通过。"
    exit 0
fi
{
    echo "系统里缺少 ${#missing[@]} 个软件包。电脑上已经有 ROS 不等于它们都装了："
    for index in "${!missing[@]}"; do printf '  %-36s %s\n' "${missing[$index]}" "${reasons[$index]}"; done
    echo "一次装齐，再重新运行 ./g1_slam setup："
    echo "  sudo apt install -y ${missing[*]}"
    echo "完整的列表在 docs/setup.md 第 1 步，整段运行也可以，装过的会跳过。"
    echo "没有 sudo 权限时：shared/overlay.sh add ${missing[*]}"
} >&2
exit 1
