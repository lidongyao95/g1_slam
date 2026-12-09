#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
DEPS="$REPO_ROOT/.deps"
VENV="$DEPS/venv"
OPEN3D_LIB="$DEPS/root/usr/lib/x86_64-linux-gnu/libOpen3D.so.0.14.1"
OPEN3D_CONFIG="$DEPS/root/usr/lib/x86_64-linux-gnu/cmake/Open3D/Open3DConfig.cmake"
LIVOX_LIB="$DEPS/sdk/lib/liblivox_lidar_sdk_shared.so"

cd "$REPO_ROOT"

ARCH="$(uname -m)"
case "$ARCH" in
    x86_64|aarch64) ;;
    *)
        echo "Unsupported architecture: $ARCH (expected x86_64 or aarch64)" >&2
        exit 1
        ;;
esac
if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    G1_ROS_DISTRO="$ROS_DISTRO"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
    G1_ROS_DISTRO=humble
elif [[ -f /opt/ros/foxy/setup.bash ]]; then
    G1_ROS_DISTRO=foxy
else
    echo "ROS 2 Humble/Foxy is missing; install it before configuring local dependencies" >&2
    exit 1
fi
case "$G1_ROS_DISTRO" in
    humble) EXPECTED_PYTHON=3.10 ;;
    foxy) EXPECTED_PYTHON=3.8 ;;
    *)
        echo "Unsupported ROS 2 distro: $G1_ROS_DISTRO" >&2
        exit 1
        ;;
esac

missing=()
for command_name in apt-get git cmake g++ make dpkg-deb ldd; do
    command -v "$command_name" >/dev/null 2>&1 || missing+=("$command_name")
done
if ((${#missing[@]})); then
    echo "Missing system commands: ${missing[*]}" >&2
    echo "Install apt, build-essential, cmake, git, dpkg and binutils before rerunning." >&2
    exit 1
fi

python_version="$(/usr/bin/python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
if [[ "$python_version" != "$EXPECTED_PYTHON" ]]; then
    echo "Expected /usr/bin/python3 $EXPECTED_PYTHON for ROS 2 ${G1_ROS_DISTRO}; found $python_version" >&2
    exit 1
fi

echo "[1/4] Fetch third-party sources"
# Directory under .deps/src, GitHub repository, and the commit this project is built against.
# The same commits are recorded as git submodules; tests/unit/test_sources.py keeps the two equal.
# The list is here as well so that a copy of the project without .git (a downloaded archive,
# an rsync) can still fetch its sources.
sources=(
    "Livox-SDK2 Livox-SDK/Livox-SDK2 c0796f04c143143899c87a773d9f6b7136453c0b"
    "livox_ros_driver2 Livox-SDK/livox_ros_driver2 21445540f0d100dc86a7e6df312dd70bbdb4afdf"
    "unitree_sdk2 unitreerobotics/unitree_sdk2 d1abf001220d3e5f59e00a0c4aaa595e00089a4a"
    "unitree_mujoco unitreerobotics/unitree_mujoco 1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d"
    "unitree_rl_mjlab unitreerobotics/unitree_rl_mjlab 1425b15f73bd4095f0df53709d7c389c3eb9e790"
)
# Only the one commit of each source is fetched, not its history, and a transfer that stalls
# for 30 s is given up instead of hanging. G1_GITHUB_MIRRORS may list addresses to use in
# place of https://github.com, tried in turn; a commit is asked for by its hash, so a mirror
# cannot hand over different code.
mirrors=${G1_GITHUB_MIRRORS:-https://github.com}
fetch_timeout=${G1_FETCH_TIMEOUT:-600}

fetch_source() {
    local name=$1 repository=$2 commit=$3 dir="$DEPS/src/$1" base
    # A repository of its own, as opposed to a plain folder inside this project's repository.
    own_repository() { [[ "$(git -C "$dir" rev-parse --show-toplevel 2>/dev/null)" -ef "$dir" ]]; }
    if own_repository; then
        if [[ "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" == "$commit" ]]; then
            # A download cut off half way can leave the right commit with files missing from disk.
            if [[ -n "$(git -C "$dir" ls-files --deleted | head -n 1)" ]]; then
                echo "$name：补回工作目录里缺失的文件"
                git -C "$dir" ls-files --deleted -z | git -C "$dir" checkout HEAD --pathspec-from-file=- --pathspec-file-nul
            fi
            echo "$name：已就位"
            return
        fi
    elif [[ -n "$(ls -A "$dir" 2>/dev/null)" ]]; then
        # sim/build_controller.py refuses sources whose commit it cannot read.
        echo "$name：目录里有文件但不是完整的 git 仓库，版本无法核对，重新下载"
    fi
    for base in $mirrors; do
        echo "$name：从 $base 下载"
        if ! own_repository; then
            # Nothing usable is there: an empty folder, or what an interrupted clone left behind.
            rm -rf -- "$dir" "$REPO_ROOT/.git/modules/.deps/src/$name"
            mkdir -p "$dir"
            git -C "$dir" init -q
        fi
        if timeout "$fetch_timeout" git -C "$dir" -c http.lowSpeedLimit=1000 -c http.lowSpeedTime=30 \
                fetch -q --depth 1 "$base/$repository.git" "$commit" &&
            git -C "$dir" checkout -q FETCH_HEAD; then
            echo "$name：已下载（$(du -sm "$dir" | cut -f1) MB）"
            return
        fi
        echo "$name：从 $base 没有下载下来" >&2
    done
    {
        echo "第三方源码 $name 没有下载下来（上面是 git 的报错），试过的地址：$mirrors"
        echo "再运行一次 ./g1_slam setup 会从 $name 接着下载，已经下载好的不会重来。"
        echo "一直不行是这台电脑访问 GitHub 有问题，见 docs/setup.md 的“问题排查”。"
    } >&2
    return 1
}

for source in "${sources[@]}"; do
    read -r name repository commit <<<"$source"
    # The robot computer needs neither the simulator nor the simulated controller's sources.
    if [[ "$ARCH" != x86_64 && "$name" == unitree_mujoco ]] || [[ "$ARCH" != x86_64 && "$name" == unitree_rl_mjlab ]]; then continue; fi
    fetch_source "$name" "$repository" "$commit"
done

livox_driver="$DEPS/src/livox_ros_driver2"
if [[ ! -f "$livox_driver/package_ROS2.xml" || -z "$(ls -A "$livox_driver/launch_ROS2" 2>/dev/null)" ]]; then
    echo "雷达驱动源码不完整：$livox_driver 里缺 package_ROS2.xml 或 launch_ROS2。删掉这个目录再运行 ./g1_slam setup，它会重新下载。" >&2
    exit 1
fi
cp -f "$livox_driver/package_ROS2.xml" "$livox_driver/package.xml"
mkdir -p "$livox_driver/launch"
cp -f "$livox_driver"/launch_ROS2/* "$livox_driver/launch/"

if [[ "$ARCH" == "x86_64" ]]; then
echo "[2/4] Configure MuJoCo Python environment"
python_packages_ok() {
    "$VENV/bin/python" - <<'PY'
import mujoco
import numpy
import matplotlib
import yaml
assert mujoco.__version__ == "3.5.0", mujoco.__version__
assert numpy.__version__ == "1.26.4", numpy.__version__
PY
}

if [[ ! -x "$VENV/bin/python" ]]; then
    if /usr/bin/python3 -c 'import ensurepip' >/dev/null 2>&1; then
        /usr/bin/python3 -m venv "$VENV"
    elif command -v uv >/dev/null 2>&1; then
        uv venv --python /usr/bin/python3 "$VENV"
    else
        echo "Install python3-venv or uv before creating the Python environment" >&2
        exit 1
    fi
fi

if ! python_packages_ok >/dev/null 2>&1; then
    packages=('mujoco==3.5.0' 'numpy==1.26.4' 'matplotlib<3.9' 'pyyaml')
    if "$VENV/bin/python" -m pip --version >/dev/null 2>&1; then
        # Fall back to a mirror inside China when the default index is unreachable.
        "$VENV/bin/python" -m pip install --timeout 20 "${packages[@]}" ||
            "$VENV/bin/python" -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple "${packages[@]}"
    elif command -v uv >/dev/null 2>&1; then
        uv pip install --python "$VENV/bin/python" "${packages[@]}"
    else
        echo "pip and uv are unavailable; install python3-venv or uv" >&2
        exit 1
    fi
fi
python_packages_ok
else
    echo "[2/4] Skip MuJoCo Python environment on ${ARCH}: simulation does not run here"
fi

if [[ "$ARCH" == "x86_64" ]]; then
echo "[3/4] Configure Open3D C++ library"
open3d_runtime_ok() {
    [[ -f "$OPEN3D_LIB" && -f "$OPEN3D_CONFIG" ]] || return 1
    local unresolved
    unresolved="$(
        LD_LIBRARY_PATH="$DEPS/root/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}" \
            ldd "$OPEN3D_LIB" 2>/dev/null | grep 'not found' || true
    )"
    [[ -z "$unresolved" ]]
}

if ! open3d_runtime_ok; then
    mkdir -p "$DEPS/debs" "$DEPS/root"
    download_dir="$(mktemp -d "$DEPS/debs/open3d.XXXXXX")"
    trap 'rm -rf -- "$download_dir"' EXIT
    (
        cd "$download_dir"
        packages=(
            'libopen3d-dev=0.14.1+dfsg-7build3'
            'libopen3d0.14=0.14.1+dfsg-7build3'
            'libfilament1.9=1.9.25+dfsg2-4build1'
            'liblapacke=3.10.0-2ubuntu1'
            'liblzf1=3.6-3'
            'libstb0=0.0~git20210910.af1a5bc+ds-1'
            'libtinyobjloader1=2.0.0~rc5+dfsg1-5build1'
            'libtmglib3=3.10.0-2ubuntu1')
        # Inside the no-sudo overlay apt runs as a mapped root and cannot drop privileges.
        # A proxy set up to reach GitHub often refuses the Ubuntu mirror (403 Forbidden naming
        # the proxy's address), so a failed download is tried once more without it.
        if ! apt-get -o APT::Sandbox::User=root download "${packages[@]}"; then
            echo "Ubuntu 软件包下载失败；不经过代理再试一次" >&2
            rm -f ./*.deb
            env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u all_proxy -u ALL_PROXY \
                apt-get -o APT::Sandbox::User=root -o Acquire::http::Proxy=false -o Acquire::https::Proxy=false \
                download "${packages[@]}"
        fi
        for package in ./*.deb; do
            dpkg-deb -x "$package" "$DEPS/root"
        done
    )
    rm -rf -- "$download_dir"
    trap - EXIT
fi

if ! open3d_runtime_ok; then
    echo "Open3D has unresolved shared-library dependencies:" >&2
    LD_LIBRARY_PATH="$DEPS/root/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}" \
        ldd "$OPEN3D_LIB" | grep 'not found' >&2
    echo "这些库来自系统软件包（libqhullcpp 随 libpcl-dev 安装）。按 docs/setup.md 第 1 步把列表装全，再运行 ./g1_slam setup。" >&2
    exit 1
fi
echo "Export this before launching Open3D nodes; the libraries live only in the local prefix:"
echo "  export LD_LIBRARY_PATH=\"$DEPS/root/usr/lib/x86_64-linux-gnu:\$LD_LIBRARY_PATH\""
else
    echo "[3/4] Skip Open3D C++ library on ${ARCH}: no packaged 0.14 build; open3d_loc is not built here"
fi

echo "[4/4] Build and install Livox SDK2"
cmake -S .deps/src/Livox-SDK2 -B .deps/sdk-build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$DEPS/sdk"
cmake --build .deps/sdk-build --parallel "${G1_BUILD_JOBS:-3}"
cmake --install .deps/sdk-build

if [[ ! -f "$LIVOX_LIB" ]]; then
    echo "Livox SDK installation is incomplete: $LIVOX_LIB is missing" >&2
    exit 1
fi

echo "Local G1 dependencies are ready."
