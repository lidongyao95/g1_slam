# 环境配置

分两部分：仿真电脑和真机。只做仿真的话，看第一部分就够了。

## 一、仿真电脑

需要一台 Ubuntu 22.04 的电脑（x86_64）。有没有显卡、有没有显示器都可以。

### 1. 安装 ROS 2 Humble 和系统依赖

把下面整段复制到终端运行：

```bash
sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y \
  ros-humble-desktop ros-humble-rmw-fastrtps-cpp \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-mppi-controller \
  ros-humble-pcl-ros ros-humble-pcl-conversions \
  python3-colcon-common-extensions python3-venv python3-pip python3-pytest \
  python3-numpy python3-scipy python3-opencv \
  build-essential cmake git libeigen3-dev libpcl-dev libyaml-cpp-dev libboost-all-dev \
  libfmt-dev libglfw3-dev libglew-dev libegl1 \
  libspirv-cross-c-shared0 libmeshoptimizer1d libtinyexr1d libastcenc1d
```

这里用的是清华镜像。在国外可以把地址换成 `http://packages.ros.org/ros2/ubuntu`。

### 2. 下载代码并编译

```bash
git clone https://github.com/lidongyao95/g1_slam.git
cd g1_slam
./g1_slam setup
```

`setup` 会下载宇树的仿真模型和行走策略、编译控制器和 ROS 包，大约 10 分钟。最后一行显示“仿真环境检查通过”就装好了。

以后更新了代码，再运行一次 `./g1_slam setup` 即可。

### 3. 验证

```bash
./g1_slam test
```

几秒钟后显示 `passed`。接着去看[纯仿真](simulation.md)。

### 4. 几个人共用一台电脑

一个人用自己的电脑时跳过这一步。几个人登录同一台电脑（比如实验室的服务器）时，每人先按[共用一台电脑](multiuser/README.md)设好自己的域号。

## 二、真机

G1 的导航程序运行在机器人背后的 PC2 上（ARM64，Ubuntu 20.04，ROS 2 Foxy）。你在自己的电脑上操作，通过网线把代码传到 PC2 并在上面编译。

### 1. 用网线连接 PC2

1. 用网线把你的电脑接到机器人的网口。
2. 把电脑有线网卡的地址设成 `192.168.123.100`，子网掩码 `255.255.255.0`，网关和 DNS 留空。
3. 测试连接：

```bash
ping -c 2 192.168.123.164
ssh unitree@192.168.123.164
```

`192.168.123.164` 是 PC2 的固定地址。

### 2. 传代码并编译

在你的电脑上，仓库根目录里运行：

```bash
./g1_slam robot deploy all
```

它把代码传到 PC2 并在上面编译，约 15 分钟，结束时显示“PC2 环境检查通过”就完成了。传输以你电脑上的代码为准，PC2 上的地图和录制数据不受影响。

想先看看 PC2 的状态而不做任何改动，用 `./g1_slam robot deploy check`。

代码传到 PC2 的 `~/ldy/g1_slam`，地图和日志在旁边的 `~/ldy/g1_real_data`。想换地址或把 `ldy` 换成别的文件夹，改 `robot/config/pc2.conf`：

```
PC2_HOST=unitree@192.168.123.164
PC2_WORKSPACE=ldy
```

### 3. 切到无线（可选）

建图时机器人要走动，拖着网线不方便。PC2 连上 Wi-Fi 后，用无线地址登录：

```bash
# 在 PC2 上查看无线地址
ip -4 addr show wlan0
# 在你的电脑上
ssh unitree@<无线地址>
```

无线地址每次可能不同。确认无线能登录后再拔掉网线。

接着去看[真机部署](robot.md)。

### 全新的 PC2

`deploy all` 会自己下载子模块源码，在 PC2 上编译 Livox SDK 和全部程序，并装上 Open3D。只有 **ROS 2 Foxy 和 Nav2** 要先在 PC2 上手工装好，见[PC2 部署记录](notes/g1_real_robot_slam_pc2_b300_guide.md)。

Open3D 的来历：Ubuntu 20.04 的软件源里没有 PC2 需要的 0.14.1 版，所以用的是一份预编译包，装在 PC2 的 `~/ldy/g1_slam/.deps/arm-open3d/`。`deploy sync` 按下面的顺序找它：

1. PC2 上本仓库里已经有：什么都不做。
2. PC2 主目录下别的仓库目录里有：拷一份过来。
3. 都没有：你的电脑从本仓库的 GitHub Release 下载预编译包（约定见 `robot/config/open3d.conf`），核对校验值后传到 PC2 解开。下载一次后留在你电脑的 `.deps/cache/` 里。

预编译包只需发布一次：在一台 Open3D 能用的 PC2 接着网线时，运行 `./g1_slam robot deploy pack-open3d`，再按它最后的提示提交校验值。

登录到 PC2 上想重新编译时，在 `~/ldy/g1_slam` 里运行 `./g1_slam setup`，效果和在你的电脑上运行 `./g1_slam robot deploy build` 相同。
