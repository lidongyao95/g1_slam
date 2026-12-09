# 2026-12-02 学生配置仿真环境的踩坑记录，及 12-07 在 devbox 上的复现

分两部分。第一部分是一名学生 12 月 2 日按 `docs/setup.md` 在一台共用的 Ubuntu 22.04 / ROS 2 Humble 服务器上独立配置环境时碰到的问题。第二部分是 12 月 7 日在 devbox 上新建干净的 Ubuntu 22.04 环境，把这些问题逐个复现，改脚本和文档，再从零验证。

服务器的地址、端口和账号不写在这里。

## 一、学生碰到的问题（12-02）

结果：四个 ROS 包编译完成，“仿真环境检查通过”，`maze-loop` 建图完成，导航运行并生成了结果文件。记录里没有写导航是否到达目标。

学生中途借用了自己笔记本上的代理（SSH 反向转发）来访问 GitHub。这不是标准做法，由此带出的三个问题（转发参数写错、命令敲在了笔记本上、在服务器上用了笔记本的端口）和服务器的环境配置无关，下面不再讨论。其余的问题：

| # | 现象 | 12-07 是否复现 |
| --- | --- | --- |
| 1 | `git ls-remote` 超时，GitHub 网页却能打开 | 部分：查询每次成功，下载才出问题，见下 |
| 2 | `[1/4]` 下载子模块报 HTTP/2 帧错误、TLS 错误 | 复现为 20 分钟下不完，报错文字不同 |
| 3 | 找不到 `package_ROS2.xml`，补上后又缺 `launch_ROS2/` | 人为删掉文件后复现；自然发生的原因没有查清 |
| 4 | `[2/4]` 提示装 python3-venv 或 uv | 复现 |
| 5 | `[3/4]` 下载 Open3D 报 `403 Forbidden`，报错里是代理地址 | 用一个只回 403 的本地代理复现 |
| 6 | 找不到 `PCLConfig.cmake` | 复现 |
| 7 | 找不到 `pcl_conversions/pcl_conversions.h` | 复现 |
| 8 | `./g1_slam test` 报 `No module named 'scipy'` | 复现 |
| 9 | `ssh -N -L` 没有提示符；远程桌面客户端不知道填什么 | 文档问题，没有复现 |
| 10 | 没有域号时不知道能不能跑 | 文档问题，没有复现 |
| 11 | 粘贴的命令前后多出 `^[[200~` 和 `~` | 没有复现（需要图形终端） |

## 二、复现环境（12-07）

devbox 上没有 sudo，也用不了 docker。干净环境是这样建的，全部在 `$DEVBOX_BASE/tmp/cleanenv/` 下，不动 `$DEVBOX_REPO`：

- 根文件系统：清华镜像上的 `ubuntu-base-22.04.5-base-amd64.tar.gz`，解到一个目录里。
- 进入方式：`bwrap` 把这个目录绑定成 `/`，用户映射成 root。网络和宿主机共用，所以访问 GitHub、镜像的情况就是 devbox 的真实情况。
- `apt install`：单一用户映射下 `dpkg` 改不了文件属主（`libutempter0` 首先失败），所以装包这一步改用 `proot -0`。`proot` 下 `apt update` 的签名校验不过，`apt update` 仍在 `bwrap` 里做。
- 仿真用域号 229，不和 devbox 上别人的仿真相撞。

建了两种“已经有 ROS”的系统：

| 系统 | 装了什么 | 相对 `docs/setup.md` 第 1 步缺什么 |
| --- | --- | --- |
| A | 第 1 步的列表去掉学生缺的 4 个包，保留 `ros-humble-desktop` | 只缺 `python3-venv`。`libpcl-dev`、`pcl_conversions`、`scipy` 都被 `ros-humble-desktop` 作为依赖带了进来 |
| B | `ros-humble-ros-base`、`ros-humble-rviz2`、Nav2，其余同上 | `python3-venv`、`python3-scipy`、`libpcl-dev`、`ros-humble-pcl-conversions`，和学生缺的 4 个完全一样 |

结论：学生那台服务器上的 ROS 是精简安装（`ros-base`），不是 `desktop`。文档原来没有提醒这一点。

## 三、复现结果

### 1. 访问 GitHub

都是在 devbox 的干净环境里直接测的。

| 操作 | 直接访问 GitHub | 经镜像 |
| --- | --- | --- |
| `git ls-remote`，连续 8 次 | 8 次都成功，每次不到 1 秒 | — |
| 第 1 步里从 `raw.githubusercontent.com` 取 ROS 密钥 | 一次 0.4 秒，一次挂了 140 秒以上（被手工终止） | 清华镜像 0.15 秒，文件校验值相同 |
| 完整克隆本项目（历史 383 MB） | 300 秒超时，`unexpected disconnect while reading sideband packet` | — |
| `--depth 1` 克隆本项目（4.6 MB） | 30 秒、38 秒各一次，另一次 200 秒超时 | `gh-proxy.com` 1–2 秒，`ghfast.top` 4 秒 |
| `Livox-SDK2`、`livox_ros_driver2`，只取指定提交 | 各 13 秒 | 1–3 秒 |
| `unitree_sdk2`（101 MB），只取指定提交 | 296 秒 | 6–7 秒 |
| `unitree_rl_mjlab`（488 MB），只取指定提交 | 282 秒后失败，`invalid index-pack output` | 11 秒、59 秒 |
| `unitree_mujoco`（411 MB），只取指定提交 | 31 秒后失败，`unable to access` | 8 秒、30 秒 |
| 旧脚本的 `git submodule update --init --recursive` | 1200 秒超时，五份里只检出了一份 | — |

学生遇到的“网页能开、查询有时能通、下载不动”就是这个情况。`git ls-remote` 能通不说明下载得动。

### 2. 旧脚本在系统 B 上：错误一个一个冒出来

第三方源码事先放好，只看系统依赖。每次失败后装上缺的包，再运行 `./g1_slam setup`：

| 第几次 | 停在哪里 | 报错 | 补装 |
| --- | --- | --- | --- |
| 1 | `[2/4]`，不到 1 秒 | `Install python3-venv or uv before creating the Python environment` | `python3-venv` |
| 2 | `[3/4]`，41 秒 | `Open3D has unresolved shared-library dependencies: libqhullcpp.so.8.0 => not found` | `libqhullcpp8.0` |
| 3 | 编译雷达驱动，72 秒 | 找不到 `PCLConfig.cmake` | `libpcl-dev` |
| 4 | 编译雷达驱动，45 秒 | `pcl_conversions/pcl_conversions.h: No such file or directory` | `ros-humble-pcl-conversions` |
| 5 | 通过，183 秒 | “仿真环境检查通过” | |
| 之后 | `./g1_slam test` | `ModuleNotFoundError: No module named 'scipy'` | `python3-scipy`，之后 119 个测试通过 |

第 2 次的 `libqhullcpp` 是学生记录里没有的：它随 `libpcl-dev` 安装，学生的服务器上大概另有来源。最后一行说明旧的自检有漏洞：自检通过了，测试却因为缺 SciPy 跑不了。

### 3. 代理让 `apt` 报 403

在干净环境里起一个对所有请求都回 403 的本地 HTTP 代理，设 `http_proxy`、`https_proxy` 后运行 `setup`：

- 旧脚本：`[3/4]` 八个包全部 `403 Forbidden [IP: 127.0.0.1 <端口>]`，退出码 100。和学生的报错一致。
- 新脚本：同样先出现八个 403，随后去掉代理重试，`setup` 通过。

### 4. 拷贝来的源码没有 `.git`

把第三方源码去掉 `.git` 后放进 `.deps/src`，旧脚本一路走到编译行走控制器才失败：`unitree_sdk2: submodule not initialized; run ./g1_slam setup`。`sim/build_controller.py` 要读每份源码的提交号。所以“拷贝源码”必须连 `.git` 一起拷。

## 关于网络的决定

服务器之后会由管理员配置网络代理。访问 GitHub 不稳定因此不算环境配置流程要解决的问题：第三节第 1 部分的数据留作记录，脚本默认只从 GitHub 取源码，文档不教学生用第三方镜像。验证时用的镜像地址是通过 `G1_GITHUB_MIRRORS` 给出的那一类用法，下面“验证”里的下载都是经 `gh-proxy.com` 完成的。代理配置好之后，要在服务器上不设 `G1_GITHUB_MIRRORS` 重跑一次 `./g1_slam setup`。

## 四、这次改了什么

脚本：

- 新增 `shared/check_system.sh`，`./g1_slam setup` 在下载任何东西之前先运行。它按文件是否存在检查 17 个系统包，缺的一次列全，并给出一条 `sudo apt install` 命令。
- `shared/setup_deps.sh` 的 `[1/4]` 重写。不再用 `git submodule update`，改为对五份源码各自只取指定的那一次提交（`git fetch --depth 1 <地址> <提交号>`）；传输停顿 30 秒即放弃；默认只从 GitHub 取，可用 `G1_GITHUB_MIRRORS` 给出别的地址依次尝试；已经在指定提交上的不再联网；工作目录里缺文件的补回；没有 `.git` 的重新下载。提交号的清单写在脚本里，所以没有 `.git` 的项目拷贝也能下载源码。
- 新增 `tests/unit/test_sources.py`：脚本里的提交号要和子模块记录、`sim/build_controller.py` 里的一致。
- `shared/setup_deps.sh` 的 `[3/4]`：`apt-get download` 失败后去掉代理再试一次；Open3D 缺系统库时提示装全第 1 步的列表。
- `shared/self_check.sh`：仿真自检多检查 SciPy 和 pytest。

文档：

- `docs/setup.md`：保持原来的篇幅。第 1 步的 ROS 密钥改从清华镜像取，并写明已有 ROS 的电脑也要运行；第 2 步改为 `git clone --depth 1`，说明 `setup` 会先检查依赖、可以重复运行；文末新增很短的“问题排查”。逐条的报错和原因只留在本记录里。
- `docs/multiuser/README.md`：新增“通过 SSH 隧道连远程桌面”和“还没有分到域号”，问题表里加了粘贴乱码一行。

## 五、验证

都在 devbox 的干净环境里，用改过的代码：

| 场景 | 结果 |
| --- | --- |
| 系统 B 上运行 `setup` | 第一屏列出缺的 4 个包和一条安装命令，退出码 1 |
| 照那条命令装上后再运行 | 五份源码都经镜像下载成功；“仿真环境检查通过”；全程 283 秒，其中编译 ROS 包 2 分 48 秒 |
| 紧接着再运行一次 | 56 秒，不再下载 |
| `./g1_slam test` | 122 个测试通过 |
| `./g1_slam sim map --scene maze-loop --gantry`，无窗口 | 92 秒，地图文件齐全 |
| `./g1_slam sim nav --scene maze-loop --goal opposite` | 到达，17.9 秒，最近距离 0.104 m，无碰撞，结束时定位误差 3.4 cm |
| 删掉雷达驱动的 `package_ROS2.xml` 和 `launch_ROS2/` | `[1/4]` 补回 12 个文件 |
| 第一个下载地址不存在 | 换到第二个地址，成功 |
| 所有下载地址都不存在 | 报出试过的地址和下一步怎么办，退出码非 0 |
| 一份源码去掉 `.git` | 提示版本无法核对，重新下载，`setup` 通过 |
| 设了只回 403 的代理 | `[3/4]` 去掉代理重试，`setup` 通过 |
| `shared/check_system.sh` 在 devbox 现有的环境（覆盖层）里 | 通过，没有误报 |

从一个什么都没装的 Ubuntu 22.04 开始、逐字执行 `docs/setup.md` 第 1–3 步的结果见文末“从零照文档走一遍”。

## 六、没有验证的和留下的问题

- 学生遇到的“雷达驱动在正确的提交上却缺文件，`git ls-files --deleted` 又不列出”没有自然复现，原因不明。现在的处理是能补则补，补不了就提示删掉目录重下。
- 粘贴乱码、远程桌面隧道、临时域号这三条只改了文档，没有在图形终端里试。
- 干净环境是 `bwrap` 加 `proot` 搭的，不是一台真的新服务器：没有试过 `sudo`，没有显卡和显示器，所以只跑了无窗口的仿真。文档按“有显卡和显示器”来写，带窗口的 `sim map`、`sim nav` 要在真机器上再确认。
- `robot/deploy.sh` 给 PC2 准备源码时仍然用 `git submodule update`，在访问 GitHub 不稳定的开发电脑上会遇到同样的问题，这次没有改。
- 本项目仓库的历史有 383 MB。文档已改为 `--depth 1`，历史为什么这么大没有查。

## 从零照文档走一遍

从只解开了基础镜像的 Ubuntu 22.04 开始，把改过的 `docs/setup.md` 里第 1、2、3 步的命令原样取出来执行（`sudo` 在这个环境里是直通的）。

| 步骤 | 结果 |
| --- | --- |
| 第 1 步：加软件源，装全部系统依赖 | 密钥和软件源都从清华镜像取到，签名校验通过。装包 775 秒，这个时间主要花在 `proot` 上，不代表真机器。有 5 个和本项目无关的包（`ghostscript`、`libgs9`、`libpaper1`、`libpaper-utils`、`dmsetup`）在 `proot` 下配置失败，是这个环境的限制 |
| 第 2 步：`git clone --depth 1`，直接访问 GitHub | 91 秒后失败：`GnuTLS recv error (-110): The TLS connection was non-properly terminated`。和学生 12 月 2 日的报错一字不差 |
| 换成镜像前缀再克隆 | 2 秒 |
| 第 2 步：`./g1_slam setup` | 系统依赖检查通过；五份源码下载成功；“仿真环境检查通过”；284 秒，其中编译 ROS 包 2 分 49 秒 |
| 第 3 步：`./g1_slam test` | 122 个测试通过 |
| `sim map --scene maze-loop --gantry`，再 `sim nav --scene maze-loop --goal opposite` | 建图完成；导航到达，最近距离 0.108 m，无碰撞 |

GitHub 上的代码还是改动之前的版本，所以克隆之后把本次改过的文件覆盖了上去再运行。改动提交并推送之后，这一步才是真正的“照文档走”。
