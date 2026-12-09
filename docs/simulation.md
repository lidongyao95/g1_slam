# 纯仿真

不需要机器人。虚拟的 G1 在 MuJoCo 的房间里走路，虚拟雷达产生点云，其余部分（建图、定位、导航）和真机用的是同一套程序。

开始前先完成[环境配置](setup.md)的第一部分。

整个过程两步：先建图，再导航。

## 第一步：建图

```bash
./g1_slam sim map
```

会打开两个窗口：

- **MuJoCo**：虚拟房间和机器人。
- **RViz**：雷达点云和正在生成的地图。

等机器人站稳，终端出现提示后，用键盘控制它在房间里走一圈：

| 按键 | 动作 |
| --- | --- |
| `w` / `s` | 前进 / 后退 |
| `a` / `d` | 向左 / 向右平移 |
| `q` / `e` | 向左 / 向右转 |
| 空格 | 停下 |
| 回车 | 保存地图并结束 |

按住键才会走，松手就停。键盘焦点要在终端窗口上。走到的地方才会进地图，所以把之后要导航的区域都走一遍，然后按回车。

前进约 0.5 m/s，后退和平移约 0.3 m/s。按住 `w`、`s`、`a`、`d` 时程序会保持按下那一刻的朝向，所以走的是直线；要拐弯就用 `q` / `e`。松手后机器人还会再走出大约 20 cm，靠近墙时早一点松手。

地图保存在 `sim/generated/maps/room/`。保存时会去掉空地上零星的孤立点，它们是行走时偶尔产生的杂点，不是障碍物。

再建一次同名的地图会覆盖旧的，而且旧地图在建图一开始就被删除。想留着旧的，就给新地图另起名字（见下面的“保存多张地图”）。

## 第二步：导航

```bash
./g1_slam sim nav
```

同样打开 MuJoCo 和 RViz。等终端显示“定位和导航已就绪”后：

1. 在 RViz 顶部工具栏点 **Nav2 Goal**。
2. 在地图的空白区域按住鼠标左键，拖动选择朝向，松开。

机器人会规划一条路线并走过去。RViz 里绿色的线是规划的路径，彩色区域是障碍物周围的禁行范围。

按 `Ctrl+C` 结束。

## 迷宫

迷宫由 80 cm 高的挡板围成，通道宽 100 cm。有三个：

| 场景 | 样子 |
| --- | --- |
| `maze-loop` | 回字形，5×5 格，中间一块封死。到任何地方都有两条路 |
| `maze-complex` | 6×5 格的迷宫，有岔路和死胡同 |
| `maze-huge` | 15×12 格，建图约 20 分钟 |

迷宫的通道多，用键盘走一遍很费时间。加 `--gantry`，由吊架吊着机器人把每条通道走一遍，自动保存地图：

```bash
./g1_slam sim map --scene maze-loop --gantry
```

然后导航。在 RViz 里点目标，或者直接用场景里起好名字的目标：

```bash
./g1_slam sim nav --scene maze-loop --goal opposite --timeout 120
```

`opposite` 是对角的格子，`side` 是同一条边另一头的格子。机器人从迷宫的一角出发，沿通道走过去，程序最后报告是否到达、用了多久、离挡板最近多少。

**近路被堵住时绕远路：**

```bash
./g1_slam sim nav --scene maze-loop --goal side --obstacle-after 0 --timeout 150
```

出发时在近路中间放一个箱子，机器人走到跟前发现过不去，改走另一边。

MuJoCo 和 RViz 的窗口要开在图形桌面上。通过远程桌面或 SSH 使用服务器时，见[共用一台电脑](multiuser/README.md)里的“窗口开在哪里”。

## 每个场景能用什么

目标名、人物组和障碍是每个场景自己定义的，不能随意搭配。查看：

```bash
./g1_slam sim scenes
```

| 场景 | 目标（`--goal`） | 人物组（`--actors`） | 障碍 |
| --- | --- | --- | --- |
| `room` | `far`、`near` | 没有 | `--obstacle-after`、`--moving-obstacle` |
| `office` | `b`、`c`、`d`、`corridor` | 有，见下面 | 没有 |
| `plaza` | `across`、`east`、`north` | 有，见下面 | `--obstacle-after` |
| 三个迷宫 | `opposite`、`side` | 没有 | `--obstacle-after` |

用了场景没有的参数，程序会直接说明并退出，不会启动仿真。比如在 `room` 里加 `--actors`，会提示哪些场景有人物组。

`--goal` 也可以写坐标（`--goal X Y`），所有场景都能用。

## 常用变化

**不用鼠标，直接给目标：**

```bash
./g1_slam sim nav --goal 3.0 0.0
```

机器人走到 (3.0, 0.0) 后程序报告结果。程序默认等 45 秒，场景里有人（用了 `--actors`）时默认等 150 秒；路远就自己加 `--timeout 秒数`。结果里的 `final_map_error_xy_m` 是结束时定位位置和真实位置的差距。

**走到一半放一个障碍物**，看它绕路：

```bash
./g1_slam sim nav --goal near --obstacle-after 2
```

障碍放在场景里固定的位置，通常正好挡在去某个目标的路上（`./g1_slam sim scenes` 会写明是哪个）。去别的目标不一定遇得到它，这时程序会提醒一句。

**场景里加一块来回移动的挡板**（只有 `room` 有）：

```bash
./g1_slam sim nav --moving-obstacle
```

**办公室里有人或东西堵着门：**

```bash
./g1_slam sim map --scene office --gantry
./g1_slam sim nav --scene office --goal d --actors door --detector
```

人和物体在第一个目标发出时开始行动。目标可以用 `--goal` 给；想自己选目标，就不写 `--goal`，启动后在 RViz 里点。

`--actors` 选一组安排好的人和物体：`door`（有人在门口站一会儿再走开）、`door-forever`（一直站着）、`box-door`、`table-door`、`panel-door`（门口放箱子、圆桌、挡板）、`corridor`（有人在走廊里来回走）、`crossing`（有人反复横穿走廊）、`gallery`（走廊里人、箱子、圆桌、挡板各一个）。

`--detector` 让机器人用雷达分辨挡路的是人还是别的东西。是人就走到跟前等，最多等一分钟；不是人就观察几秒后放弃，并说明原因。真机上不做这种识别；如果要做，可以用 G1 的相机配合 YOLO。

**广场上人来人往：**

```bash
./g1_slam sim map --scene plaza --gantry
./g1_slam sim nav --scene plaza --goal across --actors crowd --truth-objects
```

`crowd` 是十个人在广场上来回走，`few` 是其中四个；`ambush` 是两个人算好时间横穿机器人的路线，而且不看路；`crossers` 是三个人来回横穿广场，也不看路。机器人会预判走动的人两三秒后的位置：会撞上就减速让人先过、停下或横移。想看没有预判时的样子，加 `--params tests/scenarios/no_prediction.yaml`。

`--truth-objects` 由仿真器直接告诉机器人 6 米内的人在哪；换成 `--detector` 就是用雷达自己识别，位置没那么准，避让效果差一些。

**录一段视频：**

```bash
./g1_slam sim nav --scene office --goal corridor --actors gallery --detector --record
```

无窗口运行时（没有显示器，或加了 `--headless`），导航结束后程序根据运行记录画出视频，到达或失败都画，保存在本次日志目录的 `frames/video.mp4`。开着窗口运行时不会自动画，按 `Ctrl+C` 结束后手动运行 `.deps/venv/bin/python sim/recorder.py <日志目录>/frames`。视频是跟随机器人的视角，右上角是俯视图。画面里：

- 灰色和棕色是建图时就有的墙和家具，红色是建图之后才出现的东西，蓝色是人；
- 绿线是规划的路线，蓝线是走过的路线；
- 底部一行是机器人当前在做什么。

录像不影响仿真速度。

**保存多张地图**，给地图起名字：

```bash
./g1_slam sim map lab
./g1_slam sim nav lab
```

**没有显示器**（比如通过 SSH 连到服务器）时，程序自动不开窗口。这时用 `--gantry` 建图，用 `--goal` 导航，加 `--record` 事后看视频。或者直接运行自动测试：

```bash
./g1_slam test sim
```

它会并行运行全部场景：建图、重定位、房间和迷宫里的导航、被箱子堵路、被人堵门等，约 10 分钟，最后给出每个场景通过了几次。场景列表在 `tests/scenarios/suite.yaml`。

想并行跑自己的一批仿真，照着 `tests/scenarios/suite.yaml` 写一个文件，然后：

```bash
./g1_slam batch 我的批量文件.yaml --jobs 8
```

每套仿真用一个自己的 ROS 域号，从你的域号的下一个开始往后排，开始时会显示用了哪些。测试在跑的时候想再跑一批，给第二批加 `--first-domain N`，N 取第一批没用到的号，两批就不会互相干扰。

## 出问题时

每次运行的日志在 `sim/generated/logs/` 下最新的目录里，每个程序一个文件：

| 文件 | 内容 |
| --- | --- |
| `mujoco.log` | 仿真器 |
| `controller.log` | 行走控制器 |
| `mapping.log` / `localization.log` | 建图 / 定位 |
| `nav2.log` | 导航 |

常见情况：

| 现象 | 处理 |
| --- | --- |
| 提示“场景 … 没有人物组”或“不支持 …” | 这个场景没有这个参数，用 `./g1_slam sim scenes` 看它有什么 |
| 提示“目标没有按预期完成”，`nav_goal.log` 里有 `"timeout": true` | 机器人还在走，只是时间到了。加 `--timeout 秒数` |
| 加了 `--actors`，人站着不动 | 人在第一个目标发出后才开始走，在 RViz 里点一个目标 |

终端提示“已有一轮仿真在运行”时，回到之前的终端按 `Ctrl+C`，或者运行：

```bash
./g1_slam stop
```

它只停你自己账号启动的仿真。如果停完还是同样的提示，说明同一台电脑上有别人用了和你相同的域号，按[共用一台电脑](multiuser/README.md)给自己设一个。
