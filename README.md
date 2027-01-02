# 双机协同往返与 ArUco 精准降落

两架 PX4 飞机各有一条航线。先到的飞机在自己的点上等，等同一序号的两机都稳定到位，协调节点才允许继续。**默认往返，两次降落都用 ArUco。** 在 `mission.yaml` 顶层设置 `vision_enabled: false` 可让两次降落都使用[配置坐标](docs/deployment.md#是否启用视觉识别)。`return_after_delivery: false` 可在投放闭合后留在目标点。视觉、投放和返航开关独立生效。

开启视觉时，两机分别等高粗调，用新采集的多帧图像和拍摄时的飞控位姿锁定各自的板心。两机都就绪后才校位、缓降。启用投放时以投放口对准板心。启用返航时，锁桨投放并等待约定时间后再次解锁。按各自航点倒序飞回后，重新识别起点码板，以机体参考点对准板心。

**仿真**使用 ROS Noetic、PX4 SITL 和 Gazebo Classic。两架机都使用下视相机和原图中的嵌套 ArUco 板。舵机由 ROS 节点模拟命令与回执，没有接入硬件，也没有模拟载荷脱离后的动力学。双机工作空间内含视觉、码板、校位降落与外设启动代码，唯一需要叠加的项目工作空间是 `uav_base_ws`。

**实机适配**在两台机载电脑上都运行 `bash start_physical.sh`，程序按 `config/local/physical/team.yaml` 中的 IP 识别机号、配置 ROS 网络、启动本机设备并配对。每台电脑有独立的 ROS Master，同步任务阶段、进度和各机末段终点。**只有首次起飞需要飞手确认解锁和 OFFBOARD。** 启用返航时，两机在目标点落地锁桨，收到打开和闭合回执并通过复检后，会自动切换 OFFBOARD、按约定时刻请求解锁。双方确认接管后先升至各自 `target` 高度，两机都稳定到位再沿原路返航。投放区须保持无人。默认关闭任务授权，详见[双机实机部署与验收](docs/deployment.md)。双次视觉降落尚未实飞验收。

[此前版本的双机回放](docs/results/pose_ref_flight.html) · [双次视觉降落与故障测试](docs/validation.md#投放点与起点双次视觉降落) · [初始化本地参数](#初始化本地参数) · [单机视觉测试](#单机视觉测试) · [航线模板](src/dual_mission/config/mission.yaml) · [降落模板](src/precision_bringup/config/precision.yaml)

## 无舵机运行

两台机载电脑都在 `config/local/physical/precision.yaml` 中修改已有的 `drop.enabled`。仿真使用 `config/local/precision.yaml`。

```yaml
drop:
  enabled: false
```

关闭后不需要舵机串口或 `servo.yaml`，不会初始化或发送投放命令。视觉模式下机体中心对准板心，关闭视觉时对准 `target` 的 XY。两机仍须在目标点落地锁桨。`mission.yaml` 的 `return_after_delivery: false` 表示就地结束，`true` 表示两机锁桨并满足等待时间及返航条件后自动起飞。详见[实机配置](docs/deployment.md#舵机配置)。

## 初始化本地参数

新电脑检出 `uav_base_ws` 和 `uav_dual_ws` 后，先在每台机器上执行一次。只需 Python 3、PyYAML 和底座源码中的控制器模板，无需先编译、启动 ROS 或连接设备。底座默认位于 `~/uav_base_ws`，放在其他位置时先设置 `UAV_BASE_WS`。

```bash
cd ~/uav_dual_ws
bash init_local_config.sh
bash init_local_config.sh --show
```

[初始化脚本](init_local_config.sh)生成 `config/local/` 下的 11 份 YAML，仿真 6 份，实机 5 份。重复执行只补缺失文件，保留已有参数和其他资料。`--show` 只读，列出默认生效的配置和两机底座档案路径。Git 忽略整个目录，换机请单独备份。改完参数重启对应程序即可，无需重新编译。

| `config/local/` 下的路径 | 用途 |
|---|---|
| `mission.yaml` | 仿真两机的航线、时序、相机偏移、舵机角度和投放口位置 |
| `simulation.yaml` | 仿真是否等待启动信号、各自起点码板中心与朝向 |
| `precision.yaml` | 仿真视觉锁点、校位和降落阈值 |
| `sim.yaml`、`sim_camera.yaml` | 两机共用的仿真码板尺寸、相机帧率和针孔内参 |
| `control.yaml` | 两机共用的仿真底座参数，包括巡航速度和围栏。入口固定仿真模式、禁用单机自启、外部里程计检查与飞控参数写入，目标心跳超时固定为 1 秒 |
| `physical/team.yaml` | 每架机只填机载电脑 `ip` 和底座机体档案路径 `base_vehicle` |
| `physical/mission.yaml`、`physical/precision.yaml` | 实机航线、任务授权、同步投放时序、视觉校位及降落参数 |
| `physical/uav1/`、`physical/uav2/` | 各自的 `vehicle.yaml` 只包含 `board`，设置实测码板尺寸和识别阈值 |

**仿真按文件选择**，命令行 `--mission`、`--simulation` 优先，然后读取本地同名文件，缺失时才使用包内模板。无效文件、断开的链接或缺少必填字段会报错。启动时将选定参数复制到本轮 `logs/dual_*/`，场景、视觉、控制器和验收都使用本轮副本。等待起飞时修改本地参数也只影响下次启动。

**实机按完整场地选择**，显式目录优先，默认使用 `config/local/physical/`。开启视觉时两台机载电脑同步 5 个场地文件。关闭时只需同步 `team.yaml`、`mission.yaml` 和 `precision.yaml`。每台电脑只需自己的 `uav_base_ws/config/vehicles/<机体>/`，其中维护飞控串口、MAVROS 系统 ID、控制器、雷达、相机与舵机。`physical/mission.yaml` 中的 `physical_verified` 默认关闭。

**从旧版升级**时，先执行 `bash init_local_config.sh --migrate`。脚本将原来的 7 份场地文件备份到 Git 忽略的 `config/backups/`，保留航线、IP、机体路径和码板，清除实机任务授权。再将旧硬件参数与机体档案逐机核对。旧底座机体可用 `python3 scripts/vehicle.py init-servo config/vehicles/<机体>` 补建舵机配置。详见[旧场地处理](docs/deployment.md#2-建立场地档案)。

## 工作空间边界

| 包 | 责任 |
|---|---|
| [dual_mission](src/dual_mission) | 双机航线、同步、地面投放、返航、仿真和实机管理 |
| [precision_vision](src/precision_vision) | ArUco 板识别、LandingTarget 消息、图像调试和离线检测 |
| [precision_mission](src/precision_mission) | 时刻对齐、安装外参、航点跟踪与视觉降落控制 |
| [precision_bringup](src/precision_bringup) | 下视相机与舵机接入、降落参数、Gazebo 世界和码板纹理 |
| 外部 `uav_base_ws` | Livox、FAST-LIO、MAVROS、控制器及相机、串口驱动 |

`src` 下四个包同仓库维护、一起编译。仿真使用 PX4 SITL 和 Gazebo，实机直接调用底座的定位、飞控通信和控制器 launch 文件与预检工具。底座需包含 `uav_bringup.profile`、`uav_servo.configuration`、`cmd_pose_ref`、`cmd_touchdown` 和断流保护。`dual_mission/Progress` 新增 `delivery_xy_m` 字段，两台机载电脑都要先在底座执行 `bash build.sh full`，再在 dual 执行 `bash build.sh -j6`。直接订阅该消息的外部节点也需同步更新。

## 从 WSL2 启动

进入 Ubuntu 20.04，已有依赖且已编译时可以直接执行最后一行。

```bash
cd ~/uav_dual_ws
bash init_local_config.sh
bash build.sh -j6
bash start_sim.sh --gui --view both
```

左侧青色机是 `uav1`，右侧橙色机是 `uav2`。虚线标出两条航线，每条航线的投放点和起点各有一块码板。默认在两次进场时分别开启识别，锁点后关闭。两边的原图和识别图可以在四个 rqt 窗口中实时查看。关闭视觉时保留仿真相机和场景，`--view` 仅显示原图，任务不启动识别节点，也不等待图像。

[![Gazebo 双机与四路 rqt 的锁点校位画面](docs/images/pose_ref_align.png)](docs/images/pose_ref_align.png)

| 常用命令 | 效果 |
|---|---|
| `bash start_sim.sh --gui --check --view raw --keep-open` | 检查两套飞控和相机，仅看场景和两路原图，不启动飞行任务 |
| `bash start_sim.sh --gui --view debug` | 完整飞行，只打开两路叠加图和 Gazebo |
| `bash start_sim.sh --gui --view both --keep-open` | 完整飞行并保留成功结束后的场景，按 Ctrl+C 关闭 |
| `bash start_sim.sh --headless` | 无窗口跑完整任务，同样渲染相机并检查结果 |
| `bash start_sim.sh --mission docs/results/variant.yaml` | 使用第二套航线、偏航、等待时间及外设参数 |

Windows 的 `F:\Projects\uav_dual_ws` 链接到 WSL2 的 `~/uav_dual_ws`，两端编辑的是同一份源码。Git、构建和测试在 Linux 主目录运行。成功后终端输出 `[SITL] PASS` 和本轮目录，Windows 直接用浏览器打开其中的 `replay.html` 即可。回放在离线状态下可拖动时间轴、切换速度、跳转到到点等待或再次解锁。

## 仿真等待启动信号

与 `uav_inlet_ws` 一样，默认自动开始。需要先布置窗口、录屏或观察相机时，将 `config/local/simulation.yaml` 顶部的 `sim_auto_start` 设为 `false`。也可以只对本轮加 `--wait-start`，无需改文件或重新编译。

第一个 WSL 终端启动场景。

```bash
cd ~/uav_dual_ws
bash start_sim.sh --gui --view both --wait-start --keep-open
```

看到 `[SITL] 等待启动` 时，双机都已连接、落地且锁桨。两路 PX4、MAVROS、Gazebo 时钟和相机继续运行，识别叠加图保持待机。控制器、协调节点和两个 pilot 尚未启动，等待不计入任务超时。

同一 WSL 发行版的第二个终端执行一次启动命令。

```bash
cd ~/uav_dual_ws
bash start_sim.sh --start
```

脚本用工作空间锁确定本轮隔离网络，经 `nsenter` 调用一次 `/dual_sim/start`（`std_srvs/Trigger`）。`success: True` 表示已受理。脚本还会重新检查两机状态与话题来源，再进入原有的起飞协同流程。返程沿用 `relaunch_delay_s`，无需第二次触发。无需 sudo 或手动设置 ROS Master。

- `--auto-start` 临时覆盖配置为自动启动。两个覆盖选项互斥。旧布景配置缺少此字段时沿用自动启动。
- `--check` 只做场景预检，始终不接受启动信号。`--start` 单独使用，不能与启动场景的参数连用。
- 暂停 Gazebo 时先恢复仿真，等状态和相机刷新再触发。无会话、双机未就绪、重复触发都会返回失败。第一个终端可按 Ctrl+C 取消，`--keep-open` 在任务成功后保留场景。
- 本开关只影响仿真任务。底层 `uav_ctrl` 的同名参数仍由双机程序固定为 `false`，避免单机自行解锁。
- 每次仿真起飞前，两机都要收到本航段的新 `mavros/sys_status`，确认 OFFBOARD、电池正常和飞控解锁检查通过，再约定时刻。发送前再复核一次。PX4 拒绝或回执不确定时中止，不自动重试。实机首次起飞由飞手操作，返航采用自动协同解锁。

## 修改航线与时序

日常直接修改 `config/local/mission.yaml` 和 `config/local/simulation.yaml`。需要临时切换航线时，例如运行[第二套航线](docs/results/variant.yaml)，可为本轮显式指定文件。

```bash
bash start_sim.sh --mission docs/results/variant.yaml --gui --view both
```

`sim.yaml` 的 `board`、`camera.fps` 和 `camera.calibration_file` 控制仿真模型与识别。相机位置、舵机和投放点码板的 XY 与朝向取 `mission.yaml` 中各机的值，起点码板位置和朝向取 `simulation.yaml`，相机帧名由机号生成。外码黑边边长为 `outer_size_m`，使用仓库纹理时小码边长应为它的 1/10，中心距为 2/7。修改 `sim_camera.yaml` 的分辨率时同步更新内参和投影矩阵。Gazebo 模型要求无畸变、`fx = fy`，主点为 `((width + 1)/2, (height + 1)/2)`，水平视场由焦距计算。

每架机的 `map` 原点为本机启动定位的位置，固定前 X、左 Y、上 Z。仿真假定两个原点的初始朝向一致。所有距离单位为米，时间为秒，角度为度。航点使用 `[x, y, z, yaw_deg]`。两架机可以有不同的高度、点位、航向、航段长度，**航点数要相等**。

| 参数 | 如何使用 |
|---|---|
| `uav1.origin_xy_m`、`uav2.origin_xy_m` | 两台飞机的起点在公共场地中的位置。仿真出生点和两机间距使用该偏移，航点本身仍按各自局部坐标填写 |
| 各机 `waypoints` | 第一行固定在本机 `[0, 0]` 正上方，后面是中间航点。某个同步点只想让一架机移动时，另一条路线可重复一个点 |
| 各机 `target` | 自动追加的去程最后一站。开启视觉时 XY 是投放码板的预期中心，关闭时为机体落点。Z 是开始降落前和返航起飞的高度。不要再手填一遍返程 |
| 各机 `servo` | `position_flu_m` 是飞控到投放口的前、左、上偏移。开启视觉时进场先按末点偏航角补偿。锁定板心后，按降落航向从板心重新计算机体 XY，返航复用这个机体位置。通道 `channel` 从 0 开始，默认闭合 90°，打开 0°，其余通道取 `idle_deg` |
| 各机 `camera_position_flu_m` | 飞控到下视镜头的偏移，默认前 10.8 cm、下 1 cm。镜头垂直向下，画面上方朝机头。启动时检查视场和 Iris 机身遮挡 |
| `waypoint_arrival` | 底座确认到达后，按起飞、中途、中途等待、降落前末点分别检查三维距离和合速度。仿真默认均为 0.09 m 和 0.10 m/s。[实机调参](docs/deployment.md#航点到达条件) |
| `vision_enabled` | 默认 `true`。设为 `false` 时，机体在本机 `map` 中对准 `(target.x, target.y, target_pad_z_m)` 和 `(0, 0, pad_z_m)`，不做投放口偏移补偿。高度取自对应的 `precision.yaml` 的 `landing` 段 |
| `return_after_delivery` | 默认 `true`，投放后自动返航。设为 `false` 时两机在目标点降落、锁桨、投放并闭合后完成任务，跳过返航等待与再次解锁 |
| `hold_s` | 默认 0.35 s，从两机均稳定到位起计。任一架偏离或报告失效会取消共同计时 |
| `post_disarm_delay_s` | 默认 0.50 s，从两机均确认落地、上锁且投放位置合格后计时 |
| `open_s` | 两机都确认打开后至少保持 1.0 s，之后闭合并确认 |
| `relaunch_delay_s` | 从协调节点收齐两机打开回执起（无投放时从两机确认落地锁桨起），到允许再次解锁的最短时间，默认 5.0 s。闭合、控制器就绪检查和预定共同发令时间也必须满足 |
| `ground_xy_m`、`min_separation_m` | 目标点落地水平容差 0.16 m，视觉与投放同时开启时检查投放口到板心，其他模式检查机体到落点，最小机间水平距离 1.50 m。规划时检查同一段上的任意进度组合，运行时也检查两机位置 |
| `heartbeat_timeout_s` | 默认 1.5 s。失联时停止任务，旧轮次、旧目标或错误阶段的到达消息无法推进航线 |
| `simulation.yaml` 内各机 `pad_xy_m`、`pad_yaw_deg` | 仅用于放置起点着陆板和验收。两块板都故意偏离起点，开启视觉时依靠图像找到板心，关闭时按本机原点验收 |

例如默认去程号为 1、2、3、4，其中 4 对应目标点。启用返航时，目标点上锁投放后按 4、3、2、1 飞回。返程第一个点使用投放时的机体目标 XY，沿用 `target` 的巡航高度和航向。其余点按原航点及偏航角倒序复用。每个航点都会重新申领目标时间戳。

## 仿真 ROS 通信与控制权

[协调节点](src/dual_mission/src/dual_mission/coordinator.py) 只发布共同阶段和执行时刻。两个 [pilot](src/dual_mission/scripts/pilot.py) 各自维护本机的控制器、相机、舵机和飞行目标。每项输入都按命名空间隔离，`/<机名>` 取 `/uav1` 或 `/uav2`。

| 话题 | 用途 |
|---|---|
| `/dual/step` | [Step](src/dual_mission/msg/Step.msg) 含任务 ID、步骤、阶段、共同执行时刻和中止原因 |
| `/<机名>/progress` | [Progress](src/dual_mission/msg/Progress.msg) 含状态、当前目标时间戳、有效位置、可撤销的就绪标志、预约时刻回执和错误 |
| `/<机名>/mavros/state`、`extended_state`、`local_position/pose` | 每架机独立的连接、解锁、落地状态和本地位姿 |
| `/<机名>/uav_ctrl/cmd_pose`、`goal_heartbeat` | 本机 pilot 发送离散航点，并在等候对机时维持目标心跳 |
| `/<机名>/uav_ctrl/cmd_pose_ref` | 从等高粗调开始，本机 pilot 持续发送 `map` 位置参考，通常约 25 Hz。与离散航点、速度指令互斥 |
| `/<机名>/uav_ctrl/cmd_touchdown` | 本机 pilot 续发固定的落点 XY 与预计机体落稳 Z，底座保持 OFFBOARD 下降，复核地面状态后请求普通锁桨 |
| `/<机名>/uav_servo/command`、`ack` | 投放命令及同一 ID 的模拟回执。超时不重发、不再次解锁 |
| `/<机名>/camera/rgb/image_raw`、`camera_info` | Gazebo 提供的 RGB 图和内参，默认 848×480、10 Hz |
| `/<机名>/precision/phase`、`debug_image`、`target`、`pad_map` | 当前阶段、识别叠加图、粗调和精定位期间的图像偏差与有效角点、本机每次降落锁定的局部板心，先投放点后起点 |

- 到点需匹配本次受理与到达时间戳、底座持续确认稳定，并满足本航点的 `waypoint_arrival` 条件。先到的飞机保持目标心跳。实机中途点默认允许 15 cm 和 0.12 m/s，已到位等待对机时允许 20 cm 和 0.15 m/s。超出等待范围或底座撤回确认后，须重新满足首次到位条件。两段首末点默认仍为 9 cm 和 0.10 m/s。两机都达标后才累计共同停留时间。
- 目标点和起点均保持 OFFBOARD 下降。等待控制器 `LANDED`、飞控 `armed=false`、地面状态、锁桨之后的新定位样本、低速和投放口对位同时成立。全程没有强制上锁操作。
- 底座控制器的 `LANDED` 是终态。确认闭合后只重建两台本机控制器，保持 PX4、MAVROS 和定位运行，保留原始坐标系。两个 pilot 确认 OFFBOARD 就绪后，协调节点提出一个共同的 ROS 解锁时刻。两机都回报这个时刻且落地状态仍有效，协调节点才发出解锁许可。收到两机实际解锁和控制器就绪反馈后才发出返航首点。
- 运行时使用专用回环网络、进程空间和临时目录。普通终端直接连 11321 无法进入本轮 ROS 图，请使用同轮 `--view` 参数。任务异常会写明中止阶段，退出时只清理本轮仿真。

## 固定码板降落

两机共用所选配置的 `landing` 段。仿真默认读取 `config/local/precision.yaml`，实机读取场地目录中的 `precision.yaml`。每架机独立计算本机的 `map` 坐标，图像和板心均留在本机。

1. **接管悬停**。两机通过去程末点后进入 `ACQUIRE_TARGET`，返航通过 `BACK_1` 后进入 `ACQUIRE`。每次都重新建采样窗口和位置参考。本机从持有的 `POSE_CTRL` 申请 `hover`，确认 `PAUSED` 和 `ready=false`，再 `resume` 至 `HOVER` 和 `ready=true`。从实测位置和航向开始发 `cmd_pose_ref`，确认 `POSE_REF` 后开启识别。粗调、精定位、等候对机和缓降共用这一次交接。
2. **见码等高粗调**。`COARSE` 从最新一帧估计板心方向。按图像时间插值机体位姿，结合内参、畸变和安装外参，把板心射线投到当前降落点的预期板面。校正的是机体至板心的水平偏差，相机前置时机体在板心正上方的图像偏差可以不为零。单个已知侧码可以按版式估计板心。若推算的中心略超画面边缘，只使用边缘方向粗调。每张新图只推进一步，模板上限 0.15 m/s，参考点最多领先 5 cm，保持高度和航向。无有效新图则保持上次参考。即使估计板心偏远，参考点也受本机降落区约束。
3. **就近精定位**。实测机体距估计板心不超过 `coarse_tolerance_m`（默认 10 cm）且有有效米制观测时，进入 `FINE_SAMPLE`，冻结当前位置参考，丢弃切换前拍到的帧。用粗调后的保持位置判断稳定，允许离开原航点。默认速度不超过 0.085 m/s、倾角不超过 10°、距保持位置不超过 9 cm。略过不稳帧。单帧大偏差不会清空已有样本。相邻两次有效米制观测的板心估计一致，且偏差都超过粗调阈值的 1.5 倍时，清空样本并重新粗调。开启识别后最多粗调 12 秒，首次进入精定位后另计 12 秒，重入粗调不续期。
4. **锁点并等候对机**。只用中心码 2、外码 524 或多个已知码的实测角点，按图像时间和前后各 55 ms 内的飞控位姿拟合水平板。保留重投影、板面高度和校位半径检查。半径以投放点 `target` 的 XY 或本机起点为中心。默认 3 秒内至少 8 个内点、跨度至少 0.65 秒，允许漏帧，间隔超过 0.35 秒重新累计。要求三维离散度不超过 4.5 cm、角度偏差不超过 5°、内点占比至少 70% 且末帧为内点。`PAD_LOCKED` 发布一次带末帧时间戳的 `precision/pad_map`，随即关闭识别，继续发送粗调后的保持位置。两机都锁定且稳定后，投放点进入 `LAND_TARGET`，起点进入 `VISUAL_LAND`。任一机未能锁定都不会按名义航点盲降。
5. **最后校位**。投放时以锁定板心减去按降落航向旋转的投放口偏移，得到机体目标 XY。回到起点时直接用新锁定的板心。`ALIGN` 时保持高度，XY 参考点最多推进 0.20 m/s，机头默认转向图案上方加 `yaw_offset_deg`，最大 15°/s。水平误差不超过 8 cm、航向误差不超过 5°、三维速度不超过 0.12 m/s，且参考已到位，至少保持 0.35 秒并收到 5 条不同时间戳的位姿才下降。
6. **对准后缓降**。`DESCEND` 首次降低 Z 后释放航向，继续控制该次锁定的机体 XY。Z 参考以最多 0.14 m/s 下降，最多领先实测高度 15 cm。水平误差超过 11 cm 时保持实测高度并重新校正，回到 8 cm 内且低速稳定才续降。`SETTLE` 时参考高度为**锁定板面 Z 加 0.40 m**。实测相对高度进入范围、水平误差不超过 7 cm 且低速稳定后，`HANDOFF` 再次复核并从位置参考切换到同一底座的 `cmd_touchdown`，飞控保持 OFFBOARD。
7. **触地与锁桨**。控制器进入 `TOUCHDOWN` 后继续保持同一机体 XY、零偏航角速度，默认以 0.14 m/s 缓降。接近预期落稳高度且竖向停稳后，将下降指令逐步调到 0.30 m/s，供飞控判断触地。只有飞控持续报告落地且位置、姿态和速度通过复核时，才发一次普通锁桨请求。必须收到真正的 `armed=false` 和新的落地及定位样本。目标点还要通过落点检查，才允许投放或按配置结束。返航同样执行末段缓降和锁桨。详见[部署与参数](docs/deployment.md#offboard-末段降落)。

**失效处理**。从粗调至切入末段，检查每对相邻位姿。位置跳变超过 10 cm 或偏航跳变超过 12° 会中止。跟踪时短时导航变旧或倾角超限先进入 `HOLD`，位置或速度超过 0.35 秒未更新、定位异常、越界、协同失联或锁点后 45 秒超时均中止。锁点后的跟踪时限包含等候另一架。连续位置参考的时限取 0.30 秒和 `pose_timeout` 的较小值。底座断流回悬停或控制权丢失后，本次任务不会恢复旧参考。空中中止不等于已经落地，实机须由飞手确认状态并接管。

此流程适用于固定的水平码板。实机在 `config/local/physical/precision.yaml` 的 `landing` 下分别设置起点 `pad_z_m` 和投放点 `target_pad_z_m`。两者均为各机从起飞开始沿用的 `map` 坐标系中的绝对板面 Z。投放点字段省略时沿用起点高度。详见[高差设置](docs/deployment.md#投放点与起点的静态码板)。锁点后不再根据图像调整落点，缓慢定位漂移、图像时延、印刷尺寸和外参误差都会影响结果。参见[角点解算](src/precision_vision/src/precision_vision/plane.py)、[图像与位姿配对](src/precision_mission/src/precision_mission/link.py)、[等高粗调](src/precision_mission/src/precision_mission/acquisition.py)、[锁点与校位](src/precision_mission/src/precision_mission/guidance.py)和[双机放行](src/dual_mission/src/dual_mission/flight.py)。

## 单机视觉测试

在已编译的工作空间中运行 [start_vision.sh](start_vision.sh)。默认只启动底座相机和 ArUco 识别，必要时自动启动本机 ROS Master。收到第一对同步图像和 `CameraInfo` 后开始持续识别，无需对机、飞控、定位、控制器、舵机或任务授权。

```bash
cd ~/uav_dual_ws
bash start_vision.sh --view
```

`--view` 打开 rqt_image_view 并选中 `/precision/debug_image`。无桌面的终端可直接执行 `bash start_vision.sh`，终端会打印码号、像素偏差及相机系 XYZ。默认按本机 IP 选择 `team.yaml` 中的机体，单机调试也可用 `--local uav1` 或 `--local uav2` 直接选择。

| 使用场景 | 命令示例 |
|---|---|
| 确认所用机体、码板、内参和话题，不打开设备 | `bash start_vision.sh --local uav1 --check` |
| 本机已有相机发布图像，仅启动识别 | `bash start_vision.sh --local uav1 --vision-only --view` |
| 还没有标定或配置场地，先检查样图识别和像素偏差 | `bash start_vision.sh --base-vehicle ~/uav_base_ws/config/vehicles/uav_l --pixel-only --view` |

按 `Ctrl+C` 结束。请先退出视觉测试再运行双机任务。详见[参数、偏差方向和检查方法](docs/deployment.md#单机视觉测试)和[识别预览截图](docs/images/vision_test.png)。

## 实机接入

先按[初始化本地参数](#初始化本地参数)生成本机配置，再按[部署说明](docs/deployment.md)构建机载依赖。初始化不连接飞控。

将同一份场地参数部署到两机。各机的局域网 IPv4 应已分配，`team.yaml` 要填两台机载电脑的 IP 和各自的底座档案路径。日常入口会自动选择机号、配置 ROS、启动定位与外设、完成配对并管理返航时的控制器交接。无需预先执行 `export`、`roscore` 或分开启动 leader 和 pilot。

| 阶段 | 两机执行相同命令 |
|---|---|
| 仅检查网卡与机号，不接触设备 | `bash start_physical.sh --network` |
| 离线校验共享任务和本机底座档案 | `bash start_physical.sh --validate`，开发机可加 `--local uav1` 或 `--local uav2` |
| 只读核对本机旧进程归属 | `bash start_physical.sh --status` |
| 确认双机落地锁桨且任务停止后，仅回收本机上轮遗留进程 | `bash start_physical.sh --cleanup` |
| 无桨联检，接入设备，不进入任务 | `bash start_physical.sh --prepare` |
| 完成实机验收并在两机授权后的正式入口 | `bash start_physical.sh` |

默认场地为 `config/local/physical`，其他场地可在命令末尾传入目录。两端须同时更新并用 `bash build.sh` 重新编译 `Step` 和 `Progress` 消息。双机通过回传时间戳核对通信，不要求两台系统时钟严格一致。正常启动和 `--prepare` 会先核实并尝试回收本机上一轮遗留的底座，详见[上轮进程处理](docs/deployment.md#上轮进程处理)。

旧版场地文件缺少 `manual_takeoff` 时自动采用[首次起飞交接默认值](docs/deployment.md#首次起飞的交接范围)，`--validate` 可核对实际生效上限。启动后会初始化闭合舵机。飞手只在 `MANUAL_OUT` 确认首次起飞。允许飞控报告正常起飞过渡，两机都到达垂直首点并确认离地后才开始水平飞行。之后的 `RESTART → OFFBOARD_BACK → SYNC_BACK → ARM_BACK` 由程序完成，不再等待第二次操作。开发机使用 `bash tests/run_physical_mock.sh --auto` 可在隔离网络中验证全流程。

## 仿真首次搭建

在 ROS Noetic、Gazebo Classic 11、已构建的 PX4 Classic SITL 环境中按从下到上的顺序构建。若底座已正常构建，可以跳过第一条命令。已构建为 `full` 的底座也可直接使用。

```bash
(cd ~/uav_base_ws && bash build.sh sim)
cd ~/uav_dual_ws
bash init_local_config.sh
bash build.sh -j6
bash tests/run_offline.sh
```

本轮验证使用含机体舵机档案的底座和 `PX4-Autopilot@8e658a6e2d`。路径可通过 `UAV_BASE_WS` 和 `PX4_ROOT` 指定。需要 MAVROS、gazebo_ros、gazebo_plugins、cv_bridge、支持 ArUco 的 OpenCV、NumPy、PyYAML、允许普通用户创建 Linux 命名空间的系统、iproute2 和 util-linux。

WSLg 需要可用的 X/GLX，查看图像需要 `ros-noetic-rqt-image-view`。无桌面服务器可安装 Xvfb 后执行 `DUAL_VIRTUAL_SCREEN=1 bash start_sim.sh --headless`，虚拟屏幕会在本轮私有环境里启动。仿真使用独立的网络和 ROS Master，实机的返航授权只在现场任务内有效。联飞只同步航点与关键动作，未实现编队跟随、动力学联吊或避障。
