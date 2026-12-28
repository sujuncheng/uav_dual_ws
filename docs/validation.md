# 双机飞行验收记录

使用 WSL2 Ubuntu 20.04、ROS Noetic、MAVROS 1.20.1、PX4 `8e658a6e2d`、Gazebo Classic 11.15.1 和 OpenCV 4.13.0。以下时间均来自仿真时钟。本页报告的是指定配置的仿真测量，每次运行的误差和时序会有变化。

## 一轮有窗口的往返任务

[直接回放](results/flight.html) · [逐阶段记录](results/gui_events.jsonl) · [验收值](results/gui.json) · [相机内参和来源](results/gui_field.json) · [四个 rqt 订阅关系](results/gui_topics.json)

[![两条去程航线及相机待机画面](images/route_windows.png)](images/route_windows.png)

| 事件或测量值 | 1 号机 | 2 号机 |
|---|---:|---:|
| 位置目标数量 | 去 4，回 4 | 去 4，回 4 |
| 去程第 2 点确认到位 | 24.980 s | 26.476 s |
| 放行去程第 3 点 | 26.832 s | 26.832 s |
| 目标点飞控报告上锁 | 43.192 s | 43.184 s |
| 投放口打开 | 43.772 s | 43.780 s |
| 投放口距目标的水平误差 | 7.78 cm | 7.62 cm |
| 投放口关闭 | 44.840 s | 44.848 s |
| 返程解锁请求发出 | 48.824 s | 48.824 s |
| 飞控反馈已解锁 | 49.192 s | 49.184 s |
| 返程首次采样到机体中心高于 0.15 m | 56.788 s | 56.788 s |
| 视觉有效同步帧 | 119 | 116 |
| 最终机体中心距各自板心 | 0.95 cm | 1.03 cm |
| 最终状态 | 已落地上锁 | 已落地上锁 |

第 2 点上 1 号机先到，等了 1.496 s 才等到另一架。随后共同保持 0.356 s，满足配置的 0.35 s。全程最小水平间距 2.770 m，高于设置的 1.50 m。

协调节点在 43.820 s 收齐打开回执，配置等待 5.0 s。双方在 48.376 s 和 48.380 s 分别确认预约时刻 48.820 s，协调节点在 48.656 s 放行，两机实际发出请求的间隔为 0 ms。两机飞控确认时间相差 8 ms。这里的同步指同一执行时刻和反馈检查，ROS 服务和两套飞控仍各自运行。飞控确认时间与实际离地时间要分别核对。轨迹约每 40 ms 采一次，落在同一采样点只说明该分辨率下未测出差异。

## 视觉和地面投放

| 1 号机首次锁定前的有效帧 | 2 号机首次锁定前的有效帧 |
|---|---|
| [![1 号机识别](images/uav1_acquired_debug.png)](images/uav1_acquired_debug.png) | [![2 号机识别](images/uav2_acquired_debug.png)](images/uav2_acquired_debug.png) |

两个起点各放一份本仓库的 [aruco.png](../src/precision_vision/data/aruco.png)，外码为 524，内码为 1 至 5。外层黑框边长 0.70 m、小码 0.07 m、中心距 0.20 m。起点板心相对出生点分别偏移 `[0.16, -0.10]` 和 `[-0.10, 0.12]`，朝向分别为 20° 和 −15°。这些偏移只给布景和验收使用。下视相机和 CameraInfo 由 Gazebo 发布，视觉节点用图像算出板心，pilot 按拍摄时的位姿与相机外参计算校位量。识别帧、原图、内参和标注图严格匹配时间戳，验收时还会重新识别捕获阶段和低空的两组原图。

目标点按各机投放口的安装位置和航向补偿，依赖固定局部定位落地。模拟舵机只有关闭、打开、关闭三次命令，检查通道、角度、唯一命令 ID 和回执。上表的投放误差是落地打开时投放口与目标的水平距离，未引入载荷模型。与起点视觉落地误差的测量对象不同。

## 启动信号和实机接口回归

以下结果来自 2026-12-25 在 WSL2 的复测。原有的轨迹、截图和 `docs/results` 归档仍对应最初的仿真基线。

| 方案 | 验证内容 | 实测结果 |
|---|---|---|
| 配置手动启动 | `sim_auto_start: false`，暂停后尝试触发，恢复后等待 77 s，超过 75 s 的准备超时 | 暂停触发被拒。两机仍连接、锁桨，ROS 图中没有 pilot、leader、控制器和回执模拟器。一次信号完成往返，重复请求被拒。最小间距 2.772 m，回程板心误差 1.8 / 14.7 mm |
| 手动图形启动 | `--gui --view both --wait-start --keep-open` | 等待时四个 rqt 窗口已启动，触发后整轮通过，结束后保留场景且拒绝再次启动。该轮回程板心误差 31.2 / 27.8 mm |
| 自动启动 | 默认航线与四类故障，附加 `gui` 回归 | 无窗口和四路 rqt 均通过。通信中断、无 ACK、缺少同步确认和缺少 2 号机码板均按预期中止 |
| Ctrl+C | 等待信号、去程以及只检查场景 | 三种情形都完成清理并释放锁，脚本返回 130 |
| 分步实机接口模拟 | 两个仅经虚拟网线互连的 ROS Master，真实底座控制器，模拟 FCU、里程计、相机接口、视觉偏差和舵机 | 未验收时拒飞，本机预检与双向检查通过。两次人工就绪、独立控制器更换、单次投放、回程视觉控制和终态均通过，任务结束未关闭独立控制器 |
| 一键实机入口模拟 | 两机使用相同命令，预先注入错误的 ROS 地址和命名空间，先后顺序交换 | 自动匹配机号，拒绝错误机号和未验收任务。联检结束未产生舵机写入。正式流程自动协商同一批次、各更换一次控制器，完成双段飞行与一次地面投放，退出时释放本轮 Master |
| 底座 launch 参数 | 用 ROS 自带的 `--dump-params` 展开两套 MAVROS 参数、三种 Livox 驱动与定位配置 | 显式传入的目标系统 ID 生效，驱动与定位均读取各自的运行副本。此检查不打开设备 |
| 工作空间独立性 | 在临时挂载环境屏蔽其他业务工作空间，由源文件重新编译、安装 | 仅叠加底座和 Noetic，四个包均在双机仓库解析。开发与安装环境均能从原图识别出 1 到 5 号小码 |

`tests/run_physical_mock.sh` 需要 Linux 用户、进程、网络和挂载命名空间以及 veth 支持。测试中没有解锁和切换模式服务，模拟飞手只改变测试数据。联调检查的是接口与时序，实际图像识别由独立的双 PX4 Gazebo 测试覆盖。现场按[实机部署说明](deployment.md)重新验收。

## 运行测试

```bash
cd ~/uav_dual_ws
bash build.sh -j6
bash tests/run_offline.sh
bash tests/run_sitl.sh
bash tests/run_sitl.sh gui
# 手动启动、暂停、长等待和重复信号
source devel/setup.bash
python3 tests/check_start.py
python3 tests/check_shutdown.py
# 双机实机接口模拟，无串口和真实飞控
bash tests/run_physical_mock.sh --auto
bash tests/run_physical_mock.sh
bash start_sim.sh --headless --mission docs/results/variant.yaml
```

本机的 77 项离线测试全部通过，覆盖航线、几何、参数、遮挡、协同状态、时钟、地面联锁、网络机号、底座启动参数和异常退出保护。没有 PX4 模型目录时会跳过两个模型测试。完整仿真套件逐项创建新环境。单独验证某项时可以执行 `bash tests/run_sitl.sh no_sync` 等。图形回归使用隔离的 Xvfb 及 `xwininfo`、PyQt5 和四个 rqt 图像窗口，需安装 `xvfb`、`x11-utils`、`python3-pyqt5` 与 `ros-noetic-rqt-image-view`。常规 `--gui` 可直接使用 WSLg。

| 工况 | 注入方式 | 测试通过条件 |
|---|---|---|
| `normal` | 正常双机往返 | 各自按序出发与倒序返回，落地后投放一次，解锁、视觉和终态均符合验收条件 |
| `gui` | 打开 Gazebo 和四路 rqt | 通过正常任务验收，额外检查所有窗口及订阅者，并保存去程和视觉降落截图 |
| `link_loss` | 2 号机在 `OUT_2` 停止进度上报 | 两机都只收到两条位置目标，进入 `PAUSED`，只有初始化闭合命令 |
| `no_ack` | 丢弃 2 号机打开回执 | 两机保持 `LANDED`，无重发、无再次解锁 |
| `no_sync` | 2 号机不回报返程解锁时刻 | 停在 `SYNC_BACK`，两机都只发送过首次解锁请求，保持已锁桨 |
| `no_pad` | 从场景中移除 2 号机的着陆板 | 只有 1 号机能看清板心，两机均停在 `ACQUIRE`，无视觉速度指令和二次落地 |

[退出回归](../tests/check_shutdown.py) 使用独立虚拟显示，在去程第 2 点中断一轮飞行，紧接着启动只检查场景的仿真并再次退出。本次两轮按 Ctrl+C 后分别用时 3.32 s 和 1.32 s。脚本检查启动锁是否释放、清理是否结束以及 Gazebo 是否报告异常退出。返回码 130 表示主动中断。更新启动脚本后又复测了一轮[正常图形任务](results/gui_repeat.json)和通信中断，两项均通过。该轮返航解锁请求相差 8 ms，实测离地相差 44 ms，两机分别落在距板心 1.01 cm 和 0.94 cm 处。

[无窗口正常任务](results/headless.json)与[四项故障结果](results/faults.json)均已逐机复核。无窗口任务中返程解锁请求相差 8 ms，落地距板心分别为 0.89 cm 和 1.54 cm。空中异常的记录中会同时看到 `PAUSED` 与 `last_armed=true`，表示当时在空中保持位置，随后结束仿真。目标点上锁后的两项异常都保持 `last_armed=false`。

[正常验收](../tests/check_sitl.py) 独立核对实际 ROS 话题、控制器状态、目标回执、两次着陆上锁、执行时刻、舵机动作、图像和 Gazebo 轨迹。检查两机解锁请求间隔小于 100 ms、实测离地间隔小于 400 ms、起点最终水平误差小于 8 cm。[故障验收](../tests/check_fault.py) 会检查具体错误、两机收到的命令和最后状态。任意启动错误或进程崩溃都会导致测试失败。

[第二套配置](results/variant.yaml) 将去程缩短到三点，目标航向改为 18° 和 −26°，2 号机改用通道 2、95° 闭合、12° 打开，改变镜头位置和投放口偏移。共同停留 0.48 s，锁桨后等待 0.8 s，投放保持 1.6 s，再次解锁最短等待 7.5 s。WSLg 无窗口复测中，从双方投放回执到两次返程解锁请求分别为 7.508 s 和 7.504 s，实测离地相差 48 ms，最终距板心均约 0.83 cm。[查看这组结果](results/variant.json)。

## 调试与复核

每轮日志在 `logs/dual_日期_时间_随机串/`。用下列命令可以重新检查一轮正常飞行，替换为对应的日志目录名。

```bash
cd ~/uav_dual_ws
source devel/setup.bash
run=logs/dual_20261221_183657_fNdW
python3 tests/check_sitl.py "$run"
python3 scripts/replay.py "$run"
```

| 文件 | 可检查的内容 |
|---|---|
| `mission.yaml`、`simulation.yaml`、`uav1.yaml`、`uav2.yaml`、`dual.world`、`models/` | 本轮参数及实际仿真场地和机体。运行时生成，原始 PX4 模型保持不变 |
| `platform.log`、`pilots.log`、`uav*_out.log`、`uav*_back.log` | 飞控、MAVROS、Gazebo、pilot 和两段控制器的启动退出及报错 |
| `mission.log`、`events.jsonl` | 阶段、到达、撤回、双方确认的解锁时刻、中止原因 |
| `observed.jsonl`、`trajectory.csv` | 独立记录的飞控、相机、舵机及两机的场地轨迹，仿真真值只用于记录和评估 |
| `uav*_acquired_*.png`、`uav*_low_*.png` | 首个有效帧和低空帧的原图、识别图。出现无效帧时额外保存首张无效原图 |
| `result.json`、`replay.html` | 正常飞行通过验收后生成的结果和单文件回放 |
| `fault_result.json` | 故障回归通过后生成的终止阶段、每机指令计数及飞控状态 |

私有场景仅有回环网卡。两套系统的 PX4 实例号为 0 和 1，MAVLink 系统号为 1 和 2，Gazebo TCP 端口为 4560 和 4561，MAVROS 本地 UDP 端口为 14540 和 14541。多实例设计可参照 [PX4 多机仿真](https://docs.px4.io/main/en/sim_gazebo_classic/multi_vehicle_simulation)。本轮使用 Gazebo 锁步仿真的时间戳，MAVROS 1.20.1 采用 `PASSTHROUGH`，对应的实现见 [MAVROS 时间戳转换](https://github.com/mavlink/mavros/blob/1.20.1/mavros/src/lib/uas_timesync.cpp)。这项设置只针对这套仿真环境。可在启动时设置 `DUAL_KEEP_ULOG=1` 保留每台 PX4 的 ULog。

## 验收边界

- 假定平坦地面、两个定位坐标轴已对齐且起点间距已知。检查同序号两条直线航段的最小水平间距，未建立实时障碍物地图或动态避碰轨迹。两块板图案相同，依赖各自的局部搜索范围隔离。
- 相机安装检查涵盖视场、垂直光轴和移交高度时指向板心的光路。镜头向内移动 2 cm 的一次试验出现机身遮挡，现会在启动前拒绝该安装位置。两条光路检查不能覆盖全部边缘遮挡。
- 解锁时刻确认减少单边放行的机会，无法让两台独立飞控在任意通信故障下原子执行。未收到双方解锁与控制器就绪反馈时不会发出下一组位置目标。目标点锁桨由飞控落地流程完成，参见 [PX4 解锁和上锁](https://docs.px4.io/main/en/advanced_config/prearm_arm_disarm)。
- 已验证双机 SITL 和两个私有网络中的实机接口模拟。两台独立机载计算机的无线网络、时钟漂移、定位外参、实际落地与载荷机构尚未验证。
