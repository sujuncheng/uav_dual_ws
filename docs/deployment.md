# 两台机载电脑的实机部署

完成部署、标定和无桨验收后，两台机载电脑都执行同一条命令。启动先后不限，先启动的一方会等待对机，等待时限由场地的 `startup_timeout_s` 控制。

```bash
cd ~/uav_dual_ws
bash start_physical.sh
```

默认读取 `vehicles/field`。换场地时可以执行 `bash start_physical.sh vehicles/site_b`。程序自动确定机号和本机 ROS 地址，启动定位、飞控通信、控制器、相机和舵机桥，检查两机通信，并分配本轮任务编号。1 号机同时承担协调任务。**任务会驱动投放机构，两次起飞仍须飞手分别操作。** 新建档案默认拒绝启动正式任务。

## 1. 每台电脑只构建两个工作空间

使用 Ubuntu 20.04 和 ROS Noetic。先按底座仓库的 `docs/localization.md` 安装 Livox SDK、MAVROS 及雷达依赖。双机项目还用到带 ArUco 的 OpenCV、NumPy、PyYAML、iproute2 和 rosserial 串口桥。两台电脑使用相同版本代码与固件协议，并检查相机、飞控和舵机串口的设备权限。

```bash
# 缺少运行依赖时安装
sudo apt install iproute2 util-linux ros-noetic-rosserial-python
(cd ~/uav_base_ws && bash build.sh full)
(cd ~/uav_dual_ws && bash build.sh -j4)
```

底座使用其他路径时，在构建双机项目时指定 `UAV_BASE_WS`。运行时从编译后的环境定位底座，请保留底座源码与启动脚本。识别节点、视觉校位算法、消息、模型、外设入口均随本仓库部署。实机无需启动 Gazebo 或 PX4 SITL。

## 2. 建立场地档案

在一台电脑上初始化，然后将场地档案分发到两台机载电脑。重复初始化会保留现有文件并报错。`vehicles/` 已被 Git 忽略，需要单独备份和部署。

```bash
cd ~/uav_dual_ws
bash start_physical.sh --init
```

先填 [team.yaml 模板](../src/dual_mission/config/physical.example.yaml) 对应的 `vehicles/field/team.yaml`。下面的 IP、设备号和系统 ID 仅用于说明格式。

```yaml
physical_verified: false
uav1:
  ip: 192.168.50.11
  base_vehicle: uav1/lio
  fcu_url: /dev/ttyACM0:921600
  target_system_id: 1
uav2:
  ip: 192.168.50.12
  base_vehicle: uav2/lio
  fcu_url: /dev/ttyACM0:921600
  target_system_id: 2
```

`ip` 对应机载电脑之间通信所用的网卡。系统需提前通过静态配置或 DHCP 保留地址获得这些 IP，程序只设置当前进程和子进程的 ROS 环境，不修改网卡、路由或 `.bashrc`。飞控串口名和相机设备名在不同电脑上可以相同。两台电脑上的 IP 必须不同。请逐机核实 PX4 的实际系统 ID，程序不写飞控系统 ID。

### 每架机的底座档案

已有标定档案时，将 `base_vehicle` 指向对应目录即可。支持相对场地目录的路径、绝对路径和 `~/uav_base_ws/config/vehicles/机号`。未填写该字段的旧档案默认查找 `uav1/lio`、`uav2/lio`。每台电脑只读取自己对应的雷达档案。

新建档案时可用底座工具。以下为两台 Mid360s 的示例，按实物选择 `mid360`、`mid360s` 或 `mid360l`。已有测量文件时跳过建档。

```bash
cd ~/uav_dual_ws
python3 ~/uav_base_ws/scripts/vehicle.py init vehicles/field/uav1/lio --model mid360s
python3 ~/uav_base_ws/scripts/vehicle.py init vehicles/field/uav2/lio --model mid360s
```

建档后还需完成标定。应核对 `vehicle.yaml` 的雷达型号、`lidar.json` 的雷达和主机 IP、`mapping.yaml` 的外参和时间偏移，以及 `mavros.yaml`。启动程序复制这四个文件至本轮日志下的 `lio/`，将 `team.yaml` 中的飞控串口和目标系统 ID 应用到运行副本，并调用底座校验。原标定文件保持不变。为兼容两机不同的系统 ID，启动器直接向底座 `bridge_mavros.launch` 传入 `tgt_system`。打开设备前用 `roslaunch --dump-params` 检查生效值，启动后再次核对 MAVROS 实际参数和设备数据。控制器使用下表中的独立配置。

### 两机共享的任务和测量文件

两台电脑上应保留以下文件的相同副本。配对时会对这些文件和 `team.yaml` 计算摘要，文件内容不同会阻止任务开始。独立雷达目录的内容不计入跨机摘要。

| 场地目录中的文件 | 配置内容 |
|---|---|
| `mission.yaml` | 两机各自原点、去程航点、投放口目标、最小间距、地面等待和超时。由此自动生成倒序返航。初始化示例的准备时限为 180 秒 |
| `precision.yaml` | 视觉校位、丢码、移交高度和速度阈值。保留 `drop.enabled: true` 以使用带回执的投放机构。兼容旧档案中的单机字段，航点和投放只按双机任务执行 |
| `uav1/vehicle.yaml`、`uav2/vehicle.yaml` | 实测码板尺寸、相机设备、光心偏移与下视安装角修正、投放口偏移、舵机端口、通道和角度。默认闭合 90°、打开 0°，核对所有通道的安全角 |
| `uav1/camera.yaml`、`uav2/camera.yaml` | 各机实际分辨率对应的相机标定。需另行放入本机型目录。相机、飞控与舵机使用三个独立设备 |
| `uav1/control.yaml`、`uav2/control.yaml` | 本机控制器与围栏。启用实机模式及 `/Odometry` 和 `/mavros/odometry/out` 监测，关闭仿真自启和动态修改飞控参数 |

各机以启动定位时的位置为本机 `map` 原点，初始前 X、左 Y、上 Z，位置单位为米，角度单位为度。两机初始轴向需平行同向。`origin_xy_m` 是各自原点在公共场地中的偏移，程序只做平移。投放点和起点应位于同一水平面附近，地面锁桨后需满足 `|z| ≤ 0.30 m`。去程与返程保持同一定位原点，禁止在投放点重启定位。间距检查没有考虑全部定位漂移、链路延迟及动态障碍物。

## 3. 先检查网络，再做无桨联检

两机接入同一个受控局域网，允许双向 TCPROS、XML-RPC 动态端口和 11311 端口通信。确保系统时钟同步，飞行过程中避免时钟跳变。每台机载电脑执行相同的检查命令。

```bash
cd ~/uav_dual_ws
bash start_physical.sh --network
bash start_physical.sh --validate
```

- `--network` 只需填好两机 IP。程序从已启用的网卡中查找地址，恰好匹配一台才继续。若本机同时匹配两机、均未匹配、地址重复或手工指定错误机号，程序停止。该检查不打开设备或连接 Master。
- `--validate` 离线检查共享档案并输出摘要，不验证链路、设备和雷达实测值。
- 实机入口先清除继承的 `ROS_HOSTNAME`、`ROS_IPV6` 和旧命名空间，再设置本机的 `ROS_IP` 与 `ROS_MASTER_URI`。例如 2 号机将使用 `http://192.168.50.12:11311`。两个 Master 独立，日常启动无需手工设置环境变量或预开 roscore。

下面的联检会访问真实串口和相机，先拆桨、移除载荷并固定机构。串口打开可能导致设备复位或固件自行初始化。两机都保留 `physical_verified: false`，各自运行以下命令。

```bash
bash start_physical.sh --prepare
```

程序检查底座档案和外设依赖，启动本机独立 Master 或复用与本机地址一致的空闲实机 Master，然后依次启动底座 LIO 与 MAVROS、控制器、相机、视觉和串口桥。程序检查数据新鲜度、锁桨、地面状态、围栏、定位状态和节点归属，等待对机联检。两机交换专用 `CHECK` 帧，检查来源、档案摘要、时间戳和双向回包。接收时间减发送时间的允许范围为 −50 至 200 ms。**两边均应看到“双向通信通过”**。联检不启动任务、不发布航点、不发舵机命令。通过后在确认落地锁桨的条件下关闭本次启动的进程。

另行核实外参、实际图像视场、码板全程识别、舵机机械行程、固件回执和飞手接管流程。舵机 ACK 表示协议回执，无法证明机械到位或载荷脱离。按实际固件版本检查 [PX4 解锁与上锁](https://docs.px4.io/main/en/advanced_config/prearm_arm_disarm) 和 [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard) 中的相关行为。联检通过不会自动改变任务授权。

## 4. 正式运行与返航

完成场地验收、两位飞手确认并具备飞行条件后，才将两机相同的 `team.yaml` 中 `physical_verified` 设为 `true`。不要在任务进行中修改参数。两边各运行一次 `bash start_physical.sh`，也可显式使用 `--start`。

1. 两边重复本机预检和配对。1 号机生成本轮编号，2 号机回传确认。只有正式任务能协商任务编号，诊断模式无法与正式任务配对。
2. 各自启动本机 pilot，1 号机额外启动 leader。任务先在地面向舵机发送初始化闭合命令并核实回执。确认双方都显示 `MANUAL_OUT` 后，两位飞手分别完成解锁和 OFFBOARD。双机均满足地面、已解锁、OFFBOARD 和控制器 HOVER 条件才发出首个航点。
3. 每段航点都要两机稳定到位才继续。到达各自目标点后请求降落，两机均确认落地、锁桨和投放口对位后，再按任务配置打开、等待并闭合。回执缺失时不会重发。
4. 收到本机 pilot 的 `REPLACE_CONTROLLER` 阶段后，启动器独立核对地面、锁桨、控制器身份与 `LANDED` 状态，只更换本轮启动的本机控制器，保留定位、MAVROS、相机和串口。双方确认新会话并满足 `relaunch_delay_s` 后进入 `MANUAL_BACK`。
5. 两位飞手再次确认解锁和模式。双机按原路径返回，各自识别起点码板并视觉校位。两边确认落地锁桨及 `COMPLETE` 后，本次启动的进程按顺序退出。两次放行同步的是航点，实机不自动解锁或强制上锁。

## 5. 通信、故障和记录

[跨机通信模块](../src/dual_mission/src/dual_mission/network.py) 将以下两个发布者注册到对方 Master，使用 ROS1 原生 TCPROS 通信。

| 来源 | 跨机话题 | 接收者 |
|---|---|---|
| 1 号机 `/leader` | `/dual/step` | 2 号机 pilot |
| 2 号机 `/uav2/pilot` | `/uav2/progress` | 1 号机 leader |

1 号机的 `/uav1/progress` 仅在本机使用。两机的 MAVROS、控制器、定位、图像和舵机接口保留底座本地名称。不额外同步控制服务或整个 ROS 图。参数摘要用于发现配置差异，不提供网络身份认证。

| 提示或场景 | 处理 |
|---|---|
| 本机匹配数为零或二 | 用 `ip -4 addr` 对照两台机载电脑的局域网地址，排除误填雷达 IP 或双地址冲突 |
| 缺少底座档案 | 检查本机 `base_vehicle`、四个文件、雷达型号及标定值。路径相对于场地目录 |
| 已有节点、仿真时钟、Master 地址不一致 | 确认现有任务状态，检查本机 11311 的使用者。不要混跑分步调试和自动入口 |
| 等待配对或时间戳异常 | 检查两机是否都已启动同一种模式、网络双向可达、时钟同步及两侧配置摘要 |
| 任务中断或 Ctrl+C | 飞手核实实际状态并接管。终端退出不代表已经落地。程序无法确认地面锁桨时保留仍运行的平台进程并打印 PID，核实安全后人工处理 |

本机进程日志和底座运行副本在 `logs/deploy_<机号>_<随机后缀>/`。其中 `mavros.log`、`livox.log` 和 `lio.log` 分别记录通信、雷达驱动和定位。任务记录见 1 号机的 `logs/physical_leader/<批次>_<摘要>/events.jsonl`。

### 保留的分步调试

已有独立平台时仍可使用 `--controller UAV`、`--peripherals UAV`、`--check UAV`、`--check-pair UAV`。这些入口同样按 IP 核对机号。分步任务使用 `--pilot UAV 场地目录 批次名` 和 `--leader 场地目录 批次名`，需要同一批次和完整的实机授权。分步调试的外部控制器由操作者维护，返航时也需自行更换。日常部署使用自动入口即可。

### 无硬件回归

在支持用户、挂载、进程和网络命名空间的 Linux 或 WSL2 上执行以下测试。

```bash
bash tests/run_physical_mock.sh --auto
bash tests/run_physical_mock.sh
```

两项测试都使用两套隔离网卡、两套 ROS Master 和真实底座控制器。设备数据、飞手操作、视觉偏差和舵机回执由测试程序生成。自动入口测试还覆盖旧 ROS 环境污染、错误机号、未验收拒绝、无动作联检、自动换控和正常退出。测试结果不能替代真实设备验收。
