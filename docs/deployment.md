# 两台机载电脑的实机部署

完成部署、标定和无桨验收后，两台机载电脑都执行同一条命令。启动先后不限，先启动的一方会等待对机，等待时限由场地的 `startup_timeout_s` 控制。

```bash
cd ~/uav_dual_ws
bash start_physical.sh
```

默认读取 `config/local/physical`。换场地时可以执行 `bash start_physical.sh config/local/site_b`。程序自动确定机号和本机 ROS 地址，启动定位、飞控通信、控制器、相机和舵机桥，检查两机通信，并分配本轮任务编号。1 号机同时承担协调任务。**首次起飞由飞手确认。默认投放闭合后自动解锁返航，单程模式会在目标点结束。** 请全程保持投放区无人，锁桨投放期间也不要靠近。新建档案默认拒绝启动正式任务。升级不改动本地 YAML，两台机载电脑须同时更新并重新验收。旧版手动返航节点与新版无法配对。

## 1. 每台电脑只构建两个工作空间

使用 Ubuntu 20.04 和 ROS Noetic。先按底座仓库的 `docs/localization.md` 安装 Livox SDK、MAVROS 及雷达依赖。双机项目还用到带 ArUco 的 OpenCV、NumPy、PyYAML、psutil、iproute2 和 rosserial 串口桥。两台电脑使用相同版本代码与固件协议，并检查相机、飞控和舵机串口的设备权限。

```bash
# 缺少运行依赖时安装
sudo apt install python3-yaml python3-psutil iproute2 util-linux ros-noetic-rosserial-python
# 以下用于新机。旧版有 7 个场地文件时，请先按第 2 节迁移
(cd ~/uav_dual_ws && bash init_local_config.sh && bash init_local_config.sh --show)
(cd ~/uav_base_ws && bash build.sh full)  # 含 cmd_pose_ref 和 cmd_touchdown 的版本
(cd ~/uav_dual_ws && bash build.sh -j4)
```

若底座不在 `~/uav_base_ws`，在初始化和构建双机项目前设置 `UAV_BASE_WS`，例如 `export UAV_BASE_WS=/opt/uav_base_ws`。该变量用于查找控制器模板和编译依赖。各机的实测标定路径仍由 `team.yaml` 中的 `base_vehicle` 决定。运行时从编译后的环境定位底座，请保留底座源码与启动脚本。识别节点、视觉校位算法、消息、模型、外设入口均随本仓库部署。实机无需启动 Gazebo 或 PX4 SITL。

**本版需要同时更新底座和双机工作空间。** 两架飞机都先构建底座，再构建双机工作空间。联检会核对本机控制器是否订阅 `/uav_ctrl/cmd_touchdown`，旧版控制器不能执行此次末段缓降。双机协议版本已更新，相同场地的 `profile` 会变化，升级后两机应一致。已有场地和设备档案可以沿用，无需重新初始化。

### 从上一版更新

确认双机已落地锁桨、任务已停止，先保存本轮日志。使用单独的终端在两台机载电脑各执行一次。

```bash
(cd ~/uav_base_ws && git pull --ff-only && bash build.sh full) &&
(cd ~/uav_dual_ws && git pull --ff-only &&
  (python3 -c 'import psutil' || sudo apt install python3-psutil) &&
  bash build.sh -j4)
```

若旧进程占用编译锁，先按[上轮进程处理](#上轮进程处理)核对。仍有上一版 `devel/setup.bash` 时，更新源码后即可用 `--status` 和 `--cleanup` 处理遗留底座，再重新编译。请勿删除锁文件。更新完成后，在新终端进行第 3 节的无桨联检。

## 2. 建立场地档案

每台电脑运行 `bash init_local_config.sh` 后，在一处维护 `config/local/physical/` 的 5 份文件，调好后同步给两台机载电脑。`config/local/`、`config/backups/` 与旧的 `vehicles/` 均被 Git 忽略，换机时请单独备份。每台只需自己的底座机体档案。

### 从旧版迁移

旧版本在 `team.yaml` 写有 `physical_verified`、串口或系统 ID，在 `uavN/vehicle.yaml` 写有 `servo`，另有两份 `uavN/control.yaml`。先停止任务，在保留完整旧场地的机器上执行一次。

```bash
cd ~/uav_dual_ws
bash init_local_config.sh --migrate
bash init_local_config.sh
bash init_local_config.sh --show
```

1. 迁移工具将 7 份原文件备份到 `config/backups/<场地>-<随机后缀>/`，分别提取旧的 `uavN/servo.yaml`，保留场地的 IP、机体路径、航线、码板和视觉参数。迁移后的 `mission.yaml` 设置为 `physical_verified: false`。对其他场地可用 `--migrate 目录`。
2. 在**对应的机体**上逐项比较备份与底座，核实旧 `team.yaml` 的串口和系统 ID、旧 `control.yaml` 以及提取出的舵机参数。迁移工具不会覆盖底座。原文件中未测量的空值仍需实测，旧机体缺少 `servo/` 时见下节。
3. 用新场地的 5 份文件替换两机的旧场地。先保留各机的必要备份，避免只合并文件导致旧 `uavN/control.yaml` 残留。可在另一台也先执行 `--migrate`，再同步 5 份文件。若旧场地有链接、缺失或混用格式，工具会拒绝转换，请在独立的新场地中逐项核对后再切换。
4. 迁移后分别离线检查、重新进行无桨联检和验收。正式任务只认 `mission.yaml` 中的授权。

### 初始化与路径选择

- **查看与补齐**　`bash init_local_config.sh --show` 只列出路径。重复初始化只补缺失文件。已验收档案缺少文件时，先核查并将 `mission.yaml` 中的 `physical_verified` 恢复为 `false`，再补齐并重新验收。
- **旧工作空间**　没有 `config/local/physical` 时兼容 `vehicles/field`。完成格式迁移后，初始化会把普通旧目录移入 `config/local/physical`，旧路径保留 WSL 兼容链接。含符号链接的目录、挂载点或引用外部相对路径的场地会保留在原位置，按 `--show` 输出维护。
- **其他场地**　编译后执行 `bash start_physical.sh --init config/local/site_b` 可创建独立的新档案，此命令拒绝覆盖已有目录。用 `bash start_physical.sh --validate config/local/site_b` 检查。指定目录时整套使用该目录，不从默认场地或仿真配置拼接缺少的文件。

先填 [team.yaml 模板](../src/dual_mission/config/physical.example.yaml) 对应的 `config/local/physical/team.yaml`。下面的 IP 和机体目录仅为示例。

```yaml
uav1:
  ip: 192.168.50.11
  base_vehicle: ~/uav_base_ws/config/vehicles/uav1
uav2:
  ip: 192.168.50.12
  base_vehicle: ~/uav_base_ws/config/vehicles/uav2
```

`ip` 对应机载电脑之间通信所用的网卡。系统需提前通过静态配置或 DHCP 保留地址获得这些 IP，程序只设置当前进程和子进程的 ROS 环境，不修改网卡、路由或 `.bashrc`。飞控串口名和相机设备名在不同电脑上可以相同。两台电脑上的 IP 必须不同。请逐机核实 PX4 的实际系统 ID，程序不写飞控系统 ID。

### 每架机的底座档案

已有标定档案时，将 `base_vehicle` 指向对应目录即可。支持相对场地目录的路径、绝对路径和 `~/uav_base_ws/config/vehicles/机号`。原先未写路径的旧版档案会在迁移时补入 `uav1/lio` 或 `uav2/lio`。新格式要求两个机号都填写路径，每台电脑只读取自己的硬件。目录名与机号没有强制对应关系。例如实际档案名为 `uav_l`，就将对应机号的 `base_vehicle` 指向 `~/uav_base_ws/config/vehicles/uav_l`。

新建档案时可用底座工具。以下为两台 Mid360s 的示例，按实物选择 `mid360`、`mid360s` 或 `mid360l`。已有测量文件时跳过建档。

```bash
cd ~/uav_base_ws
# 1 号机示例。2 号机将路径中的 uav1 换为本机档案名
python3 scripts/vehicle.py init config/vehicles/uav1 --model mid360s
```

以下路径均相对于 `base_vehicle`。每个参数只在对应机体设置一次。下表中 `vehicle.yaml` 属于底座，同名的 dual 文件仅描述场地码板。

| 底座文件 | 生效参数 |
|---|---|
| `vehicle.yaml` | 雷达型号、飞控串口 `fcu_url`、标定日期 |
| `mavros.yaml` | `target_system_id` 对应本机实际 PX4 系统 ID。旧档案未指定时沿用底座默认值 1，逐机核实。不要根据 `uav1`、`uav2` 猜测 ID |
| `lidar.json`、`mapping.yaml` | 雷达和主机地址、外参、时间偏移 |
| `control.yaml` | 本机控制与围栏。双机任务要求存在该文件，启用实机和外部定位监测，关闭仿真自启与飞控参数写入 |
| `camera/` | 采集设备、内参和安装位姿 |
| `servo/servo.yaml` | 串口、波特率、投放通道、投放口偏移、闭合角、投放角、其他通道角度与回执超时 |

启动器原样复制底座的 `vehicle.yaml`、`lidar.json`、`mapping.yaml`、`mavros.yaml` 到本轮日志的 `lio/` 并调用底座校验。通信通过 `uav_bringup/communication.launch` 启动，显式传入底座解析的 `fcu_url` 和 `tgt_system`。接入前用 `roslaunch --dump-params` 检查，接入后再次核对 MAVROS 实际参数。

### 舵机配置

**不投放时**，将两台机载电脑 `config/local/physical/precision.yaml` 中已有的 `drop.enabled` 改为 `false`。启动日志会显示 `drop.enabled=false` 和 `servo=off`。可跳过本节其余舵机配置。启用投放时保持 `true`。

```yaml
drop:
  enabled: false
```

关闭投放时，程序不读取舵机硬件档案、不打开舵机串口，也不等待舵机回执。`INIT_CLOSED`、`RELEASE`、`CLOSE` 均跳过。机体直接对准识别的板心或配置的目标点，`ground_xy_m` 检查机体位置。飞控串口、定位、双机通信和地面锁桨确认照常工作。

- `return_after_delivery: false` 时，双机确认目标点落地锁桨后从 `LAND_TARGET` 进入 `COMPLETE`。
- `return_after_delivery: true` 时，双机确认目标点落地锁桨后进入 `RESTART`，`relaunch_delay_s` 从双机确认锁桨开始计时。满足等待时间并通过换控检查后自动解锁返航。`post_disarm_delay_s` 和 `open_s` 仅用于投放。

```bash
cd ~/uav_base_ws
# 仅旧机体缺少 servo/ 时执行
python3 scripts/vehicle.py init-servo config/vehicles/uav1
# 编辑该机体的 servo/servo.yaml，再做离线检查
python3 scripts/vehicle.py servo config/vehicles/uav1
```

`position_flu_m` 是飞控原点到投放口的实测偏移，前 X、左 Y、上 Z，单位米。`channel` 从 0 起，`idle_deg` 的长度匹配 3 路或 6 路固件。`closed_deg` 默认 90°，`open_deg` 默认 0°。核对机构行程和所有通道的角度。飞控、相机与舵机必须各用独立设备。任务入口自动启动底座串口桥，单独调试的 `start_servo.sh` 须事先退出。

### 相机配置

仅启用视觉降落或单独测试识别时需要相机配置。关闭任务视觉可跳到[两机共享的任务和测量文件](#两机共享的任务和测量文件)。

先在各自的 `uav_base_ws` 中核对本机设备。以 1 号机为例，使用已建的机体目录。标定前关闭已有的相机节点。

```bash
cd ~/uav_base_ws
# 只有旧机体尚无 camera/ 时才执行下面这行
python3 scripts/vehicle.py init-camera config/vehicles/uav1
# 先按实物填写 camera/camera.yaml，缺少对应内参时再标定
bash start_camera.sh --vehicle config/vehicles/uav1 --calibrate
```

| 机体目录下的文件 | 实机需要的内容 |
|---|---|
| `camera/camera.yaml` | 设备索引或稳定的 `/dev/...` 路径、分辨率、采集与发布频率、曝光、原图和内参话题、光学帧名。与舵机、飞控分开使用设备 |
| `camera/intrinsics.yaml` | 与实际采集模式一致的标定结果。识别节点用原图、K 和 D，并逐帧检查分辨率、畸变模型及系数。支持 `plumb_bob` 与 `rational_polynomial` |
| `camera/extrinsics.yaml` | 实测 `mount_xyz_q: [x, y, z, qx, qy, qz, qw]`，单位为米，单位四元数表示 `camera_link` 在 `base_link` 下的姿态。两个安装帧都采用前、左、上。需单独测量安装位置和方向 |

底座默认用 `calibration_file: auto` 和 `extrinsics_file: auto` 解析相邻文件，也支持按 `camera.yaml` 所在目录解析的相对路径和绝对路径。程序调用底座的 `uav_cam.configuration`，按与底座静态 TF 相同的顺序组合 `base_link ← camera_link ← 光学帧`。光学系为右、下、前。设置 `publish_tf: false` 时仍需提供实测安装外参，计算使用同一档案的固定变换。缺少内参、安装四元数无效、镜头未朝下或分辨率不匹配时，预检将拒绝启动。不要用零四元数、仿真内参或原来的角度修正值代替实测安装参数。

更早版本若还有独立 `camera` 段，先按本节迁好底座标定，在新场地核对数据。对照[降落参数模板](../src/precision_bringup/config/precision.yaml)更新现场 `precision.yaml`。缺失的采样窗口、跨度、位置配对容差和离群阈值会补默认值，原 `min_frames` 仍生效，旧 `loss_timeout_s` 已停用。两台机载电脑部署相同的场地文件。

入口将机体目录传给 `uav_cam/camera.launch` 的 `vehicle` 参数，每台电脑只启动一个采集节点。即使打开 `publish_rectified`，识别也只使用 `image_topic` 原图与 `info_topic`。调试单机时可单独执行底座的 `start_camera.sh --vehicle ...`，正式使用双机入口前先关闭它。相机时间戳取自底座 OpenCV 读帧返回时的 ROS 时间，不能反映硬件曝光与传输延迟。现场需检查时间同步、采集缓冲和悬停时的定位波动。

### 单机视觉测试

在机载电脑上进入 `~/uav_dual_ws`。日常使用 `bash start_vision.sh --view`，只启动底座相机、持续识别和可选的 rqt_image_view 窗口。无需对机在线或事先启动 base 的飞行程序，`physical_verified` 可以保持 `false`。不要与正在运行的双机任务混用。

```bash
cd ~/uav_dual_ws
# 台架上可直接选机号，省略 --local 时按本机 IP 匹配
bash start_vision.sh --local uav1 --check
bash start_vision.sh --local uav1 --view
```

- **按机号测试**　默认从 `config/local/physical/team.yaml` 找到 `base_vehicle`，读取该机 `camera/camera.yaml`、内参和场地 `uav1/vehicle.yaml` 或 `uav2/vehicle.yaml` 中的码板尺寸。`--local` 无需配置两机 IP。换场地可在命令末尾追加目录。`--base-vehicle PATH` 临时覆盖机体路径，相对路径从当前终端目录解析。
- **已经启动相机**　使用 `bash start_vision.sh --local uav1 --vision-only --view`。在同一本机 ROS Master 上，原图和 `CameraInfo` 各需要一个发布者，话题、帧名和内参需与所选档案一致，两条消息的时间戳需相同。退出识别后保留原相机。
- **尚未标定**　使用 `bash start_vision.sh --base-vehicle ~/uav_base_ws/config/vehicles/uav_l --pixel-only --view`，将示例机体名替换为自己的目录。此组合只需该机 `camera/camera.yaml`。以[仓库样图](../src/precision_vision/data/aruco.png)的相对布局估算板心，忽略尺寸和内参，`metric_valid=false`，米制坐标为 `NaN`。此时 `/precision/camera_ready` 也保持 `false`，它表示已校验内参。缺少标定时默认模式会报错，只有显式选择 `--pixel-only` 才进入像素模式。
- **无图形环境**　省略 `--view`。终端每秒报告一次识别状态。需要预览时使用带桌面或 X11 转发的终端，并安装 `ros-noetic-rqt-image-view`。
- **退出**　按 `Ctrl+C`。测试结束后再运行 `bash start_physical.sh`。双机任务启用视觉时，在投放点和返航起点接管悬停后分别开启识别。

预览中的青色十字为参考中心，橙色圆圈为码板中心，绿色轮廓为实际识别出的码。`/precision/target` 的 `du` 向右为正，`dv` 向下为正。米制模式以标定主点为参考，像素模式以图像几何中心为参考。`metric_valid=true` 时，`center_camera` 表示从相机光心指向板心的向量，X 向右、Y 向下、Z 沿镜头朝前，单位为米。使用标定相机时，单个侧码会显示 `single_satellite`，只能估算板心像素，`metric_valid=false`。单机测试不依赖机体安装外参，不会输出 `map` 落点或控制指令。正式任务仍严格检查安装外参。

下图使用仓库样图生成的测试视频，显示相机主点、板心和五个识别框。底部读数来自测试视频的内参和预设几何关系，实机需要自己的标定数据。

![单机 ArUco 实时识别，五个小码、水平和垂直偏差、相机坐标](images/vision_test.png)

### 离线单张图片

若已保存本机同分辨率的原始图像，可在不连接飞控的情况下离线检查识别与米制偏差。将下列路径替换成本机实际路径。

```bash
cd ~/uav_dual_ws
source devel/setup.bash
python3 src/precision_vision/scripts/detect_image.py /path/to/raw.png \
  --vehicle config/local/physical/uav1/vehicle.yaml \
  --base-vehicle ~/uav_base_ws/config/vehicles/uav1
```

输出中的 `camera_m` 是光学系板心向量。静态图片不包含飞控位姿，无法单独解算本机 `map` 落点。

### 两机共享的任务和测量文件

两台电脑同步 `team.yaml`、`mission.yaml` 和 `precision.yaml`。开启视觉时还需同步两份码板配置。两机交换所用文件的摘要。底座硬件各自维护，启动器单独检查本机飞控、雷达、相机、舵机及控制器档案是否发生变化。参数变化时需重新核查并启动。

| 场地目录中的文件 | 配置内容 |
|---|---|
| `team.yaml` | 每架机各有 `ip`、`base_vehicle` 两个字段 |
| `mission.yaml` | `physical_verified`、`vision_enabled`、`return_after_delivery`、`manual_takeoff`、`waypoint_arrival`、两机各自原点、去程航点、投放口目标、最小间距、地面等待和超时。由此自动生成倒序返航。初始化示例的准备时限为 180 秒 |
| `precision.yaml` | 等高粗调速度、进入精定位的距离、悬停采样帧数与时间窗、飞控位姿配对容差、离群判据、校位和移交高度、速度阈值。`drop.enabled` 控制是否使用带回执的投放机构。设为 `false` 即可无舵机运行。兼容旧档案中的单机字段，航点和投放只按双机任务执行 |
| `uav1/vehicle.yaml`、`uav2/vehicle.yaml` | 各机投放点与起点共用的 `board` 实测尺寸与识别阈值 |

各机以启动定位时的位置为本机 `map` 原点，初始前 X、左 Y、上 Z，位置单位为米，角度单位为度。两机初始轴向需平行同向。`origin_xy_m` 是各自原点在公共场地中的偏移，程序只做平移。起点和投放平台各自应水平，允许两处高度不同。去程与返程保持同一定位原点，禁止在投放点重启定位。间距检查没有考虑全部定位漂移、链路延迟及动态障碍物。

### 首次起飞的交接范围

新建实机档案时，`mission.yaml` 顶层包含以下设置。已有场地可以沿用原文件，缺项自动采用下列默认值。`bash init_local_config.sh` 会保留现有文件。两机更新到相同版本后，在各自机载电脑运行 `bash start_physical.sh --validate`，核对 `profile` 和 `MANUAL_OUT` 的实际生效值。需要调整时，两边使用相同的场地文件。

```yaml
manual_takeoff:
  max_xy_m: 0.25         # 水平距本机原点的上限，允许 0.05 至 0.40 m
  max_z_m: 0.50          # map Z 上限，允许 0.10 至 0.60 m，下限固定为 -0.30 m
  max_speed_mps: 0.50    # 三轴合速度上限，允许 0.05 至 0.60 m/s
```

这些值只限制 `MANUAL_OUT` 期间的实测状态，不会改变飞行速度、目标高度、投放半径、双机间距或解锁前的地面检查。首个航点仍须在本机原点正上方。

### 是否启用视觉识别

在两台机载电脑的 `config/local/physical/mission.yaml` **顶层**写入相同的布尔值，与 `return_after_delivery` 同级。仿真使用 `config/local/mission.yaml`。旧档案没有此项时默认开启。更新代码不会改写本地档案。

```yaml
vision_enabled: false
```

- `true` 时保留码板粗调、多帧精定位和投放口偏移补偿。识别失败时不自动改用坐标降落。
- `false` 时实机不启动相机和识别节点，不等待视觉就绪，无需相机标定或两份 `board` 配置。舵机照常运行。单独执行 `bash start_vision.sh` 仍会使用相机测试识别。
- 关闭视觉时，日志仍使用 `ACQUIRE_TARGET`、`ACQUIRE` 和 `VISUAL_LAND` 作为双机同步阶段名。可根据 `Configured pad` 确认配置落点。以下坐标直接用作 `map` 中的落点。机体参考点对准 XY，不再补偿投放口。请按实际机构偏移核对投放位置。两次降落都沿用双机同步、校位缓降、OFFBOARD 末段、落地和锁桨确认。定位偏差会直接影响落点。

| 位置 | 本机 XY | `precision.yaml` 板面 Z | 航向 |
|---|---|---|---|
| 投放点 | `target` 前两个值 | `landing.target_pad_z_m` | `target[3]` |
| 返航起点 | `(0, 0)` | `landing.pad_z_m` | 第一个航点的航向 |

`origin_xy_m` 仅用于两机的场地坐标换算。`target[2]` 仍是巡航高度。程序缓降到板面 Z 加 `handoff_height_m` 后进入底座的 OFFBOARD 末段。两机均运行 `bash start_physical.sh --validate` 可离线核对 `vision_enabled`、两处高度和 `profile`。

### 投放后是否返航

在两台机载电脑的 `config/local/physical/mission.yaml` 顶层填写同一设置，与 `hold_s` 同级。启动时核对 `return_after_delivery` 和 `profile`。仿真使用 `config/local/mission.yaml` 中的同名参数。

```yaml
return_after_delivery: false   # 单程，在目标点投放闭合后结束
```

- `false` 时，两机仍须完成目标点降落、锁桨。启用投放时还需投放和闭合。收到两机闭合确认后，协调节点从 `CLOSE` 进入 `COMPLETE`，不等 `relaunch_delay_s`，不换控制器，不再次解锁。再次执行新任务前需按场地档案恢复起飞位置和定位原点。
- `true` 或未填写时，保留自动解锁和原路返航。请使用不加引号的布尔值。

### 航点到达条件

两台机载电脑都需更新并编译。实机读取 `config/local/physical/mission.yaml` 顶层的 `waypoint_arrival`，与 `hold_s` 同级。旧档案缺项时自动使用以下实机默认值，更新代码不会覆盖本地参数。只想调中途点时，改 `transit` 和 `transit_hold` 即可。两机使用相同的场地文件，分别运行 `bash start_physical.sh --validate` 核对 `profile` 和生效值。

```yaml
waypoint_arrival:
  takeoff:      {distance_m: 0.09, speed_mps: 0.10}  # 去、返程各自的垂直起飞首点
  transit:      {distance_m: 0.15, speed_mps: 0.12}  # 中途首次到位
  transit_hold: {distance_m: 0.20, speed_mps: 0.15}  # 中途已到位，等待对机
  approach:     {distance_m: 0.09, speed_mps: 0.10}  # 投放点或起点进入视觉前的末点
```

以每程四个点为例，`OUT_1` 和 `BACK_4` 使用 `takeoff`，`OUT_4` 和 `BACK_1` 使用 `approach`，其余都是中途点。距离是 XYZ 三维误差，速度是三轴合速度，各允许 0.01 至 0.50，单位分别为 m 和 m/s。两项都要达标。

`transit_hold` 两项均须大于或等于 `transit` 对应值。省略某项时，程序取该项等待默认值和首次到位上限中的较大值。任一项超出等待范围、底座撤回到达确认或切换航点，都会清除中途到位状态。

排查超时时先看两台机的 `[waypoint]` 日志。

- `base_stable=False` 表示底座尚未确认本次目标稳定，或已撤回确认。检查各机 Base 档案 `control.yaml` 的 `threshold_distance`、`settle_speed`、`yaw_threshold_deg` 和 `hold_time`。即使 Dual 等待时允许 0.15 m/s，底座配置为 0.12 m/s 时仍需满足底座条件。
- `base_stable=True` 时，`distance` 和 `speed` 分别打印实测值和当前阶段上限。两机必须同时保持就绪满 `hold_s` 才能前进。中途点参数不影响视觉采样、校位、降落或投放判定。

### OFFBOARD 末段降落

目标点和起点共用此流程，视觉和投放开关均不改变触地判定。日志里的 `HANDOFF` 表示在同一个底座内从 `POSE_REF` 转到 `TOUCHDOWN`。正常降落不再请求 AUTO.LAND。飞控仍保持 OFFBOARD，底座保持已校正的水平位置，发送零偏航角速度和受限的下降速度。

- 进入末段前，双机档案 `config/local/physical/precision.yaml` 的 `landing.descent_mps` 控制位置参考的下降速度，`handoff_height_m` 默认 0.40 m，表示进入末段时相对板面的高度。应检查该高度对应的机体位置比实际落稳位置高 0.02 m 以上且不超过 0.70 m。
- 末段参数在各机 `team.yaml` 指定的 `base_vehicle/control.yaml` 顶层。旧档案无需补写。执行 `bash start_physical.sh --validate` 可查看受 `max_vel_cmd_z` 限制后的实际指令上限。下列两项单位均为 m/s。

```yaml
touchdown_speed_mps: 0.14
touchdown_contact_mps: 0.30
```

控制器进入末段后使用第一项。进入至少 0.6 秒、靠近预计落稳位置、机体低速稳定且竖向速度绝对值连续 0.30 秒不超过 0.04 m/s 时，才逐步使用第二项。后者是供飞控判断着地的下降指令，不代表已经触地。具体固件对下降指令的要求参见 [PX4 落地检测](https://docs.px4.io/v1.16/en/advanced_config/land_detector) 和 [v1.16.2 代码](https://github.com/PX4/PX4-Autopilot/blob/v1.16.2/src/modules/land_detector/MulticopterLandDetector.cpp#L202-L215)。请按实际固件核对落地检测、普通锁桨和飞手接管行为。

`controller.log` 中的 `h` 是相对预计机体落稳位置的高度。只有至少两条新鲜、不同时间戳的 `/mavros/extended_state` 反馈持续为 `ON_GROUND`，并且机体水平误差、落稳高度偏差、速度、倾角均通过检查，控制器才请求一次普通锁桨。程序等待真实的 `armed=false` 和锁桨后的地面与定位样本。飞控可自行锁桨，服务回执不能单独确认完成。无强制锁桨操作。

如果末段参考失效、飞控落地信号过期或下降超时，底座在仍持权且定位有效时暂停下降，任务中止。看到 `PAUSED`、`Normal disarm rejected` 或 `ABORT` 时，飞手按现场预案核对并接管。定位超时、越界时底座保留原有应急降落策略，仍可能调用 AUTO.LAND。请在无桨台架上先核对话题、固件和模式切换，再按现场条件验证单机触地与普通锁桨。

### 投放点与起点的静态码板

**两台机载电脑需同时更新并编译。** 沿用现有场地文件。启用视觉时，在每架机的 `target` 和起点各放一块固定、水平、与本机 `board` 尺寸一致的码板，共四块。两次进场共用识别和下降参数，分别核实板面高度和视场。投放点的 `target` XY 填预期板心，程序会自动补偿投放口偏移。

两台机载电脑的 `config/local/physical/precision.yaml` 都要按场地实测填写。在已有 `landing` 段内调整下列两项，保留其余参数。两项都是本机 `map` 中的**板面绝对 Z**，向上为正。若起飞前定位参考点离起点板面 18 cm，投放平台低 25 cm，则投放板面为 −0.18 − 0.25 = −0.43 m。

```yaml
landing:
  pad_z_m: -0.18
  target_pad_z_m: -0.43
```

- `ACQUIRE_TARGET` 用 `target_pad_z_m`，返航 `ACQUIRE` 用 `pad_z_m`。旧档案省略 `target_pad_z_m` 时，两处使用起点高度。两机共享这一对数值。配置文件由各机本地维护，`git pull` 不会更新它们。
- 启用视觉时高度参与进场视场检查、粗调射线投影和精定位高度筛选。进入末段的参考高度为视觉实测板面加 `handoff_height_m`。关闭视觉时直接使用对应配置板面加 `handoff_height_m`。若实测与预期一致且相对板面高度为 0.40 m，本例投放点和起点进入末段时的机体 `map` Z 分别为 −0.03 m、+0.22 m。
- 假设两处支撑脚到定位参考点的竖直距离相同，投放落稳时的**机体** Z 应为两板高度之差，本例为 −0.25 m。程序以此检查落稳、投放和返航换控。自动起飞的首个航点仍使用原 `target[2]`，无需扣减高差。核对机体落稳和进入末段的位置都在各机围栏内。
- 运行 `bash start_physical.sh --validate` 查看两个板面和投放落稳时的预计机体 Z，并比对两机的 `profile`。若在非机载电脑离线核对，指定 `--local uav1` 或 `--local uav2`。Gazebo 默认平地场景使用独立的 `config/local/precision.yaml`，两处板面保持 0。

起点间距取两机 `origin_xy_m` 的水平距离。投放点间距先把每架机的 `origin_xy_m` 与各自的 `target` XY 相加，再计算两点间的水平距离。

| 飞行模式 | 起点最小间距 | 投放点最小间距 |
|---|---|---|
| 关闭视觉，单程或返航 | `min_separation_m` | `min_separation_m` |
| 视觉单程 `return_after_delivery: false` | `min_separation_m` | `min_separation_m + 2 × max_radius_m` |
| 视觉返航 `return_after_delivery: true` 或省略 | `min_separation_m + 2 × max_radius_m` | `min_separation_m + 2 × max_radius_m` |

每个视觉降落点都要给两架飞机分别留出 `max_radius_m` 的校位范围。单程不在起点视觉降落。所有模式都会检查各航段和飞行中的实际间距，锁定落点后还会用机体目标 XY 复核末段。关闭视觉时 `max_radius_m` 仍约束降落阶段的实际机体位置。用 `bash start_physical.sh --validate` 离线查看不满足条件的区域、配置间距和要求值。

在场地 `precision.yaml` 的 `landing` 中设置以下参数。新建档案使用[当前模板](../src/precision_bringup/config/precision.yaml)。已部署档案请保留现场实测值，两机同步修改后重新校验摘要。

| 核对项 | 参数和判据 |
|---|---|
| 见码粗调 | `coarse_speed_mps` 默认为 0.15 m/s，实际取它与 `max_xy_mps` 之中的较小值。按拍摄时的机体姿态及相机外参补偿安装偏移。机体距估计板心不超过 `coarse_tolerance_m`（默认 0.10 m）并得到有效米制观测后，固定当前位置参考，开始采新帧 |
| 识别时限 | `coarse_timeout_s` 从开启识别算起，默认 12 秒。进入 `FINE_SAMPLE` 后按 `acquire_timeout_s` 另计时，默认 12 秒。退回粗调不会重置这个计时。原有档案缺失三个 `coarse_` 参数时自动采用默认值，两机均需更新代码，保留已标定的本地参数 |
| 水平板与高度 | 核实 `vehicle.yaml` 的三项印刷尺寸。估计高度与当前降落点的预期板面 Z 相差超过 `max_plane_error_m` 的帧会被剔除。末段起始高度为锁定板面 Z 加 `handoff_height_m`，默认 0.40 m。距地高度、机体参考点和相机高度要分开测量 |
| 机头与印刷方向 | 新模板 `align_yaw` 为真，取从中心码 2 指向上方小码 4 的方向，加 `yaw_offset_deg`，绕 +Z 逆时针为正。设为假则校位时保持交接航向。首次降低 Z 后都释放偏航角控制，暂停重对准也不再追航向 |
| 有效采样 | 模板要求 3 秒内至少 8 个不同时间戳的内点，覆盖至少 0.65 秒。`max_age_s` 限制单帧年龄，`max_sample_gap_s` 限制相邻有效观测的间隔。检查镜头时间戳与本机定位时间基准，旧帧或没有双侧匹配位姿的非同步帧会跳过 |
| 参考与移交 | `max_xy_mps`、`descent_mps`、`max_yaw_rate_deg_s` 限制参考点的推进。`align_m`、`pause_m`、`handoff_xy_m` 是实测水平误差门限。`stable_s` 与 `stable_poses` 需同时满足。`tracking_timeout_s` 从本机锁点起计，包括等候对机和最后校位 |
| 旧场地 | 未配置 `align_yaw` 时保持交接航向。已有的速度、时间和误差门限继续生效。旧 `kp_xy`、`ki_xy`、`damping_xy`、`loss_timeout_s` 会忽略，可从两机档案一起移除 |

锁点后不再使用图像闭环。码板需静止、水平，定位须在锁点至落地期间维持同一个局部参考系。确认悬停视场内能看到中心码、外码或至少两个不同的已知小码。仅见单个侧码时可以做等高粗调，无法据此锁点或下降。整个可见范围内应避免放置其他同 ID 的标记。若已确定机头无对齐要求，可先关闭 `align_yaw`，减少进场转向。

## 3. 先检查网络，再做无桨联检

两机接入同一个受控局域网，允许双向 TCPROS、XML-RPC 动态端口和 11311 端口通信。两机之间允许固定时差，无需为联检手工对时。每台机器的本地时钟仍需稳定，运行过程中避免跳变。每台机载电脑执行相同的检查命令。

```bash
cd ~/uav_dual_ws
bash start_physical.sh --network
bash start_physical.sh --validate
```

- `--network` 只需填好两机 IP。程序从已启用的网卡中查找地址，恰好匹配一台才继续。若本机同时匹配两机、均未匹配、地址重复或手工指定错误机号，程序停止。该检查不打开设备或连接 Master。
- `--validate` 离线检查共享文件及底座配置并输出摘要。网卡匹配时只读本机档案，末段间距在联检时补查。网卡均未匹配时检查两份底座及补偿后的全航线。开发机也可执行 `bash start_physical.sh --validate --local uav1` 指定一份。`--local` 仅限离线检查，不能指定实机身份。此步骤不验证现场链路、设备和雷达实测值。
- 实机入口先清除继承的 `ROS_HOSTNAME`、`ROS_IPV6` 和旧命名空间，再设置本机的 `ROS_IP` 与 `ROS_MASTER_URI`。例如 2 号机将使用 `http://192.168.50.12:11311`。两个 Master 独立，日常启动无需手工设置环境变量或预开 roscore。

下面的联检会访问真实串口和相机，先拆桨、移除载荷并固定机构。串口打开可能导致设备复位或固件自行初始化。两机的 `mission.yaml` 都保留 `physical_verified: false`，各自运行以下命令。

```bash
bash start_physical.sh --prepare
```

程序检查底座档案和外设依赖，启动本机独立 Master 或复用与本机地址一致的空闲实机 Master，然后依次启动底座 LIO 与 MAVROS、控制器。启用投放时启动舵机串口桥，开启视觉时启动相机和识别节点。程序检查数据新鲜度、锁桨、地面状态、围栏、定位状态和节点归属，等待对机联检。两机交换专用 `CHECK` 帧，核对机号、模式、任务摘要和投放航段。**两边均应看到“双向通信通过”**。联检不启动任务、不发布航点、不发舵机命令。通过后在确认落地锁桨的条件下关闭本次启动的进程。

每台机器把收到的对方消息时间戳原样回传。发送方用本机单调时钟核对往返耗时，重复、乱序和过期回执不计数。双方开始确认后，至少再等 0.5 秒，并收到相隔至少 0.2 秒的有效回执。联检阶段短暂断流会在原启动期限内重新等待。对方重启 Master 时，允许重新注册本轮联检话题。正式飞行中的失联仍会中止任务。

联检只检查本机 `/mavros/sys_status` 的来源和消息时效。实机任务不单独判断电池标志、电压或剩余电量，起飞前请核对实际电量及飞控告警。自动返航仍须通过 PX4 的解锁检查。联检还会确认 `/mavros/set_mode`、`/mavros/cmd/arming` 和 `/mavros/cmd/land` 的服务提供者为本机 MAVROS。`--prepare` 不调用这些服务，无法证明实际飞控会接受再次解锁。请按所用固件和设备配置完成无桨台架验证。

另行核实外参、两次降落悬停高度的实际视场、码板识别和落点估计、舵机机械行程、固件回执和飞手接管流程。舵机 ACK 表示协议回执，无法证明机械到位或载荷脱离。按实际固件版本检查 [PX4 解锁与上锁](https://docs.px4.io/main/en/advanced_config/prearm_arm_disarm) 和 [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard) 中的相关行为。联检通过不会自动改变任务授权。

## 4. 正式运行与返航

完成场地验收、两位飞手确认并具备飞行条件后，才将两机相同的 `mission.yaml` 中 `physical_verified` 设为 `true`。不要在任务进行中修改参数。两边各运行一次 `bash start_physical.sh`，也可显式使用 `--start`。

1. 两边重复本机预检和配对。1 号机生成本轮编号，2 号机回传确认。只有正式任务能协商任务编号，诊断模式无法与正式任务配对。
2. 各自启动本机 pilot，1 号机额外启动 leader。仅启用投放时在地面向舵机发送初始化闭合命令并核实回执。确认双方都显示 `MANUAL_OUT` 后，两位飞手分别完成解锁和 OFFBOARD。请勿手动拉升或横移。两机均确认解锁、OFFBOARD 和本阶段的新 `HOVER/ready` 后才发出 `OUT_1`。两机在各自垂直首点稳定且都收到新鲜的 `IN_AIR` 后，才放行水平航段。
3. 每段航点都要两机满足[航点到达条件](#航点到达条件)才继续。两机放行后，如果底座暂时撤回到达标志，本机在航点时限内保持原目标心跳并等待重新稳定。目标被取消或控制权丢失时中止。到达目标点后进入 `ACQUIRE_TARGET`，开启视觉时用新图像完成 `COARSE → FINE_SAMPLE → PAD_LOCKED`，关闭时按配置直接进入 `PAD_LOCKED`。两机锁定后才进入 `LAND_TARGET`，校位并在 OFFBOARD 下缓降至触地。两机均确认落地锁桨，且各自水平误差满足 `ground_xy_m` 后，才打开、等待并闭合。仅视觉和投放均启用时检查投放口到板心，其余情况检查机体到落点。回执缺失时不会重发。
4. 单程模式在第 3 步闭合确认后进入 `COMPLETE` 并退出。以下步骤仅适用于返航模式。`RESTART` 阶段两机均保持锁桨。启动器收到本机 `REPLACE_CONTROLLER` 后独立核对地面、锁桨、旧控制器身份与 `LANDED` 状态，只更换本次启动的控制器。定位、MAVROS、已启用的相机与串口持续运行。两台新控制器都进入 `WAIT_OFFBOARD` 且最短投放等待已满足，才进入自动返航流程。
5. 两台飞控按下表完成自动交接。首个返航航点使用本次投放的机体目标 XY、各自 `target[2]` 的高度及目标航向。两机均达到首点、稳定且飞控报告已在空中，才放行下一个航点。四个航点时，顺序为 `BACK_4 → BACK_3 → BACK_2 → BACK_1`。
6. 两机回到 `BACK_1` 后进入 `ACQUIRE`，切入 `POSE_REF`。视觉模式重新采样起点板心，固定坐标模式使用本机原点。锁点后保持位置等待对机。双机都就绪后执行[最后校位和缓降](../README.md#固定码板降落)。两机确认落地锁桨及 `COMPLETE` 后，本轮进程按顺序退出。

### 如何判断起飞和落地

- `PREPARE` 要求锁桨、地面静止、定位和外设正常。仅在 `MANUAL_OUT` 等待飞手且仍在地面锁桨时，单帧相机数据异常可等待最多 1.30 秒恢复，期间不放行。连接丢失仍会中止。
- `MANUAL_OUT` 允许飞控从 `ON_GROUND(1)` 过渡到 `TAKEOFF(3)` 或 `IN_AIR(2)`。若离地报告先于解锁和 OFFBOARD 心跳到达，最多等 1.30 秒，期间不发航点。控制权撤回、状态过期、未知状态、`LANDING(4)` 或越界时仍中止。两机都就绪并共同保持至少 0.16 秒才放行。`READY goal=0` 仅表示当前阶段没有航点时间戳。
- `LAND_TARGET` 和 `VISUAL_LAND` 分别记录本次 `LANDED` 后首个符合条件的锁桨时间。等待位姿和地面报告跟上该时间，后续心跳不再重置时间基准。确认落稳前的接地抖动在原 `landing_timeout_s` 内等待，期间不能投放。确认后继续检查地面状态、解锁状态、位置和速度。
- 查询底座降落服务时，本机持续更新视觉降落位置参考。发令前再核验控制权和位置。请求发出后不再发送位置参考，服务结果不明时不重试。

### 自动返航的交接条件

`relaunch_delay_s` 从协调节点收齐两机打开回执时开始计时。舵机打开保持时间、闭合和控制器更换与计时重叠。设为 0 只取消额外等待，完整回执、控制器预热、飞控健康检查和双机同步始终生效。

| 阶段 | 本机执行的检查和动作 |
|---|---|
| `OFFBOARD_BACK` | 在锁桨和地面确认仍有效时，向本机 MAVROS 请求 OFFBOARD。当前已在此模式时不重复请求。必须收到新的 OFFBOARD 状态，随后收到新的 `SYS_STATUS`，确认 PX4 的 `PREARM_CHECK` 通过。准备条件不满足时最多等待 10 秒，受较短的 `startup_timeout_s` 限制 |
| `SYNC_BACK` | 协调端按 1 号机时钟提出解锁时刻，两机复核后回报同一个时刻。缺少确认、时间不一致或条件撤回时中止 |
| `ARM_BACK` | 1 号机按本机时钟等待，2 号机等待协调端在约定时刻或之后发出的新指令，并用本机回执估计时延上界。两机发令前复核本地控制器、设备连接、地面、位置、飞控状态和指令时效。各机只向本机 `/mavros/cmd/arming` 发送一次普通解锁请求。错过 100 ms 的发令窗口则中止，不补发 |
| `BACK_N` | 必须先收到两机本次请求之后的 `armed=true`、OFFBOARD 和控制器 `HOVER/ready`。两机均通过后才发送各自的首个返航航点。确认离地后仍要满足航点稳定与双机间距约束 |

正常流程中，飞手只在 `MANUAL_OUT` 确认首次起飞。控制器 `HOVER` 表示具备位置保持能力，不能单凭这个状态确认已经起飞。旧版 `MANUAL_BACK` 已移除。

下列地面约束用于首次起飞前的 `PREPARE` 和自动返航**发送解锁请求之前**。发令后允许正常上升，仍检查新鲜的位姿和速度、定位、设备连接、水平偏差、飞控模式与控制器就绪状态。此时飞控可以报告 `ON_GROUND`、`TAKEOFF` 或 `IN_AIR`，不会因正常离地或上升速度超过地面阈值中止。

| 地面交接检查 | 判定依据 |
|---|---|
| 地面确认 | `/mavros/extended_state` 更新不超过 1.30 秒、时间戳有效且 `landed_state=1`。状态过期与明确报告离地会分别记录 |
| 高度 | 机体 `map` Z 与该平台预计落稳高度的偏差不超过 0.30 m。起点参考为 0，投放点参考为 `target_pad_z_m - pad_z_m` |
| 速度 | `/mavros/local_position/velocity_local` 的三轴合速度不超过 0.15 m/s |
| 水平位置 | 距该段起始机体参考点不超过 0.18 m。去程用本机原点，返航用投放时的机体目标，投放位置还须满足所选模式的 `ground_xy_m` |

**共同发令不保证两台飞控同时接受。** 任一机拒绝、响应超时或丢失控制权时，另一机可能已经解锁。任务不会自动重试、强制锁桨或继续发送返航航点。若出现 `ABORT`，两位飞手应立即核对各自模式、实际位置和解锁状态，按现场预案接管。任务不会因等待、再次解锁或切换 OFFBOARD 而恢复，也不会因中止自动发起降落。仍持有控制权且定位有效的底座可能继续保持原位置。不要在未确认两机均落地锁桨时停止底座、重启或开始下一轮任务。

## 5. 通信、故障和记录

[跨机通信模块](../src/dual_mission/src/dual_mission/network.py) 将以下两个发布者注册到对方 Master，使用 ROS1 原生 TCPROS 通信。

| 来源 | 跨机话题 | 接收者 |
|---|---|---|
| 1 号机 `/leader` | `/dual/step` | 2 号机 pilot |
| 2 号机 `/uav2/pilot` | `/uav2/progress` | 1 号机 leader |

每机用本机 `servo/servo.yaml` 中的 `position_flu_m` 和目标偏航计算补偿后的机体终点，在本机围栏内检查所有航点。联检 `CHECK` 及放行前的 `PREPARE` 通过原进度消息的 `delivery_xy_m` 传递终点 XY。协调机按两机原点换算到场地坐标，检查两条末段的最小水平间距，缺失或冲突时不放行。分步启动也执行这项检查。

实机飞行同样使用往返回执判断对方消息是否新鲜。`leader_stamp` 与协调机本地时间比较，`uav2_stamp` 与 2 号机本地时间比较。航点回执与该机发送进度的时间在同一个时钟下核对。旧阶段的消息只能更新通信回执或传递中止，不能把上一阶段的就绪状态带到下一步。

1 号机的 `/uav1/progress` 仅在本机使用。两机的 MAVROS、控制器、定位、图像和舵机接口保留底座本地名称。不额外同步控制服务或整个 ROS 图。参数摘要用于发现配置差异，不提供网络身份认证。

### 上轮进程处理

任务中止后，若无法确认落地锁桨，启动器会保留底座供飞手接管。此时再次看到 `Node already registered on ROS master: /mavros`，只能说明本机 Master 已登记该节点。先核实两机实际状态和原终端。**未确认双机安全落地、锁桨且任务停止前，不要回收进程或重启。**

```bash
bash start_physical.sh --status   # 只读检查本机注册和启动日志归属，不判断是否落地
bash start_physical.sh --cleanup  # 仅处理本机上一轮遗留底座，处理后退出
```

- 正常启动和 `--prepare` 发现已有 Master 时，会自动执行相同的回收流程。无需每轮手动清理。它不会续飞之前的任务。
- 回收使用本机的启动锁、ROS 节点所属进程、启动命令和 `logs/deploy_<机号>_*/` 日志文件核实归属，并重新订阅本机 MAVROS 的连接、锁桨、地面、位姿和速度数据。每次停止设备前都会复查。仅对已核实的上一轮启动器发送 `SIGINT`，先外设和控制器，再定位、雷达和 MAVROS，最后处理同轮启动的 roscore。留存原日志。
- 其他终端的飞行任务、手动启动的 MAVROS 和外部 Master 不会被强行关闭。若节点无法响应、归属混杂、地面状态不明或进程未退出，程序保留剩余进程并报告原因。先查原终端及启动目录，确认可停机后由原启动者正常退出。避免按进程名批量结束 ROS 进程。

### 常见提示

| 提示或场景 | 处理 |
|---|---|
| 本机匹配数为零或二 | 用 `ip -4 addr` 对照两台机载电脑的局域网地址，排除误填雷达 IP 或双地址冲突 |
| 缺少底座档案 | 检查本机 `base_vehicle`、雷达配置、飞控连接、`control.yaml`、`camera/` 和 `servo/servo.yaml`。相对路径以场地目录为准 |
| `Return readiness unavailable` | 检查返航 OFFBOARD 心跳、`/mavros/sys_status` 时间戳和飞控的解锁检查报告。若提示 `PX4 PREARM_CHECK`，请核对当前模式下的飞控告警 |
| `PX4 rejected return arm` 或 `Unconfirmed service` | 立即核实两台飞控实际模式和解锁状态，按现场预案接管。保留双方本轮日志，切勿重发解锁命令 |
| `Manual takeoff handover rejected` | 对照 `MANUAL_OUT` 生效上限、状态时间、`map_xyz`、`dxy`、合速度和飞控模式。若仍显示旧版 `Ground handover rejected`，检查两台机的软件版本及实际加载的工作空间 |
| `Unconfirmed touchdown` 或 `OFFBOARD descent stopped` | 查看底座 `controller.log` 中的高度差 h、水平误差 xy、速度、landed_state 和剩余指令有效期。核对两处板面高差、位置与速度时戳、控制权和底座版本 |
| `Missing landing confirmation` | 核对 `ctrl`、`armed`、`landed_state` 和 `lock`。若锁桨后有 `Waiting for touchdown to settle`，检查速度、高度和实际投放口或机体到板心的偏差 |
| `等待超时或 ROS 退出` | 控制器与外设启动超时会列出仍缺少的接口。若有 `/uav_servo/command`，应检查串口桥是否已注册命令订阅，以及 `peripherals.log` 的串口或固件报错 |
| `Ground readiness not confirmed` | 按每个话题的详情区分未收到消息、更新过期、时间戳无效或当前状态不允许退出。若在 `ABORT` 之后出现，表示启动器无法确认可以安全关闭底座。先核对两机并接管，再查看本轮任务最早的中止原因 |
| `COARSE` 超时 | 查看 `precision/debug_image` 与 `target.reason`。确认图像、内参、相机方向和时间戳匹配。`coarse_radius_limit` 表示移动参考已接近本机降落区边界，核对实际板位和定位原点 |
| `FINE_SAMPLE` 超时 | `unstable_hover` 显示速度和相对粗调保持位置的误差。`outside_pad_area` 中的 `radius` 是板心距 `target` 的 XY 或本机起点的水平距离，`dz` 是估计板面与当前 `expected_z` 的绝对差值，斜线后为上限。若只有高度超差，核对定位起始时机体参考点至板面的高度、印刷尺寸和相机外参。核对目标平台高差，板面高度与相机安装 Z 分别填写 |
| 没有进入 `POSE_REF` | 核对是否在新底座运行，检查 `PAUSED` 和 `HOVER` 的新状态回报、空中状态、目标是否在围栏内以及 `max_carrot_dist`。交接前不得有其他指令源 |
| `Lost POSE_REF` 或 `Position reference stream interrupted` | 检查 `/uav_ctrl/state`、`/uav_ctrl/ready`、`/uav_ctrl/cmd_pose_ref` 的时间戳与本机日志。控制器持权且定位正常时，断流超过 `min(0.30, pose_timeout)` 秒会保持当前位置。任务中止，飞手核实两机状态并接管，不自动恢复旧参考 |
| 锁点后下降中止 | 检查 `localization_status`、位姿与速度时效、板心 XY 误差、围栏、协同心跳及控制器状态。若码板发生移动或定位原点改变，由飞手接管 |
| 已有节点、仿真时钟、Master 地址不一致 | 确认现有任务状态，检查本机 11311 的使用者。不要混跑分步调试和自动入口 |
| 双机联检超时 | 对照两机的版本和 `profile`。确认都已重新编译、启动同一种模式且两个方向均可通信。若出现旧版 `Peer clock or link invalid`，核对实际加载的工作空间和版本 |
| 任务中断或 Ctrl+C | 飞手核实实际状态并接管。终端退出不代表已经落地。程序无法确认地面锁桨时保留仍运行的平台进程并打印 PID，确认落地锁桨且任务停止后可用 `--status` 和 `--cleanup` |

本机进程日志和底座运行副本在 `logs/deploy_<机号>_<随机后缀>/`。其中 `mavros.log`、`livox.log` 和 `lio.log` 分别记录通信、雷达驱动和定位。使用 `session` 中的批次号匹配两机日志。1 号机的 `logs/physical_leader/<批次>_<摘要>/events.jsonl` 记录协调事件。pilot 捕获任务异常后，即使 ROS 已退出或暂停请求失败，仍会尝试将最早的原因另存为本机 `logs/physical_<机号>/<批次>_<摘要>/abort.txt`。如需还原实际起升和模式变化，保留同批次的 `controller.log`、`mavros.log`、飞控日志及已有的 ROS bag。

[PX4 默认按每次解锁分别记录飞行日志](https://docs.px4.io/v1.16/en/dev_log/logging)。排查返航交接时，应找到**第二次解锁**对应的 `.ulg`。优先对照 `vehicle_status`、`vehicle_land_detected`、`vehicle_local_position` 和 `trajectory_setpoint`（以实际记录的主题为准）。先用各自日志的解锁和模式切换事件对齐时间轴，再对比目标高度、估计高度、速度和离地判定。PX4 本地 NED 的 Z 向下，ROS 本地 `map` 的 Z 向上。是否有 ROS 消息延迟或丢失，还需核对机载端时间戳或已有 ROS bag。

### 保留的分步调试

已有独立平台时仍可使用 `--controller UAV`、`--peripherals UAV`、`--check UAV`、`--check-pair UAV`。这些入口同样按 IP 核对机号。分步任务使用 `--pilot UAV 场地目录 批次名` 和 `--leader 场地目录 批次名`，需要同一批次和完整的实机授权。分步调试的外部控制器由操作者维护，返航时也需自行更换。日常部署使用自动入口即可。

### 无硬件回归

在支持用户、挂载、进程和网络命名空间的 Linux 或 WSL2 上执行以下测试。

```bash
bash tests/run_physical_mock.sh --auto
bash tests/run_physical_mock.sh --no-vision
bash tests/run_physical_mock.sh --handover-fault
bash tests/run_physical_mock.sh --arm-reject
bash tests/run_physical_mock.sh
```

这些测试都使用两套隔离网卡、两套 ROS Master 和真实底座控制器。模拟场地的投放板面为 −0.43 m，起点板面为 −0.18 m。正常任务逐机检查两次移交高度和机体落稳高度。`--no-vision` 移除测试档案的码板与标定文件，检查两次落点、移交高度和投放。启用视觉时，模拟相机按各自底座档案发布原图与内参，生产视觉节点处理交替出现的空帧与码板帧，锁点后仅发布空帧。飞控、定位、飞手操作和舵机回执由测试程序模拟。自动入口测试还覆盖旧 ROS 环境污染、错误机号、未验收拒绝、无动作联检、自动换控和正常退出。正常场景模拟解锁后先升起、另一台飞控延迟确认。`--handover-fault` 模拟发令前失去地面确认，检查两机均未解锁。`--arm-reject` 模拟一台飞控拒绝解锁，检查没有自动重试或返航航点，并保留已解锁一侧的控制器。测试结果不能替代真实设备验收。
