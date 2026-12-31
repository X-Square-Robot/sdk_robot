# TwinDEX-3FUMI-Plus 三指外骨骼与 VR 示例

安装与设备软件配套的 `x2robot-sdk` wheel，激活对应的 Python 环境后，
在本目录运行以下命令。将 `192.168.1.10:55051` 替换为 MiniPC 的实际地址和端口。
各脚本可单独运行。连接带三指手的桌面从臂时，见[桌面从臂与三指手遥操](#桌面从臂与三指手遥操)。

这些示例使用原生 `x2robot_sdk`。读取示例不发送控制命令。`set_vr_control.py` 显式设置 VR 控制开关。
每次读取和流中的每一项均为 `SdkResult`：先检查 `is_success`，成功后访问 `data`，
失败时查看 `error` 和 `request_id`。

## 安装与连接自检

```bash
python check_sdk.py 192.168.1.10:55051
```

脚本显示 SDK 版本与导入路径，并检查关节、相机和 VR 的 16 个客户端方法。
它根据接口能力检查设备，不依赖设备的内部型号字符串。
自检成功不代表设备已提供真实数据，还需分别运行下列读取示例。

## 左右外骨骼关节

```bash
python read_exoskeleton.py 192.168.1.10:55051 --side left
python read_exoskeleton.py 192.168.1.10:55051 --side right
python read_exoskeleton.py 192.168.1.10:55051 --side left --stream --count 20
python read_exoskeleton.py 192.168.1.10:55051 --side right --stream --count 20
```

`robot.exo_hand.get_left_joint_state(timeout=1)` 返回单次关节数据；右侧将 `left`
换为 `right`，连续读取使用 `get_left_joint_state_stream(timeout=5)` 或右侧同名接口。
数据包含时间戳、`frame_id`、`name`、`position`、`velocity`、`effort`。
SDK 保留设备提供的单位、顺序和数组长度，`velocity`、`effort` 可以为空。
脚本的关节流总时限为 5 秒。

## 外骨骼相机：左右虎口与掌心

每侧外骨骼有虎口、掌心两路相机，共四路。使用含位置名称的接口选择画面：

| 位置 | Python 接口 | C++ 接口 |
| --- | --- | --- |
| 左虎口 | `get_left_purlicue_camera_stream()` | `GetLeftPurlicueCameraStream()` |
| 右虎口|`get_right_purlicue_camera_stream()`|`GetRightPurlicueCameraStream()` |
| 左掌心 | `get_left_palm_camera_stream()` | `GetLeftPalmCameraStream()` |
| 右掌心 | `get_right_palm_camera_stream()` | `GetRightPalmCameraStream()` |

这些方法通过 `robot.exo_hand` 调用。虎口统一使用 `purlicue`，掌心使用 `palm`。

```bash
python read_exoskeleton_camera.py 192.168.1.10:55051 \
  --side left --position purlicue --count 5 --output frames/left-purlicue
python read_exoskeleton_camera.py 192.168.1.10:55051 \
  --side right --position purlicue --count 5 --output frames/right-purlicue
python read_exoskeleton_camera.py 192.168.1.10:55051 \
  --side left --position palm --count 5 --output frames/left-palm
python read_exoskeleton_camera.py 192.168.1.10:55051 \
  --side right --position palm --count 5 --output frames/right-palm
```

`--position` 默认为 `purlicue`。每帧保留 `header`、`format` 和 `data`，
其中 `data` 是已编码的压缩图像字节。示例直接保存 JPEG/PNG，文件名包含左右与位置，
例如 `left_palm_0000.jpg`；同名 JSON 记录相机选择、时间戳、`frame_id`、格式和字节数。
保存压缩图像不需要 OpenCV 或 Pillow，显示或处理时再选择对应的解码器。

## VR world 与 related

| 读取部位 | world 接口 | related 接口 |
| --- | --- | --- |
| 左手 | `get_left_arm_pose_stream()` | `get_left_arm_pose_related_stream()` |
| 右手 | `get_right_arm_pose_stream()` | `get_right_arm_pose_related_stream()` |
| 头部 | `get_head_pose_stream()` | `get_head_pose_related_stream()` |

`world` 是 VR 跟踪系统世界参考系中的绝对位姿，该参考系不自动等同于机器人底座或地图。
`related` 是以开启控制时刻建立的零点为参考的相对位姿。它不是简单的 world 位置相减，也不能一概当作“相对头部”。
SDK 分别读取两类数据，不自动转换，也不会在 related 无数据时使用 world 替代。

```bash
python read_vr.py 192.168.1.10:55051 \
  --part head --frame world --count 10 --timeout 10
python read_vr.py 192.168.1.10:55051 \
  --part left --frame world --count 10 --timeout 10
python read_vr.py 192.168.1.10:55051 \
  --part right --frame world --count 10 --timeout 10
python read_vr.py 192.168.1.10:55051 \
  --part head --frame related --count 10 --timeout 15
python read_vr.py 192.168.1.10:55051 \
  --part left --frame related --count 10 --timeout 15
python read_vr.py 192.168.1.10:55051 \
  --part right --frame related --count 10 --timeout 15
```

related 需要先开启 VR 控制开关（见下文），且设备追踪有效才会持续提供数据。
打开 SDK 流接口本身不会触发设备提供数据；world 有数据不保证 related 同时有数据。
脚本打印原始时间戳、`frame_id`、位置 xyz 和四元数 xyzw；六路位姿独立读取，
联合使用时应按时间戳匹配。

## VR 头部相机

`robot.vr.get_head_camera_stream(timeout=5)` 读取头部前视相机的压缩图像流；
C++ 对应 `robot.GetVR().GetHeadCameraStream()`。返回结构同样为
`SdkResult[CompressedImage]`，保留原始编码字节与源时间戳。

```bash
python read_vr_camera.py 192.168.1.10:55051 \
  --count 5 --timeout 10 --output frames/head
```

示例保存 `head_0000.jpg`（或 `.png`）及对应 JSON。相机读取独立于 VR 位姿的
world/related 选择，不需要通过手柄触发 related 位姿。

## 超时与退出

Python `timeout` 的单位是秒，对流接口表示整条 RPC 的总时限，不是每帧等待时长。
VR 和相机示例读取指定数量后主动取消流，并在错误或提前结束时报告失败。
所有流均在 `finally` 中取消，连接由 `with` 管理并关闭。

### VR 控制开关与 related 零点

先显式开启控制，再读取 related 位姿：

```bash
python set_vr_control.py 192.168.1.10:55051 --enabled true
python read_vr.py 192.168.1.10:55051 --part right --frame related
python set_vr_control.py 192.168.1.10:55051 --enabled false
```

Python 接口为 `robot.vr.set_control_enabled(True, timeout=3)`，返回 `SdkResult`，成功时 `data` 为 `None`；
C++ 为 `robot.GetVR().SetControlEnabled(true, Deadline{3000})`，返回 `SdkResult<void>`。
`True` 开启控制，以开启时刻建立 related 相对位姿零点；`False` 关闭。world 使用 VR 世界/追踪坐标系，
不随该开关建立零点。SDK 原样传递位姿，不自行计算 world 到 related 的变换。
读取接口和连接自检不会自动开启控制，断开 SDK 连接也不会自动关闭开关。
切换成功仅表示驱动接受设置；THREE_DOF、休眠、碰撞等异常仍可能使 related 停发。
再次开启可能重建零点；超时或取消时请求可能已送达，不要自动重试开启。

## 桌面从臂与三指手遥操

[`twindex-3fumi_desktop_arm_3fhand_teleop.py`](twindex-3fumi_desktop_arm_3fhand_teleop.py) 在一台 Linux x86_64 主机上同时连接 MiniPC 和 Desktop。
每侧的 VR 手柄控制同侧从臂，外骨骼控制安装在该从臂上的 RM003 三指灵巧手。可以只接一侧。

| 设备 | 脚本访问方式 | 作用 |
| --- | --- | --- |
| MiniPC | `--minipc`，SDK2 gRPC | 读取 VR `related` 位姿和外骨骼关节流 |
| Desktop | `--desktop`，SDK2 gRPC | 读取从臂末端起点，按 `END_POSE` 模式发送目标 |
| RM003 | `--left-hand` 或 `--right-hand`，本机 `dexhand` | 在 CAN FD 或 EtherCAT 上读反馈、发七轴位置 |

**运行脚本的主机必须能直接访问手的总线。** 如果适配器插在 Desktop 工控机，就在该工控机运行脚本，
把 Desktop 地址改成它本机可达的 SDK2 地址。只连 Desktop 的 gRPC 端口无法访问手的总线。
脚本不控制桌面主臂或原配夹爪。请确保 Desktop 空闲，手已失能，没有其他程序占用 VR 开关、从臂或手。

### 安装与预览

在安装好配套 `x2robot-sdk` 的 Python 环境中，按实际路径安装三指手 SDK 仓库 `sdk_hand_rm003/dist`
中的一个 wheel。以下为 CAN FD 示例，先按手的开发者文档配置接口，再用 `ip -br link show type can` 核对接口名。

```bash
python -m pip install 'numpy>=1.23,<3' 'scipy>=1.10'
python -m pip install --no-index --no-deps /path/to/sdk_hand_rm003/dist/dexhand_sdk-1.1.1+canfd-py3-none-linux_x86_64.whl
python -c 'import x2robot_sdk, dexhand; print(x2robot_sdk.__file__, dexhand.__version__)'
```

EtherCAT 请改装同版本 `+both` wheel，确保 IgH 主站可用、能加载 `libethercat.so.1`，且有权访问主站设备。
手的参数写成 `ec:主站号:从站位置`，例如 `--right-hand ec:0:0`。同一主站的两只手须填写不同从站位置。
脚本先打开全部手，再以失能命令启动 EtherCAT 总线，首次启动可能需要数秒。

在本目录执行，按实际情况替换两个地址和总线。先佩戴外骨骼并确认 VR 跟踪正常。

```bash
MINI=192.168.1.10:55051
DESKTOP=192.168.1.20:55051

# 常用预览。临时打开 VR 开关并在退出时关闭，不切换 Desktop 模式，不打开手的总线
python twindex-3fumi_desktop_arm_3fhand_teleop.py --minipc "$MINI" --desktop "$DESKTOP" --right-hand can0 --enable-vr

# VR 已由其他程序开启时，省略两个动作开关即可只读预览，不改变 VR 零点
python twindex-3fumi_desktop_arm_3fhand_teleop.py --minipc "$MINI" --desktop "$DESKTOP" --left-hand can0 --right-hand can1
```

预览打印从臂目标 `xyz`（米）、`xyzw`（四元数）及手的 `M1..M7` 目标（弧度）。
先小幅移动单个手柄、弯曲单根手指，核对侧别、轴向和幅度。预览不验证手的接线、使能或实际跟踪。

`--position-scale` 指定两侧从臂共用的 XYZ 平移倍率，取值大于 0 且不超过 1，默认 `0.25`。
手柄移动 10 cm 时，默认的末端目标位移为 2.5 cm。传入 `--position-scale 1` 可等幅跟随。
倍率只作用于手柄相对位移，旋转、起始位姿和手指目标不受影响。预览和执行请使用相同的倍率。

### 执行与停止

确认从臂已在合适的起始姿态，清空手指开合范围和机械臂工作区，确保可随时急停。
`--execute` 在输入 `YES` 后才会操作总线、重新建立 VR 零点、切换模式和使能。
**无需预先对齐手指。** 控制开始时，即使外骨骼保持静止，灵巧手也会向外骨骼当前姿态运动。
双侧时在同一条命令里指定两只手，Desktop 的工作模式和末端控制模式由两侧共用。
**请空手试验。** 暂停会失能灵巧手，手指可能松开或下垂。不要依赖暂停保持抓握。

```bash
# 右侧，运行 5 秒
python twindex-3fumi_desktop_arm_3fhand_teleop.py --minipc "$MINI" --desktop "$DESKTOP" --right-hand can0 --seconds 5 --execute

# 双侧，运行 10 秒
python twindex-3fumi_desktop_arm_3fhand_teleop.py --minipc "$MINI" --desktop "$DESKTOP" --left-hand can0 --right-hand can1 --position-scale 0.25 --execute
```

- **从臂**使用 `get_{side}_arm_pose_related_stream()`。直连时 `/vr/cmd/{side}_pose_related` 转发至
  `/{side}_arm_cartesian_controller/pose_cmd`，与 Desktop 的 `set_end_pose` 对应。
  `world` 走另一路带启用和跟踪有效标志的 VR 接口，示例不使用它补帧。
  按照启动或恢复时手柄与从臂末端局部轴对齐的假设，目标为
  `T_arm_start × scaled(inverse(T_related_start) × T_related_now)`。其中 `scaled` 仅将相对变换的平移向量乘以指定倍率，保留原旋转。
  每段都从固定参考计算，不累计重复帧。示例不限制从臂目标相对起点的范围或相邻目标之间的变化量。
  手柄跟踪跳变会直接影响目标位姿。执行前请确认控制器配置并通过预览核对运动方向及幅度。
- **手指**要求 `get_{side}_joint_state_stream()` 提供 `joint_1` 至 `joint_7`，按名称同向映射到 M1 至 M7。
  直接使用外骨骼的七轴绝对角度作为目标，不扣除初始偏差，也没有单独的对齐阶段。
  使能前后读取灵巧手反馈，以使能后的实测角度为限速起点，每周期每轴的指令最多变化 0.03 rad。
  按 `HandConfig` 限位截断，越界超过 0.1 rad 则拒绝。未做个体标定。
- **时序**以 50 Hz 为目标，取各流最新值。跳过初始化零时间戳，启动时最多等 5 秒，要求各流时间戳连续推进。
  手的 SDK 看门狗设为 500 ms。`--seconds` 只累计跟随时间，暂停期间不计时，恢复后继续剩余时间。

### 只在收到新帧时下发

在预览或执行命令中加 `--on-new-frame`。例如先预览左侧 10 秒。

```bash
python twindex-3fumi_desktop_arm_3fhand_teleop.py --minipc "$MINI" --desktop "$DESKTOP" --left-hand can0 --on-new-frame --enable-vr --seconds 10
```

每侧的 VR 和外骨骼分开处理。VR 有新帧才更新从臂，外骨骼有新帧才更新手指。没有新帧时，该路不发目标，手指不会继续用旧帧做限速步进。
每路每 20 ms 最多取一帧，积压时只取最新帧。重复时间戳和估算已超过 150 ms 的帧跳过。结束时 `New targets` 分别统计臂和手的目标数。

进入控制前仍检查所有输入。跟随时，短时缺帧不会触发整组暂停。手指目标仍按关节限位和每周期变化量处理。
没发新指令时，设备可能继续执行最后收到的目标。手部反馈过期时会主动读取一次，读取失败或仍过期则退出。读取不会给看门狗续期。
任一输入失去有效更新超过 500 ms 时进入下述暂停流程。若手部看门狗先触发，则直接退出。

### 输入超时后的暂停与恢复

1. 默认模式下，任一侧 VR 或外骨骼输入停更、积压超过 150 ms，或本周期目标过期时，示例停止下发全部选中侧的目标。
   执行模式下会失能已使能的手、交还已取得的 Desktop 控制权到 IDLE。出现 `PAUSED` 后，保留输入订阅和本次开启的 VR 开关，持续读取新帧。
2. 所有输入须在 5 秒内恢复并连续正常 0.5 秒，否则退出。预览模式自动重新建立参考，仍不会打开手部总线或进入 SDK 模式。
3. **执行模式不会自动恢复运动。** 看到 `Type RESUME` 后，确认现场无人进入、急停可用，保持手柄稳定，在同一交互终端输入 `RESUME` 并回车。
   提前输入无效。确认期间再次超时会撤销提示，需要等新提示。首次提示起 30 秒内未确认、输入其他内容或按 Ctrl+C 都会退出。
4. 确认后重新检查输入、手部状态并申请控制。以当前从臂末端位姿和手柄位姿重建参考，手指从使能后重读的位置限速跟随当前外骨骼绝对角度。
   不回放断流期间的动作。

时间戳回退、流报错或结束、手反馈过期、硬件故障、命令失败及清理失败会直接退出。多侧指令依次发送，无法撤回已送达的指令。
退出时尝试失能手、交还已取得的 Desktop 控制权、取消流、关闭本次开启的 VR 开关并断开连接。若开关超时或清理报错，先核实设备实际状态，避免直接重试。
