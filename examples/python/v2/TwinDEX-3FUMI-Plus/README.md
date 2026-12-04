# TwinDEX-3FUMI-Plus 三指外骨骼与 VR 读取示例

安装与设备软件配套的 `x2robot-sdk` wheel，激活对应的 Python 环境后，
在本目录运行以下命令。将 `192.168.1.10:55051` 替换为 MiniPC 的实际地址和端口。
六个脚本也可以复制到同一工作目录后直接运行。

这些示例使用原生 `x2robot_sdk`。读取示例不发送控制命令；`set_vr_control.py` 显式设置 VR 控制开关。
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
