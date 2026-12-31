# TwinDEX 3F 整机末端

Quanta X1 和 Quanta X3为左右手分别提供服务。两侧可以在同一个连接上同时调用。

| 侧别 | gRPC 服务 | Python 入口 | C++ 入口 |
| --- | --- | --- | --- |
| 左手 | `LeftTwinDEX3F` | `robot.left_twindex_3f` | `robot.GetLeftTwinDEX3F()` |
| 右手 | `RightTwinDEX3F` | `robot.right_twindex_3f` | `robot.GetRightTwinDEX3F()` |

`supports_service("LeftTwinDEX3F")` 和 `supports_service("RightTwinDEX3F")` 查询客户端的机型支持情况。
服务端按实际安装的末端逐侧注册服务，只装单手时调用另一侧会返回不支持。
Quanta X1 需要通过设备静态信息辨识，以区分同产品族的其他设备。

左右手服务使用相同的方法。选定上表中的服务句柄后调用下列接口。

| 功能 | Python | C++ | 结果数据 |
| --- | --- | --- | --- |
| 设置关节位置 | `set_joint_positions(v2.JointPositions(positions=angles))` | `SetJointPositions(target)` | 无业务数据，成功表示已发布目标 |
| 获取当前关节角度 | `get_joint_states()` | `GetJointStates()` | `JointState`，名称在 name，弧度在 position |
| 订阅关节角度 | `get_joint_states_stream()` | `GetJointStatesStream()` | 每项为相同格式的关节状态 |
| 虎口相机 | `get_purlicue_camera_stream()` | `GetPurlicueCameraStream()` | 原始 CompressedImage |
| 掌心相机 | `get_palm_camera_stream()` | `GetPalmCameraStream()` | 原始 CompressedImage |

位置数组依次对应 1_1、1_2、1_3、2_1、2_2、2_3、3_1 七个关节，单位为 rad。
反馈以相同顺序返回，并保留源时间戳及可用的 velocity、effort 字段。
`set` 和 `demo` 先进入 SDK 工作模式，再调用 `robot.robot_control.set_manipulator_control_mode`
切换到 `MANIPULATOR_JOINT_POSITIONS`。只有切换成功才下发第一条手部目标。切换失败会报错并交还 IDLE。
服务端按手的 EVT1、EVT2 或 DVT1 配置检查角度，
已配置 TwinDEX 灵巧手但未识别出具体修订版时，使用 DVT1 的七关节限位。

## 按机型运行

从包含 `examples/` 的 SDK 目录运行，请将地址换成机器人地址。

| 机型 | 关节控制和反馈 | 相机获取 |
| --- | --- | --- |
| Quanta X1 | [hello_hand.py](quanta_x1/twindex-3f/hello_hand.py) | [read_camera.py](quanta_x1/twindex-3f/read_camera.py) |
| Quanta X3 | [hello_hand.py](quanta_x3/twindex-3f/hello_hand.py) | [read_camera.py](quanta_x3/twindex-3f/read_camera.py) |

```bash
HAND=examples/python/v2/quanta_x1/twindex-3f
# Quanta X3 使用 HAND=examples/python/v2/quanta_x3/twindex-3f
python3 "$HAND/hello_hand.py" --server 192.168.1.10:55051 --side left state
python3 "$HAND/hello_hand.py" --server 192.168.1.10:55051 --side left demo
python3 "$HAND/hello_hand.py" --server 192.168.1.10:55051 --side right set 0.30 0 0.10 0.10 0.15 0.20 0.15
python3 "$HAND/read_camera.py" --server 192.168.1.10:55051 --side left --position purlicue --snapshot left.png
python3 "$HAND/read_camera.py" --server 192.168.1.10:55051 --side right --position palm --output right.h26x --packets 60
```

`state` 打印所选手的七个关节角度。`demo` 读取实测角度后，依次握拳、张开，
每段用 2 秒线性插值，每 50 ms 下发一步。两个预设都在三个修订版的公共限位内。
`set` 一次下发七个自定义弧度值。两种控制动作都会检查实测反馈，要求每个关节
在 3 秒内进入目标的 0.05 rad 容差范围；结束或异常时交还 IDLE 模式。

相机支持 Orin 上的左右虎口（`purlicue`）和掌心（`palm`）。
`--snapshot` 连续解码 H.264/H.265 数据，等到第一张可解码图像后保存 PNG；
依赖见 [requirements-examples.txt](../requirements-examples.txt)。
`--output` 按接收顺序保存原始编码字节，`--packets` 按包计数。
`--timeout` 是整条相机流的总时限（默认 10 秒）。输出请使用新文件名。

同一连接并行读取两侧关节的示例：

```python
from concurrent.futures import ThreadPoolExecutor

with ThreadPoolExecutor(max_workers=2) as pool:
    left = pool.submit(robot.left_twindex_3f.get_joint_states, timeout=3)
    right = pool.submit(robot.right_twindex_3f.get_joint_states, timeout=3)
    for side, call in (("left", left), ("right", right)):
        result = call.result()
        if not result.is_success:
            raise RuntimeError(f"{side}: {result.error}")
        print(side, result.data.position)
```
