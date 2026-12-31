# C++ v2 录制式采集与回放

本目录使用 SDK 的 Recording 和 Files 接口完成开始录制、停止录制和文件下载。
采集不会调用 GetXXXStream 或下发运动命令。下载使用 SDK 分片传输与长度、MD5 校验。

| 源文件 | 可执行程序 | 用途 |
| --- | --- | --- |
| `data_collection_v2.cpp` | `data_collection_v2` | 列出本地配置项、启停、下载及调用离线解析器 |
| `data_replay_example.cpp` | `data_replay_v2` | 回放 `stream_*.pb`，或离线检查回放计划 |
| `config/quanta_x1.conf`、`quanta_x1_dual_head_camera.conf`、`quanta_x2.conf`、`quanta_x3.conf` | — | 各机型默认采集项 |

在源码仓库执行 `./scripts/build.sh examples`，程序安装到 `artifacts/bin/`。
也可按 [C++ 构建说明](../README.md) 从 SDK 发布包构建。以下命令从发布包根目录执行；
源码构建后可先 `cd artifacts`。配置和解析器按发布包位置查找，支持从其他工作目录启动。

```bash
# 离线查看预设中的数据项及英文说明
./bin/data_collection_v2 --address ROBOT_IP:55051 --action list --preset quanta_x1_dual_head_camera
# 按机型默认配置采集 10 秒，下载并解析为 JSON/MP4 及两种回放格式
./bin/data_collection_v2 --address ROBOT_IP:55051 --preset quanta_x1_dual_head_camera --duration 10 --output-dir ./collected
# 自定义配置，仅下载 rosbag，不依赖 Python
./bin/data_collection_v2 --address ROBOT_IP:55051 \
  --config ./examples/cpp/data_collection_v2/config/quanta_x3.conf --raw-only
# 临时指定数据项，覆盖配置文件
./bin/data_collection_v2 --address ROBOT_IP:55051 --items imu odom --raw-only
```

Python 和 C++ 使用完全相同的 `.conf` 配置结构、数据项及英文说明。
提供 quanta_x1、quanta_x1_dual_head_camera、quanta_x2、quanta_x3 四套预设。
双目头部需显式选择 --preset quanta_x1_dual_head_camera，机型仍为 quanta_x1。

```ini
[preset]
name = custom_capture
model = quanta_x1

[item.joint_states]
enabled = true
description = Whole body joint feedback

[item.head_left_eye_rgb]
enabled = true
description = Head left eye color images; requires dual head cameras
```

优先级为 `--items` > `--config` > `--preset` > 连接机型的同名预设。
每个 item 必须有英文 description 和 enabled=true/false；只提交启用的 ID。
默认腕部相机适用于平行夹爪，专属末端状态/控制/触觉默认关闭，需按实际装配修改。
`--action list` 完全离线，省略配置时展示 quanta_x1。客户端不查询或自动筛选硬件能力；
recorder 在 Start 时校验实际支持，任一不支持项会使整个 Start 失败并返回具体 ID。
空选择、重复节/键、非法 ID、未知字段均报错；仅显式 `--items all` 选择全部。

```bash
# 分步操作：保留同一个 session-id
./bin/data_collection_v2 --address ROBOT_IP:55051 --action start --session-id demo_001
./bin/data_collection_v2 --address ROBOT_IP:55051 --action status --session-id demo_001
./bin/data_collection_v2 --address ROBOT_IP:55051 --action stop --session-id demo_001
./bin/data_collection_v2 --address ROBOT_IP:55051 --action download --session-id demo_001 --raw-only
```

Stop 等待 READY 后返回，不自动下载；download 只获取已结束录制的产物。
status/stop/download 不依赖采集配置。`--finalize-timeout` 默认 600 秒，用于停止后的等待与单次下载超时。
`--duration 0` 等待 Enter 或 stdin 关闭。collect 在 Ctrl-C/SIGTERM 或开始后的等待失败时尝试停止当前会话，
失败时保留原错误和会话 ID。单独 start 会持续录制直到显式 stop；Start 超时不表示没有开始，
应使用已打印的 ID 查询并停止。下载不覆盖已有文件，解析失败会保留原始 tar。

默认下载后调用共享的 `tools/rosbag_to_json_mp4/convert_rosbag.py`。
先在安装了 SDK 的 Python 环境中安装解析依赖：

```bash
python3 -m pip install -r tools/rosbag_to_json_mp4/requirements.txt
# raw-only 下载的包也可稍后独立解析
python3 tools/rosbag_to_json_mp4/convert_rosbag.py \
  --bag-path ./data_collection_v2/demo_001.tar --output-dir ./parsed/demo_001 --replay-format both
# 离线检查，两种模式均不会连接机器人
./bin/data_replay_v2 ./parsed/demo_001/replay --mode joint_pos --dry-run
./bin/data_replay_v2 ./parsed/demo_001/replay --mode end_pose --dry-run
```

可通过 `--python /path/to/python` 选择解析环境。`--replay-format none|json|both`
与 Python 采集示例一致。C++ 回放需要 `both` 产生的 `stream_*.pb`；
Python 回放读取同目录中的 `episode.json`。JSON/MP4 的字段和机型适配见
[完整录制说明](../../python/v2/data_collection_v2/SDK2_RECORDING_CN.md)。

真实回放使用 `--address ROBOT_IP:55051` 并去掉 `--dry-run`，按终端提示确认后下发动作；
`--speed` 调整速度，`--max-lag-ms` 指定过期指令的丢弃阈值（默认 0 不丢弃），
`--yes` 跳过通用确认，手臂起点仍由操作者确认。退出时交还本示例占用的 SDK 模式。

下载自动打印进度、速度和预计剩余时间；完成长度/MD5 校验与本地发布后才显示 `download_complete`。
`--status-timeout` 默认 30 秒，控制状态查询超时，后台轮询间隔仍为 5 秒。
`collect`/`download` 默认在下载落盘和长度/MD5 校验成功后清理该 session 的机器人 rosbag 和 tar。
需要保留远端文件时加 `--keep-robot-data`；原 `--cleanup-after-download` 参数保留兼容，两者互斥。
`start`/`stop`/`status` 不自动清理；SDK 通用下载 API 本身不删除文件。清理失败单独报错、本地 tar 保留；可通过
`--action delete --session-id SESSION_ID` 重试。独立 delete 会直接删除远端数据，请先确认已备份。
清理发生在解析之前，解析失败可用本地 tar 重试。详细接口和状态语义见完整录制说明。

## 关节回放限位

普通和 `data_collection_v2` 的 Python/C++ 回放共用 `examples/config/replay_joint_limits.conf`，
根据连接机型裁剪实际发送的头部、左右臂、腰部关节位置，以及 Quanta X1 的升降位置。
配置来自各机型服务端 `state_limit`，支持 quanta_x1、quanta_x2、quanta_x3 和 desktop（仅双臂）；
当前 SDK 没有限位查询接口，机器人使用定制限位时需同步这份随包配置。
角度单位为 rad，升降为 m；Quanta X3 腰部顺序是 `[lift, pitch, yaw]`。
头部和升降的 float32 边界向允许范围内取整，避免序列化后再次越界。

`Joint clamp plan` / `joint_clamp` 按部位汇总计划记录数、被裁剪记录数和各关节次数，不表示已执行次数。
v2 对选中模式的目标在内存中做限位规划。末端模式按位姿指令回放，原始 JSON、protobuf 和 rosbag 保持不变。
该模式仍发送的头部和升降指令会裁剪。关节数量错误、非有限数值和缺失机型限位会在进入 SDK 模式前报错。
v2 的起点检查使用裁剪后的指令，v2 的 `--dry-run` 使用录制清单中的机型；实机回放使用连接机型。

## 回放告警与底盘控制

v2 回放中的单条运动指令被拒绝时输出告警，并继续后续指令；结束时汇总失败次数。Python 同一操作的示例告警最多每 5 秒输出一次；C++ 每个数据流首次失败时告警，其余失败计入汇总。SDK 自身的 RPC 错误日志仍保留。工作模式切换等启动准备失败时不会开始回放。

Python/C++ v2 底盘回放均设置速度控制模式，依据当前里程计与记录的目标位置计算限速跟随指令（平移各轴不超过 0.3 m/s，偏航不超过 0.5 rad/s）。C++ 此行为仅在 data_replay_v2 中启用，原有回放入口保持原行为。

## 回放起点检查与部分数据

正式回放默认先平滑对齐，再按录制时间播放。若所选模式包含手臂记录，终端先显示参与回放的左臂或右臂起点。关节模式显示关节角（rad），末端模式显示位置（m）和四元数。示例只读比较每条参与回放的手臂与起点的偏差。关节模式默认允许各关节最大偏差 0.1 rad；末端模式默认允许 0.03 m 的位置偏差和 0.1 rad 的姿态偏差。任一项超差会阻止启动，请手动调整后重试。检查通过后，操作者输入 `yes` 并回车，才开始其他部位的对齐和正式回放。双臂从时间线第一条记录开始下发限位内的指令。底盘、头部、腰或升降继续通过实时反馈平滑对齐。量子 1 号 Pro 的差速底盘根据实时里程计选择前进或倒车，先转向行进方向，再接近录制起点，最后恢复录制时的朝向。位置和朝向按 replay.conf 中的底盘容差验收，默认分别是 5 cm 和 0.1 rad。线速度上限为 0.10 m/s，角速度上限为 0.25 rad/s。日志显示当前阶段、剩余位置与朝向误差，以及请求的前后速度和角速度。使用底盘数据时，请确认当前里程计与录制时共用同一原点，清空运动路径并现场看护急停。跨重启或里程计重置后，相同坐标可能对应不同的物理位置。

使用 `--executor client` 时，对齐速度与 `--speed` 无关。对齐中的部位需连续 3 次反馈到位。读写失败、连续 5 秒无进展或对齐超过 90 秒会中断，并尝试停止正在对齐的底盘。正式回放前会复检需自动对齐的部位。Python 的 `--no-confirm` 和 C++ 的 `--yes` 仅跳过通用提示。有手臂参与时仍须输入 `yes`；空回车、其他回答或输入结束均会在切模式前取消。

对齐和播放共用同一份指令限位。规划时将关节、夹爪和末端位置投到允许区间，非零且有限的姿态四元数先归一化。对齐点从可达的合法区域内插值，并保留每轴的单步位移预算。反馈轻微越界时，示例会等加速段允许到达最近边界后再发第一条指令。若反馈离边界超过整个周期的最大步长，或录制的四元数为零、数值非有限，启动检查会给出原因。原始录制文件保持不变。

量子 1 号 Pro 的 DVT1 及以后版本默认头部 pitch 为 **−0.9 至 0.58 rad**，yaw 为 **−1.2 至 1.2 rad**。部分已交付服务端仍使用旧 pitch 区间。SDK 当前没有查询生效限位的 RPC。请以设备正在使用的 `head.yml` 为准。要应用该设备的完整范围，可从 SDK2 根目录生成专用配置。将 `./head.yml` 换成该设备配置的本地副本：

```bash
python examples/python/v2/data_collection_v2/import_head_limits.py \
  --model quanta_x1 --head-config ./head.yml --output ./device-limits.conf
```

在 Python 或 C++ 原回放命令后加 `--command-limits ./device-limits.conf`。离线检查、起点检查、对齐和播放均使用该配置，重新采集数据前后都可使用。夹爪在回放时间线上收到该侧第一条记录时，直接按开度限位下发起点值，后续记录继续按时间下发。夹爪开度反馈不参与起点对齐和到位判定。左右侧的开度限位可按实际装配调整。

默认阈值在示例目录的 `replay.conf` 中，可通过 `--start-check-config FILE` 指定完整配置：关节及头部 0.1 rad、末端位置 0.03 m、末端姿态 0.1 rad、升降 0.02 m、底盘平面位置 0.05 m/偏航 0.1 rad，状态读取超时 3 s。姿态比较考虑四元数 q 与 -q 等价；关节按 SDK 指令顺序比较，双方有名称时还校验名称顺序。无名称的 SDK 状态仍必须与记录的关节维度一致。

Quanta X1 的双臂关节、头部和升降起点检查通过 `State.GetAllJointStates` 读取整机反馈，按关节名对照录制起点。头部和升降对齐时，每轮重新读取整机反馈。末端模式的双臂位姿通过末端位姿接口读取。

`--check-only` 连接机器人并只执行起点检查，不切换模式、不发送运动指令；`--dry-run` 仍仅检查本地数据，不验证机器人的当前状态。只读检查通过后开始正式回放时会再次检查，不能用先前结果跳过。

未录制的数据流不查询状态，也不发送对应指令。`joint_pos` 只使用关节数据控制双臂/腰部；`end_pose` 只使用末端数据。头部、夹爪、升降、底盘按各自记录独立参与。未录制双臂/腰部时不切换操作臂控制模式；未录制底盘时不发送底盘模式或停止指令；当前模式没有任何可回放数据时直接退出，不连接机器人。

`data_replay_v2` 默认使用机器人端回放。支持本地录制 tar、导出目录和 `recordings:<session_id>.tar`。例如 `data_replay_v2 demo.tar --address ROBOT_IP:55051 --mode joint_pos --speed 1.5`。客户端通过随示例交付的 Python 转换工具生成上传件，需要安装 Python SDK 和 rosbag 转换依赖。已有规范轨迹 tar 可加 `--package` 直接上传。用 `--executor client` 可运行原逐点调用路径。

**沿用原回放命令即可。** 机器人端默认以 1 倍速对齐起点，所有部位共用 120 秒。对齐完成后，`--speed` 控制正式回放的倍速，默认按录制原速回放。

- `--alignment-timeout-s` 接受正整数秒。从进入 `ALIGNING` 开始统一计时，含起点检查、各部位运动和最终复核。上传、等待人工确认和正式回放时间不计入。超时后任务失败，不下发正式轨迹。关节连续 5 秒没有进展等故障可提前结束任务。
- `--alignment-speed` 只调整对齐速度，范围为 **0.1 到 1**。在原命令后加 `--alignment-speed 0.5` 可将对齐速率降至一半。如需同时将总时限改成 15 秒，可用 `--alignment-speed 0.5 --alignment-timeout-s 15`。
- 这两个选项仅用于启用对齐的机器人端回放。未指定时沿用机器人端默认值。显式指定机器人端不支持的选项会在上传前报错。

量子 1 号 Pro 的头部和升降可同步对齐，底盘单独对齐。双臂仍需人工确认起点，不自动移到起点。下表列出对齐指令的速度上限。实际用时还取决于起点偏差、加减速、反馈跟踪和机型限速。

| 对齐部位 | `--alignment-speed 0.5` | 默认 1 倍速 |
| --- | ---: | ---: |
| 头部俯仰、偏航（每轴） | 0.375 rad/s | 0.75 rad/s |
| 升降 | 60 mm/s | 120 mm/s |
| 底盘直行 | 0.15 m/s | 0.30 m/s |
| 底盘转向 | 0.375 rad/s | 0.75 rad/s |

直接调用 SDK 时，可在 `StartReplayRequest` 中设置这两项参数。C++ 用 `request.set_alignment_timeout_s(15)`、`request.set_alignment_speed(0.5)`，Python 用 `request.alignment_timeout_s = 15`、`request.alignment_speed = 0.5`。接口字段省略或传 0 表示使用机器人端默认值，可从 `ReplayCapabilities.default_alignment_timeout_s` 和 `ReplayCapabilities.default_alignment_speed` 读取。

预打包轨迹会回放包中所有部位。需要筛选部位或应用自定义指令限位时，请将原始录制文件交给示例并指定 `--stream` 或 `--command-limits`。机器人端按录制时间和速度顺序下发；落后时立即下发到期指令，并在结果中报告最大延迟。自定义 `--start-check-config` 和 `--max-lag-ms` 可用于客户端执行。
