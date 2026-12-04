# Inference samples

从 SDK 包根目录执行对应的启动脚本。两版均连接 SDK2 服务，机器人默认端口为 `55051`。两版使用相同的位置参数、模型输入输出和控制模式。

| 机型 | v1 兼容接口（`x2robot`） | v2 接口（`x2robot_sdk`） |
| --- | --- | --- |
| 量子一号 Pro | [v1/quanta_x1](v1/quanta_x1/README_CN.md) | [v2/quanta_x1](v2/quanta_x1/README_CN.md) |
| 桌面主从 | [v1/desktop](v1/desktop/README_CN.md) | [v2/desktop](v2/desktop/README_CN.md) |

量子一号 Pro 使用 `[pitch, yaw]` 弧度顺序；当前 DVT1+ 的 pitch 限位为 `[-0.9, 0.58]`，yaw 限位为 `[-1.2, 1.2]`。

在源码工作区安装 SDK2 wheel 和示例依赖后，可从 `sdkv2/` 执行 `python tests/test_sample_parity.py`，使用模拟输入对照两版的观测数据和动作序列。
