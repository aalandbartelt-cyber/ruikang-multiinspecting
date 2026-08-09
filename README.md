# 睿抗多模态巡检足式机器人系统

本仓库为 **2026 睿抗机器人开发者大赛（RAICOM）CAIR 强体赛道·足式机器人赛项·多模态巡检**参赛项目代码，由“无言以队”开发。

项目以宇树四足机器人为运动平台，融合 D435i RGB-D 视觉、前置相机、IMU/里程计和机械臂，实现障碍跨越、迷宫避障、台阶通行、物资抓取与转运、警示标志识别、终点障碍跨越和蓝色启停区回停等完整任务。

## 系统组成

- `cpp_core`：C++17 主控、有限状态机、运动控制、IMU/里程计闭环及机械臂任务调度。
- `vision_py`：RGB-D/前置相机采集，黑线、圆码、红点、警示标志、白条和蓝色启停区识别。
- `arm_grasp_py`：机械臂抓取、双货舱中转和最终放置任务。
- `config`：机械臂与货物流程配置。
- `test`、`cpp_core/tests`：状态逻辑与机械臂通信测试。

视觉进程通过 UDP 向 C++ 主控发送检测结果；C++ 主控以 100 Hz 更新状态机，并通过 Unitree SDK 2 控制机器人。

## 比赛流程

| 状态 | 主要任务 |
| --- | --- |
| State01 | 系统初始化与机械臂归位 |
| State02 | 起点栏杆跨越 |
| State03 | 五框深度感知迷宫避障与 IMU 闭环转向 |
| State04 | 黑线航向对正与台阶通行 |
| State05 | 抓取平台取物、圆码识别与平台编号记忆 |
| State06 | 中转平台双货舱搬运 |
| State07 | 红点世界坐标锁存、足端覆盖停靠与警示标志动作 |
| State08 | 按平台编号完成最终放置 |
| State09 | 白色条状障碍识别、跨越及蓝色启停区智能回停 |
| State10 | 终点稳定停靠 |

`example/cpp_core/main.cpp` 当前默认从 `State01` 开始执行完整比赛流程。

## 硬件与运行环境

- 宇树四足机器人及 Unitree SDK 2
- Intel RealSense D435i
- 前置 RGB 相机
- 串口机械臂与双货舱机构
- Ubuntu Linux（机器人端）
- CMake 3.10+、支持 C++17 的编译器
- CycloneDDS / `ddscxx`
- Python 3、OpenCV、NumPy、pyrealsense2、pyserial

硬件接口、相机编号及现场阈值均与实车标定有关，运行前请检查 `example/vision_py/config.json`、`example/cpp_core/include/common/config.hpp` 和 `example/config/`。

## 安装 Python 依赖

```bash
python3 -m pip install -r example/vision_py/requirements.txt
python3 -m pip install -r example/arm_grasp_py/requirements.txt
```

## 编译 C++ 主控

```bash
cd example/cpp_core
cmake -S . -B build
cmake --build build -j2
```

如需执行 C++ 测试：

```bash
ctest --test-dir build --output-on-failure
```

## 启动与停止

启动前确认机器人周围无人、机械臂运动空间无遮挡，并准备随时急停。

```bash
cd example
bash ./run_robot.sh
```

停止全部进程：

```bash
cd example
bash ./stop_robot.sh
```

运行日志位于：

- `/tmp/ruikang_cpp.log`
- `/tmp/ruikang_vision.log`
- `/tmp/ruikang_launcher.log`

## 现场平台编号覆盖

`example/platform_override.txt` 仅包含一个整数：

- `0`：采用 State05 实际识别到的圆码编号（默认）。
- `1`：强制 State08 使用 1 号平台。
- `2`：强制 State08 使用 2 号平台。

该覆盖只改变最终放置平台选择，不改变 State05 的视觉检测流程。

## 目录结构

```text
example/
├── arm_grasp_py/       # 机械臂 worker 与调试程序
├── config/             # 抓取、货舱及中转配置
├── cpp_core/           # C++ 主控与测试
├── test/               # Python 状态测试
├── vision_py/          # 视觉检测与相机接口
├── platform_override.txt
├── run_robot.sh
└── stop_robot.sh
```

机械臂双舱数据关系与恢复策略详见 [`example/CARGO_FLOW.md`](example/CARGO_FLOW.md)，五框避障调试说明见 [`example/五框避障调试说明.md`](example/五框避障调试说明.md)。

## 安全说明

本项目直接控制实体四足机器人与机械臂。首次部署、参数修改或单状态测试时，应架空或限制机器人活动范围，由现场人员持续监护，并确保急停脚本可立即执行。请勿在未经标定的机器人或无人监护环境中直接运行完整流程。
