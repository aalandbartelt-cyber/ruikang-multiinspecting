#!/bin/bash
# ============================================================
# 睿抗机器人 一键启动脚本
# 同时启动 Python 视觉（main_vision.py） + C++ 主控（RobotMain）
# ============================================================
set -e

# ★★ 脱机运行关键：忽略 SIGHUP ★★
# 拔网线 / 关 SSH 终端时，系统会向本会话发 SIGHUP。
# 默认行为 = 杀掉本脚本及其子进程 → 视觉进程被杀 → 下台阶后没巡线。
# 这里让脚本本身忽略 HUP；下面两个子进程再用 nohup + </dev/null 彻底脱离终端。
trap '' HUP

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
VISION_DIR="$SCRIPT_DIR/vision_py"
CPP_BUILD_DIR="$SCRIPT_DIR/cpp_core/build"
CPP_BINARY="$CPP_BUILD_DIR/RobotMain"

echo "[CONFIG] cargo flow=dual_slot (fixed); RUIKANG_CARGO_FLOW is ignored"

echo "========================================"
echo "  睿抗机器人 一键启动"
echo "  时间: $(date '+%Y-%m-%d %H:%M:%S')"
echo "========================================"

# ---- 1. 检查 / 编译 C++ 可执行文件 ----
# 当前目录内可能带着狗上旧的RobotMain。只要源码比二进制新，就自动增量重编译，
# 防止闭环转角源码已经上传但实际仍运行旧避障程序。
NEED_BUILD=0
if [ ! -f "$CPP_BINARY" ]; then
    NEED_BUILD=1
elif find "$SCRIPT_DIR/cpp_core/src" "$SCRIPT_DIR/cpp_core/include" \
          "$SCRIPT_DIR/cpp_core/main.cpp" "$SCRIPT_DIR/cpp_core/CMakeLists.txt" \
          -type f -newer "$CPP_BINARY" -print -quit | grep -q .; then
    NEED_BUILD=1
fi

if [ "$NEED_BUILD" -eq 1 ]; then
    echo "[BUILD] C++源码已更新或可执行文件不存在，开始增量编译..."
    cd "$SCRIPT_DIR/cpp_core"
    mkdir -p build && cd build
    cmake .. && make -j$(nproc)
    if [ ! -f "$CPP_BINARY" ]; then
        echo "[ERROR] 编译失败，请检查 CMake 输出"
        exit 1
    fi
    echo "[BUILD] 编译完成"
    cd "$SCRIPT_DIR"
fi

# ---- 2. 启动 Python 视觉进程 ----
echo "[START] 启动 Python 视觉..."
cd "$VISION_DIR"
# nohup + </dev/null：彻底脱离 SSH 终端，拔网线后不被 SIGHUP 杀掉
nohup python3 main_vision.py < /dev/null > /tmp/ruikang_vision.log 2>&1 &
VISION_PID=$!
echo "[START] 视觉 PID: $VISION_PID  (日志: /tmp/ruikang_vision.log)"

# 等待视觉初始化完成
sleep 2

# ---- 3. 启动 C++ 主控 ----
echo "[START] 启动 C++ 主控..."
cd "$SCRIPT_DIR"
# nohup + </dev/null：同上，主控也脱离终端
nohup "$CPP_BINARY" < /dev/null > /tmp/ruikang_cpp.log 2>&1 &
CPP_PID=$!
echo "[START] 主控 PID: $CPP_PID  (日志: /tmp/ruikang_cpp.log)"

# ---- 4. 写入 PID 文件 ----
echo "$VISION_PID" > /tmp/ruikang_vision.pid
echo "$CPP_PID"   > /tmp/ruikang_cpp.pid

echo "========================================"
echo "  机器人已启动"
echo "  视觉 PID : $VISION_PID"
echo "  主控 PID : $CPP_PID"
echo "  停止脚本 : ./stop_robot.sh"
echo "  视觉日志 : tail -f /tmp/ruikang_vision.log"
echo "  主控日志 : tail -f /tmp/ruikang_cpp.log"
echo "========================================"

# 等待任意子进程退出
wait -n 2>/dev/null
echo ""
echo "[WARN] 有进程异常退出！请检查日志："
echo "  cat /tmp/ruikang_vision.log"
echo "  cat /tmp/ruikang_cpp.log"
