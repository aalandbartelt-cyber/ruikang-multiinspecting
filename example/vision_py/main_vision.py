# -*- coding: utf-8 -*-
"""
main_vision.py V2.5 (最终交付版)
- 适配扁平化 config.json 及其 null 值逻辑
- 生产环境安全模式：默认关闭 GUI 窗口，防止实车崩溃
- 交付标准：输出中心像素坐标 + 映射 platform_tag (0/1/2)
"""
import cv2
import json
import os
import socket
import numpy as np
import time
from collections import deque, Counter

from detectors.line_tracker import find_line_offset
from detectors.line_heading_detector import detect_line_heading, draw_line_heading_debug
from detectors.white_bar_detector import detect_white_bar_on_line, draw_white_bar_debug
from detectors.blue_zone_detector import BlueZoneDetector, draw_blue_zone_debug
from detectors.red_dock_preview_detector import (
    RedDockPreviewDetector,
    draw_red_dock_preview,
)
from detectors.sign_detector import process_sign, get_consecutive_sign, check_reset
import detectors.sign_detector as sign_detector_mod
from detectors.red_dot_detector import detect_red_dot  # 👈 新增这一行

# ⚠️ 兼容层：处理 tag_detector 接口
try:
    from detectors.tag_detector import process_tag
    TAG_DETECTOR_AVAILABLE = True
    print("✅ tag_detector 模块加载成功")
except ImportError as e:
    print(f"⚠️ tag_detector 不可用，使用 stub 代替: {e}")
    TAG_DETECTOR_AVAILABLE = False
    def process_tag(frame, mode="mixed"):
        return "NONE", -1, -1, frame 

from communication.udp_sender import UDPSender
from hardware.realsense_handler import RealSenseHandler
from hardware.go2_camera import Go2FrontCamera

import threading
from http.server import HTTPServer, BaseHTTPRequestHandler

# 修改这个 flag 可以开启/关闭 Go2 前摄 ArUco 可视化窗口。
GO2_FRONT_ARUCO_PREVIEW_ENABLED = False
GO2_FRONT_ARUCO_PREVIEW_WINDOW = "Go2 Front ArUco Debug"
GO2_TAG_MODE_CONTROL_PORT = 8081
GO2_TAG_MODE_MIXED = "mixed"
GO2_TAG_MODE_ROUND_ONLY = "round_only"

go2_tag_mode = GO2_TAG_MODE_MIXED
go2_tag_mode_lock = threading.Lock()
go2_round_tag_session_id = 0

# 🆕 警示牌会话管理
sign_detector_mod.history_lock = threading.Lock()
WARNING_SIGN_CONTROL_PORT = 8082

# D435i 实时预览帧（主循环写入，HTTP 线程读取）
d435i_preview_frame = None

class MJPEGHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        while True:
            if d435i_preview_frame is not None:
                _, buf = cv2.imencode('.jpg', d435i_preview_frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + buf.tobytes() + b'\r\n')

def _start_d435i_preview(port=8889):
    """后台线程：MJPEG 推流 D435i 实时画面"""
    try:
        server = HTTPServer(('0.0.0.0', port), MJPEGHandler)
        print(f"[D435i] 实时预览 → http://<狗IP>:{port}")
        server.serve_forever()
    except Exception as e:
        print(f"[D435i] 预览端口 {port} 被占用或启动失败: {e}")

def _start_warning_sign_control(port=8082):
    """监听 C++ 发来的警示牌 reset 命令，清空 sign_history 并递增 session_id。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", port))
        print(f"[SignControl] 警示牌 reset 端口已启动: 127.0.0.1:{port}")
        while True:
            data, _addr = sock.recvfrom(512)
            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception as exc:
                print(f"[SignControl] 忽略无效控制包: {exc}")
                continue
            if payload.get("warning_sign_session") == "reset":
                sign_detector_mod.reset_requested = True
                print(f"[VIS] warning-sign session -> {sign_detector_mod.warning_sign_session_id + 1}")
    except Exception as e:
        print(f"[SignControl] 端口 {port} 启动失败: {e}")
    finally:
        sock.close()

def _start_go2_tag_mode_control(port=GO2_TAG_MODE_CONTROL_PORT):
    """监听 C++ 主控发来的 Go2 前摄标识识别模式切换命令。"""
    global go2_tag_mode, go2_round_tag_session_id
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", port))
        print(f"[Go2TagMode] 控制端口已启动: 127.0.0.1:{port}, default={go2_tag_mode}")
        while True:
            data, _addr = sock.recvfrom(512)
            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception as exc:
                print(f"[Go2TagMode] 忽略无效控制包: {exc}")
                continue

            requested = payload.get("go2_tag_mode")
            reset_round_session = (
                payload.get("round_tag_session") == "reset"
            )
            if requested not in (
                None,
                GO2_TAG_MODE_MIXED,
                GO2_TAG_MODE_ROUND_ONLY,
            ):
                print(f"[Go2TagMode] 忽略未知模式: {requested}")
                continue

            with go2_tag_mode_lock:
                if requested is not None and go2_tag_mode != requested:
                    go2_tag_mode = requested
                    print(f"[Go2TagMode] mode -> {go2_tag_mode}")
                if reset_round_session:
                    go2_round_tag_session_id += 1
                    print(
                        "[Go2TagMode] round-tag session reset -> "
                        f"{go2_round_tag_session_id}"
                    )
    except Exception as e:
        print(f"[Go2TagMode] 控制端口 {port} 启动失败: {e}")
    finally:
        sock.close()

def get_stable(history_deque):
    """防抖函数：连续出现 3 次才认为有效"""
    if not history_deque:
        return "NONE"
    counts = Counter(history_deque)
    most_common, count = counts.most_common(1)[0]
    return most_common if count >= 3 else "NONE"

def get_consecutive_tag(history_deque, required=3):
    """State05圆码只接受末尾连续required张完全相同的新图像结果。"""
    if len(history_deque) < required:
        return "NONE"
    recent = list(history_deque)[-required:]
    candidate = recent[-1]
    if candidate == "NONE":
        return "NONE"
    return candidate if all(item == candidate for item in recent) else "NONE"

def has_gui_display():
    """OpenCV imshow 需要本机桌面或 X11/Wayland 转发。"""
    return os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))

def main():
    print("🚀 启动 main_vision.py V2.5 (机器人实车就绪版)")
    threading.Thread(
        target=_start_go2_tag_mode_control,
        args=(GO2_TAG_MODE_CONTROL_PORT,),
        daemon=True,
    ).start()
    threading.Thread(
        target=_start_warning_sign_control,
        args=(WARNING_SIGN_CONTROL_PORT,),
        daemon=True,
    ).start()
    
    # ================= 1. 安全加载最新版扁平化配置 =================
    current_path = os.path.dirname(os.path.abspath(__file__))
    config_path = os.path.join(current_path, 'config.json')
    config = {}
    if os.path.exists(config_path):
        with open(config_path, 'r', encoding='utf-8') as f:
            config = json.load(f)

    # 提取字段（适配 M 的最新格式）
    udp_ip = config.get('udp_ip', '127.0.0.1')
    udp_port = config.get('udp_port', 8080)
    enable_go2_cam = config.get('enable_go2_cam', True)
    front_cam_source = config.get('front_camera_source', 'v4l2')  # unitree 或 v4l2
    front_cam_id = config.get('front_camera_id')
    network_iface = config.get('network_interface', 'eth0')
    go2_front_preview_enabled = GO2_FRONT_ARUCO_PREVIEW_ENABLED
    if go2_front_preview_enabled and not has_gui_display():
        print("⚠️ Go2 前摄可视化已请求开启，但当前无图形显示环境，自动关闭窗口显示")
        go2_front_preview_enabled = False
    if go2_front_preview_enabled:
        print(f"🖥️ Go2 前摄 ArUco 可视化已开启: {GO2_FRONT_ARUCO_PREVIEW_WINDOW}")

    # ================= 2. 初始化硬件 (防弹衣模式) =================
    # A. 深度相机 (D435i)
    try:
        rs_handler = RealSenseHandler(
            avoidance_config=config.get("depth_avoidance", {})
        )
        if not rs_handler.start():
            print("❌ D435i 启动失败：未连接硬件")
            rs_handler = None
        else:
            # 启动 D435i 实时预览 MJPEG 推流（与处理共用同一路画面）
            threading.Thread(target=_start_d435i_preview, args=(8889,), daemon=True).start()
    except Exception as e:
        print(f"⚠️ D435i 初始化异常: {e}")
        rs_handler = None

    # B. 前置摄像头 (Go2 自带 或 外接USB)
    cap_front = None
    if enable_go2_cam and front_cam_id is not None:
        if front_cam_source == "unitree":
            try:
                cap_front = Go2FrontCamera(network_iface)
                print(f"📷 前置摄像头已启用: unitree://go2_front (VideoClient)")
            except Exception as e:
                print(f"⚠️ Go2 前摄初始化失败: {e}")
        else:
            # v4l2 模式：直接用 cv2.VideoCapture 打开 /dev/videoX
            cap_front = cv2.VideoCapture(front_cam_id)
            if cap_front.isOpened():
                print(f"📷 前置摄像头已启用: {front_cam_id} (V4L2)")
            else:
                print(f"⚠️ 无法打开 V4L2 设备: {front_cam_id}")
                cap_front = None
    else:
        print("⚠️ 前置摄像头已禁用 (config 中设为 null 或 enable_go2_cam=false)")

    # C. UDP 通信
    try:
        sender = UDPSender(
            udp_ip,
            udp_port,
            log_every_n=config.get("udp_log_every_n", 10),
        )
        print(f"📡 UDP 链路就绪：{udp_ip}:{udp_port}")
    except Exception as e:
        print(f"⚠️ UDP 链路初始化失败: {e}")
        sender = None

    # 防抖队列
    sign_history = deque(maxlen=10)
    tag_history = deque(maxlen=15)
    blue_zone_detector = BlueZoneDetector(
        config.get("blue_zone_detection", {}))
    # State07 red docking phase 1: measurement and preview only.  The legacy
    # red-dot trigger below remains authoritative for robot motion.
    red_dock_preview_detector = RedDockPreviewDetector(
        config.get("red_dock_preview", {}))
    last_go2_tag_mode = GO2_TAG_MODE_MIXED
    last_go2_round_tag_session_id = 0
    round_tag_frame_id = -1
    log_tick = 0
    depth_debug_preview = bool(config.get("depth_debug_preview", True))
    
    print("--- 👁️ 视觉系统开始循环，按 Ctrl+C 或 Q 退出 ---")

    try:
        while True:
            # ========== A. D435i：寻迹与避障 ==========
            if rs_handler is None or not rs_handler.update():
                color_frame = np.zeros((480, 640, 3), dtype=np.uint8)
                depth_valid = False
                depth_frame_id = -1
                depth_zones = [9.99] * 5
                depth_occupancies = [0.0] * 5
                obstacle_metrics = None
            else:
                color_frame = rs_handler.get_color_frame()
                obstacle_metrics = rs_handler.get_obstacle_metrics()
                depth_valid = obstacle_metrics["valid"]
                depth_frame_id = obstacle_metrics["frame_id"]
                depth_zones = obstacle_metrics["distances"]
                depth_occupancies = obstacle_metrics["occupancies"]

            # 兼容旧状态使用的三字段：L1/C/R1 分别映射到 left/front/right。
            depth_far_left, depth_left, depth_front, depth_right, depth_far_right = depth_zones

            # 接收三个返回值：偏移量、弯道趋势、直角弯检测
            offset, trend, is_sharp_turn = find_line_offset(color_frame, threshold=config.get("black_line_threshold", 60))

            # State03 -> State04出口：鸟瞰图只估计黑线方向，不使用横向位置。
            line_heading = detect_line_heading(
                color_frame,
                threshold=config.get("black_line_threshold", 60),
                detector_config=config.get("line_heading_detection", {}),
            )

            # State09 终点白条：只认“中央黑线被高亮条状物中断”的候选，
            # 具体连续帧确认和盲走距离由 C++ State09 完成。
            white_bar = detect_white_bar_on_line(
                color_frame,
                black_threshold=config.get("black_line_threshold", 60),
                detector_config=config.get("white_bar_detection", {}),
            )

            # RGB-D恢复蓝区米制位姿并发送给C++；State09跳后会锁存可靠帧，
            # 再结合SportModeState里程计与IMU完成智能回停。
            # State09仍不使用这些字段控制任何运动。
            blue_zone = blue_zone_detector.detect(
                color_frame,
                rs_handler.get_depth() if rs_handler is not None else None,
                rs_handler.depth_scale if rs_handler is not None else 0.001,
                rs_handler.get_color_intrinsics()
                    if rs_handler is not None else None,
            )

            # Preview-only State07 geometry.  This does not participate in the
            # state machine yet, so a failed fit cannot change robot behaviour.
            red_dock_preview = red_dock_preview_detector.detect(
                color_frame,
                rs_handler.get_depth() if rs_handler is not None else None,
                rs_handler.depth_scale if rs_handler is not None else 0.001,
                rs_handler.get_color_intrinsics()
                    if rs_handler is not None else None,
            )

            # Keep the original detector, thresholds and trigger semantics.
            # It draws on the input, therefore use a copy.
            red_dot_detected, red_dot_cx, _ = detect_red_dot(
                color_frame.copy())

            # 更新 D435i 预览帧；不论显示彩色或深度伪彩色，均叠加白条候选框。
            global d435i_preview_frame
            if depth_debug_preview and rs_handler is not None and obstacle_metrics is not None:
                d435i_preview_frame = rs_handler.make_obstacle_debug_frame(obstacle_metrics)
            else:
                d435i_preview_frame = color_frame.copy() if color_frame is not None else None
            d435i_preview_frame = draw_white_bar_debug(d435i_preview_frame, white_bar)
            d435i_preview_frame = draw_line_heading_debug(
                d435i_preview_frame,
                line_heading,
            )
            d435i_preview_frame = draw_blue_zone_debug(
                d435i_preview_frame,
                blue_zone,
                config.get("blue_zone_detection", {}),
            )
            d435i_preview_frame = draw_red_dock_preview(
                d435i_preview_frame,
                red_dock_preview,
                config.get("red_dock_preview", {}),
            )

            # ★ 红点检测：用 D435i 朝下看地面（不是 Go2 前摄！）
            # Legacy trigger already evaluated above; no second evaluation.

            # ========== B. 前置相机：警示牌与标识识别 ==========
            stable_sign = "NONE"
            stable_tag = "NONE"
            tag_cx, tag_cy = -1, -1
            frame_front = None
            with go2_tag_mode_lock:
                current_go2_tag_mode = go2_tag_mode
                current_round_tag_session_id = go2_round_tag_session_id
            if (current_go2_tag_mode != last_go2_tag_mode or
                    current_round_tag_session_id
                    != last_go2_round_tag_session_id):
                tag_history.clear()
                last_go2_tag_mode = current_go2_tag_mode
                last_go2_round_tag_session_id = (
                    current_round_tag_session_id
                )
                print(
                    "[Go2TagMode] tag history cleared, "
                    f"active mode={current_go2_tag_mode}, "
                    f"session={current_round_tag_session_id}"
                )

            if cap_front is not None:
                ret, frame_front = cap_front.read()
                # 👇 换成这行终极防弹判断！
                if ret and frame_front is not None and frame_front.size > 0:
                    round_tag_frame_id += 1
                    # 🆕 识别警示牌（带 session 管理）
                    check_reset()
                    raw_sign, _ = process_sign(frame_front)
                    sign_history.append(raw_sign)
                    stable_sign = get_consecutive_sign(sign_history, required=3)

                    # 识别 ArUco/标志；State05 会切到 round_only，仅识别红黑圆形标识。
                    raw_tag, raw_cx, raw_cy, frame_front = process_tag(
                        frame_front,
                        mode=current_go2_tag_mode,
                    )
                    tag_history.append(raw_tag)
                    if current_go2_tag_mode == GO2_TAG_MODE_ROUND_ONLY:
                        stable_tag = get_consecutive_tag(
                            tag_history,
                            required=3,
                        )
                    else:
                        stable_tag = get_stable(tag_history)

                    if raw_cx != -1:
                        tag_cx, tag_cy = raw_cx, raw_cy

            # ========== C. 逻辑映射 (0/1/2) ==========
            platform_id = 0
            # 💡 确保这里包含 "ARUCO_0"
            if "ARUCO_1" in stable_tag or "ARUCO_37" in stable_tag or "ARUCO_0" in stable_tag or "1 号标识" in stable_tag:
                platform_id = 1  # 对应 1 号台阶/任务
            elif "ARUCO_2" in stable_tag or "2 号标识" in stable_tag:
                platform_id = 2  # 对应 2 号台阶/任务

            

            # ========== D. UDP 数据封装与发送 ==========
            if sender:
                payload = {
                    "warning_sign": stable_sign,
                    "warning_sign_frame_id": sign_detector_mod.warning_sign_frame_id,
                    "warning_sign_session_id": sign_detector_mod.warning_sign_session_id,
                    "platform_tag": platform_id,
                    "round_tag_frame_id": int(round_tag_frame_id),
                    "round_tag_session_id": int(
                        current_round_tag_session_id
                    ),
                    "aruco_detected": "ARUCO" in stable_tag,
                    "aruco_center_x": int(tag_cx),
                    "aruco_center_y": int(tag_cy),
                    "line_offset": int(offset),
                    "turn_trend": int(trend),
                    "is_sharp_turn": is_sharp_turn,
                    "line_heading_valid": bool(line_heading["valid"]),
                    "line_heading_error_deg": float(line_heading["error_deg"]),
                    "line_heading_confidence": float(line_heading["confidence"]),
                    # 黑线航向与D435i彩色/深度同帧，复用深度帧号供C++去重。
                    "line_heading_frame_id": int(depth_frame_id),
                    "white_bar_detected": bool(white_bar["detected"]),
                    "white_bar_center_y": float(white_bar["center_y"]),
                    "white_bar_confidence": float(white_bar["confidence"]),
                    # 白条检测与 D435i 深度帧同源，复用该帧号供 C++ 去重确认。
                    "white_bar_frame_id": int(depth_frame_id),
                    # 蓝区位姿：State09跳后用于世界坐标锁存和智能回停。
                    "blue_zone_valid": bool(blue_zone.get("valid", False)),
                    "blue_zone_candidate": bool(
                        blue_zone.get("usable_candidate", False)),
                    "blue_zone_usable": bool(
                        blue_zone.get("usable", False)),
                    "blue_zone_full": bool(
                        blue_zone.get("full_visible", False)),
                    "blue_zone_confidence": float(
                        blue_zone.get("confidence", 0.0)),
                    "blue_zone_forward_m": float(blue_zone.get(
                        "filtered_forward_m",
                        blue_zone.get("center_forward_m", 0.0))),
                    "blue_zone_left_body_m": float(blue_zone.get(
                        "filtered_left_m",
                        blue_zone.get("center_left_m", 0.0))),
                    "blue_zone_left_camera_m": float(
                        blue_zone.get("center_left_camera_m", 0.0)),
                    "blue_zone_axis_deg": float(blue_zone.get(
                        "filtered_axis_deg",
                        blue_zone.get("axis_deg", 0.0))),
                    "blue_zone_observed_length_m": float(blue_zone.get(
                        "filtered_length_m",
                        blue_zone.get("length_m", 0.0))),
                    "blue_zone_observed_width_m": float(blue_zone.get(
                        "filtered_width_m",
                        blue_zone.get("width_m", 0.0))),
                    "blue_zone_length_visible_ratio": float(
                        blue_zone.get("length_visible_ratio", 0.0)),
                    "blue_zone_width_visible_ratio": float(
                        blue_zone.get("width_visible_ratio", 0.0)),
                    "blue_zone_completion_uncertainty_m": float(
                        blue_zone.get("completion_uncertainty_m", 0.0)),
                    "blue_zone_completion_mode": "{}/{}".format(
                        blue_zone.get("long_completion_mode", "NONE"),
                        blue_zone.get("short_completion_mode", "NONE")),
                    "blue_zone_clip_edges": str(
                        blue_zone.get("clipped_roi_edges", "NONE")),
                    "blue_zone_frame_id": int(depth_frame_id),
                    "depth_front": float(depth_front),
                    "depth_left": float(depth_left),
                    "depth_right": float(depth_right),
                    # 五框深度：[L2, L1, C, R1, R2]
                    "depth_far_left": float(depth_far_left),
                    "depth_far_right": float(depth_far_right),
                    "depth_occ_far_left": float(depth_occupancies[0]),
                    "depth_occ_left": float(depth_occupancies[1]),
                    "depth_occ_front": float(depth_occupancies[2]),
                    "depth_occ_right": float(depth_occupancies[3]),
                    "depth_occ_far_right": float(depth_occupancies[4]),
                    "depth_valid": bool(depth_valid),
                    "depth_frame_id": int(depth_frame_id),
                    # 红点定位字段（State07 RED_DOT_ALIGN 依赖）
                    "red_dot_detected": red_dot_detected,
                    "red_dot_center_x": int(red_dot_cx),
                    # State07 phase-2 docking geometry.  C++ still uses the
                    # legacy red_dot_detected field as the initial trigger.
                    "red_dock_valid": bool(red_dock_preview.get("valid", False)),
                    "red_dock_confidence": float(
                        red_dock_preview.get("confidence", 0.0)),
                    "red_dock_forward_body_m": float(
                        red_dock_preview.get("red_forward_body_m", 0.0)),
                    "red_dock_left_body_m": float(
                        red_dock_preview.get("red_left_body_m", 0.0)),
                    "red_dock_tangent_deg": float(
                        red_dock_preview.get("curve_tangent_deg", 0.0)),
                    "red_dock_path_to_red_m": float(
                        red_dock_preview.get("path_to_red_m", 0.0)),
                    "red_dock_curve_span_m": float(
                        red_dock_preview.get("curve_span_m", 0.0)),
                    "red_dock_curve_rms_m": float(
                        red_dock_preview.get("curve_rms_m", 0.0)),
                    "red_dock_plane_rms_m": float(
                        red_dock_preview.get("plane_rms_m", 0.0)),
                    "red_dock_frame_id": int(depth_frame_id),
                }
                sender.send_data(payload)

                # 调试日志：每秒打印一次警示牌 + 红点状态（深度/偏移已由 udp_sender 每帧打印）
                if log_tick % 30 == 0:
                    print(f"[VIS] Sign={stable_sign} | Tag={stable_tag} mode={current_go2_tag_mode} | "
                          f"RedDot={red_dot_detected}(cx={red_dot_cx}) | "
                          f"off={offset:.0f} trend={trend:.0f} | "
                          f"Head={line_heading['valid']}"
                          f"(err={line_heading['error_deg']:+.1f}, conf={line_heading['confidence']:.2f}) | "
                          f"WhiteBar={white_bar['detected']}"
                          f"(conf={white_bar['confidence']:.2f}, y={white_bar['center_y']:.0f}) | "
                          f"Blue={blue_zone['valid']}"
                          f"(conf={blue_zone['confidence']:.2f}, "
                          f"F={blue_zone.get('filtered_forward_m', blue_zone['center_forward_m']):+.2f}, "
                          f"L={blue_zone.get('filtered_left_m', blue_zone['center_left_m']):+.2f}, "
                          f"axis={blue_zone.get('filtered_axis_deg', blue_zone['axis_deg']):+.1f}) | "
                          f"RedDock={red_dock_preview['valid']}"
                          f"(conf={red_dock_preview['confidence']:.2f}, "
                          f"Fbody={red_dock_preview['red_forward_body_m']:+.2f}, "
                          f"Lbody={red_dock_preview['red_left_body_m']:+.2f}, "
                          f"tan={red_dock_preview['curve_tangent_deg']:+.1f}, "
                          f"arc={red_dock_preview['path_to_red_m']:.2f}, "
                          f"reason={red_dock_preview['reason']})")

            # ========== E. Go2 前摄 ArUco 可视化 ==========
            if go2_front_preview_enabled and cap_front is not None and frame_front is not None:
                if tag_cx != -1:
                    cv2.drawMarker(
                        frame_front,
                        (int(tag_cx), int(tag_cy)),
                        (0, 255, 0),
                        cv2.MARKER_CROSS,
                        20,
                        2,
                    )
                cv2.putText(
                    frame_front,
                    f"Mode:{current_go2_tag_mode} Stable:{stable_tag} ID:{platform_id} cx:{tag_cx} cy:{tag_cy}",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (255, 100, 255),
                    2,
                )
                cv2.imshow(GO2_FRONT_ARUCO_PREVIEW_WINDOW, frame_front)

            log_tick += 1
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    except KeyboardInterrupt:
        print("\n👋 接收到退出信号")
    finally:
        print("🏁 正在清理资源并退出...")
        if cap_front is not None:
            cap_front.release()
        if rs_handler is not None:
            rs_handler.stop()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
