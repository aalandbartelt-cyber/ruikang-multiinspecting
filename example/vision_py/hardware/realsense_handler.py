# -*- coding: utf-8 -*-
"""
hardware/realsense_handler.py
Intel RealSense D435i 五框深度处理模块

物理参数：
  - 安装位置：狗头上方
  - 朝向：前倾约 45° 朝下
  - 7.20实测无障碍物时地面距离基线：约 0.54m

输出逻辑：
  - 五个横向 ROI：[L2, L1, C, R1, R2]
  - 每框取最近一部分有效像素的中位数，并计算近障像素占比
  - 再由 C++ State03 负责居中、减速、确认和转弯
"""
import pyrealsense2 as rs
import cv2
import numpy as np
from collections import deque


class RealSenseHandler:
    def __init__(self, depth_width=848, depth_height=480,
                 color_width=640, color_height=480, fps=30,
                 avoidance_config=None):
        avoidance_config = avoidance_config or {}
        self.pipeline = None
        self.align = None
        self.depth_scale = 0.001
        self.spatial = rs.spatial_filter()
        self.temporal = rs.temporal_filter()
        self.hole_filling = rs.hole_filling_filter()
        self._last_color = None
        self._last_depth = None
        self._color_intrinsics = None
        self._started = False

        # 保存配置参数供 start() 使用
        self._depth_width = depth_width
        self._depth_height = depth_height
        self._color_width = color_width
        self._color_height = color_height
        self._fps = fps

        # 五框深度避障参数。所有横向坐标均为画面宽度比例，便于兼容不同分辨率。
        default_edges = [0.05, 0.23, 0.41, 0.59, 0.77, 0.95]
        edges = avoidance_config.get("x_edges", default_edges)
        if (not isinstance(edges, list) or len(edges) != 6
                or any(not isinstance(v, (int, float)) for v in edges)
                or any(edges[i] >= edges[i + 1] for i in range(5))
                or edges[0] < 0.0 or edges[-1] > 1.0):
            print(f"[RS] ⚠️ depth_avoidance.x_edges 无效，回退默认值: {default_edges}")
            edges = default_edges

        self._roi_x_edges = tuple(float(v) for v in edges)
        self._roi_y_start = float(avoidance_config.get("y_start", 0.30))
        self._roi_y_end = float(avoidance_config.get("y_end", 0.70))
        if not (0.0 <= self._roi_y_start < self._roi_y_end <= 1.0):
            print("[RS] ⚠️ depth_avoidance y 范围无效，回退 0.30~0.70")
            self._roi_y_start, self._roi_y_end = 0.30, 0.70

        self._valid_min_m = float(avoidance_config.get("valid_min_m", 0.20))
        self._valid_max_m = float(avoidance_config.get("valid_max_m", 5.00))
        self._nearest_fraction = float(avoidance_config.get("nearest_fraction", 0.10))
        self._nearest_fraction = min(max(self._nearest_fraction, 0.01), 0.50)
        self._min_valid_pixels = max(10, int(avoidance_config.get("min_valid_pixels", 50)))
        self._occupancy_threshold_m = float(
            avoidance_config.get("occupancy_threshold_m", 0.50)
        )
        self._preview_slowdown_m = float(
            avoidance_config.get("preview_slowdown_m", 0.51)
        )
        self._preview_turn_m = float(
            avoidance_config.get("preview_turn_m", 0.46)
        )
        self._preview_turn_occupancy = float(
            avoidance_config.get("preview_turn_occupancy", 0.08)
        )
        temporal_window = max(1, int(avoidance_config.get("temporal_window", 3)))
        self._zone_history = [deque(maxlen=temporal_window) for _ in range(5)]
        self._zone_names = ("L2", "L1", "C", "R1", "R2")
        self._depth_frame_id = 0

        print(
            "[RS] 五框避障配置: "
            f"x={list(self._roi_x_edges)}, y={self._roi_y_start:.2f}~{self._roi_y_end:.2f}, "
            f"nearest={self._nearest_fraction:.0%}, occupancy<{self._occupancy_threshold_m:.2f}m, "
            f"temporal={temporal_window}"
        )

    def start(self):
        """启动 D435i 管线（由 main_vision.py 调用），返回 True/False"""
        import time

        # 检查设备是否存在
        ctx = rs.context()
        devices = ctx.query_devices()
        if len(devices) == 0:
            print("[RS] ❌ 未检测到 D435i，请检查 USB 连接")
            return False

        # 仅在相机卡死时才硬件复位（正常启动不 reset）
        dev = devices[0]
        try:
            # 尝试快速探测设备是否响应
            device_name = dev.get_info(rs.camera_info.name)
            print(f"[RS] 检测到设备: {device_name}")
            if dev.supports(rs.camera_info.usb_type_descriptor):
                usb_type = dev.get_info(rs.camera_info.usb_type_descriptor)
                print(f"[RS] USB type: {usb_type}")
        except:
            print("[RS] 🔄 设备无响应，尝试硬件复位...")
            try:
                dev.hardware_reset()
                time.sleep(3.0)
            except:
                pass

        requested_profiles = [
            (self._depth_width, self._depth_height, self._color_width, self._color_height, self._fps),
            (640, 480, 640, 480, 30),
            (640, 480, 640, 480, 15),
            (424, 240, 424, 240, 30),
            (424, 240, 424, 240, 15),
        ]

        last_error = None
        self.profile = None
        for depth_width, depth_height, color_width, color_height, fps in requested_profiles:
            self.pipeline = rs.pipeline()
            self.config = rs.config()
            try:
                self.config.enable_stream(
                    rs.stream.depth, depth_width, depth_height,
                    rs.format.z16, fps
                )
                self.config.enable_stream(
                    rs.stream.color, color_width, color_height,
                    rs.format.bgr8, fps
                )
                print(
                    "[RS] trying stream profile: "
                    f"depth={depth_width}x{depth_height}@{fps}, "
                    f"color={color_width}x{color_height}@{fps}"
                )
                self.profile = self.pipeline.start(self.config)
                self._depth_width = depth_width
                self._depth_height = depth_height
                self._color_width = color_width
                self._color_height = color_height
                self._fps = fps
                break
            except Exception as e:
                last_error = e
                print(
                    "[RS] stream profile failed: "
                    f"depth={depth_width}x{depth_height}@{fps}, "
                    f"color={color_width}x{color_height}@{fps}: {e}"
                )
                try:
                    self.pipeline.stop()
                except Exception:
                    pass
                self.pipeline = None

        if self.profile is None:
            print(f"[RS] ❌ 管线启动失败: {last_error}")
            return False

        self.align = rs.align(rs.stream.color)
        depth_sensor = self.profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()
        self._started = True
        print(f"[RS] ✅ D435i 启动成功，depth_scale={self.depth_scale:.4f}")
        return True

    def update(self):
        """主循环每次调用，拉一帧新数据"""
        if not self._started or self.pipeline is None:
            return False
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=2000)
        except Exception as e:
            print(f"[RS] wait_for_frames 失败: {e}")
            return False

        aligned = self.align.process(frames)
        depth_frame = aligned.get_depth_frame()
        color_frame = aligned.get_color_frame()

        if not depth_frame or not color_frame:
            return False

        # 应用滤波链
        depth_frame = self.spatial.process(depth_frame)
        depth_frame = self.temporal.process(depth_frame)
        depth_frame = self.hole_filling.process(depth_frame)

        self._last_color = np.asanyarray(color_frame.get_data())
        self._last_depth = np.asanyarray(depth_frame.get_data())
        try:
            intr = color_frame.profile.as_video_stream_profile().get_intrinsics()
            self._color_intrinsics = {
                "width": int(intr.width),
                "height": int(intr.height),
                "fx": float(intr.fx),
                "fy": float(intr.fy),
                "ppx": float(intr.ppx),
                "ppy": float(intr.ppy),
            }
        except Exception:
            self._color_intrinsics = None
        self._depth_frame_id += 1
        return True

    def get_color(self):
        """返回当前彩色帧"""
        return self._last_color

    def get_color_frame(self):
        """返回当前彩色帧（main_vision.py 调用的接口名）"""
        return self._last_color

    def get_depth(self):
        """返回当前深度帧"""
        return self._last_depth

    def get_color_intrinsics(self):
        """返回与当前对齐深度对应的彩色相机内参。"""
        return self._color_intrinsics

    def get_obstacle_distances(self):
        """兼容旧接口：返回 (depth_front, depth_left, depth_right)。"""
        if self._last_depth is None:
            return 9.99, 9.99, 9.99
        metrics = self.get_obstacle_metrics()
        zones = metrics["distances"]
        return zones[2], zones[1], zones[3]

    def _roi_rectangles(self):
        """返回当前深度图上的五个 ROI 像素矩形。"""
        if self._last_depth is None:
            return []
        h, w = self._last_depth.shape
        y1 = int(h * self._roi_y_start)
        y2 = int(h * self._roi_y_end)
        return [
            (int(w * self._roi_x_edges[i]), y1,
             int(w * self._roi_x_edges[i + 1]), y2)
            for i in range(5)
        ]

    def _measure_roi(self, zone_index, rect):
        """计算单框的近端距离和近障像素占比。"""
        x1, y1, x2, y2 = rect
        roi = self._last_depth[y1:y2, x1:x2]
        min_raw = self._valid_min_m / self.depth_scale
        max_raw = self._valid_max_m / self.depth_scale
        valid = roi[(roi > min_raw) & (roi < max_raw)]

        if valid.size < self._min_valid_pixels:
            self._zone_history[zone_index].clear()
            return 9.99, 0.0

        # 不用普通平均值：取最近一部分像素的中位数，避免远处地面稀释近墙。
        nearest_count = max(10, int(valid.size * self._nearest_fraction))
        nearest_count = min(nearest_count, valid.size)
        nearest = np.partition(valid, nearest_count - 1)[:nearest_count]
        distance_m = float(np.median(nearest)) * self.depth_scale

        # 占比用来区别“大面积墙面”和“几个孤立噪点”。
        occupancy_raw = self._occupancy_threshold_m / self.depth_scale
        occupancy = float(np.count_nonzero(valid < occupancy_raw)) / float(valid.size)

        history = self._zone_history[zone_index]
        history.append(distance_m)
        filtered_distance = float(np.median(np.asarray(history, dtype=np.float32)))
        return filtered_distance, occupancy

    def get_obstacle_metrics(self):
        """
        返回五框避障数据：
          distances = [L2, L1, C, R1, R2]，单位米
          occupancies = 各框中小于 occupancy_threshold_m 的有效像素比例
        """
        if self._last_depth is None:
            return {
                "valid": False,
                "frame_id": self._depth_frame_id,
                "distances": [9.99] * 5,
                "occupancies": [0.0] * 5,
                "rectangles": [],
            }

        rectangles = self._roi_rectangles()
        measured = [self._measure_roi(i, rect) for i, rect in enumerate(rectangles)]
        return {
            "valid": True,
            "frame_id": self._depth_frame_id,
            "distances": [item[0] for item in measured],
            "occupancies": [item[1] for item in measured],
            "rectangles": rectangles,
        }

    def make_obstacle_debug_frame(self, metrics):
        """生成带五框、距离和占比的深度伪彩色调试画面。"""
        if self._last_depth is None:
            return self._last_color

        min_raw = self._valid_min_m / self.depth_scale
        max_raw = min(2.0, self._valid_max_m) / self.depth_scale
        clipped = np.clip(self._last_depth.astype(np.float32), min_raw, max_raw)
        normalized = 255.0 - (clipped - min_raw) * 255.0 / max(max_raw - min_raw, 1.0)
        normalized = np.clip(normalized, 0, 255).astype(np.uint8)
        depth_vis = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
        depth_vis[self._last_depth == 0] = 0

        distances = metrics["distances"]
        occupancies = metrics["occupancies"]
        for i, (x1, y1, x2, y2) in enumerate(metrics["rectangles"]):
            d = distances[i]
            occ = occupancies[i]
            if d < self._preview_turn_m and occ >= self._preview_turn_occupancy:
                color = (0, 0, 255)
            elif d < self._preview_slowdown_m and occ >= 0.04:
                color = (0, 255, 255)
            else:
                color = (0, 255, 0)
            cv2.rectangle(depth_vis, (x1, y1), (x2, y2), color, 2)
            label = f"{self._zone_names[i]} {d:.2f}m {occ * 100:.0f}%"
            cv2.putText(
                depth_vis, label, (x1 + 3, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv2.LINE_AA
            )

        cv2.putText(
            depth_vis,
            f"Depth frame={metrics['frame_id']}  red<{self._preview_turn_m:.2f}m "
            f"yellow<{self._preview_slowdown_m:.2f}m",
            (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
            (255, 255, 255), 2, cv2.LINE_AA
        )
        return depth_vis

    def get_distance_in_roi(self, roi_x_start, roi_x_end,
                             roi_y_start, roi_y_end):
        """
        在指定 ROI 内计算距离（米）
        策略：取配置比例的最近像素中值，避开远处地面背景
        """
        if self._last_depth is None:
            return 9.99

        roi = self._last_depth[roi_y_start:roi_y_end, roi_x_start:roi_x_end]
        min_raw = self._valid_min_m / self.depth_scale
        max_raw = self._valid_max_m / self.depth_scale
        valid = roi[(roi > min_raw) & (roi < max_raw)]

        if valid.size < 50:
            return 9.99

        # 兼容旧接口，同样使用配置中的近端像素比例。
        n_top = max(10, int(valid.size * self._nearest_fraction))
        n_top = min(n_top, valid.size)
        nearest = np.partition(valid, n_top - 1)[:n_top]
        median_mm = np.median(nearest)

        return float(median_mm) * self.depth_scale

    def get_front_distance(self):
        """中央前方距离（用于触发转弯）"""
        if self._last_depth is None:
            return 9.99
        h, w = self._last_depth.shape
        # 中央窄区，避开两侧
        return self.get_distance_in_roi(
            roi_x_start=int(w * 0.40),
            roi_x_end=int(w * 0.60),
            roi_y_start=int(h * 0.30),  # 上半部分（D435i 前倾，上半看更远）
            roi_y_end=int(h * 0.70),
        )

    def get_left_distance(self):
        """左前方距离"""
        if self._last_depth is None:
            return 9.99
        h, w = self._last_depth.shape
        return self.get_distance_in_roi(
            roi_x_start=int(w * 0.10),
            roi_x_end=int(w * 0.30),
            roi_y_start=int(h * 0.30),
            roi_y_end=int(h * 0.70),
        )

    def get_right_distance(self):
        """右前方距离"""
        if self._last_depth is None:
            return 9.99
        h, w = self._last_depth.shape
        return self.get_distance_in_roi(
            roi_x_start=int(w * 0.70),
            roi_x_end=int(w * 0.90),
            roi_y_start=int(h * 0.30),
            roi_y_end=int(h * 0.70),
        )

    def stop(self):
        try:
            if self.pipeline is not None:
                self.pipeline.stop()
                print("[RS] 📷 D435i 已停止")
            self._started = False
        except Exception as e:
            print(f"[RS] 停止异常: {e}")
