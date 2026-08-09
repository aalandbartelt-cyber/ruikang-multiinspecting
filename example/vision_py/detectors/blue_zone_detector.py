# -*- coding: utf-8 -*-
"""
D435i 蓝色启停区 RGB-D 预览检测。

本模块当前只做视觉测量和调试叠加，不向 C++ 发送字段，也不控制机器人。
坐标约定：
  - forward_m > 0：蓝区中心位于机器人前方
  - left_m    > 0：蓝区中心位于机器人左侧
  - axis_deg  > 0：蓝区长轴从机器人前方向左旋转
长轴是无方向直线，因此角度统一到 [-90, 90)。
"""

import math
from collections import deque

import cv2
import numpy as np


def _clip(value, low, high):
    return max(low, min(high, value))


def _axis_angle_deg(angle):
    """将无方向长轴角归一化到 [-90, 90)。"""
    while angle >= 90.0:
        angle -= 180.0
    while angle < -90.0:
        angle += 180.0
    return float(angle)


def _axis_delta_deg(angle, reference):
    return _axis_angle_deg(angle - reference)


def _invalid(reason, mask=None):
    return {
        "valid": False,
        "pixel_valid": False,
        "metric_valid": False,
        "stable": False,
        "usable_candidate": False,
        "usable": False,
        "reason": str(reason),
        "confidence": 0.0,
        "mask": mask,
        "pixel_corners": None,
        "pixel_center": None,
        "pixel_axis_points": None,
        "center_forward_m": 0.0,
        "center_left_m": 0.0,
        "axis_deg": 0.0,
        "length_m": 0.0,
        "width_m": 0.0,
        "plane_rms_m": 0.0,
        "depth_fraction": 0.0,
        "full_visible": False,
        "history_count": 0,
        "center_std_m": 0.0,
        "axis_std_deg": 0.0,
        "size_std_m": 0.0,
    }


def _deproject(depth_raw, depth_scale, intrinsics, xs, ys):
    z = depth_raw[ys, xs].astype(np.float32) * float(depth_scale)
    x = (xs.astype(np.float32) - float(intrinsics["ppx"])) \
        / float(intrinsics["fx"]) * z
    y = (ys.astype(np.float32) - float(intrinsics["ppy"])) \
        / float(intrinsics["fy"]) * z
    return np.column_stack((x, y, z)).astype(np.float32)


def _project_pixels_to_ground(xs, ys, intrinsics, plane):
    """Intersect color-camera rays with the fitted ground plane.

    Unlike deprojecting only pixels that have valid blue-surface depth, this
    keeps the complete RGB contour geometry even when the low-texture blue mat
    has sparse or uneven D435i depth.
    """
    xs = np.asarray(xs, dtype=np.float32).reshape(-1)
    ys = np.asarray(ys, dtype=np.float32).reshape(-1)
    if xs.size == 0:
        return np.empty((0, 2), dtype=np.float32)

    rays = np.column_stack((
        (xs - float(intrinsics["ppx"])) / float(intrinsics["fx"]),
        (ys - float(intrinsics["ppy"])) / float(intrinsics["fy"]),
        np.ones_like(xs),
    )).astype(np.float32)

    normal = plane["normal"]
    denominator = np.dot(rays, normal)
    numerator = float(np.dot(plane["origin"], normal))
    valid = np.abs(denominator) > 1.0e-6
    distance = np.zeros_like(denominator, dtype=np.float32)
    distance[valid] = numerator / denominator[valid]
    valid &= np.isfinite(distance) & (distance > 0.0)
    if not np.any(valid):
        return np.empty((0, 2), dtype=np.float32)

    points = rays[valid] * distance[valid, None]
    relative = points - plane["origin"]
    right = np.dot(relative, plane["right_axis"])
    forward = np.dot(relative, plane["forward_axis"])
    left = -right
    return np.column_stack((forward, left)).astype(np.float32)


def _complete_axis_extent(
        observed_min, observed_max, expected_size,
        clipped_min, clipped_max, cfg, axis_name):
    """Complete one rectangle axis from its known physical size.

    A single clipped side can be reconstructed from the opposite visible side.
    If both sides are clipped, keep the observed midpoint but expose the
    remaining center uncertainty so that heavily cropped frames are rejected.
    """
    observed_size = float(observed_max - observed_min)
    expected_size = max(float(expected_size), 1.0e-3)
    visible_ratio = observed_size / expected_size
    min_visible_ratio = float(cfg.get(
        "usable_min_{}_visible_ratio".format(axis_name), 0.65))
    max_oversize_m = float(cfg.get("usable_max_oversize_m", 0.080))
    trigger_m = float(cfg.get("completion_trigger_m", 0.020))

    valid = bool(
        visible_ratio >= min_visible_ratio
        and observed_size <= expected_size + max_oversize_m
    )
    missing_m = max(0.0, expected_size - observed_size)
    observed_center = 0.5 * float(observed_min + observed_max)
    center = observed_center
    mode = "NONE"
    uncertainty_m = 0.0

    if missing_m > trigger_m:
        if clipped_min and not clipped_max:
            center = float(observed_max) - 0.5 * expected_size
            mode = "MIN"
        elif clipped_max and not clipped_min:
            center = float(observed_min) + 0.5 * expected_size
            mode = "MAX"
        elif clipped_min and clipped_max:
            center = observed_center
            mode = "BOTH"
            uncertainty_m = 0.5 * missing_m
        else:
            # A substantially undersized contour without a matching ROI clip
            # cannot be safely interpreted as the competition rectangle.
            mode = "UNEXPLAINED"
            valid = False

    return {
        "center": float(center),
        "observed_size": observed_size,
        "visible_ratio": float(min(visible_ratio, 1.0)),
        "mode": mode,
        "uncertainty_m": float(uncertainty_m),
        "valid": valid,
    }


def _fit_ground_plane(depth_raw, depth_scale, intrinsics, cfg):
    h, w = depth_raw.shape[:2]
    y1 = int(h * float(cfg.get("plane_roi_y_start", 0.22)))
    y2 = int(h * float(cfg.get("plane_roi_y_end", 0.96)))
    x1 = int(w * float(cfg.get("plane_roi_x_start", 0.04)))
    x2 = int(w * float(cfg.get("plane_roi_x_end", 0.96)))
    step = max(3, int(cfg.get("plane_sample_step", 8)))

    yy, xx = np.mgrid[y1:y2:step, x1:x2:step]
    xs = xx.reshape(-1)
    ys = yy.reshape(-1)
    raw = depth_raw[ys, xs]
    z = raw.astype(np.float32) * float(depth_scale)
    valid = (
        (raw > 0)
        & (z >= float(cfg.get("depth_min_m", 0.20)))
        & (z <= float(cfg.get("depth_max_m", 2.50)))
    )
    xs = xs[valid]
    ys = ys[valid]
    if xs.size < int(cfg.get("plane_min_points", 350)):
        return None, "ground points insufficient"

    points = _deproject(depth_raw, depth_scale, intrinsics, xs, ys)
    inliers = np.ones(points.shape[0], dtype=bool)
    threshold = float(cfg.get("plane_inlier_threshold_m", 0.025))

    # 地面占据画面主体，使用迭代 SVD 并剔除离群点比逐帧重型 RANSAC 更轻。
    normal = None
    centroid = None
    for _ in range(3):
        fit_points = points[inliers]
        if fit_points.shape[0] < int(cfg.get("plane_min_points", 350)):
            return None, "ground inliers insufficient"
        centroid = np.mean(fit_points, axis=0)
        centered = fit_points - centroid
        _u, _s, vh = np.linalg.svd(centered, full_matrices=False)
        normal = vh[-1].astype(np.float32)
        normal /= max(float(np.linalg.norm(normal)), 1.0e-6)
        residuals = np.abs(np.dot(points - centroid, normal))
        inliers = residuals <= threshold

    fit_points = points[inliers]
    centroid = np.mean(fit_points, axis=0)
    centered = fit_points - centroid
    _u, _s, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1].astype(np.float32)
    normal /= max(float(np.linalg.norm(normal)), 1.0e-6)
    residuals = np.abs(np.dot(fit_points - centroid, normal))
    rms = float(np.sqrt(np.mean(np.square(residuals))))

    # 原点取相机光心到地面的垂足。
    plane_d = -float(np.dot(normal, centroid))
    origin = (-plane_d * normal).astype(np.float32)

    camera_right = np.asarray([1.0, 0.0, 0.0], dtype=np.float32)
    right_axis = camera_right - normal * float(np.dot(camera_right, normal))
    right_norm = float(np.linalg.norm(right_axis))
    if right_norm < 1.0e-4:
        return None, "ground right axis degenerate"
    right_axis /= right_norm
    if float(np.dot(right_axis, camera_right)) < 0.0:
        right_axis = -right_axis

    camera_forward = np.asarray([0.0, 0.0, 1.0], dtype=np.float32)
    forward_axis = camera_forward - normal * float(np.dot(camera_forward, normal))
    forward_axis -= right_axis * float(np.dot(forward_axis, right_axis))
    forward_norm = float(np.linalg.norm(forward_axis))
    if forward_norm < 1.0e-4:
        return None, "ground forward axis degenerate"
    forward_axis /= forward_norm
    if float(np.dot(forward_axis, camera_forward)) < 0.0:
        forward_axis = -forward_axis

    return {
        "normal": normal,
        "centroid": centroid.astype(np.float32),
        "origin": origin,
        "right_axis": right_axis.astype(np.float32),
        "forward_axis": forward_axis.astype(np.float32),
        "rms": rms,
        "inlier_ratio": float(fit_points.shape[0]) / float(points.shape[0]),
        "threshold": threshold,
    }, ""


def _pixel_blue_mask(color_frame, cfg):
    hsv = cv2.cvtColor(color_frame, cv2.COLOR_BGR2HSV)
    lower = np.asarray([
        int(cfg.get("h_min", 88)),
        int(cfg.get("s_min", 45)),
        int(cfg.get("v_min", 30)),
    ], dtype=np.uint8)
    upper = np.asarray([
        int(cfg.get("h_max", 135)),
        int(cfg.get("s_max", 255)),
        int(cfg.get("v_max", 255)),
    ], dtype=np.uint8)
    mask = cv2.inRange(hsv, lower, upper)

    h, w = mask.shape
    roi = np.zeros_like(mask)
    x1 = int(w * float(cfg.get("roi_x_start", 0.02)))
    x2 = int(w * float(cfg.get("roi_x_end", 0.98)))
    y1 = int(h * float(cfg.get("roi_y_start", 0.10)))
    y2 = int(h * float(cfg.get("roi_y_end", 0.98)))
    roi[y1:y2, x1:x2] = 255
    mask = cv2.bitwise_and(mask, roi)

    open_size = max(1, int(cfg.get("open_kernel", 5)))
    close_size = max(1, int(cfg.get("close_kernel", 19)))
    if open_size % 2 == 0:
        open_size += 1
    if close_size % 2 == 0:
        close_size += 1
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_size, open_size)),
    )
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_CLOSE,
        cv2.getStructuringElement(cv2.MORPH_RECT, (close_size, close_size)),
    )
    return mask


def detect_blue_zone(color_frame, depth_raw, depth_scale, intrinsics, cfg):
    if not bool(cfg.get("enabled", True)):
        return _invalid("disabled")
    if color_frame is None or color_frame.size == 0:
        return _invalid("no color frame")

    mask = _pixel_blue_mask(color_frame, cfg)
    contours_info = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = contours_info[-2]
    if not contours:
        return _invalid("no blue component", mask)

    contour = max(contours, key=cv2.contourArea)
    contour_area = float(cv2.contourArea(contour))
    h, w = mask.shape
    area_ratio = contour_area / float(max(h * w, 1))
    if area_ratio < float(cfg.get("min_area_ratio", 0.012)):
        return _invalid("blue area too small", mask)

    hull = cv2.convexHull(contour)
    pixel_rect = cv2.minAreaRect(hull)
    (pcx, pcy), (rect_w, rect_h), _rect_angle = pixel_rect
    pixel_rect_area = max(float(rect_w * rect_h), 1.0)
    rectangularity = _clip(contour_area / pixel_rect_area, 0.0, 1.0)
    pixel_corners = cv2.boxPoints(pixel_rect).astype(np.int32)

    # Judge clipping from the real blue contour against the configured RGB
    # search ROI.  The perspective min-area rectangle can legitimately extend
    # close to (or beyond) the image edge even when the contour itself is fully
    # visible, so its synthetic corners must not participate in this decision.
    border = int(cfg.get("full_visible_border_px", 4))
    roi_x1 = int(w * float(cfg.get("roi_x_start", 0.02)))
    roi_x2 = int(w * float(cfg.get("roi_x_end", 0.98)))
    roi_y1 = int(h * float(cfg.get("roi_y_start", 0.10)))
    roi_y2 = int(h * float(cfg.get("roi_y_end", 0.98)))
    contour_points = contour.reshape(-1, 2)
    visibility_margins_px = (
        int(np.min(contour_points[:, 0])) - roi_x1,
        (roi_x2 - 1) - int(np.max(contour_points[:, 0])),
        int(np.min(contour_points[:, 1])) - roi_y1,
        (roi_y2 - 1) - int(np.max(contour_points[:, 1])),
    )
    full_visible = bool(min(visibility_margins_px) >= border)

    # 像素长轴仅用于没有深度时的预览箭头。
    edges = np.roll(pixel_corners, -1, axis=0) - pixel_corners
    edge_lengths = np.linalg.norm(edges.astype(np.float32), axis=1)
    longest_index = int(np.argmax(edge_lengths))
    pixel_axis = edges[longest_index].astype(np.float32)
    pixel_axis /= max(float(np.linalg.norm(pixel_axis)), 1.0)
    pixel_half = 0.38 * float(edge_lengths[longest_index])
    pixel_axis_points = (
        (int(round(pcx - pixel_axis[0] * pixel_half)),
         int(round(pcy - pixel_axis[1] * pixel_half))),
        (int(round(pcx + pixel_axis[0] * pixel_half)),
         int(round(pcy + pixel_axis[1] * pixel_half))),
    )

    base = {
        "valid": False,
        "pixel_valid": True,
        "metric_valid": False,
        "stable": False,
        "usable_candidate": False,
        "usable": False,
        "reason": "RGB rectangle only",
        "confidence": 0.0,
        "mask": mask,
        "pixel_corners": pixel_corners,
        "pixel_center": (int(round(pcx)), int(round(pcy))),
        "pixel_axis_points": pixel_axis_points,
        "center_forward_m": 0.0,
        "center_left_m": 0.0,
        "axis_deg": 0.0,
        "length_m": 0.0,
        "width_m": 0.0,
        "plane_rms_m": 0.0,
        "depth_fraction": 0.0,
        "full_visible": full_visible,
        "visibility_margins_px": visibility_margins_px,
        "area_ratio": area_ratio,
        "rectangularity": rectangularity,
        "history_count": 0,
        "center_std_m": 0.0,
        "axis_std_deg": 0.0,
        "size_std_m": 0.0,
    }

    if depth_raw is None or intrinsics is None:
        base["reason"] = "RGB OK, no aligned depth/intrinsics"
        return base

    plane, plane_reason = _fit_ground_plane(
        depth_raw, depth_scale, intrinsics, cfg)
    if plane is None:
        base["reason"] = "RGB OK, " + plane_reason
        return base

    sample_step = max(1, int(cfg.get("blue_sample_step", 3)))
    ys, xs = np.nonzero(mask)
    if xs.size == 0:
        base["reason"] = "blue mask empty after morphology"
        return base
    xs = xs[::sample_step]
    ys = ys[::sample_step]
    raw = depth_raw[ys, xs]
    z = raw.astype(np.float32) * float(depth_scale)
    valid_depth = (
        (raw > 0)
        & (z >= float(cfg.get("depth_min_m", 0.20)))
        & (z <= float(cfg.get("depth_max_m", 2.50)))
    )
    total_sampled = max(int(xs.size), 1)
    xs = xs[valid_depth]
    ys = ys[valid_depth]
    if xs.size < int(cfg.get("blue_min_depth_points", 120)):
        base["depth_fraction"] = float(xs.size) / float(total_sampled)
        base["reason"] = "RGB OK, blue depth points insufficient"
        return base

    blue_points = _deproject(
        depth_raw, depth_scale, intrinsics, xs, ys)
    plane_residual = np.abs(np.dot(
        blue_points - plane["centroid"], plane["normal"]))
    on_ground = plane_residual <= float(
        cfg.get("blue_ground_tolerance_m", 0.035))
    blue_points = blue_points[on_ground]
    depth_fraction = float(blue_points.shape[0]) / float(total_sampled)
    base["depth_fraction"] = depth_fraction
    base["plane_rms_m"] = float(plane["rms"])
    if blue_points.shape[0] < int(cfg.get("blue_min_depth_points", 120)):
        base["reason"] = "RGB OK, blue points not on ground"
        return base

    # Geometry comes from the complete RGB contour projected onto the fitted
    # ground plane.  Do not use PCA over valid blue depth pixels here: D435i
    # depth holes on the low-texture mat are spatially uneven and can rotate a
    # PCA axis by tens of degrees after a pure lateral translation.
    contour_xy = contour.reshape(-1, 2)
    ground_boundary = _project_pixels_to_ground(
        contour_xy[:, 0], contour_xy[:, 1], intrinsics, plane)
    if ground_boundary.shape[0] < 4:
        base["reason"] = "RGB OK, contour-to-ground projection insufficient"
        return base

    geometry_limit = float(cfg.get("ground_geometry_limit_m", 3.50))
    geometry_valid = (
        np.isfinite(ground_boundary).all(axis=1)
        & (ground_boundary[:, 0] > 0.02)
        & (ground_boundary[:, 0] < geometry_limit)
        & (np.abs(ground_boundary[:, 1]) < geometry_limit)
    )
    ground_boundary = ground_boundary[geometry_valid]
    if ground_boundary.shape[0] < 4:
        base["reason"] = "RGB OK, projected contour outside ground limits"
        return base

    ground_hull = cv2.convexHull(
        ground_boundary.reshape(-1, 1, 2)).reshape(-1, 2)
    ground_rect = cv2.minAreaRect(
        ground_hull.reshape(-1, 1, 2).astype(np.float32))
    metric_corners = cv2.boxPoints(ground_rect).astype(np.float32)
    metric_edges = np.roll(metric_corners, -1, axis=0) - metric_corners
    metric_edge_lengths = np.linalg.norm(metric_edges, axis=1)
    longest_metric_edge = int(np.argmax(metric_edge_lengths))
    long_axis = metric_edges[longest_metric_edge].astype(np.float32)
    length_m = float(metric_edge_lengths[longest_metric_edge])
    long_axis /= max(length_m, 1.0e-6)
    width_m = float(metric_edge_lengths[(longest_metric_edge + 1) % 4])
    if width_m > length_m:
        length_m, width_m = width_m, length_m
        long_axis = metric_edges[
            (longest_metric_edge + 1) % 4].astype(np.float32)
        long_axis /= max(length_m, 1.0e-6)

    short_axis = np.asarray(
        [-long_axis[1], long_axis[0]], dtype=np.float32)
    long_projection = np.dot(ground_boundary, long_axis)
    short_projection = np.dot(ground_boundary, short_axis)
    observed_long_min = float(np.min(long_projection))
    observed_long_max = float(np.max(long_projection))
    observed_short_min = float(np.min(short_projection))
    observed_short_max = float(np.max(short_projection))

    # Classify each touched image-ROI edge by which metric rectangle endpoint
    # it cuts.  This works for either sign of the undirected long axis and also
    # remains valid when the dog has a moderate yaw error.
    clipped_long_min = False
    clipped_long_max = False
    clipped_short_min = False
    clipped_short_max = False
    clipped_roi_edges = []
    edge_masks = (
        ("L", contour_xy[:, 0] <= roi_x1 + border),
        ("R", contour_xy[:, 0] >= roi_x2 - 1 - border),
        ("T", contour_xy[:, 1] <= roi_y1 + border),
        ("B", contour_xy[:, 1] >= roi_y2 - 1 - border),
    )
    long_mid = 0.5 * (observed_long_min + observed_long_max)
    short_mid = 0.5 * (observed_short_min + observed_short_max)
    for edge_label, edge_mask in edge_masks:
        if not np.any(edge_mask):
            continue
        edge_ground = _project_pixels_to_ground(
            contour_xy[edge_mask, 0], contour_xy[edge_mask, 1],
            intrinsics, plane)
        if edge_ground.shape[0] == 0:
            continue
        clipped_roi_edges.append(edge_label)
        edge_long = float(np.median(np.dot(edge_ground, long_axis)))
        edge_short = float(np.median(np.dot(edge_ground, short_axis)))
        if edge_long <= long_mid:
            clipped_long_min = True
        else:
            clipped_long_max = True
        if edge_short <= short_mid:
            clipped_short_min = True
        else:
            clipped_short_max = True

    expected_length_m = float(cfg.get("expected_length_m", 0.715))
    expected_width_m = float(cfg.get("expected_width_m", 0.500))
    long_completion = _complete_axis_extent(
        observed_long_min, observed_long_max, expected_length_m,
        clipped_long_min, clipped_long_max, cfg, "length")
    short_completion = _complete_axis_extent(
        observed_short_min, observed_short_max, expected_width_m,
        clipped_short_min, clipped_short_max, cfg, "width")

    center_ground_camera = (
        long_axis * float(long_completion["center"])
        + short_axis * float(short_completion["center"])
    ).astype(np.float32)
    camera_left_offset_m = float(cfg.get("camera_left_offset_m", 0.041))
    center_ground_body = center_ground_camera.copy()
    center_ground_body[1] += camera_left_offset_m

    model_half_length = 0.5 * expected_length_m
    model_half_width = 0.5 * expected_width_m
    metric_corners = np.asarray([
        center_ground_camera
            - long_axis * model_half_length - short_axis * model_half_width,
        center_ground_camera
            + long_axis * model_half_length - short_axis * model_half_width,
        center_ground_camera
            + long_axis * model_half_length + short_axis * model_half_width,
        center_ground_camera
            - long_axis * model_half_length + short_axis * model_half_width,
    ], dtype=np.float32)
    axis_deg = _axis_angle_deg(math.degrees(
        math.atan2(float(long_axis[1]), float(long_axis[0]))))

    plane_score = _clip(
        1.0 - float(plane["rms"])
        / max(float(cfg.get("plane_inlier_threshold_m", 0.025)), 1.0e-3),
        0.0, 1.0)
    area_score = _clip(
        area_ratio / max(float(cfg.get("good_area_ratio", 0.08)), 1.0e-3),
        0.0, 1.0)
    depth_score = _clip(
        depth_fraction / max(float(cfg.get("good_depth_fraction", 0.55)), 1.0e-3),
        0.0, 1.0)
    confidence = (
        0.25 * area_score
        + 0.25 * rectangularity
        + 0.25 * depth_score
        + 0.25 * plane_score
    )

    size_valid = (
        float(cfg.get("min_length_m", 0.35)) <= length_m
        <= float(cfg.get("max_length_m", 2.50))
        and float(cfg.get("min_width_m", 0.25)) <= width_m
        <= float(cfg.get("max_width_m", 1.80))
        and length_m / max(width_m, 1.0e-3)
        >= float(cfg.get("min_aspect_ratio", 1.05))
    )
    geometry_ok = (
        confidence >= float(cfg.get("min_confidence", 0.50))
        and size_valid
    )
    length_error_m = abs(length_m - expected_length_m)
    width_error_m = abs(width_m - expected_width_m)
    max_completion_uncertainty_m = float(
        cfg.get("usable_max_completion_uncertainty_m", 0.040))
    completion_uncertainty_m = max(
        float(long_completion["uncertainty_m"]),
        float(short_completion["uncertainty_m"]))
    usable_completion = bool(
        long_completion["valid"]
        and short_completion["valid"]
        and completion_uncertainty_m <= max_completion_uncertainty_m
    )
    usable_candidate = bool(
        geometry_ok
        and usable_completion
        and confidence
            >= float(cfg.get("usable_min_confidence", 0.80))
        and float(plane["rms"])
            <= float(cfg.get("usable_max_plane_rms_m", 0.012))
    )
    valid = geometry_ok

    base.update({
        "valid": bool(valid),
        "metric_valid": True,
        "reason": (
            "OK_FULL" if usable_candidate and full_visible
            else "OK_PARTIAL_USABLE" if usable_candidate
            else "metric OK, physical size not usable"
            if geometry_ok
            else "metric confidence/size check failed"
        ),
        "usable_candidate": usable_candidate,
        "usable": False,
        "confidence": float(confidence),
        "center_forward_m": float(center_ground_body[0]),
        "center_left_m": float(center_ground_body[1]),
        "center_forward_camera_m": float(center_ground_camera[0]),
        "center_left_camera_m": float(center_ground_camera[1]),
        "camera_left_offset_m": camera_left_offset_m,
        "axis_deg": float(axis_deg),
        "length_m": float(length_m),
        "width_m": float(width_m),
        "model_length_m": expected_length_m,
        "model_width_m": expected_width_m,
        "expected_length_m": expected_length_m,
        "expected_width_m": expected_width_m,
        "length_error_m": float(length_error_m),
        "width_error_m": float(width_error_m),
        "length_visible_ratio": float(long_completion["visible_ratio"]),
        "width_visible_ratio": float(short_completion["visible_ratio"]),
        "long_completion_mode": str(long_completion["mode"]),
        "short_completion_mode": str(short_completion["mode"]),
        "completion_uncertainty_m": completion_uncertainty_m,
        "clipped_roi_edges": "/".join(clipped_roi_edges) or "NONE",
        "metric_corners": metric_corners,
        "geometry_source": "ground_contour_rect",
        "plane_rms_m": float(plane["rms"]),
        "ground_inlier_ratio": float(plane["inlier_ratio"]),
    })
    return base


class BlueZoneDetector:
    def __init__(self, config=None):
        self.config = config or {}
        self.history = deque(maxlen=max(
            3, int(self.config.get("temporal_window", 7))))

    def detect(self, color_frame, depth_raw, depth_scale, intrinsics):
        result = detect_blue_zone(
            color_frame, depth_raw, depth_scale, intrinsics, self.config)
        if result.get("usable_candidate", False):
            self.history.append({
                "forward": float(result["center_forward_m"]),
                "left": float(result["center_left_m"]),
                "angle": float(result["axis_deg"]),
                "length": float(result["length_m"]),
                "width": float(result["width_m"]),
            })
        else:
            # A partial rectangle may remain usable, but a frame that fails the
            # confidence/known-size checks must not inherit an old stable pose.
            self.history.clear()

        result["history_count"] = len(self.history)
        if not self.history:
            return result

        reference_angle = self.history[-1]["angle"]
        unwrapped_angles = [
            reference_angle + _axis_delta_deg(item["angle"], reference_angle)
            for item in self.history
        ]
        forward_values = np.asarray(
            [item["forward"] for item in self.history], dtype=np.float32)
        left_values = np.asarray(
            [item["left"] for item in self.history], dtype=np.float32)
        angle_values = np.asarray(unwrapped_angles, dtype=np.float32)
        length_values = np.asarray(
            [item["length"] for item in self.history], dtype=np.float32)
        width_values = np.asarray(
            [item["width"] for item in self.history], dtype=np.float32)

        result["filtered_forward_m"] = float(np.median(forward_values))
        result["filtered_left_m"] = float(np.median(left_values))
        result["filtered_axis_deg"] = _axis_angle_deg(
            float(np.median(angle_values)))
        result["filtered_length_m"] = float(np.median(length_values))
        result["filtered_width_m"] = float(np.median(width_values))
        result["center_std_m"] = float(max(
            np.std(forward_values), np.std(left_values)))
        result["axis_std_deg"] = float(np.std(angle_values))
        result["size_std_m"] = float(max(
            np.std(length_values), np.std(width_values)))
        result["stable"] = bool(
            result.get("usable_candidate", False)
            and len(self.history)
                >= int(self.config.get("stable_history_frames", 5))
            and result["center_std_m"]
                <= float(self.config.get("stable_center_std_m", 0.03))
            and result["axis_std_deg"]
                <= float(self.config.get("stable_axis_std_deg", 2.0))
            and result["size_std_m"]
                <= float(self.config.get("stable_size_std_m", 0.05))
        )
        result["usable"] = bool(result["stable"])
        return result


def draw_blue_zone_debug(frame, result, config=None):
    if frame is None:
        return None
    config = config or {}
    output = frame.copy()
    mask = result.get("mask")
    if mask is not None and bool(config.get("preview_mask", True)):
        overlay = np.zeros_like(output)
        overlay[mask > 0] = (255, 0, 180)
        output = cv2.addWeighted(
            output, 1.0, overlay,
            float(config.get("preview_mask_alpha", 0.24)), 0.0)

    corners = result.get("pixel_corners")
    status_color = (0, 255, 0) if result.get("valid") else (0, 165, 255)
    if corners is not None:
        cv2.polylines(output, [corners], True, status_color, 3, cv2.LINE_AA)
        for index, point in enumerate(corners):
            point_tuple = (int(point[0]), int(point[1]))
            cv2.circle(output, point_tuple, 6, (0, 255, 255), -1)
            cv2.putText(
                output, "B{}".format(index), (point_tuple[0] + 5, point_tuple[1] - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)

    center = result.get("pixel_center")
    if center is not None:
        cv2.drawMarker(
            output, center, (255, 255, 255),
            cv2.MARKER_CROSS, 24, 2, cv2.LINE_AA)

    axis_points = result.get("pixel_axis_points")
    if axis_points is not None:
        cv2.arrowedLine(
            output, axis_points[0], axis_points[1],
            (0, 255, 255), 3, cv2.LINE_AA, tipLength=0.12)

    h, _w = output.shape[:2]
    history_count = int(result.get("history_count", 0))
    state = "STABLE" if result.get("usable") else (
        "OK" if result.get("valid") else "INVALID")
    lines = [
        "BLUE {} conf={:.2f} hist={}".format(
            state,
            float(result.get("confidence", 0.0)),
            history_count,
        ),
        "coverage: full={} usable={} candidate={}".format(
            int(bool(result.get("full_visible", False))),
            int(bool(result.get("usable", False))),
            int(bool(result.get("usable_candidate", False))),
        ),
    ]
    margins = result.get("visibility_margins_px")
    if margins is not None and not result.get("full_visible", False):
        lines.append(
            "ROI margin L/R/T/B={}/{}/{}/{}px (need >= {}px)".format(
                int(margins[0]), int(margins[1]),
                int(margins[2]), int(margins[3]),
                int(config.get("full_visible_border_px", 4)),
            )
        )

    if result.get("metric_valid", False):
        forward = float(result.get(
            "filtered_forward_m", result.get("center_forward_m", 0.0)))
        left = float(result.get(
            "filtered_left_m", result.get("center_left_m", 0.0)))
        angle = float(result.get(
            "filtered_axis_deg", result.get("axis_deg", 0.0)))
        length = float(result.get(
            "filtered_length_m", result.get("length_m", 0.0)))
        width = float(result.get(
            "filtered_width_m", result.get("width_m", 0.0)))
        left_camera = float(result.get(
            "center_left_camera_m", left))
        lines.extend([
            "center: Fcam={:+.3f}m Lbody={:+.3f}m Lcam={:+.3f}m".format(
                forward, left, left_camera),
            "long-axis[RECT]={:+.2f}deg observed={:.3f} x {:.3f}m".format(
                angle, length, width),
            "model={:.3f}x{:.3f}m complete={}/{} clip={} visible={:.0f}%/{:.0f}%".format(
                float(result.get("model_length_m", 0.0)),
                float(result.get("model_width_m", 0.0)),
                result.get("long_completion_mode", "NONE"),
                result.get("short_completion_mode", "NONE"),
                result.get("clipped_roi_edges", "NONE"),
                100.0 * float(result.get("length_visible_ratio", 0.0)),
                100.0 * float(result.get("width_visible_ratio", 0.0)),
            ),
            "std: center={:.3f}m angle={:.2f}deg size={:.3f}m plane={:.3f}m".format(
                float(result.get("center_std_m", 0.0)),
                float(result.get("axis_std_deg", 0.0)),
                float(result.get("size_std_m", 0.0)),
                float(result.get("plane_rms_m", 0.0)),
            ),
        ])
    else:
        lines.append("metric unavailable: {}".format(
            result.get("reason", "unknown")))

    block_height = 27 * len(lines) + 12
    top = max(0, h - block_height)
    cv2.rectangle(output, (0, top), (output.shape[1], h), (0, 0, 0), -1)
    for index, line in enumerate(lines):
        cv2.putText(
            output, line, (10, top + 24 + index * 27),
            cv2.FONT_HERSHEY_SIMPLEX, 0.57,
            (80, 255, 80) if index == 0 and result.get("valid")
            else (255, 255, 255),
            2, cv2.LINE_AA)
    return output
