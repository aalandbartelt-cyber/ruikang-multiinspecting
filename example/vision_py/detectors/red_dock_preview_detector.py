# -*- coding: utf-8 -*-
"""Preview-only RGB-D geometry for the State07 red-dot docking experiment.

This module deliberately does not control the robot and does not replace the
legacy red-dot trigger.  It estimates three quantities that will be needed by
the later closed-loop State07 implementation:

* the red-dot position on the fitted ground plane;
* the black-track tangent at the red dot;
* an approximate centre-line arc length from the body origin to the red dot.

The ground-plane implementation is shared with the proven State09 blue-zone
detector so the coordinate convention stays identical: +forward and +left.
"""

import math

import cv2
import numpy as np

from detectors.blue_zone_detector import (
    _fit_ground_plane,
    _project_pixels_to_ground,
)


def _clip(value, low, high):
    return max(low, min(high, value))


def _invalid(reason, red_mask=None, curve_mask=None):
    return {
        "valid": False,
        "reason": str(reason),
        "confidence": 0.0,
        "red_detected": False,
        "red_confidence": 0.0,
        "red_pixel": None,
        "red_radius_px": 0.0,
        "red_forward_camera_m": 0.0,
        "red_forward_body_m": 0.0,
        "red_left_camera_m": 0.0,
        "red_left_body_m": 0.0,
        "curve_tangent_deg": 0.0,
        "path_to_red_m": 0.0,
        "curve_span_m": 0.0,
        "curve_rms_m": 0.0,
        "plane_rms_m": 0.0,
        "red_mask": red_mask,
        "curve_mask": curve_mask,
        "skeleton_pixels": None,
        "fit_pixels": None,
        "tangent_pixels": None,
    }


def _red_mask(frame, cfg):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    s_min = int(cfg.get("red_s_min", 100))
    v_min = int(cfg.get("red_v_min", 100))
    h1_max = int(cfg.get("red_h1_max", 10))
    h2_min = int(cfg.get("red_h2_min", 160))
    mask = cv2.bitwise_or(
        cv2.inRange(hsv, np.array([0, s_min, v_min]),
                    np.array([h1_max, 255, 255])),
        cv2.inRange(hsv, np.array([h2_min, s_min, v_min]),
                    np.array([180, 255, 255])),
    )
    kernel_size = max(3, int(cfg.get("red_close_kernel", 5)) | 1)
    kernel = np.ones((kernel_size, kernel_size), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def _best_red_component(mask, cfg):
    contours_info = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = contours_info[-2]
    best = None
    min_area = float(cfg.get("min_red_area_px", 500.0))
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if area < min_area:
            continue
        perimeter = float(cv2.arcLength(contour, True))
        if perimeter <= 1.0:
            continue
        (cx, cy), radius = cv2.minEnclosingCircle(contour)
        circle_area = math.pi * radius * radius
        fill_ratio = area / max(circle_area, 1.0)
        circularity = 4.0 * math.pi * area / (perimeter * perimeter)
        _x, _y, width, height = cv2.boundingRect(contour)
        aspect = float(width) / max(float(height), 1.0)
        if not (float(cfg.get("red_aspect_min", 0.50))
                <= aspect <= float(cfg.get("red_aspect_max", 1.90))):
            continue
        if circularity < float(cfg.get("red_min_circularity", 0.48)):
            continue
        if fill_ratio < float(cfg.get("red_min_fill", 0.55)):
            continue

        area_score = _clip(area / float(cfg.get("good_red_area_px", 2200.0)),
                           0.0, 1.0)
        circle_score = _clip(
            (circularity - float(cfg.get("red_min_circularity", 0.48)))
            / 0.40, 0.0, 1.0)
        fill_score = _clip(
            (fill_ratio - float(cfg.get("red_min_fill", 0.55)))
            / 0.35, 0.0, 1.0)
        confidence = 0.35 * area_score + 0.35 * circle_score + 0.30 * fill_score
        candidate = {
            "contour": contour,
            "center": (int(round(cx)), int(round(cy))),
            "radius": float(radius),
            "confidence": float(confidence),
            "area": area,
        }
        if best is None or candidate["confidence"] > best["confidence"]:
            best = candidate
    return best


def _black_track_component(frame, red_mask, red, cfg):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    threshold = int(cfg.get("black_threshold", 72))
    black = cv2.inRange(gray, 0, threshold)
    height, width = black.shape
    roi = np.zeros_like(black)
    x1 = int(width * float(cfg.get("roi_x_start", 0.02)))
    x2 = int(width * float(cfg.get("roi_x_end", 0.98)))
    y1 = int(height * float(cfg.get("roi_y_start", 0.18)))
    y2 = int(height * float(cfg.get("roi_y_end", 0.98)))
    roi[max(0, y1):min(height, y2), max(0, x1):min(width, x2)] = 255
    black = cv2.bitwise_and(black, roi)

    # Restore the black band hidden by the red marker, then close small cracks.
    repair = max(int(round(red["radius"] * 1.20)),
                 int(cfg.get("red_repair_radius_px", 18)))
    cv2.circle(black, red["center"], repair, 255, -1)
    black = cv2.bitwise_or(black, cv2.bitwise_and(red_mask, roi))
    open_size = max(1, int(cfg.get("black_open_kernel", 3)) | 1)
    close_size = max(3, int(cfg.get("black_close_kernel", 13)) | 1)
    black = cv2.morphologyEx(
        black, cv2.MORPH_OPEN,
        np.ones((open_size, open_size), np.uint8))
    black = cv2.morphologyEx(
        black, cv2.MORPH_CLOSE,
        np.ones((close_size, close_size), np.uint8))

    count, labels, stats, _centroids = cv2.connectedComponentsWithStats(
        black, connectivity=8)
    if count <= 1:
        return None

    cx, cy = red["center"]
    sample_radius = max(3, int(red["radius"] * 0.50))
    yy1, yy2 = max(0, cy - sample_radius), min(height, cy + sample_radius + 1)
    xx1, xx2 = max(0, cx - sample_radius), min(width, cx + sample_radius + 1)
    local_labels = labels[yy1:yy2, xx1:xx2]
    label_values, label_counts = np.unique(
        local_labels[local_labels > 0], return_counts=True)
    label = 0
    if label_values.size:
        label = int(label_values[int(np.argmax(label_counts))])
    else:
        # Conservative fallback: choose the nearest sufficiently large component.
        best_distance = None
        min_component_area = int(cfg.get("min_curve_component_area_px", 1800))
        for index in range(1, count):
            if int(stats[index, cv2.CC_STAT_AREA]) < min_component_area:
                continue
            left = int(stats[index, cv2.CC_STAT_LEFT])
            top = int(stats[index, cv2.CC_STAT_TOP])
            comp_w = int(stats[index, cv2.CC_STAT_WIDTH])
            comp_h = int(stats[index, cv2.CC_STAT_HEIGHT])
            dx = max(left - cx, 0, cx - (left + comp_w - 1))
            dy = max(top - cy, 0, cy - (top + comp_h - 1))
            distance = dx * dx + dy * dy
            if best_distance is None or distance < best_distance:
                best_distance = distance
                label = index

    if label <= 0:
        return None
    if int(stats[label, cv2.CC_STAT_AREA]) < int(
            cfg.get("min_curve_component_area_px", 1800)):
        return None
    return np.where(labels == label, 255, 0).astype(np.uint8)


def _morphological_skeleton(mask, cfg):
    scale = float(cfg.get("skeleton_scale", 0.50))
    scale = _clip(scale, 0.30, 1.0)
    if scale < 0.999:
        work = cv2.resize(mask, None, fx=scale, fy=scale,
                          interpolation=cv2.INTER_NEAREST)
    else:
        work = mask.copy()
    work = np.where(work > 0, 255, 0).astype(np.uint8)
    skeleton = np.zeros_like(work)
    element = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    max_iterations = int(cfg.get("skeleton_max_iterations", 100))
    for _ in range(max_iterations):
        opened = cv2.morphologyEx(work, cv2.MORPH_OPEN, element)
        skeleton = cv2.bitwise_or(skeleton, cv2.subtract(work, opened))
        work = cv2.erode(work, element)
        if cv2.countNonZero(work) == 0:
            break
    if scale < 0.999:
        skeleton = cv2.resize(skeleton, (mask.shape[1], mask.shape[0]),
                              interpolation=cv2.INTER_NEAREST)
    ys, xs = np.nonzero(skeleton)
    if xs.size == 0:
        return np.empty((0, 2), dtype=np.int32)
    step = max(1, int(cfg.get("curve_sample_step", 3)))
    return np.column_stack((xs[::step], ys[::step])).astype(np.int32)


def _robust_quadratic(points, red_point, cfg):
    center = np.median(points, axis=0)
    centered = points - center
    covariance = np.cov(centered.T)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    axis = eigenvectors[:, int(np.argmax(eigenvalues))].astype(np.float64)
    if axis[0] < 0.0:  # Orient the path toward robot-forward.
        axis = -axis
    normal = np.asarray([-axis[1], axis[0]], dtype=np.float64)
    s_all = np.dot(centered, axis)
    n_all = np.dot(centered, normal)

    radius = float(cfg.get("curve_fit_radius_m", 1.30))
    around_red = np.linalg.norm(points - red_point[None, :], axis=1) <= radius
    if np.count_nonzero(around_red) >= int(cfg.get("min_curve_points", 30)):
        s = s_all[around_red]
        n = n_all[around_red]
    else:
        s, n = s_all, n_all
    if s.size < int(cfg.get("min_curve_points", 30)):
        return None, "curve metric points insufficient"

    inliers = np.ones(s.size, dtype=bool)
    coefficients = None
    for _ in range(4):
        if np.count_nonzero(inliers) < int(cfg.get("min_curve_points", 30)):
            return None, "curve fit inliers insufficient"
        coefficients = np.polyfit(s[inliers], n[inliers], 2)
        residual = n - np.polyval(coefficients, s)
        median = float(np.median(residual[inliers]))
        mad = float(np.median(np.abs(residual[inliers] - median)))
        limit = max(float(cfg.get("curve_inlier_floor_m", 0.025)),
                    float(cfg.get("curve_inlier_mad_scale", 3.0))
                    * 1.4826 * mad)
        inliers = np.abs(residual - median) <= limit

    residual = n[inliers] - np.polyval(coefficients, s[inliers])
    rms = float(np.sqrt(np.mean(np.square(residual))))
    low, high = np.percentile(s[inliers], [3.0, 97.0])
    span = float(high - low)
    red_s = float(np.dot(red_point - center, axis))
    derivative = 2.0 * float(coefficients[0]) * red_s \
        + float(coefficients[1])
    tangent = axis + derivative * normal
    tangent /= max(float(np.linalg.norm(tangent)), 1.0e-6)
    if tangent[0] < 0.0:
        tangent = -tangent
    tangent_deg = math.degrees(math.atan2(tangent[1], tangent[0]))

    # Body origin is behind the camera ground origin.  Find the closest point
    # on a modestly extrapolated curve, then integrate to the red-dot station.
    body_origin = np.asarray([
        -float(cfg.get("camera_forward_offset_m", 0.270)), 0.0
    ], dtype=np.float64)
    search_low = min(float(low), red_s) - float(
        cfg.get("curve_start_extrapolation_m", 0.35))
    search_high = max(float(high), red_s) + 0.05
    search_s = np.linspace(search_low, search_high, 300)
    search_n = np.polyval(coefficients, search_s)
    search_points = center + search_s[:, None] * axis \
        + search_n[:, None] * normal
    start_index = int(np.argmin(np.linalg.norm(
        search_points - body_origin[None, :], axis=1)))
    start_s = float(search_s[start_index])
    integration_s = np.linspace(start_s, red_s, 200)
    integration_derivative = 2.0 * float(coefficients[0]) \
        * integration_s + float(coefficients[1])
    arc = float(abs(np.trapz(
        np.sqrt(1.0 + np.square(integration_derivative)), integration_s)))

    fit_s = np.linspace(float(low), float(high), 120)
    fit_n = np.polyval(coefficients, fit_s)
    fit_points = center + fit_s[:, None] * axis \
        + fit_n[:, None] * normal
    return {
        "center": center,
        "axis": axis,
        "normal": normal,
        "coefficients": coefficients,
        "red_s": red_s,
        "tangent": tangent,
        "tangent_deg": float(tangent_deg),
        "path_to_red_m": arc,
        "span_m": span,
        "rms_m": rms,
        "fit_ground_points": fit_points.astype(np.float32),
    }, ""


def _ground_to_pixels(points, intrinsics, plane):
    points = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    camera_points = plane["origin"][None, :] \
        + points[:, 0:1] * plane["forward_axis"][None, :] \
        - points[:, 1:2] * plane["right_axis"][None, :]
    z = camera_points[:, 2]
    valid = np.isfinite(z) & (z > 1.0e-4)
    output = np.full((points.shape[0], 2), -1, dtype=np.int32)
    output[valid, 0] = np.rint(
        camera_points[valid, 0] / z[valid] * float(intrinsics["fx"])
        + float(intrinsics["ppx"])).astype(np.int32)
    output[valid, 1] = np.rint(
        camera_points[valid, 1] / z[valid] * float(intrinsics["fy"])
        + float(intrinsics["ppy"])).astype(np.int32)
    return output


def detect_red_dock_preview(color_frame, depth_raw, depth_scale,
                            intrinsics, cfg):
    if not bool(cfg.get("enabled", True)):
        return _invalid("disabled")
    if color_frame is None or color_frame.size == 0:
        return _invalid("no color frame")

    red_mask = _red_mask(color_frame, cfg)
    red = _best_red_component(red_mask, cfg)
    if red is None:
        return _invalid("no red dot", red_mask=red_mask)

    result = _invalid("metric geometry pending", red_mask=red_mask)
    result.update({
        "red_detected": True,
        "red_confidence": float(red["confidence"]),
        "red_pixel": red["center"],
        "red_radius_px": float(red["radius"]),
    })
    if depth_raw is None or intrinsics is None:
        result["reason"] = "depth or intrinsics unavailable"
        return result

    plane, plane_reason = _fit_ground_plane(
        depth_raw, depth_scale, intrinsics, cfg)
    if plane is None:
        result["reason"] = plane_reason
        return result
    result["plane_rms_m"] = float(plane["rms"])

    red_ground = _project_pixels_to_ground(
        np.asarray([red["center"][0]]),
        np.asarray([red["center"][1]]), intrinsics, plane)
    if red_ground.shape[0] != 1:
        result["reason"] = "red ray does not intersect ground"
        return result
    red_ground = red_ground[0].astype(np.float64)
    result.update({
        "red_forward_camera_m": float(red_ground[0]),
        "red_forward_body_m": float(
            red_ground[0] + float(cfg.get("camera_forward_offset_m", 0.270))),
        "red_left_camera_m": float(red_ground[1]),
        "red_left_body_m": float(
            red_ground[1] + float(cfg.get("camera_left_offset_m", 0.041))),
    })

    component = _black_track_component(color_frame, red_mask, red, cfg)
    result["curve_mask"] = component
    if component is None:
        result["reason"] = "black component at red dot unavailable"
        return result
    skeleton_pixels = _morphological_skeleton(component, cfg)
    result["skeleton_pixels"] = skeleton_pixels
    if skeleton_pixels.shape[0] < int(cfg.get("min_curve_points", 30)):
        result["reason"] = "curve skeleton insufficient"
        return result

    curve_ground = _project_pixels_to_ground(
        skeleton_pixels[:, 0], skeleton_pixels[:, 1], intrinsics, plane)
    if curve_ground.shape[0] < int(cfg.get("min_curve_points", 30)):
        result["reason"] = "curve ground points insufficient"
        return result
    finite = np.all(np.isfinite(curve_ground), axis=1)
    geometry_limit = float(cfg.get("ground_geometry_limit_m", 3.0))
    finite &= (np.abs(curve_ground[:, 0]) <= geometry_limit)
    finite &= (np.abs(curve_ground[:, 1]) <= geometry_limit)
    curve_ground = curve_ground[finite]

    fit, fit_reason = _robust_quadratic(
        curve_ground.astype(np.float64), red_ground, cfg)
    if fit is None:
        result["reason"] = fit_reason
        return result

    fit_pixels = _ground_to_pixels(
        fit["fit_ground_points"], intrinsics, plane)
    result["fit_pixels"] = fit_pixels
    tangent_length = float(cfg.get("tangent_preview_length_m", 0.35))
    red_curve_point = red_ground
    tangent_points = np.row_stack((
        red_curve_point - 0.5 * tangent_length * fit["tangent"],
        red_curve_point + 0.5 * tangent_length * fit["tangent"],
    ))
    result["tangent_pixels"] = _ground_to_pixels(
        tangent_points, intrinsics, plane)

    span_score = _clip(
        fit["span_m"] / float(cfg.get("good_curve_span_m", 0.65)), 0.0, 1.0)
    rms_scale = max(float(cfg.get("curve_rms_scale_m", 0.055)), 1.0e-3)
    fit_score = math.exp(-fit["rms_m"] / rms_scale)
    plane_scale = max(float(cfg.get("plane_rms_scale_m", 0.012)), 1.0e-3)
    plane_score = math.exp(-float(plane["rms"]) / plane_scale)
    confidence = float(red["confidence"]) * (
        0.40 * span_score + 0.40 * fit_score + 0.20 * plane_score)
    valid = bool(
        fit["span_m"] >= float(cfg.get("min_curve_span_m", 0.25))
        and fit["rms_m"] <= float(cfg.get("max_curve_rms_m", 0.085))
        and confidence >= float(cfg.get("min_confidence", 0.45))
    )
    result.update({
        "valid": valid,
        "reason": "ok" if valid else "curve quality below threshold",
        "confidence": confidence,
        "curve_tangent_deg": float(fit["tangent_deg"]),
        "path_to_red_m": float(fit["path_to_red_m"]),
        "curve_span_m": float(fit["span_m"]),
        "curve_rms_m": float(fit["rms_m"]),
    })
    return result


class RedDockPreviewDetector:
    """Small wrapper kept for future temporal filtering and world locking."""

    def __init__(self, config=None):
        self.config = config or {}

    def detect(self, color_frame, depth_raw, depth_scale, intrinsics):
        return detect_red_dock_preview(
            color_frame, depth_raw, depth_scale, intrinsics, self.config)


def draw_red_dock_preview(frame, result, config=None):
    if frame is None:
        return None
    config = config or {}
    output = frame.copy()
    curve_mask = result.get("curve_mask")
    if curve_mask is not None and bool(config.get("preview_mask", True)):
        overlay = np.zeros_like(output)
        overlay[curve_mask > 0] = (180, 70, 0)
        output = cv2.addWeighted(
            output, 1.0, overlay,
            float(config.get("preview_mask_alpha", 0.22)), 0.0)

    skeleton = result.get("skeleton_pixels")
    if skeleton is not None and skeleton.shape[0] > 0:
        for x, y in skeleton[::max(1, skeleton.shape[0] // 220)]:
            if 0 <= x < output.shape[1] and 0 <= y < output.shape[0]:
                output[int(y), int(x)] = (255, 255, 0)

    fit_pixels = result.get("fit_pixels")
    if fit_pixels is not None:
        in_frame = (
            (fit_pixels[:, 0] >= 0) & (fit_pixels[:, 0] < output.shape[1])
            & (fit_pixels[:, 1] >= 0) & (fit_pixels[:, 1] < output.shape[0]))
        points = fit_pixels[in_frame]
        if points.shape[0] >= 2:
            cv2.polylines(output, [points.reshape(-1, 1, 2)], False,
                          (0, 255, 255), 3, cv2.LINE_AA)

    red_pixel = result.get("red_pixel")
    if red_pixel is not None:
        radius = max(6, int(round(result.get("red_radius_px", 8.0))))
        cv2.circle(output, red_pixel, radius,
                   (0, 255, 0) if result.get("valid") else (0, 165, 255),
                   3, cv2.LINE_AA)
        cv2.drawMarker(output, red_pixel, (0, 0, 255),
                       cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA)

    tangent = result.get("tangent_pixels")
    if tangent is not None and np.all(tangent >= 0):
        cv2.arrowedLine(output, tuple(tangent[0]), tuple(tangent[1]),
                        (255, 0, 255), 3, cv2.LINE_AA, tipLength=0.18)

    # Only replace the bottom status area once a red candidate exists.  With no
    # red dot, the established blue-zone/line-heading preview remains untouched.
    if not result.get("red_detected", False):
        return output
    lines = [
        "RED_DOCK_PREVIEW {} conf={:.2f} reason={}".format(
            "OK" if result.get("valid") else "INVALID",
            float(result.get("confidence", 0.0)), result.get("reason", "")),
        "red: Fbody={:+.3f}m Lbody={:+.3f}m  Fcam={:+.3f}m Lcam={:+.3f}m".format(
            float(result.get("red_forward_body_m", 0.0)),
            float(result.get("red_left_body_m", 0.0)),
            float(result.get("red_forward_camera_m", 0.0)),
            float(result.get("red_left_camera_m", 0.0))),
        "curve: tangent={:+.2f}deg arc_to_red={:.3f}m span={:.3f}m".format(
            float(result.get("curve_tangent_deg", 0.0)),
            float(result.get("path_to_red_m", 0.0)),
            float(result.get("curve_span_m", 0.0))),
        "quality: curve_rms={:.3f}m plane_rms={:.3f}m  PREVIEW ONLY".format(
            float(result.get("curve_rms_m", 0.0)),
            float(result.get("plane_rms_m", 0.0))),
    ]
    panel_height = 29 * len(lines) + 8
    top = max(0, output.shape[0] - panel_height)
    cv2.rectangle(output, (0, top),
                  (output.shape[1], output.shape[0]), (0, 0, 0), -1)
    for index, line in enumerate(lines):
        color = ((80, 255, 80) if result.get("valid") else (0, 180, 255)) \
            if index == 0 else (255, 255, 255)
        cv2.putText(output, line, (10, top + 24 + 29 * index),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2, cv2.LINE_AA)
    return output
