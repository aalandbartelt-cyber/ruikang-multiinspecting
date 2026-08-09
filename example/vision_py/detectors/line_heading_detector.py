# -*- coding: utf-8 -*-
"""Bird's-eye black-line heading estimator for the State03 -> State04 exit.

This detector intentionally does not use the line's horizontal position.
Only the fitted direction in a perspective-corrected ground view is exposed
to the controller, so a robot that is parallel but left/right of the tape is
not commanded to move toward the tape centre.
"""

import math

import cv2
import numpy as np


def _normalised_points(points, width, height):
    default = [
        [0.33, 0.30],
        [0.67, 0.30],
        [0.92, 0.95],
        [0.08, 0.95],
    ]
    if not isinstance(points, list) or len(points) != 4:
        points = default
    try:
        result = np.asarray(
            [[float(p[0]) * width, float(p[1]) * height] for p in points],
            dtype=np.float32,
        )
    except (TypeError, ValueError, IndexError):
        result = np.asarray(
            [[p[0] * width, p[1] * height] for p in default],
            dtype=np.float32,
        )
    return result


def _wrap_heading_degrees(angle):
    while angle > 90.0:
        angle -= 180.0
    while angle < -90.0:
        angle += 180.0
    return angle


def _detect_line_heading_view(
    frame,
    threshold=60,
    detector_config=None,
    source_points_config=None,
    mode="MAIN",
    transform_source_points_config=None,
    horizontal_padding=0,
):
    """Run one bird's-eye heading estimate with the requested source polygon.

    Positive ``angle_deg`` means the far end of the line lies to the right of
    its near end. ``error_deg`` is angle minus the configurable camera target.
    """

    cfg = detector_config or {}
    result = {
        "valid": False,
        "angle_deg": 0.0,
        "error_deg": 0.0,
        "confidence": 0.0,
        "source_points": None,
        "debug_bird": None,
        "mode": mode,
    }
    if frame is None or frame.size == 0:
        return result

    height, width = frame.shape[:2]
    base_out_width = max(160, int(cfg.get("output_width", 400)))
    out_height = max(200, int(cfg.get("output_height", 480)))
    source_points = _normalised_points(
        source_points_config,
        width,
        height,
    )
    transform_source_points = _normalised_points(
        (
            transform_source_points_config
            if transform_source_points_config is not None
            else source_points_config
        ),
        width,
        height,
    )
    destination_points = np.asarray(
        [
            [0.0, 0.0],
            [float(base_out_width - 1), 0.0],
            [float(base_out_width - 1), float(out_height - 1)],
            [0.0, float(out_height - 1)],
        ],
        dtype=np.float32,
    )
    transform = cv2.getPerspectiveTransform(
        transform_source_points,
        destination_points,
    )

    padding = max(0, int(horizontal_padding))
    out_width = base_out_width + 2 * padding
    warp_input = frame
    if padding > 0:
        # Keep the MAIN metric calibration and only enlarge its output canvas.
        # Re-warping a wider trapezoid to the same 400 px width compresses the
        # heading angle and makes a large yaw error look almost parallel.
        translation = np.asarray(
            [
                [1.0, 0.0, float(padding)],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        transform = translation @ transform

        # The blue fallback polygon remains the actual search region. Painting
        # everything else white prevents black image borders/background from
        # becoming a false connected component on the padded canvas.
        search_mask = np.zeros((height, width), dtype=np.uint8)
        polygon = np.round(source_points).astype(np.int32).reshape((-1, 1, 2))
        cv2.fillPoly(search_mask, [polygon], 255)
        warp_input = frame.copy()
        warp_input[search_mask == 0] = (255, 255, 255)

    bird = cv2.warpPerspective(
        warp_input,
        transform,
        (out_width, out_height),
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(255, 255, 255),
    )

    gray = cv2.cvtColor(bird, cv2.COLOR_BGR2GRAY)
    _, black_mask = cv2.threshold(
        gray,
        int(cfg.get("black_threshold", threshold)),
        255,
        cv2.THRESH_BINARY_INV,
    )

    roi_start = float(cfg.get("roi_y_start", 0.08))
    roi_end = float(cfg.get("roi_y_end", 0.96))
    y_start = int(np.clip(roi_start, 0.0, 0.95) * out_height)
    y_end = int(np.clip(roi_end, 0.05, 1.0) * out_height)
    if y_end <= y_start:
        y_start, y_end = 0, out_height
    black_mask[:y_start, :] = 0
    black_mask[y_end:, :] = 0

    kernel_size = max(1, int(cfg.get("morph_kernel", 5)))
    if kernel_size % 2 == 0:
        kernel_size += 1
    kernel = cv2.getStructuringElement(
        cv2.MORPH_RECT,
        (kernel_size, kernel_size),
    )
    black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_CLOSE, kernel)
    black_mask = cv2.morphologyEx(black_mask, cv2.MORPH_OPEN, kernel)

    count, labels, stats, _centroids = cv2.connectedComponentsWithStats(
        black_mask,
        connectivity=8,
    )
    min_area = max(50, int(cfg.get("min_component_area", 500)))
    min_span = max(30, int(cfg.get("min_vertical_span_px", 120)))
    best_label = -1
    best_score = -1.0
    for label in range(1, count):
        area = int(stats[label, cv2.CC_STAT_AREA])
        span = int(stats[label, cv2.CC_STAT_HEIGHT])
        if area < min_area or span < min_span:
            continue
        # No centre-x term: lateral line position must not influence selection.
        score = float(span) * math.sqrt(float(area))
        if score > best_score:
            best_score = score
            best_label = label

    debug_bird = bird.copy()
    result["source_points"] = source_points
    result["debug_bird"] = debug_bird
    if best_label < 0:
        cv2.putText(
            debug_bird,
            "HEADING INVALID: no long black component",
            (8, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )
        return result

    selected = labels == best_label
    ys, xs = np.nonzero(selected)
    points = np.column_stack((xs, ys)).astype(np.float32)
    if points.shape[0] < min_area:
        return result

    # Fit the centre of the tape at every image row. Using every black pixel
    # makes a wide but perfectly straight tape look "noisy", because half of
    # the tape width is incorrectly counted as a line-fit residual.
    row_counts = np.bincount(ys, minlength=out_height).astype(np.float32)
    row_x_sums = np.bincount(
        ys,
        weights=xs.astype(np.float32),
        minlength=out_height,
    )
    centre_rows = np.flatnonzero(row_counts > 0)
    centre_xs = row_x_sums[centre_rows] / row_counts[centre_rows]
    centre_points = np.column_stack((centre_xs, centre_rows)).astype(np.float32)
    if centre_points.shape[0] < min_span:
        return result

    line = cv2.fitLine(centre_points, cv2.DIST_L1, 0, 0.01, 0.01)
    vx, vy, x0, y0 = (float(value) for value in line.reshape(-1))
    if vy > 0.0:
        vx = -vx
        vy = -vy

    angle_deg = math.degrees(math.atan2(vx, -vy))
    target_deg = float(cfg.get("target_angle_deg", 0.0))
    error_deg = _wrap_heading_degrees(angle_deg - target_deg)

    normal_x = -vy
    normal_y = vx
    residuals = np.abs(
        (centre_points[:, 0] - x0) * normal_x
        + (centre_points[:, 1] - y0) * normal_y
    )
    median_residual = float(np.median(residuals))
    vertical_span = float(ys.max() - ys.min() + 1)
    area = float(points.shape[0])

    span_confidence = min(1.0, vertical_span / max(float(min_span) * 1.6, 1.0))
    area_confidence = min(1.0, area / max(float(min_area) * 2.0, 1.0))
    residual_scale = max(4.0, float(cfg.get("residual_scale_px", 22.0)))
    straight_confidence = max(0.0, 1.0 - median_residual / residual_scale)
    confidence = float(
        (span_confidence * area_confidence * straight_confidence) ** (1.0 / 3.0)
    )

    max_abs_angle = float(cfg.get("max_abs_angle_deg", 35.0))
    min_confidence = float(cfg.get("min_confidence", 0.55))
    valid = abs(error_deg) <= max_abs_angle and confidence >= min_confidence

    result.update(
        {
            "valid": bool(valid),
            "angle_deg": float(angle_deg),
            "error_deg": float(error_deg),
            "confidence": confidence,
            "debug_bird": debug_bird,
        }
    )

    selected_overlay = np.zeros_like(debug_bird)
    selected_overlay[selected] = (0, 180, 0)
    debug_bird[:] = cv2.addWeighted(debug_bird, 0.70, selected_overlay, 0.30, 0)

    scale = float(max(out_width, out_height) * 2)
    p1 = (int(round(x0 - vx * scale)), int(round(y0 - vy * scale)))
    p2 = (int(round(x0 + vx * scale)), int(round(y0 + vy * scale)))
    clipped, clipped_p1, clipped_p2 = cv2.clipLine(
        (0, 0, out_width, out_height),
        p1,
        p2,
    )
    if clipped:
        cv2.line(
            debug_bird,
            clipped_p1,
            clipped_p2,
            (0, 255, 255) if valid else (0, 0, 255),
            3,
            cv2.LINE_AA,
        )
    cv2.putText(
        debug_bird,
        (
            f"{mode} angle={angle_deg:+.2f} "
            f"err={error_deg:+.2f} conf={confidence:.2f}"
        ),
        (8, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (0, 255, 0) if valid else (0, 0, 255),
        1,
        cv2.LINE_AA,
    )
    return result


def detect_line_heading(frame, threshold=60, detector_config=None):
    """Estimate black-line direction without using its lateral position.

    The calibrated MAIN bird's-eye view is used whenever possible. If the
    tape has moved outside that polygon because the robot heading error is
    larger, a wider FALLBACK view is tried only to recover the direction.
    """

    cfg = detector_config or {}
    if not bool(cfg.get("enabled", True)):
        return {
            "valid": False,
            "angle_deg": 0.0,
            "error_deg": 0.0,
            "confidence": 0.0,
            "source_points": None,
            "debug_bird": None,
            "mode": "DISABLED",
        }

    main_result = _detect_line_heading_view(
        frame,
        threshold,
        cfg,
        cfg.get("source_points"),
        "MAIN",
    )
    if main_result["valid"]:
        return main_result

    fallback_points = cfg.get("fallback_source_points")
    if not isinstance(fallback_points, list) or len(fallback_points) != 4:
        return main_result

    fallback_cfg = dict(cfg)
    fallback_cfg["min_component_area"] = int(
        cfg.get(
            "fallback_min_component_area",
            cfg.get("min_component_area", 500),
        )
    )
    fallback_cfg["min_vertical_span_px"] = int(
        cfg.get(
            "fallback_min_vertical_span_px",
            cfg.get("min_vertical_span_px", 120),
        )
    )
    fallback_cfg["min_confidence"] = float(
        cfg.get(
            "fallback_min_confidence",
            cfg.get("min_confidence", 0.55),
        )
    )

    return _detect_line_heading_view(
        frame,
        threshold,
        fallback_cfg,
        fallback_points,
        "WIDE",
        transform_source_points_config=cfg.get("source_points"),
        horizontal_padding=int(cfg.get("fallback_horizontal_padding_px", 320)),
    )


def draw_line_heading_debug(frame, heading):
    """Overlay source ROI and a small bird's-eye inset on the D435i preview."""

    if frame is None or heading is None:
        return frame
    output = frame
    source_points = heading.get("source_points")
    if source_points is not None:
        polygon = np.round(source_points).astype(np.int32).reshape((-1, 1, 2))
        cv2.polylines(output, [polygon], True, (255, 180, 0), 2, cv2.LINE_AA)

    valid = bool(heading.get("valid", False))
    mode = str(heading.get("mode", "MAIN"))
    cv2.putText(
        output,
        (
            f"LINE_HEAD {'OK' if valid else 'INVALID'}[{mode}] "
            f"err={heading.get('error_deg', 0.0):+.2f}deg "
            f"conf={heading.get('confidence', 0.0):.2f}"
        ),
        (12, output.shape[0] - 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 255, 0) if valid else (0, 0, 255),
        2,
        cv2.LINE_AA,
    )

    bird = heading.get("debug_bird")
    if bird is not None and bird.size > 0:
        inset_height = min(210, max(120, output.shape[0] // 2))
        inset_width = max(100, int(round(bird.shape[1] * inset_height / bird.shape[0])))
        inset = cv2.resize(bird, (inset_width, inset_height))
        x0 = max(0, output.shape[1] - inset_width - 8)
        y0 = 8
        x1 = min(output.shape[1], x0 + inset_width)
        y1 = min(output.shape[0], y0 + inset_height)
        output[y0:y1, x0:x1] = inset[: y1 - y0, : x1 - x0]
        cv2.rectangle(output, (x0, y0), (x1 - 1, y1 - 1), (255, 180, 0), 2)
    return output
