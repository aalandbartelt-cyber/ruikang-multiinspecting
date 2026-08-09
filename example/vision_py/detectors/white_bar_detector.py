# -*- coding: utf-8 -*-
"""终点白条障碍检测：黑线中断 + 高亮白条候选。

相机画面中引导黑线从图像上方延伸至下方。横贯赛道的白色条状障碍
会遮住黑线，形成“中间一段黑线消失、上下仍有黑线”的稳定特征。
白色地面本身不作为单独触发条件，只用来排除黑线断裂处的暗噪声。
"""

import cv2
import numpy as np


def _defaults():
    return {
        "enabled": True,
        "scan_x_start": 0.30,
        "scan_x_end": 0.70,
        "scan_y_start": 0.18,
        "scan_y_end": 0.82,
        "min_black_pixels_per_row": 10,
        "min_gap_height_px": 8,
        "max_gap_height_px": 70,
        "context_rows": 16,
        "min_context_line_ratio": 0.60,
        "white_value_min": 150,
        "white_saturation_max": 90,
        "min_white_fraction": 0.55,
        "target_y_ratio": 0.55,
        "min_confidence": 0.62,
    }


def detect_white_bar_on_line(frame, black_threshold=60, detector_config=None):
    """返回白条候选结果。

    结果中的 ``detected`` 仅表示本帧候选；C++ State09 仍会对不同相机帧
    做连续确认，确认后才开始短距离盲走。
    """
    result = {
        "detected": False,
        "center_y": -1.0,
        "confidence": 0.0,
        "gap_top": -1,
        "gap_bottom": -1,
        "scan_x0": 0,
        "scan_x1": 0,
        "source_width": 0,
        "source_height": 0,
    }
    if frame is None or frame.size == 0:
        return result

    cfg = _defaults()
    if detector_config:
        cfg.update(detector_config)
    if not cfg["enabled"]:
        return result

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    height, width = gray.shape
    result["source_width"] = width
    result["source_height"] = height

    x0 = max(0, min(width - 1, int(width * cfg["scan_x_start"])))
    x1 = max(x0 + 1, min(width, int(width * cfg["scan_x_end"])))
    y0 = max(0, min(height - 1, int(height * cfg["scan_y_start"])))
    y1 = max(y0 + 1, min(height, int(height * cfg["scan_y_end"])))
    result["scan_x0"] = x0
    result["scan_x1"] = x1

    # 黑线在该纵向走廊内每一行应有足够多黑像素；白条遮挡处则会出现空洞。
    black_mask = gray[y0:y1, x0:x1] < int(black_threshold)
    black_counts = np.count_nonzero(black_mask, axis=1)
    line_present = black_counts >= int(cfg["min_black_pixels_per_row"])

    # 白色只做辅助确认：低饱和、高亮。白色地面不能单独触发检测。
    white_mask = (
        (hsv[y0:y1, x0:x1, 1] <= int(cfg["white_saturation_max"]))
        & (hsv[y0:y1, x0:x1, 2] >= int(cfg["white_value_min"]))
    )

    min_gap = int(cfg["min_gap_height_px"])
    max_gap = int(cfg["max_gap_height_px"])
    context = int(cfg["context_rows"])
    min_context_line = float(cfg["min_context_line_ratio"])
    min_white = float(cfg["min_white_fraction"])
    target_y = float(cfg["target_y_ratio"]) * height

    best = None
    row = 0
    while row < line_present.size:
        if line_present[row]:
            row += 1
            continue

        gap_start = row
        while row < line_present.size and not line_present[row]:
            row += 1
        gap_end = row
        gap_height = gap_end - gap_start
        if gap_height < min_gap or gap_height > max_gap:
            continue
        if gap_start < context or gap_end + context > line_present.size:
            continue

        before_ratio = float(np.mean(line_present[gap_start - context:gap_start]))
        after_ratio = float(np.mean(line_present[gap_end:gap_end + context]))
        # Walking vibration and motion blur can break one or two context rows.
        # Keep both black-line sides mandatory, but do not require nearly every
        # row to be perfect.
        if (before_ratio < min_context_line
                or after_ratio < min_context_line):
            continue

        white_fraction = float(np.mean(white_mask[gap_start:gap_end, :]))
        if white_fraction < min_white:
            continue

        # 上下黑线连续性为主，白色比例为辅；优先取接近预期观察区域的候选。
        continuity = 0.5 * (before_ratio + after_ratio)
        gap_cleanliness = 1.0 - min(
            1.0,
            float(np.mean(black_counts[gap_start:gap_end]))
            / max(1.0, float(cfg["min_black_pixels_per_row"]))
        )
        white_score = min(
            1.0,
            (white_fraction - min_white) / max(1e-6, 1.0 - min_white)
        )
        confidence = 0.55 * continuity + 0.25 * gap_cleanliness + 0.20 * white_score
        center_y = y0 + 0.5 * (gap_start + gap_end)
        score = confidence - 0.12 * abs(center_y - target_y) / max(1.0, height)
        candidate = (score, confidence, center_y, y0 + gap_start, y0 + gap_end)
        if best is None or candidate[0] > best[0]:
            best = candidate

    if best is not None:
        _, confidence, center_y, gap_top, gap_bottom = best
        result.update({
            "detected": confidence >= float(cfg["min_confidence"]),
            "center_y": float(center_y),
            "confidence": float(confidence),
            "gap_top": int(gap_top),
            "gap_bottom": int(gap_bottom),
        })
    return result


def draw_white_bar_debug(frame, result):
    """在 D435i 调试画面上标注扫描走廊与本帧候选。"""
    if frame is None or frame.size == 0:
        return frame
    out = frame.copy()
    src_w = max(1, int(result.get("source_width", out.shape[1])))
    src_h = max(1, int(result.get("source_height", out.shape[0])))
    scale_x = float(out.shape[1]) / src_w
    scale_y = float(out.shape[0]) / src_h
    x0 = int(result.get("scan_x0", 0) * scale_x)
    x1 = int(result.get("scan_x1", 0) * scale_x)
    if x1 > x0:
        cv2.rectangle(out, (x0, 0), (x1, out.shape[0] - 1), (255, 180, 0), 1)
    if result.get("gap_top", -1) >= 0:
        color = (0, 255, 0) if result.get("detected", False) else (0, 180, 255)
        y0 = int(result["gap_top"] * scale_y)
        y1 = int(result["gap_bottom"] * scale_y)
        cv2.rectangle(out, (x0, y0), (x1, y1), color, 2)
        text = "WHITE_BAR %.2f y=%.0f" % (
            float(result.get("confidence", 0.0)),
            float(result.get("center_y", -1.0)),
        )
        cv2.putText(out, text, (max(4, x0 - 10), max(20, y0 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 2, cv2.LINE_AA)
    return out
