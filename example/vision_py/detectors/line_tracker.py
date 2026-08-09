# -*- coding: utf-8 -*-
import cv2
import numpy as np

_llog_cnt = 0  # 璋冭瘯鏃ュ織璁℃暟鍣?

def find_line_offset(frame, threshold=60):
    """
    涓夊垏鐗囬鍒ゅ杩?+ 鐩磋寮娴嬶紙5.12鐗堬級
    杩斿洖: (immediate_offset, turn_trend, is_sharp_turn)
    """
    # 1. 棰勫鐞?
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    _, thresh = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY_INV)

    height, width = thresh.shape
    center_x = width // 2

    # ---------------------------------------------------------
    # 2. 鍐呴儴宸ュ叿鍑芥暟锛氳绠楁寚瀹氬尯鍩熺殑榛戠嚎璐ㄥ績 X 鍧愭爣
    # ---------------------------------------------------------
    def get_roi_center(y_start_percent, y_end_percent, crop_ratio=0.10):
        y_top = int(height * y_start_percent)
        y_bottom = int(height * y_end_percent)
        crop = int(width * crop_ratio)
        roi = thresh[y_top:y_bottom, crop:width - crop]

        M = cv2.moments(roi)
        if M["m00"] > 0:
            return int(M["m10"] / M["m00"]) + crop
        return None

    # ---------------------------------------------------------
    # 3. 涓夊垏鐗囬噰鏍?
    # ---------------------------------------------------------
    # 杩戠锛堣剼涓?80%-100%锛夛細鐢ㄤ簬缁存寔褰撳墠骞宠　
    x_near = get_roi_center(0.80, 1.0)
    # 涓锛?0%-75%锛夛細鐢ㄤ簬寮亾瓒嬪娍
    x_mid  = get_roi_center(0.50, 0.75)
    # 杩滅锛?0%-45%锛夛細鐢ㄤ簬棰勫垽鐩磋寮紙涓庤繎娈典腑娈靛悓涓€瑁佸壀锛屾帓闄よ竟缂樺櫔鐐癸級
    x_far  = get_roi_center(0.20, 0.45)

    # ---------------------------------------------------------
    # 4. 甯歌宸＄嚎杈撳嚭
    # ---------------------------------------------------------
    immediate_offset = (x_near - center_x) if x_near is not None else 0
    turn_trend = (x_mid - x_near) if (x_near is not None and x_mid is not None) else 0

    # ---------------------------------------------------------
    # 5. 鈽?鐩磋寮娴嬶細浠呭彸鍋忔柟鍚戯紝杩戔啋杩滆烦鍙?> 150px
    # ---------------------------------------------------------
    sharp_dx_threshold = 80
    sharp_far_right_threshold = center_x + 60
    sharp_mid_right_threshold = center_x + 80
    dx = None
    is_sharp_turn = False
    if x_near is not None and x_far is not None:
        dx = x_far - x_near          # >0=鍋忓彸(鍙宠浆)  <0=鍋忓乏(宸﹁浆)
        if dx > sharp_dx_threshold and x_far > sharp_far_right_threshold:
            is_sharp_turn = True
    elif x_far is None and x_mid is not None:
        dx = x_mid - center_x
        if x_mid > sharp_mid_right_threshold:
            is_sharp_turn = True

    # 璋冭瘯鏃ュ織锛堟瘡10甯ф墦鍗皒鍊硷紝鏂逛究瑙傚療瀹為檯鏁版嵁锛?
    global _llog_cnt
    _llog_cnt += 1
    if _llog_cnt % 10 == 0:
        print(f"[TRACK] near={x_near} mid={x_mid} far={x_far} dx={dx} sharp={is_sharp_turn}")

    # 鍙鍖栵紙浠呬緵鏈湴璋冭瘯锛?
    if x_near: cv2.circle(frame, (x_near, int(height*0.90)), 7, (0, 255, 0), -1)
    if x_mid:  cv2.circle(frame, (x_mid,  int(height*0.62)), 7, (255, 255, 0), -1)
    if x_far:  cv2.circle(frame, (x_far,  int(height*0.32)), 7, (0, 0, 255), -1)

    return float(immediate_offset), float(turn_trend), bool(is_sharp_turn)
