#ifndef DATA_TYPES_HPP
#define DATA_TYPES_HPP

#include <string>

namespace ruikang {

// 视觉与雷达传过来的多模态数据
struct VisionData {
    float line_offset = 0.0f;
    float obstacle_distance = 9.99f;
    int platform_tag = 0;
    int round_tag_frame_id = -1;   // Go2前摄成功取得的新图像帧，单调递增
    int round_tag_session_id = 0;  // State05请求清空旧圆码历史后递增
    std::string warning_sign = "NONE";
    int   warning_sign_frame_id = -1;       // 🆕 仅在 Go2 前摄成功取得新帧时递增
    int   warning_sign_session_id = 0;      // 🆕 仅在收到 reset 后递增
    bool aruco_detected = false;
    float aruco_center_x = -1.0f;  // ArUco 码中心 x（像素坐标），-1 表示未检测到
    float aruco_center_y = -1.0f;  // ArUco 码中心 y（像素坐标），-1 表示未检测到

    // ★★ 深度相机数据（D435i）★★
    // 物理基线：D435i 前倾约 45°，无障碍时地面 ≈ 0.66m
    float depth_front = 9.99f;   // 中央前方
    float depth_left  = 9.99f;   // 左前方
    float depth_right = 9.99f;   // 右前方

    // 五框避障：[far_left, left, front, right, far_right]
    // left/front/right 保留旧字段名，避免影响 State06 等已有逻辑。
    float depth_far_left  = 9.99f;
    float depth_far_right = 9.99f;
    float depth_occ_far_left  = 0.0f;  // 小于视觉端近障阈值的有效像素占比
    float depth_occ_left      = 0.0f;
    float depth_occ_front     = 0.0f;
    float depth_occ_right     = 0.0f;
    float depth_occ_far_right = 0.0f;
    bool  depth_valid = false;
    int   depth_frame_id = -1;         // 只在 D435i 成功取得新帧时递增

    // Y 视觉：双切片弯道预判（近切片 vs 远切片 ΔX）
    // >0 = 前方线偏右（预示右弯），<0 = 前方线偏左（预示左弯）
    float turn_trend = 0.0f;

    // 鸟瞰地面黑线航向：只描述方向，不描述/控制横向位置。
    // error_deg > 0 表示鸟瞰图中黑线远端位于近端右侧。
    bool  line_heading_valid = false;
    float line_heading_error_deg = 0.0f;
    float line_heading_confidence = 0.0f;
    int   line_heading_frame_id = -1;

    // 红点检测（State07 检测平台精确定位）
    bool  red_dot_detected  = false;
    float red_dot_center_x  = -1.0f;  // 红点中心 x（像素坐标），-1 表示未检测到

    // State07 red-dot docking geometry. Coordinates are compensated from the
    // D435i ground origin to the robot body/odometry origin by Python.
    bool  red_dock_valid = false;
    float red_dock_confidence = 0.0f;
    float red_dock_forward_body_m = 0.0f;
    float red_dock_left_body_m = 0.0f;
    float red_dock_tangent_deg = 0.0f;
    float red_dock_path_to_red_m = 0.0f;
    float red_dock_curve_span_m = 0.0f;
    float red_dock_curve_rms_m = 0.0f;
    float red_dock_plane_rms_m = 0.0f;
    int   red_dock_frame_id = -1;

    // ★ 5.12 新增：视觉端直角弯检测（vision_py 三切片 ROI 断层跳变）
    bool  is_sharp_turn     = false;

    // State09 终点白条：D435i 中央黑线被横向白条中断的视觉候选。
    // C++ 仅在不同 white_bar_frame_id 上连续确认，避免控制循环重复计数。
    bool  white_bar_detected  = false;
    float white_bar_center_y  = -1.0f;
    float white_bar_confidence = 0.0f;
    int   white_bar_frame_id  = -1;

    // State09 blue finish-zone telemetry.  Third-stage testing is read-only:
    // these fields are logged but never used to command or stop the robot.
    bool  blue_zone_valid = false;
    bool  blue_zone_candidate = false;
    bool  blue_zone_usable = false;
    bool  blue_zone_full = false;
    float blue_zone_confidence = 0.0f;
    float blue_zone_forward_m = 0.0f;       // camera-ground origin
    float blue_zone_left_body_m = 0.0f;     // camera-left offset compensated
    float blue_zone_left_camera_m = 0.0f;
    float blue_zone_axis_deg = 0.0f;        // undirected axis in [-90, 90)
    float blue_zone_observed_length_m = 0.0f;
    float blue_zone_observed_width_m = 0.0f;
    float blue_zone_length_visible_ratio = 0.0f;
    float blue_zone_width_visible_ratio = 0.0f;
    float blue_zone_completion_uncertainty_m = 0.0f;
    std::string blue_zone_completion_mode = "NONE/NONE";
    std::string blue_zone_clip_edges = "NONE";
    int   blue_zone_frame_id = -1;
};

} // namespace ruikang

#endif // DATA_TYPES_HPP
