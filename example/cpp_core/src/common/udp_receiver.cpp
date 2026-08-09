#include "common/udp_receiver.hpp"
#include "common/data_types.hpp"
#include "common/json.hpp" 
#include <iostream>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>

using json = nlohmann::json;
using namespace ruikang;

UdpReceiver::UdpReceiver(int port) : running_(false) {
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) {
        std::cerr << "[UDP] Error creating socket" << std::endl;
        return;
    }

    struct sockaddr_in servaddr;
    memset(&servaddr, 0, sizeof(servaddr));
    servaddr.sin_family = AF_INET;
    servaddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1
    servaddr.sin_port = htons(port);

    if (bind(sockfd_, (const struct sockaddr *)&servaddr, sizeof(servaddr)) < 0) {
        std::cerr << "[UDP] Error binding socket" << std::endl;
    }

    // 初始化默认安全距离，后续会被 main.cpp 里的 C++ 雷达强制覆盖
    latest_data_.obstacle_distance = 9.99f;
}

UdpReceiver::~UdpReceiver() {
    stop();
    if (sockfd_ >= 0) {
        close(sockfd_);
    }
}

void UdpReceiver::start() {
    running_ = true;
    recv_thread_ = std::thread(&UdpReceiver::receiveLoop, this);
}

void UdpReceiver::stop() {
    running_ = false;
    if (recv_thread_.joinable()) {
        recv_thread_.join();
    }
}

VisionData UdpReceiver::getLatestData() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return latest_data_;
}

void UdpReceiver::receiveLoop() {
    // 五框深度和占比字段增加后包体会变大；预留空间并保留结尾 '\0'。
    char buffer[2048];
    while (running_) {
        int n = recvfrom(sockfd_, (char *)buffer, sizeof(buffer) - 1,
                         MSG_DONTWAIT, NULL, NULL);
        if (n > 0) {
            buffer[n] = '\0';

            try {
                json j = json::parse(buffer);

                std::lock_guard<std::mutex> lock(data_mutex_);

                // 视觉
                if (j.contains("line_offset"))
                    latest_data_.line_offset = j["line_offset"].get<float>();
                if (j.contains("platform_tag")) {
                    // platform_tag 可能是 int 也可能是 str（兼容）
                    auto& v = j["platform_tag"];
                    if (v.is_number())
                        latest_data_.platform_tag = v.get<int>();
                }
                if (j.contains("round_tag_frame_id"))
                    latest_data_.round_tag_frame_id =
                        j["round_tag_frame_id"].get<int>();
                if (j.contains("round_tag_session_id"))
                    latest_data_.round_tag_session_id =
                        j["round_tag_session_id"].get<int>();
                if (j.contains("warning_sign"))
                    latest_data_.warning_sign = j["warning_sign"].get<std::string>();
                if (j.contains("warning_sign_frame_id"))
                    latest_data_.warning_sign_frame_id = j["warning_sign_frame_id"].get<int>();
                if (j.contains("warning_sign_session_id"))
                    latest_data_.warning_sign_session_id = j["warning_sign_session_id"].get<int>();
                if (j.contains("aruco_detected"))
                    latest_data_.aruco_detected = j["aruco_detected"].get<bool>();
                // ArUco 码中心坐标（State04 台阶对齐用，Y 发 JSON 时需同步加字段）
                if (j.contains("aruco_center_x"))
                    latest_data_.aruco_center_x = j["aruco_center_x"].get<float>();
                if (j.contains("aruco_center_y"))
                    latest_data_.aruco_center_y = j["aruco_center_y"].get<float>();

                // ★ 深度相机字段（方案三 V2）
                if (j.contains("depth_front"))
                    latest_data_.depth_front = j["depth_front"].get<float>();
                if (j.contains("depth_left"))
                    latest_data_.depth_left  = j["depth_left"].get<float>();
                if (j.contains("depth_right"))
                    latest_data_.depth_right = j["depth_right"].get<float>();
                if (j.contains("depth_far_left"))
                    latest_data_.depth_far_left = j["depth_far_left"].get<float>();
                if (j.contains("depth_far_right"))
                    latest_data_.depth_far_right = j["depth_far_right"].get<float>();
                if (j.contains("depth_occ_far_left"))
                    latest_data_.depth_occ_far_left = j["depth_occ_far_left"].get<float>();
                if (j.contains("depth_occ_left"))
                    latest_data_.depth_occ_left = j["depth_occ_left"].get<float>();
                if (j.contains("depth_occ_front"))
                    latest_data_.depth_occ_front = j["depth_occ_front"].get<float>();
                if (j.contains("depth_occ_right"))
                    latest_data_.depth_occ_right = j["depth_occ_right"].get<float>();
                if (j.contains("depth_occ_far_right"))
                    latest_data_.depth_occ_far_right = j["depth_occ_far_right"].get<float>();
                if (j.contains("depth_valid"))
                    latest_data_.depth_valid = j["depth_valid"].get<bool>();
                if (j.contains("depth_frame_id"))
                    latest_data_.depth_frame_id = j["depth_frame_id"].get<int>();
                if (j.contains("turn_trend"))
                    latest_data_.turn_trend = j["turn_trend"].get<float>();
                if (j.contains("line_heading_valid"))
                    latest_data_.line_heading_valid = j["line_heading_valid"].get<bool>();
                if (j.contains("line_heading_error_deg"))
                    latest_data_.line_heading_error_deg = j["line_heading_error_deg"].get<float>();
                if (j.contains("line_heading_confidence"))
                    latest_data_.line_heading_confidence = j["line_heading_confidence"].get<float>();
                if (j.contains("line_heading_frame_id"))
                    latest_data_.line_heading_frame_id = j["line_heading_frame_id"].get<int>();
                if (j.contains("red_dot_detected"))
                    latest_data_.red_dot_detected = j["red_dot_detected"].get<bool>();
                if (j.contains("red_dot_center_x"))
                    latest_data_.red_dot_center_x = j["red_dot_center_x"].get<float>();
                if (j.contains("red_dock_valid"))
                    latest_data_.red_dock_valid = j["red_dock_valid"].get<bool>();
                if (j.contains("red_dock_confidence"))
                    latest_data_.red_dock_confidence = j["red_dock_confidence"].get<float>();
                if (j.contains("red_dock_forward_body_m"))
                    latest_data_.red_dock_forward_body_m = j["red_dock_forward_body_m"].get<float>();
                if (j.contains("red_dock_left_body_m"))
                    latest_data_.red_dock_left_body_m = j["red_dock_left_body_m"].get<float>();
                if (j.contains("red_dock_tangent_deg"))
                    latest_data_.red_dock_tangent_deg = j["red_dock_tangent_deg"].get<float>();
                if (j.contains("red_dock_path_to_red_m"))
                    latest_data_.red_dock_path_to_red_m = j["red_dock_path_to_red_m"].get<float>();
                if (j.contains("red_dock_curve_span_m"))
                    latest_data_.red_dock_curve_span_m = j["red_dock_curve_span_m"].get<float>();
                if (j.contains("red_dock_curve_rms_m"))
                    latest_data_.red_dock_curve_rms_m = j["red_dock_curve_rms_m"].get<float>();
                if (j.contains("red_dock_plane_rms_m"))
                    latest_data_.red_dock_plane_rms_m = j["red_dock_plane_rms_m"].get<float>();
                if (j.contains("red_dock_frame_id"))
                    latest_data_.red_dock_frame_id = j["red_dock_frame_id"].get<int>();
                if (j.contains("is_sharp_turn"))
                    latest_data_.is_sharp_turn = j["is_sharp_turn"].get<bool>();
                if (j.contains("white_bar_detected"))
                    latest_data_.white_bar_detected = j["white_bar_detected"].get<bool>();
                if (j.contains("white_bar_center_y"))
                    latest_data_.white_bar_center_y = j["white_bar_center_y"].get<float>();
                if (j.contains("white_bar_confidence"))
                    latest_data_.white_bar_confidence = j["white_bar_confidence"].get<float>();
                if (j.contains("white_bar_frame_id"))
                    latest_data_.white_bar_frame_id = j["white_bar_frame_id"].get<int>();
                if (j.contains("blue_zone_valid"))
                    latest_data_.blue_zone_valid = j["blue_zone_valid"].get<bool>();
                if (j.contains("blue_zone_candidate"))
                    latest_data_.blue_zone_candidate = j["blue_zone_candidate"].get<bool>();
                if (j.contains("blue_zone_usable"))
                    latest_data_.blue_zone_usable = j["blue_zone_usable"].get<bool>();
                if (j.contains("blue_zone_full"))
                    latest_data_.blue_zone_full = j["blue_zone_full"].get<bool>();
                if (j.contains("blue_zone_confidence"))
                    latest_data_.blue_zone_confidence = j["blue_zone_confidence"].get<float>();
                if (j.contains("blue_zone_forward_m"))
                    latest_data_.blue_zone_forward_m = j["blue_zone_forward_m"].get<float>();
                if (j.contains("blue_zone_left_body_m"))
                    latest_data_.blue_zone_left_body_m = j["blue_zone_left_body_m"].get<float>();
                if (j.contains("blue_zone_left_camera_m"))
                    latest_data_.blue_zone_left_camera_m = j["blue_zone_left_camera_m"].get<float>();
                if (j.contains("blue_zone_axis_deg"))
                    latest_data_.blue_zone_axis_deg = j["blue_zone_axis_deg"].get<float>();
                if (j.contains("blue_zone_observed_length_m"))
                    latest_data_.blue_zone_observed_length_m =
                        j["blue_zone_observed_length_m"].get<float>();
                if (j.contains("blue_zone_observed_width_m"))
                    latest_data_.blue_zone_observed_width_m =
                        j["blue_zone_observed_width_m"].get<float>();
                if (j.contains("blue_zone_length_visible_ratio"))
                    latest_data_.blue_zone_length_visible_ratio =
                        j["blue_zone_length_visible_ratio"].get<float>();
                if (j.contains("blue_zone_width_visible_ratio"))
                    latest_data_.blue_zone_width_visible_ratio =
                        j["blue_zone_width_visible_ratio"].get<float>();
                if (j.contains("blue_zone_completion_uncertainty_m"))
                    latest_data_.blue_zone_completion_uncertainty_m =
                        j["blue_zone_completion_uncertainty_m"].get<float>();
                if (j.contains("blue_zone_completion_mode"))
                    latest_data_.blue_zone_completion_mode =
                        j["blue_zone_completion_mode"].get<std::string>();
                if (j.contains("blue_zone_clip_edges"))
                    latest_data_.blue_zone_clip_edges =
                        j["blue_zone_clip_edges"].get<std::string>();
                if (j.contains("blue_zone_frame_id"))
                    latest_data_.blue_zone_frame_id = j["blue_zone_frame_id"].get<int>();

            } catch (const json::parse_error& e) {
                std::cerr << "[UDP] JSON Parse Error: " << e.what() << std::endl;
            }
        }
        usleep(2000);
    }
}
