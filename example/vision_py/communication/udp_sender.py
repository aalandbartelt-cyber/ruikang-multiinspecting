# -*- coding: utf-8 -*-
import socket
import json


class UDPSender:
    def __init__(self, ip="127.0.0.1", port=8080, log_every_n=10):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.log_every_n = max(1, int(log_every_n))
        self.send_count = 0

    def send_data(self, data_dict):
        """
        发送字典 → JSON
        深度字段同时保留旧三框和新五框，兼容其他状态。
        """
        try:
            json_str = json.dumps(data_dict)
            self.sock.sendto(json_str.encode('utf-8'), (self.ip, self.port))
            self.send_count += 1
            if self.send_count % self.log_every_n == 0:
                preview = (
                    f"off={data_dict.get('line_offset', 0):.0f} "
                    f"D5=[{data_dict.get('depth_far_left', 9.99):.2f},"
                    f"{data_dict.get('depth_left', 9.99):.2f},"
                    f"{data_dict.get('depth_front', 9.99):.2f},"
                    f"{data_dict.get('depth_right', 9.99):.2f},"
                    f"{data_dict.get('depth_far_right', 9.99):.2f}] "
                    f"occC={data_dict.get('depth_occ_front', 0.0):.0%} "
                    f"head={data_dict.get('line_heading_error_deg', 0.0):+.1f}deg/"
                    f"{data_dict.get('line_heading_confidence', 0.0):.2f} "
                    f"blue={int(bool(data_dict.get('blue_zone_usable', False)))}/"
                    f"{data_dict.get('blue_zone_forward_m', 0.0):+.2f}/"
                    f"{data_dict.get('blue_zone_left_body_m', 0.0):+.2f}/"
                    f"{data_dict.get('blue_zone_axis_deg', 0.0):+.1f}deg "
                    f"frame={data_dict.get('depth_frame_id', -1)} "
                    f"valid={data_dict.get('depth_valid', False)}"
                )
                print(f"[UDP] {preview}")
        except Exception as e:
            print(f"[UDP 失败] {e}")

    def close(self):
        self.sock.close()

    # 兼容旧调用
    def send_offset(self, offset):
        self.send_data({
            "line_offset": float(offset),
            "depth_front": 9.99,
            "depth_left": 9.99,
            "depth_right": 9.99,
        })
