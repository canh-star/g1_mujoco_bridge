#!/usr/bin/env python3

import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class MonitorGuiNode(Node):
    def __init__(self):
        super().__init__('monitor_gui')

        self.subscription = self.create_subscription(
            Float64MultiArray,
            '/g1_mujoco/low_cmd_debug',
            self.callback,
            20,
        )

        self.kp_history = deque(maxlen=25)
        self.last_print_time = 0.0

        self.kp_min = 5.0
        self.kp_max = 20.0
        self.bar_width = 30

        self.get_logger().info('Monitor GUI da san sang. Dang nghe /g1_mujoco/low_cmd_debug')

    def callback(self, msg: Float64MultiArray):
        if len(msg.data) < 7:
            return

        kp = float(msg.data[6])
        hip_l = float(msg.data[0])
        hip_r = float(msg.data[3])

        self.kp_history.append(kp)

        status = self.estimate_status(hip_l, hip_r)
        bar = self.build_bar(kp)

        now = time.monotonic()
        if (now - self.last_print_time) >= 0.12:
            self.last_print_time = now
            self.render_table(status, kp, bar)

    def estimate_status(self, hip_l: float, hip_r: float) -> str:
        # Trang thai "Dao dong" neu Kp vua bi giam hoac chuyen dong hip dao nguoc manh.
        kp_drop_detected = False
        if len(self.kp_history) >= 2:
            kp_drop_detected = (self.kp_history[-1] + 1e-9) < self.kp_history[-2]

        high_hip_opposition = abs(hip_l - hip_r) > 0.18

        if kp_drop_detected or high_hip_opposition:
            return 'Dao dong'

        return 'On dinh'

    def build_bar(self, kp: float) -> str:
        kp_clamped = max(self.kp_min, min(self.kp_max, kp))
        ratio = (kp_clamped - self.kp_min) / (self.kp_max - self.kp_min)
        filled = int(round(ratio * self.bar_width))
        empty = self.bar_width - filled
        return '[' + ('#' * filled) + ('-' * empty) + ']'

    def render_table(self, status: str, kp: float, bar: str):
        # Xoa man hinh de tao cam giac dashboard realtime.
        os.system('clear')

        print('=' * 78)
        print(' MONITOR G1 MUJOCO AUTO-TUNING '.center(78, '='))
        print('=' * 78)
        print(f"{'Trang thai':<20} | {'Kp hien tai':<14} | {'Do thi thanh Kp':<36}")
        print('-' * 78)
        print(f"{status:<20} | {kp:<14.3f} | {bar:<36}")
        print('-' * 78)
        print('Ghi chu: Kp giam 10% khi he thong phat hien dao dong tan so cao o hip.')


def main():
    rclpy.init()
    node = MonitorGuiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
