import time

import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class ClickControlNode(Node):
    def __init__(self):
        super().__init__('click_control_node')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('deadzone_px', 45)
        self.declare_parameter('window_width', 640)
        self.declare_parameter('window_height', 480)
        self.declare_parameter('publish_rate_hz', 10.0)

        self.cmd_vel_topic = (
            self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        )
        self.linear_speed = abs(
            float(self.get_parameter('linear_speed').get_parameter_value().double_value)
        )
        self.width = max(
            320,
            int(self.get_parameter('window_width').get_parameter_value().integer_value),
        )
        self.height = max(
            240,
            int(self.get_parameter('window_height').get_parameter_value().integer_value),
        )
        self.center_y = self.height // 2
        raw_deadzone = int(
            self.get_parameter('deadzone_px').get_parameter_value().integer_value
        )
        self.deadzone_px = max(10, min(raw_deadzone, self.center_y - 50))
        self.publish_rate_hz = max(
            1.0,
            float(self.get_parameter('publish_rate_hz').get_parameter_value().double_value),
        )

        self.stop_top = self.center_y - self.deadzone_px
        self.stop_bottom = self.center_y + self.deadzone_px

        self.window_name = 'FOSSBot Click Control'
        self.last_click = None
        self.active_state = 'STOP'
        self.current_linear_x = 0.0
        self.should_quit = False
        self.frame_count = 0

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.publish_cmd_vel)

        cv2.namedWindow(self.window_name, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(self.window_name, self.on_mouse)

        self.get_logger().info(
            f'Click Control GUI ready | topic={self.cmd_vel_topic} '
            f'speed={self.linear_speed:.2f} m/s deadzone={self.deadzone_px}px '
            f'window={self.width}x{self.height} rate={self.publish_rate_hz:.1f}Hz'
        )

    def publish_cmd_vel(self):
        msg = Twist()
        msg.linear.x = float(self.current_linear_x)
        self.cmd_vel_pub.publish(msg)

    def set_motion(self, state, linear_x):
        self.active_state = state
        self.current_linear_x = float(linear_x)
        self.publish_cmd_vel()

    def stop_robot(self):
        self.timer.cancel()
        self.active_state = 'STOP'
        self.current_linear_x = 0.0
        if rclpy.ok():
            zero_msg = Twist()
            for _ in range(3):
                try:
                    self.cmd_vel_pub.publish(zero_msg)
                except Exception:
                    break
                time.sleep(0.03)
            self.get_logger().info('Safe stop sent (linear.x=0.0, angular.z=0.0).')

    def on_mouse(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        self.last_click = (x, y)
        if y < self.stop_top:
            self.set_motion('FORWARD', self.linear_speed)
        elif y > self.stop_bottom:
            self.set_motion('BACKWARD', -self.linear_speed)
        else:
            self.set_motion('STOP', 0.0)

        self.get_logger().info(
            f'Click at ({x}, {y}) -> {self.active_state} '
            f'(linear.x={self.current_linear_x:.2f} m/s)'
        )

    def draw_centered_text(self, canvas, text, center_y, scale=0.85, color=(240, 240, 240), thickness=2):
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        x = max(8, (self.width - tw) // 2)
        y = center_y + th // 2
        cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv2.LINE_AA)

    def update_window(self):
        canvas = np.zeros((self.height, self.width, 3), dtype=np.uint8)

        fwd_color = (45, 110, 45) if self.active_state == 'FORWARD' else (30, 60, 30)
        stop_color = (45, 45, 130) if self.active_state == 'STOP' else (45, 45, 70)
        bwd_color = (120, 75, 35) if self.active_state == 'BACKWARD' else (65, 45, 25)

        canvas[0:self.stop_top, :] = fwd_color
        canvas[self.stop_top:self.stop_bottom, :] = stop_color
        canvas[self.stop_bottom:self.height, :] = bwd_color

        # Linie podziału i linia środkowa
        cv2.line(canvas, (0, self.stop_top), (self.width, self.stop_top), (220, 220, 220), 2)
        cv2.line(canvas, (0, self.stop_bottom), (self.width, self.stop_bottom), (220, 220, 220), 2)
        cv2.line(canvas, (0, self.center_y), (self.width, self.center_y), (140, 140, 160), 1)

        # Etykiety stref
        label_scale = 0.85 if self.width >= 520 else 0.6
        self.draw_centered_text(
            canvas,
            f'FORWARD (+{self.linear_speed:.2f} m/s)',
            self.stop_top // 2,
            scale=label_scale,
        )
        self.draw_centered_text(
            canvas,
            'STOP (0.00 m/s)',
            self.center_y,
            scale=max(0.55, label_scale - 0.05),
        )
        self.draw_centered_text(
            canvas,
            f'BACKWARD (-{self.linear_speed:.2f} m/s)',
            (self.stop_bottom + self.height) // 2,
            scale=label_scale,
        )

        # Górny pasek stanu
        cv2.rectangle(canvas, (0, 0), (self.width, 36), (25, 25, 25), -1)
        cv2.putText(
            canvas,
            f'{self.active_state} | vx: {self.current_linear_x:+.2f} m/s | {self.cmd_vel_topic}',
            (14, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (120, 255, 170) if self.active_state != 'STOP' else (220, 220, 220),
            1,
            cv2.LINE_AA,
        )

        # Dolny pasek podpowiedzi
        cv2.rectangle(canvas, (0, self.height - 32), (self.width, self.height), (25, 25, 25), -1)
        cv2.putText(
            canvas,
            'Click zone to move | SPACE: stop | q / ESC / X: safe exit',
            (14, self.height - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (190, 190, 190),
            1,
            cv2.LINE_AA,
        )

        # Marker ostatniego kliknięcia
        if self.last_click is not None:
            cx, cy = self.last_click
            cv2.circle(canvas, (cx, cy), 9, (0, 215, 255), 2)
            cv2.circle(canvas, (cx, cy), 3, (0, 215, 255), -1)

        cv2.imshow(self.window_name, canvas)
        key = cv2.waitKey(1) & 0xFF
        self.frame_count += 1

        if key == ord(' '):
            self.set_motion('STOP', 0.0)
            self.get_logger().info('SPACE pressed -> STOP (linear.x=0.00 m/s)')
        elif key in (ord('q'), 27):
            self.get_logger().info('Exit key pressed. Stopping robot and shutting down...')
            self.should_quit = True
        elif self.frame_count > 5:
            try:
                if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) == 0:
                    self.get_logger().info('Window closed. Stopping robot and shutting down...')
                    self.should_quit = True
            except cv2.error:
                self.should_quit = True


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ClickControlNode()
    try:
        while rclpy.ok() and not node.should_quit:
            rclpy.spin_once(node, timeout_sec=0.03)
            node.update_window()
    except KeyboardInterrupt:
        node.get_logger().info('Ctrl+C received. Stopping robot...')
    finally:
        node.stop_robot()
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
