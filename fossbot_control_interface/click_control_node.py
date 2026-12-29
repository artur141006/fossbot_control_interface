import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node


class ClickControlNode(Node):
    def __init__(self):
        super().__init__('click_control_node')
        self.width = 640
        self.height = 480
        self.center_y = self.height // 2
        self.window_name = 'FOSSBot Click Control'
        self.last_click = None
        self.last_zone = 'Waiting for click...'
        self.linear_speed = 0.2
        self.current_linear_x = 0.0
        self.should_quit = False

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.publish_cmd_vel)

        cv2.namedWindow(self.window_name, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(self.window_name, self.on_mouse)

        self.get_logger().info(
            'Click Control GUI started (publishing to /cmd_vel). '
            'Press "q" or ESC in the window to exit.'
        )

    def publish_cmd_vel(self):
        msg = Twist()
        msg.linear.x = float(self.current_linear_x)
        self.cmd_vel_pub.publish(msg)

    def on_mouse(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        self.last_click = (x, y)
        if y < self.center_y:
            self.current_linear_x = self.linear_speed
            self.last_zone = 'ABOVE center (FORWARD)'
        elif y > self.center_y:
            self.current_linear_x = -self.linear_speed
            self.last_zone = 'BELOW center (BACKWARD)'
        else:
            self.current_linear_x = 0.0
            self.last_zone = 'EXACT CENTER'

        self.publish_cmd_vel()
        self.get_logger().info(
            f'Click at ({x}, {y}) -> {self.last_zone} '
            f'(linear.x={self.current_linear_x:.2f} m/s)'
        )

    def update_window(self):
        canvas = np.full((self.height, self.width, 3), 40, dtype=np.uint8)
        cv2.line(
            canvas,
            (0, self.center_y),
            (self.width, self.center_y),
            (200, 200, 200),
            2,
        )

        cv2.putText(
            canvas,
            f'Last: {self.last_zone}',
            (16, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            f'linear.x: {self.current_linear_x:.2f} m/s',
            (16, 62),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (100, 255, 160),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            'Click above or below the line | q / ESC to quit',
            (16, self.height - 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (180, 180, 180),
            1,
            cv2.LINE_AA,
        )

        if self.last_click is not None:
            cv2.circle(canvas, self.last_click, 8, (0, 200, 255), -1)

        cv2.imshow(self.window_name, canvas)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            self.get_logger().info('Exit key pressed. Shutting down...')
            self.should_quit = True


def main(args=None):
    rclpy.init(args=args)
    node = ClickControlNode()
    try:
        while rclpy.ok() and not node.should_quit:
            rclpy.spin_once(node, timeout_sec=0.03)
            node.update_window()
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
