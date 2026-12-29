from collections import deque
import math
import time

import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('history_sec', 15.0)
        self.declare_parameter('dashboard_fps', 15.0)
        self.declare_parameter('obstacle_warn_m', 0.5)

        self.cmd_vel_topic = (
            self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        )
        self.odom_topic = (
            self.get_parameter('odom_topic').get_parameter_value().string_value
        )
        self.scan_topic = (
            self.get_parameter('scan_topic').get_parameter_value().string_value
        )
        self.history_sec = max(
            5.0,
            float(self.get_parameter('history_sec').get_parameter_value().double_value),
        )
        self.dashboard_fps = max(
            2.0,
            float(self.get_parameter('dashboard_fps').get_parameter_value().double_value),
        )
        self.obstacle_warn_m = max(
            0.1,
            float(self.get_parameter('obstacle_warn_m').get_parameter_value().double_value),
        )

        # Stan odbieranych sygnałów
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.cmd_vel_received = False

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_received = False

        self.min_distance = None
        self.scan_received = False

        # Bufory historii
        self.vel_history = deque()
        self.scan_history = deque()
        self.trajectory = deque(maxlen=600)

        # Subskrybenci
        self.cmd_vel_sub = self.create_subscription(
            Twist, self.cmd_vel_topic, self.cmd_vel_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )

        # Konfiguracja okna
        self.width = 960
        self.height = 560
        self.window_name = 'FOSSBot Telemetry Dashboard'
        self.should_quit = False
        self.frame_count = 0
        self.last_draw_time = 0.0
        self.draw_interval = 1.0 / self.dashboard_fps

        cv2.namedWindow(self.window_name, cv2.WINDOW_AUTOSIZE)

        self.get_logger().info(
            f'Dashboard started | cmd_vel={self.cmd_vel_topic} '
            f'odom={self.odom_topic} scan={self.scan_topic} '
            f'history={self.history_sec:.1f}s warn={self.obstacle_warn_m:.2f}m'
        )

    def cmd_vel_callback(self, msg):
        self.linear_x = float(msg.linear.x)
        self.angular_z = float(msg.angular.z)
        self.cmd_vel_received = True

    def odom_callback(self, msg):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.odom_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_x = x
        self.odom_y = y
        self.odom_received = True

        if (
            not self.trajectory
            or math.hypot(x - self.trajectory[-1][0], y - self.trajectory[-1][1]) >= 0.02
        ):
            self.trajectory.append((x, y))

    def scan_callback(self, msg):
        min_valid = max(float(msg.range_min), 0.0)
        max_valid = float(msg.range_max)
        valid_ranges = [
            float(r)
            for r in msg.ranges
            if math.isfinite(r) and min_valid < r < max_valid
        ]
        self.min_distance = min(valid_ranges) if valid_ranges else None
        self.scan_received = True

    def record_sample(self, now):
        self.vel_history.append((now, self.linear_x, self.angular_z))
        self.scan_history.append((now, self.min_distance))
        cutoff = now - self.history_sec
        while self.vel_history and self.vel_history[0][0] < cutoff:
            self.vel_history.popleft()
        while self.scan_history and self.scan_history[0][0] < cutoff:
            self.scan_history.popleft()

    def draw_panel_box(self, canvas, x, y, w, h, title):
        cv2.rectangle(canvas, (x, y), (x + w, y + h), (34, 34, 42), -1)
        cv2.rectangle(canvas, (x, y), (x + w, y + h), (78, 78, 92), 1)
        cv2.rectangle(canvas, (x, y), (x + w, y + 30), (44, 44, 54), -1)
        cv2.putText(
            canvas,
            title,
            (x + 12, y + 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (235, 235, 245),
            1,
            cv2.LINE_AA,
        )

    def draw_vel_panel(self, canvas, now, x, y, w, h):
        self.draw_panel_box(
            canvas, x, y, w, h, f'Velocities ({self.cmd_vel_topic})'
        )
        font = cv2.FONT_HERSHEY_SIMPLEX
        px0, py0 = x + 52, y + 54
        px1, py1 = x + w - 14, y + h - 22

        # Legenda z aktualnymi wartościami
        vx_txt = f'vx: {self.linear_x:+.2f} m/s' if self.cmd_vel_received else 'vx: waiting'
        wz_txt = f'wz: {self.angular_z:+.2f} rad/s' if self.cmd_vel_received else 'wz: waiting'
        cv2.putText(canvas, vx_txt, (x + 12, y + 46), font, 0.44, (90, 235, 130), 1, cv2.LINE_AA)
        cv2.putText(canvas, wz_txt, (x + 170, y + 46), font, 0.44, (60, 190, 255), 1, cv2.LINE_AA)

        # Skalowanie osi Y symetrycznie wokół 0
        max_abs = 0.5
        for _, vx, wz in self.vel_history:
            max_abs = max(max_abs, abs(vx), abs(wz))
        y_max = max(0.5, math.ceil(max_abs * 2.0) / 2.0)
        y_min = -y_max

        def to_py(val):
            clamped = max(y_min, min(y_max, val))
            return py0 + int((y_max - clamped) / (y_max - y_min) * (py1 - py0))

        # Siatka i osie
        cv2.rectangle(canvas, (px0, py0), (px1, py1), (24, 24, 30), -1)
        for tick in (y_min, y_min / 2.0, 0.0, y_max / 2.0, y_max):
            ty = to_py(tick)
            color = (95, 95, 110) if tick == 0.0 else (48, 48, 58)
            cv2.line(canvas, (px0, ty), (px1, ty), color, 1)
            cv2.putText(canvas, f'{tick:+.2f}', (x + 6, ty + 4), font, 0.36, (165, 165, 175), 1, cv2.LINE_AA)

        cv2.putText(canvas, f'-{int(self.history_sec)}s', (px0, y + h - 6), font, 0.36, (150, 150, 160), 1, cv2.LINE_AA)
        cv2.putText(canvas, 'now', (px1 - 24, y + h - 6), font, 0.36, (150, 150, 160), 1, cv2.LINE_AA)

        # Krzywe czasowe
        t_min = now - self.history_sec
        lin_pts = []
        ang_pts = []
        for t, vx, wz in self.vel_history:
            tx = px0 + int((t - t_min) / self.history_sec * (px1 - px0))
            tx = max(px0, min(px1, tx))
            lin_pts.append((tx, to_py(vx)))
            ang_pts.append((tx, to_py(wz)))

        if len(ang_pts) >= 2:
            cv2.polylines(canvas, [np.array(ang_pts, dtype=np.int32)], False, (60, 190, 255), 2, cv2.LINE_AA)
        if len(lin_pts) >= 2:
            cv2.polylines(canvas, [np.array(lin_pts, dtype=np.int32)], False, (90, 235, 130), 2, cv2.LINE_AA)

    def draw_scan_panel(self, canvas, now, x, y, w, h):
        self.draw_panel_box(
            canvas, x, y, w, h, f'LiDAR Min Distance ({self.scan_topic})'
        )
        font = cv2.FONT_HERSHEY_SIMPLEX
        px0, py0 = x + 52, y + 54
        px1, py1 = x + w - 14, y + h - 22

        if not self.scan_received:
            status_txt = 'waiting for /scan...'
            status_col = (180, 180, 190)
        elif self.min_distance is None:
            status_txt = 'min: inf (no obstacle in range)'
            status_col = (255, 220, 80)
        elif self.min_distance <= self.obstacle_warn_m:
            status_txt = f'WARN min: {self.min_distance:.2f} m'
            status_col = (80, 90, 255)
        else:
            status_txt = f'min: {self.min_distance:.2f} m'
            status_col = (255, 220, 80)

        cv2.putText(canvas, status_txt, (x + 12, y + 46), font, 0.44, status_col, 1, cv2.LINE_AA)

        # Zakres osi Y
        max_seen = 3.0
        for _, dist in self.scan_history:
            if dist is not None and dist > max_seen:
                max_seen = dist
        y_max = max(3.0, min(12.0, math.ceil(max_seen)))
        y_min = 0.0

        def to_py(val):
            clamped = max(y_min, min(y_max, val))
            return py0 + int((y_max - clamped) / (y_max - y_min) * (py1 - py0))

        cv2.rectangle(canvas, (px0, py0), (px1, py1), (24, 24, 30), -1)

        steps = 4
        for i in range(steps + 1):
            tick = y_min + i * (y_max - y_min) / steps
            ty = to_py(tick)
            cv2.line(canvas, (px0, ty), (px1, ty), (48, 48, 58), 1)
            cv2.putText(canvas, f'{tick:.1f}m', (x + 6, ty + 4), font, 0.36, (165, 165, 175), 1, cv2.LINE_AA)

        # Linia ostrzegawcza
        if y_min <= self.obstacle_warn_m <= y_max:
            wy = to_py(self.obstacle_warn_m)
            cv2.line(canvas, (px0, wy), (px1, wy), (70, 75, 210), 1)
            cv2.putText(
                canvas,
                f'warn {self.obstacle_warn_m:.2f}m',
                (px1 - 82, max(py0 + 12, wy - 4)),
                font,
                0.35,
                (110, 115, 240),
                1,
                cv2.LINE_AA,
            )

        cv2.putText(canvas, f'-{int(self.history_sec)}s', (px0, y + h - 6), font, 0.36, (150, 150, 160), 1, cv2.LINE_AA)
        cv2.putText(canvas, 'now', (px1 - 24, y + h - 6), font, 0.36, (150, 150, 160), 1, cv2.LINE_AA)

        # Wykres łamany z przerwami dla wartości None (inf)
        t_min = now - self.history_sec
        segment = []
        for t, dist in self.scan_history:
            if dist is None:
                if len(segment) >= 2:
                    cv2.polylines(canvas, [np.array(segment, dtype=np.int32)], False, (255, 220, 80), 2, cv2.LINE_AA)
                segment = []
                continue
            tx = px0 + int((t - t_min) / self.history_sec * (px1 - px0))
            tx = max(px0, min(px1, tx))
            segment.append((tx, to_py(dist)))

        if len(segment) >= 2:
            cv2.polylines(canvas, [np.array(segment, dtype=np.int32)], False, (255, 220, 80), 2, cv2.LINE_AA)

    def draw_odom_panel(self, canvas, x, y, w, h):
        self.draw_panel_box(
            canvas, x, y, w, h, f'2D Trajectory ({self.odom_topic})'
        )
        font = cv2.FONT_HERSHEY_SIMPLEX

        if self.odom_received:
            yaw_deg = math.degrees(self.odom_yaw)
            pose_txt = f'x: {self.odom_x:+.2f} m | y: {self.odom_y:+.2f} m | yaw: {yaw_deg:+.0f} deg'
            pose_col = (210, 235, 255)
        else:
            pose_txt = 'waiting for /odom...'
            pose_col = (180, 180, 190)

        cv2.putText(canvas, pose_txt, (x + 12, y + 48), font, 0.44, pose_col, 1, cv2.LINE_AA)

        # Kwadratowy obszar wykresu zachowujący proporcje 1:1
        side = min(w - 64, h - 92)
        sq_x0 = x + (w - side) // 2 + 12
        sq_y0 = y + 60
        sq_x1 = sq_x0 + side
        sq_y1 = sq_y0 + side
        cx = (sq_x0 + sq_x1) // 2
        cy = (sq_y0 + sq_y1) // 2

        cv2.rectangle(canvas, (sq_x0, sq_y0), (sq_x1, sq_y1), (24, 24, 30), -1)
        cv2.rectangle(canvas, (sq_x0, sq_y0), (sq_x1, sq_y1), (66, 66, 78), 1)

        if not self.odom_received:
            msg = 'No /odom data yet'
            (tw, th), _ = cv2.getTextSize(msg, font, 0.55, 1)
            cv2.putText(canvas, msg, (cx - tw // 2, cy + th // 2), font, 0.55, (150, 150, 160), 1, cv2.LINE_AA)
            return

        xs = [p[0] for p in self.trajectory] + [self.odom_x]
        ys = [p[1] for p in self.trajectory] + [self.odom_y]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        mid_x = 0.5 * (min_x + max_x)
        mid_y = 0.5 * (min_y + max_y)
        span = max(2.0, (max_x - min_x) * 1.25, (max_y - min_y) * 1.25)
        scale = side / span

        if span <= 4.0:
            step = 0.5
        elif span <= 10.0:
            step = 1.0
        else:
            step = 2.0

        def to_px(wx, wy):
            return (
                int(cx + (wx - mid_x) * scale),
                int(cy - (wy - mid_y) * scale),
            )

        # Siatka metryczna
        gx = math.floor((mid_x - span / 2.0) / step) * step
        while gx <= mid_x + span / 2.0 + 1e-6:
            px, _ = to_px(gx, mid_y)
            if sq_x0 <= px <= sq_x1:
                gcol = (78, 78, 90) if abs(gx) < 1e-6 else (46, 46, 56)
                cv2.line(canvas, (px, sq_y0), (px, sq_y1), gcol, 1)
                lbl = 0.0 if abs(gx) < 1e-6 else gx
                cv2.putText(canvas, f'{lbl:.1f}', (px - 10, sq_y1 + 15), font, 0.34, (150, 150, 160), 1, cv2.LINE_AA)
            gx += step

        gy = math.floor((mid_y - span / 2.0) / step) * step
        while gy <= mid_y + span / 2.0 + 1e-6:
            _, py = to_px(mid_x, gy)
            if sq_y0 <= py <= sq_y1:
                gcol = (78, 78, 90) if abs(gy) < 1e-6 else (46, 46, 56)
                cv2.line(canvas, (sq_x0, py), (sq_x1, py), gcol, 1)
                lbl = 0.0 if abs(gy) < 1e-6 else gy
                cv2.putText(canvas, f'{lbl:.1f}', (sq_x0 - 34, py + 4), font, 0.34, (150, 150, 160), 1, cv2.LINE_AA)
            gy += step

        # Etykiety osi
        cv2.putText(canvas, 'X [m]', (cx - 14, sq_y1 + 28), font, 0.38, (175, 175, 185), 1, cv2.LINE_AA)
        cv2.putText(canvas, 'Y [m]', (sq_x0 - 36, sq_y0 - 6), font, 0.36, (175, 175, 185), 1, cv2.LINE_AA)

        # Znacznik początku układu (0, 0)
        ox, oy = to_px(0.0, 0.0)
        if sq_x0 <= ox <= sq_x1 and sq_y0 <= oy <= sq_y1:
            cv2.drawMarker(canvas, (ox, oy), (120, 120, 140), cv2.MARKER_CROSS, 10, 1)

        # Trajektoria
        if len(self.trajectory) >= 2:
            pts = np.array([to_px(px, py) for px, py in self.trajectory], dtype=np.int32)
            cv2.polylines(canvas, [pts], False, (255, 185, 70), 2, cv2.LINE_AA)

        # Punkt startowy
        if self.trajectory:
            sx, sy = to_px(*self.trajectory[0])
            cv2.circle(canvas, (sx, sy), 5, (0, 215, 255), -1)

        # Pozycja i kierunek robota
        rx, ry = to_px(self.odom_x, self.odom_y)
        tip_x = rx + int(20 * math.cos(self.odom_yaw))
        tip_y = ry - int(20 * math.sin(self.odom_yaw))
        cv2.circle(canvas, (rx, ry), 7, (90, 235, 130), -1)
        cv2.arrowedLine(canvas, (rx, ry), (tip_x, tip_y), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)

    def update_window(self):
        now = time.monotonic()
        if now - self.last_draw_time >= self.draw_interval:
            self.last_draw_time = now
            self.record_sample(now)

            canvas = np.full((self.height, self.width, 3), 24, dtype=np.uint8)

            # Nagłówek
            cv2.rectangle(canvas, (0, 0), (self.width, 44), (32, 32, 40), -1)
            cv2.putText(
                canvas,
                'FOSSBot Telemetry Dashboard',
                (16, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (245, 245, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                canvas,
                f'Window: {int(self.history_sec)}s | Points: {len(self.trajectory)}',
                (self.width - 250, 27),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (180, 180, 195),
                1,
                cv2.LINE_AA,
            )

            # Panele wykresów
            self.draw_vel_panel(canvas, now, 16, 60, 472, 220)
            self.draw_scan_panel(canvas, now, 16, 296, 472, 220)
            self.draw_odom_panel(canvas, 504, 60, 440, 456)

            # Dolny pasek podpowiedzi
            cv2.rectangle(canvas, (0, self.height - 30), (self.width, self.height), (20, 20, 26), -1)
            cv2.putText(
                canvas,
                'r: clear trajectory | q / ESC / X: close dashboard',
                (16, self.height - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (180, 180, 190),
                1,
                cv2.LINE_AA,
            )

            cv2.imshow(self.window_name, canvas)

        key = cv2.waitKey(1) & 0xFF
        self.frame_count += 1

        if key == ord('r'):
            self.trajectory.clear()
            if self.odom_received:
                self.trajectory.append((self.odom_x, self.odom_y))
            self.get_logger().info('Trajectory history cleared.')
        elif key in (ord('q'), 27):
            self.get_logger().info('Exit key pressed. Closing dashboard...')
            self.should_quit = True
        elif self.frame_count > 5:
            try:
                if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) == 0:
                    self.get_logger().info('Dashboard window closed. Shutting down...')
                    self.should_quit = True
            except cv2.error:
                self.should_quit = True


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = DashboardNode()
    try:
        while rclpy.ok() and not node.should_quit:
            rclpy.spin_once(node, timeout_sec=0.03)
            node.update_window()
    except KeyboardInterrupt:
        node.get_logger().info('Ctrl+C received. Closing dashboard...')
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
