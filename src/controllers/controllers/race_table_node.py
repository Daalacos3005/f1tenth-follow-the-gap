import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA
from rviz_2d_overlay_msgs.msg import OverlayText


class Car:
    def __init__(self, name, topic, start_offset):
        self.name = name
        self.topic = topic
        self.start_offset = start_offset
        self.start_pos = None
        self.heading = None
        self.prev_pos = None
        self.prev_s = 0.0
        self.dist_since_line = 0.0
        self.total_dist = 0.0
        self.lap_count = 0
        self.lap_start_time = None
        self.best_lap = None
        self.started = False

    def update(self, x, y, yaw, now):
        pos = np.array([x, y])
        if self.start_pos is None:
            self.start_pos = pos
            self.heading = np.array([np.cos(yaw), np.sin(yaw)])
            self.prev_pos = pos
            self.lap_start_time = None
            return
        
        if not self.started:
            if np.linalg.norm(pos - self.start_pos) < 0.05:
                return
            self.started = True
            self.lap_start_time = now
            self.prev_pos = self.start_pos

        step = float(np.linalg.norm(pos - self.prev_pos))
        self.dist_since_line += step
        self.total_dist += step
        self.prev_pos = pos
        rel = pos - self.start_pos
        s = float(np.dot(rel, self.heading))
        lateral = abs(float(-rel[0] * self.heading[1] + rel[1] * self.heading[0]))
        crossed = self.prev_s < 0.0 and s >= 0.0
        if crossed and lateral < 3.0 and self.dist_since_line > 30.0:
            lap_time = now - self.lap_start_time
            self.lap_count += 1
            if self.best_lap is None or lap_time < self.best_lap:
                self.best_lap = lap_time
            self.lap_start_time = now
            self.dist_since_line = 0.0
        self.prev_s = s

    def progress(self):
        return self.start_offset + self.total_dist

    def current_time(self, now):
        if self.lap_start_time is None:
            return None
        return now - self.lap_start_time


def build_table(cars, now):
    ordered = sorted(cars, key=lambda c: c.progress(), reverse=True)
    lines = [f'{"POS |":<4}{"CAR |":<8}{"LAP |":>4}{"BEST |":>9}{"TIME":>8}']
    for i, c in enumerate(ordered, start=1):
        best = f'| {c.best_lap:.3f} |' if c.best_lap is not None else '--'
        cur = c.current_time(now)
        cur = f'{cur:.1f}' if cur is not None else '--'
        lines.append(f'{i:<4}{c.name:<8}{c.lap_count:>4}{best:>9}{cur:>8}')
    return '\n'.join(lines)


class RaceTable(Node):

    def __init__(self):
        super().__init__('race_table')
        self.cars = [
            Car('| YOU |', '/ego_racecar/odom', 0.0),
            Car('| ROBOT2 |', '/opp_racecar/odom', 5.0),
            Car('| ROBOT3 |', '/opp2_racecar/odom', 15.0),
            Car('| ROBOT4 |', '/opp3_racecar/odom', 25.0),
        ]
        for car in self.cars:
            self.create_subscription(Odometry, car.topic,
                                     lambda msg, c=car: self.odom_cb(msg, c), 10)
        self.pub = self.create_publisher(OverlayText, '/race_table', 10)
        self.create_timer(0.2, self.publish_table)
        self.get_logger().info('Race table started')

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def odom_cb(self, msg, car):
        q = msg.pose.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        car.update(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, self.now_s())

    def publish_table(self):
        msg = OverlayText()
        msg.action = OverlayText.ADD
        msg.width = 340
        msg.height = 130
        msg.horizontal_distance = 10
        msg.vertical_distance = 10
        msg.horizontal_alignment = OverlayText.RIGHT
        msg.vertical_alignment = OverlayText.TOP
        msg.bg_color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.6)
        msg.line_width = 2
        msg.text_size = 12.0
        msg.font = 'DejaVu Sans Mono'
        msg.fg_color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        msg.text = build_table(self.cars, self.now_s())
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = RaceTable()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()