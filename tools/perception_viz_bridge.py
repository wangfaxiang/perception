#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
感知新接口可视化桥接脚本（测试用，非正式链路节点）

订阅（新契约输出的 4 个话题）:
  /perception/object_recognition/detection/front/objects  autoware_perception_msgs/DetectedObjects
  /perception/object_recognition/detection/rear/objects   autoware_perception_msgs/DetectedObjects
  /perception/cliff_edge/front/points                     autodth_perception_msgs/CliffEdgePoints
  /perception/cliff_edge/rear/points                      autodth_perception_msgs/CliffEdgePoints

发布（rviz2 默认 MarkerArray 插件可直接显示）:
  /perception/viz/detection/front/objects   visualization_msgs/MarkerArray  （前雷达障碍物包围盒）
  /perception/viz/detection/rear/objects    visualization_msgs/MarkerArray  （后雷达障碍物包围盒）
  /perception/viz/cliff_edge/front/points   visualization_msgs/MarkerArray  （前雷达边坡边沿折线/点）
  /perception/viz/cliff_edge/rear/points    visualization_msgs/MarkerArray  （后雷达边坡边沿折线/点）

用法:
  source /opt/ros/galactic/setup.bash
  source install/setup.bash
  python3 tools/perception_viz_bridge.py
  # 另开终端（前/后雷达坐标系不同，本仓库无两者间 TF，建议用两个 rviz）:
  rviz2 -d perception_viz_front.rviz
  rviz2 -d perception_viz_rear.rviz

可选参数:
  --ros-args -p edge_danger_dist:=2.8 -p edge_caution_dist:=3.0
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from autoware_perception_msgs.msg import DetectedObjects
from autodth_perception_msgs.msg import CliffEdgePoints
from visualization_msgs.msg import Marker, MarkerArray


LABEL_NAMES = {
    0: 'UNKNOWN',
    1: 'CAR',
    2: 'TRUCK',
    3: 'BUS',
    4: 'TRAILER',
    5: 'MOTORCYCLE',
    6: 'BICYCLE',
    7: 'PEDESTRIAN',
    8: 'ANIMAL',
    9: 'HAZARD',
    10: 'OVER_DRIVABLE',
    11: 'UNDER_DRIVABLE',
}

LABEL_COLORS = {
    1: (0.20, 0.55, 1.00),   # CAR 蓝
    2: (0.20, 0.55, 1.00),   # TRUCK
    3: (0.20, 0.55, 1.00),   # BUS
    4: (0.20, 0.55, 1.00),   # TRAILER
    5: (0.85, 0.40, 0.95),   # MOTORCYCLE
    6: (0.85, 0.40, 0.95),   # BICYCLE
    7: (1.00, 0.20, 0.20),   # PEDESTRIAN 红
    8: (1.00, 0.50, 0.10),   # ANIMAL
    9: (1.00, 0.50, 0.00),   # HAZARD 橙
    0: (0.95, 0.85, 0.20),   # UNKNOWN 黄
}


class PerceptionVizBridge(Node):
    def __init__(self):
        super().__init__('perception_viz_bridge')

        self.declare_parameter('edge_danger_dist', 2.8)
        self.declare_parameter('edge_caution_dist', 3.0)
        self.edge_danger_dist = float(self.get_parameter('edge_danger_dist').value)
        self.edge_caution_dist = float(self.get_parameter('edge_caution_dist').value)

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )

        # ---- 可视化输出（MarkerArray）----
        self.pub_objects = {
            'front': self.create_publisher(
                MarkerArray, '/perception/viz/detection/front/objects', qos),
            'rear': self.create_publisher(
                MarkerArray, '/perception/viz/detection/rear/objects', qos),
        }
        self.pub_cliff = {
            'front': self.create_publisher(
                MarkerArray, '/perception/viz/cliff_edge/front/points', qos),
            'rear': self.create_publisher(
                MarkerArray, '/perception/viz/cliff_edge/rear/points', qos),
        }

        # ---- 订阅新契约输出 ----
        self.create_subscription(
            DetectedObjects,
            '/perception/object_recognition/detection/front/objects',
            lambda m: self.on_objects(m, 'front'), qos)
        self.create_subscription(
            DetectedObjects,
            '/perception/object_recognition/detection/rear/objects',
            lambda m: self.on_objects(m, 'rear'), qos)
        self.create_subscription(
            CliffEdgePoints,
            '/perception/cliff_edge/front/points',
            lambda m: self.on_cliff(m, 'front'), qos)
        self.create_subscription(
            CliffEdgePoints,
            '/perception/cliff_edge/rear/points',
            lambda m: self.on_cliff(m, 'rear'), qos)

        self._prev_obj_count = {'front': 0, 'rear': 0}
        self._prev_obj_frame = {'front': 'base_link', 'rear': 'base_link'}
        self._prev_cliff_frame = {'front': 'base_link', 'rear': 'base_link'}
        self._last_count = {}
        self._last_log_time = {}

        self.get_logger().info(
            'perception_viz_bridge started: 输出 MarkerArray 到 '
            '/perception/viz/{detection,cliff_edge}/{front,rear}/...')

    @staticmethod
    def _stamp_or_now(node, msg):
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            return node.get_clock().now().to_msg()
        return stamp

    @staticmethod
    def _frame_or_default(msg):
        return msg.header.frame_id if msg.header.frame_id else 'base_link'

    def _log_count_change(self, key, count, detail=''):
        now = self.get_clock().now().nanoseconds * 1e-9
        prev = self._last_count.get(key)
        prev_time = self._last_log_time.get(key, 0.0)
        # 数量持续抖动时最多 1 秒打印一次；0↔非 0 切换立即打印
        if prev != count and (prev is None or prev == 0 or count == 0 or now - prev_time >= 1.0):
            self._last_count[key] = count
            self._last_log_time[key] = now
            self.get_logger().info(f'{key}: {count} {detail}'.rstrip())

    @staticmethod
    def _pick_label(obj):
        if not obj.classification:
            return 0, 'UNKNOWN'
        best = max(obj.classification, key=lambda c: c.probability)
        label = int(best.label)
        return label, LABEL_NAMES.get(label, f'LABEL_{label}')

    @staticmethod
    def _make_delete(ns, marker_id, frame_id, stamp):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.action = Marker.DELETE
        return m

    # ------------------------------------------------------------------
    # DetectedObjects -> MarkerArray（CUBE 包围盒 + 文字标签）
    # ------------------------------------------------------------------
    def on_objects(self, msg, side):
        frame = self._frame_or_default(msg)
        stamp = self._stamp_or_now(self, msg)
        arr = MarkerArray()

        ns_box = f'detected_objects_{side}'
        ns_text = f'detected_objects_text_{side}'
        n = len(msg.objects)

        for i, obj in enumerate(msg.objects):
            _, label_name = self._pick_label(obj)
            # 能进入该话题的障碍物都已通过连续帧 IoU 匹配消抖，统一显示为黄色
            r, g, b = 1.0, 1.0, 0.0

            dims = obj.shape.dimensions
            dx = dims.x if dims.x > 1e-3 else 0.5
            dy = dims.y if dims.y > 1e-3 else 0.5
            dz = dims.z if dims.z > 1e-3 else 0.5
            pose = obj.kinematics.pose_with_covariance.pose

            cube = Marker()
            cube.header.frame_id = frame
            cube.header.stamp = stamp
            cube.ns = ns_box
            cube.id = i
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose = pose
            cube.scale.x = dx
            cube.scale.y = dy
            cube.scale.z = dz
            cube.color.r = r
            cube.color.g = g
            cube.color.b = b
            cube.color.a = 0.55
            arr.markers.append(cube)

            dist = math.hypot(pose.position.x, pose.position.y)
            text = Marker()
            text.header.frame_id = frame
            text.header.stamp = stamp
            text.ns = ns_text
            text.id = i
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = pose.position.x
            text.pose.position.y = pose.position.y
            text.pose.position.z = pose.position.z + 0.5 * dz + 0.25
            text.pose.orientation.w = 1.0
            text.scale.z = 0.30
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.text = f'#{i} {label_name} {dist:.1f}m'
            arr.markers.append(text)

        # 删除上一帧多出来的旧 id（含清空情况）
        prev_n = self._prev_obj_count[side]
        prev_frame = self._prev_obj_frame[side]
        for i in range(n, prev_n):
            arr.markers.append(self._make_delete(ns_box, i, prev_frame, stamp))
            arr.markers.append(self._make_delete(ns_text, i, prev_frame, stamp))

        self._prev_obj_count[side] = n
        self._prev_obj_frame[side] = frame
        self.pub_objects[side].publish(arr)
        self._log_count_change(f'objects_{side}', n, f'objects (frame={frame})')

    # ------------------------------------------------------------------
    # CliffEdgePoints -> MarkerArray（点 + 折线 + 最近距离文字）
    # ------------------------------------------------------------------
    def on_cliff(self, msg, side):
        frame = self._frame_or_default(msg)
        stamp = self._stamp_or_now(self, msg)
        arr = MarkerArray()

        ns_line = f'cliff_line_{side}'
        ns_points = f'cliff_points_{side}'
        ns_text = f'cliff_text_{side}'
        n = len(msg.points)

        if n == 0:
            del_frame = self._prev_cliff_frame[side]
            arr.markers.append(self._make_delete(ns_line, 0, del_frame, stamp))
            arr.markers.append(self._make_delete(ns_points, 0, del_frame, stamp))
            arr.markers.append(self._make_delete(ns_text, 0, del_frame, stamp))
        else:
            self._prev_cliff_frame[side] = frame
            nearest = min(msg.points, key=lambda p: math.hypot(p.x, p.y))
            dmin = math.hypot(nearest.x, nearest.y)
            if dmin < self.edge_danger_dist:
                r, g, b = 1.0, 0.15, 0.15   # DANGER 红
            elif dmin <= self.edge_caution_dist:
                r, g, b = 1.0, 0.90, 0.10  # CAUTION 黄
            else:
                r, g, b = 0.15, 0.90, 0.25  # SAFE 绿

            points_marker = Marker()
            points_marker.header.frame_id = frame
            points_marker.header.stamp = stamp
            points_marker.ns = ns_points
            points_marker.id = 0
            points_marker.type = Marker.POINTS
            points_marker.action = Marker.ADD
            points_marker.pose.orientation.w = 1.0
            points_marker.scale.x = 0.12
            points_marker.scale.y = 0.12
            points_marker.color.r = r
            points_marker.color.g = g
            points_marker.color.b = b
            points_marker.color.a = 1.0
            points_marker.points = msg.points
            arr.markers.append(points_marker)

            if n >= 2:
                line = Marker()
                line.header.frame_id = frame
                line.header.stamp = stamp
                line.ns = ns_line
                line.id = 0
                line.type = Marker.LINE_STRIP
                line.action = Marker.ADD
                line.pose.orientation.w = 1.0
                line.scale.x = 0.06
                line.color.r = r
                line.color.g = g
                line.color.b = b
                line.color.a = 0.9
                line.points = msg.points
                arr.markers.append(line)
            else:
                arr.markers.append(self._make_delete(ns_line, 0, frame, stamp))

            text = Marker()
            text.header.frame_id = frame
            text.header.stamp = stamp
            text.ns = ns_text
            text.id = 0
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = nearest.x
            text.pose.position.y = nearest.y
            text.pose.position.z = nearest.z + 0.30
            text.pose.orientation.w = 1.0
            text.scale.z = 0.30
            text.color.r = r
            text.color.g = g
            text.color.b = b
            text.color.a = 1.0
            text.text = f'cliff {dmin:.2f}m'
            arr.markers.append(text)

        self.pub_cliff[side].publish(arr)
        self._log_count_change(f'cliff_{side}', n, f'points (frame={frame})')


def main():
    rclpy.init()
    node = PerceptionVizBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
