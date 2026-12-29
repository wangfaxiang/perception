#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bag_cloud_dumper_node —— 把正在回放的 bag 对应的「调平后点云」逐帧落盘为 PCD。

功能:
  1) 自动识别当前正在执行的 `ros2 bag play <bag>` 进程，拿到 bag 目录（绝对路径）；
  2) 订阅调平后的点云话题（默认 /front/rslidar_points_leveled、/rear/rslidar_points_leveled）；
  3) 每一帧点云保存为一个二进制 PCD，前/后雷达分目录，文件名用【录制数据时的时间】
     （即消息 header.stamp，非当前系统时间）转换的可读日期时间：
       默认存到【被回放 bag 的所在目录】（即 rosbag2_xxx 目录的上一级）:
       <bag所在目录>/front/2026-11-30_18-01-10.418489600.pcd
       <bag所在目录>/rear/2026-11-30_18-01-10.381023488.pcd
       （可用 output_root 参数指定其它固定目录）
  4) bag 是 --loop 循环播放的：按 header.stamp 去重，重复帧不会重复保存；
  5) 读取 bag 的 metadata.yaml 得到每个话题的总帧数，当某路已保存帧数 == 总帧数时判定该路完成；
     两路都完成（或 bag 内本来就没有该路话题）时打印「采集完成」并写 <输出目录>/DONE.txt；
  6) 检测到新的 `ros2 bag play` 进程（换了包 / 重启回放）时自动切换到新 bag 的输出目录，重新开始统计，
     因此无需重启本节点即可连续处理多个 bag。

参数:
  front_topic      (默认 /front/rslidar_points_leveled)  前端调平点云话题
  rear_topic       (默认 /rear/rslidar_points_leveled)   后端调平点云话题
  front_bag_topic  (默认 /front/rslidar_points)          bag 中该路的原始话题名（用于从 metadata 取总帧数）
  rear_bag_topic   (默认 /rear/rslidar_points)           bag 中该路的原始话题名
  output_root      (默认空 = 存到被回放 bag 的所在目录)      输出目录（非空时直接存到这里，下建 front/rear）
  bag_path         (默认空 = 自动获取)                    手动指定 bag 目录（指定后不再自动检测）
  bag_poll_period_s(默认 1.0)                            检测 bag 进程的周期（秒）
  save_every_n     (默认 1)                              每 N 帧保存 1 帧（1=全存，2=隔一帧取一帧，3=每三帧取一帧）

用法:
  ros2 run bag_cloud_dumper bag_cloud_dumper_node
  或 ros2 launch bag_cloud_dumper bag_cloud_dumper.launch.py
"""

import datetime
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

SIDES = ('front', 'rear')

# PointField.datatype -> numpy dtype
_PF_DTYPES = {
    1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2',
    5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8',
}

# `ros2 bag play` 里带值选项（解析 bag 路径时需要跳过它们的值）
_BAG_PLAY_OPTIONS_WITH_VALUE = {
    '--rate', '-r', '--storage', '--storage-config-file', '--qos-profile-overrides-path',
    '--remap', '--topics', '--max-cache-size', '--read-ahead-queue-size',
    '-u', '--delay',
}


def find_bag_play_processes():
    """扫描 /proc，返回当前正在执行的 rosbag 回放: [(pid, bag绝对路径), ...]"""
    found = []
    try:
        entries = os.listdir('/proc')
    except OSError:
        return found
    self_pid = os.getpid()
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == self_pid:
            continue
        try:
            with open('/proc/%d/cmdline' % pid, 'rb') as f:
                raw = f.read()
        except OSError:
            continue
        if not raw:
            continue
        args = [a.decode('utf-8', 'ignore') for a in raw.split(b'\0') if a]
        # 形如: /usr/bin/python3 /opt/ros/galactic/bin/ros2 bag play <bag> --loop
        try:
            bag_idx = args.index('bag')
        except ValueError:
            continue
        if bag_idx + 1 >= len(args) or args[bag_idx + 1] != 'play':
            continue
        bag_arg = None
        skip_next = False
        for a in args[bag_idx + 2:]:
            if skip_next:
                skip_next = False
                continue
            if a in _BAG_PLAY_OPTIONS_WITH_VALUE:
                skip_next = True
                continue
            if a.startswith('-'):
                continue
            bag_arg = a
            break
        if bag_arg is None:
            continue
        try:
            cwd = os.readlink('/proc/%d/cwd' % pid)
        except OSError:
            cwd = ''
        path = bag_arg if os.path.isabs(bag_arg) else os.path.normpath(os.path.join(cwd, bag_arg))
        path = path.rstrip('/')
        if os.path.isdir(path) and os.path.isfile(os.path.join(path, 'metadata.yaml')):
            found.append((pid, path))
    return found


def read_bag_metadata(bag_path):
    """读 metadata.yaml → (各话题帧数字典, 时长秒)。读不到返回 ({}, 0.0)"""
    meta_path = os.path.join(bag_path, 'metadata.yaml')
    counts = {}
    duration = 0.0
    if yaml is None:
        return counts, duration
    try:
        with open(meta_path, 'r') as f:
            data = yaml.safe_load(f)
    except Exception:
        return counts, duration
    try:
        info = data.get('rosbag2_bagfile_information', {}) if isinstance(data, dict) else {}
        duration = float(info.get('duration', {}).get('nanoseconds', 0)) / 1e9
        for item in info.get('topics_with_message_count', []) or []:
            name = item.get('topic_metadata', {}).get('name')
            if name:
                counts[name] = int(item.get('message_count', 0))
    except Exception:
        pass
    return counts, duration


def cloud_to_xyzi(msg):
    """sensor_msgs/PointCloud2 → (N,4) float32 数组 [x,y,z,intensity]"""
    offsets = {}
    formats = {}
    for field in msg.fields:
        if field.name in ('x', 'y', 'z', 'intensity'):
            offsets[field.name] = field.offset
            formats[field.name] = _PF_DTYPES.get(field.datatype, '<f4')
    if not all(k in offsets for k in ('x', 'y', 'z')):
        return None
    dt = np.dtype({
        'names': ['x', 'y', 'z', 'intensity'],
        'formats': [formats['x'], formats['y'], formats['z'], formats.get('intensity', '<f4')],
        'offsets': [offsets['x'], offsets['y'], offsets['z'], offsets.get('intensity', 0)],
        'itemsize': msg.point_step,
    })
    n = msg.width * msg.height
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=n)
    out = np.empty((n, 4), dtype='<f4')
    out[:, 0] = arr['x']
    out[:, 1] = arr['y']
    out[:, 2] = arr['z']
    if 'intensity' in offsets:
        out[:, 3] = arr['intensity']
    else:
        out[:, 3] = 0.0
    return out


def stamp_to_filename(sec, nanosec):
    """header.stamp（录制时间）→ 可读文件名：2026-11-30_18-01-10.418489600.pcd（本地时区）"""
    dt = datetime.datetime.fromtimestamp(sec)
    return '%s.%09d.pcd' % (dt.strftime('%Y-%m-%d_%H-%M-%S'), nanosec)


def write_pcd_binary(path, points):
    """把 (N,4) float32 [x,y,z,intensity] 写成二进制 PCD (DATA binary)"""
    n = int(points.shape[0])
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z intensity\n'
        'SIZE 4 4 4 4\n'
        'TYPE F F F F\n'
        'COUNT 1 1 1 1\n'
        'WIDTH %d\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        'POINTS %d\n'
        'DATA binary\n'
    ) % (n, n)
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(np.ascontiguousarray(points, dtype='<f4').tobytes())


class BagCloudDumper(Node):

    def __init__(self):
        super().__init__('bag_cloud_dumper')

        self.declare_parameter('front_topic', '/front/rslidar_points_leveled')
        self.declare_parameter('rear_topic', '/rear/rslidar_points_leveled')
        self.declare_parameter('front_bag_topic', '/front/rslidar_points')
        self.declare_parameter('rear_bag_topic', '/rear/rslidar_points')
        self.declare_parameter('output_root', '')
        self.declare_parameter('bag_path', '')
        self.declare_parameter('bag_poll_period_s', 1.0)
        self.declare_parameter('save_every_n', 1)

        self.cloud_topics = {
            'front': self.get_parameter('front_topic').value,
            'rear': self.get_parameter('rear_topic').value,
        }
        self.bag_topics = {
            'front': self.get_parameter('front_bag_topic').value,
            'rear': self.get_parameter('rear_bag_topic').value,
        }
        output_root = self.get_parameter('output_root').value.strip()
        self.output_root = os.path.abspath(output_root) if output_root else ''
        self.bag_path_override = self.get_parameter('bag_path').value.strip()
        poll_period = float(self.get_parameter('bag_poll_period_s').value)
        if poll_period <= 0.0:
            poll_period = 1.0
        self.save_every_n = int(self.get_parameter('save_every_n').value)
        if self.save_every_n < 1:
            self.save_every_n = 1

        # 当前 bag 会话状态
        self.cur_pid = None
        self.cur_bag = None
        self.out_dir = None
        self.expected = {'front': None, 'rear': None}  # None = 包内无该路话题
        self.seen = {'front': set(), 'rear': set()}    # 已收到（去重）的时间戳
        self.saved = {'front': set(), 'rear': set()}   # 已落盘的时间戳
        self.loop_seen = {'front': False, 'rear': False}
        self.done = False
        self._warned_no_bag = False

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.subs = {}
        for side in SIDES:
            self.subs[side] = self.create_subscription(
                PointCloud2, self.cloud_topics[side],
                (lambda msg, s=side: self.on_cloud(msg, s)), qos)

        self.poll_timer = self.create_timer(poll_period, self.poll_bag)
        self.get_logger().info(
            'bag_cloud_dumper 启动: front=%s, rear=%s, 输出目录=%s, bag=%s, save_every_n=%d' % (
                self.cloud_topics['front'], self.cloud_topics['rear'],
                self.output_root if self.output_root else '<被回放 bag 的所在目录>',
                self.bag_path_override if self.bag_path_override else '<自动检测 ros2 bag play>',
                self.save_every_n))
        self.poll_bag()

    # ------------------------------------------------------------------ bag 检测
    def poll_bag(self):
        if self.done and self.bag_path_override:
            return
        if self.bag_path_override:
            candidates = [(0, os.path.abspath(self.bag_path_override))]
        else:
            candidates = find_bag_play_processes()

        if not candidates:
            if not self._warned_no_bag:
                self._warned_no_bag = True
                self.get_logger().warn(
                    '未检测到正在回放的 ros2 bag play 进程，点云暂时不会被保存…')
            return
        self._warned_no_bag = False

        pid, path = candidates[0]
        if path != self.cur_bag or (pid != self.cur_pid and pid != 0):
            self.start_bag_session(pid, path)

    def start_bag_session(self, pid, bag_path):
        self.cur_pid = pid
        self.cur_bag = bag_path
        # 默认存到被回放 bag 的所在目录（rosbag2_xxx 的上一级），如 .../lin_gong_data/1218/
        self.out_dir = self.output_root if self.output_root else os.path.dirname(bag_path)
        for side in SIDES:
            os.makedirs(os.path.join(self.out_dir, side), exist_ok=True)

        counts, duration = read_bag_metadata(bag_path)
        self.expected = {}
        for side in SIDES:
            topic = self.bag_topics[side]
            if topic in counts:
                self.expected[side] = counts[topic]
            else:
                self.expected[side] = None  # 包内没有该路话题 → 无需等待
        self.seen = {'front': set(), 'rear': set()}
        self.saved = {'front': set(), 'rear': set()}
        self.loop_seen = {'front': False, 'rear': False}
        self.done = False

        # 清掉上一次运行留下的 DONE 标记
        done_file = os.path.join(self.out_dir, 'DONE.txt')
        if os.path.exists(done_file):
            try:
                os.remove(done_file)
            except OSError:
                pass

        self.get_logger().info(
            '检测到回放 bag: %s (pid=%s, 时长 %.1fs, save_every_n=%d)\n'
            '  输出目录: %s\n'
            '  front: 订阅 %s, 包内 %s 帧%s\n'
            '  rear : 订阅 %s, 包内 %s 帧%s' % (
                bag_path, pid if pid else '手动指定', duration, self.save_every_n,
                self.out_dir,
                self.cloud_topics['front'],
                self.expected['front'] if self.expected['front'] is not None else '无该话题',
                '',
                self.cloud_topics['rear'],
                self.expected['rear'] if self.expected['rear'] is not None else '无该话题',
                ''))
        # bag 内本来就没有该路话题 → 直接算该路完成
        for side in SIDES:
            if self.expected[side] is None:
                os.makedirs(os.path.join(self.out_dir, side), exist_ok=True)
                self.seen[side] = set()
                self.saved[side] = set()
        self.check_done()

    # ------------------------------------------------------------------ 点云回调
    def on_cloud(self, msg, side):
        if self.cur_bag is None:
            if not self._warned_no_bag:
                self._warned_no_bag = True
                self.get_logger().warn('尚未检测到回放 bag，丢弃当前点云…')
            return
        if self.done:
            return
        if self.expected[side] is None:  # 包内无该路话题，忽略
            return

        stamp = msg.header.stamp
        key = (int(stamp.sec), int(stamp.nanosec))
        if key in self.seen[side]:
            # 循环回放导致的重复帧
            if not self.loop_seen[side]:
                self.loop_seen[side] = True
                self.get_logger().info(
                    '[%s] 出现重复时间戳 %d.%09d —— 回放已循环，已收 %d/%s 帧、存 %d 帧' % (
                        side, key[0], key[1], len(self.seen[side]),
                        self.expected[side], len(self.saved[side])))
            return
        self.seen[side].add(key)
        frame_index = len(self.seen[side])  # 从 1 开始的新帧序号

        # 抽帧：每 save_every_n 帧保存 1 帧（第 1 帧存，接着第 1+n、1+2n …）
        if (frame_index - 1) % self.save_every_n != 0:
            self.check_done()
            return

        points = cloud_to_xyzi(msg)
        if points is None:
            self.get_logger().warn('[%s] PointCloud2 缺少 x/y/z 字段，跳过' % side)
            return

        fname = stamp_to_filename(key[0], key[1])
        out_path = os.path.join(self.out_dir, side, fname)
        try:
            write_pcd_binary(out_path, points)
        except OSError as exc:
            self.get_logger().error('[%s] 写文件失败 %s: %s' % (side, out_path, exc))
            self.check_done()
            return
        self.saved[side].add(key)
        self.get_logger().info(
            '[%s] 收 %d/%s 帧 → 保存第 %d 帧: %s (%d 点)' % (
                side, len(self.seen[side]), self.expected[side],
                len(self.saved[side]), fname, points.shape[0]))
        self.check_done()

    # ------------------------------------------------------------------ 完成判定
    def _side_finished(self, side):
        exp = self.expected[side]
        if exp is None:
            return True
        return len(self.seen[side]) >= exp

    def check_done(self):
        if self.done:
            return
        if not all(self._side_finished(s) for s in SIDES):
            return
        self.done = True
        lines = ['================ 采集完成 ================']
        lines.append('bag: %s' % self.cur_bag)
        lines.append('抽帧间隔 save_every_n=%d（每 %d 帧保存 1 帧）' % (
            self.save_every_n, self.save_every_n))
        for side in SIDES:
            exp = self.expected[side]
            extra = '（包内无该路话题）' if exp is None else ''
            lines.append('  %s: 共收 %d/%s 帧，已保存 %d 帧 %s -> %s' % (
                side, len(self.seen[side]), '0' if exp is None else exp,
                len(self.saved[side]), extra,
                os.path.join(self.out_dir, side)))
        lines.append('可以播放下一个包了（本节点会自动检测并切换）')
        lines.append('==========================================')
        self.get_logger().info('\n'.join(lines))
        try:
            with open(os.path.join(self.out_dir, 'DONE.txt'), 'w') as f:
                f.write('\n'.join(lines) + '\n')
        except OSError:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = BagCloudDumper()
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
