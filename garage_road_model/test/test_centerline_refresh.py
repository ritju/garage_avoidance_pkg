"""通道改形后刷新旧线，未改通道保留人工线，清空后不恢复旧线。"""

import os
import signal
import subprocess
import time

import rclpy
from capella_ros_msg.msg import LaneCenterPaths
from garage_utils_msgs.msg import RoadModelArray
from garage_utils_msgs.msg import Polygons
from geometry_msgs.msg import Point32, Polygon, PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import MarkerArray


def rectangle(left, right):
    return Polygon(points=[Point32(x=float(x), y=float(y))
                           for x, y in [(left, 0), (right, 0), (right, 5), (left, 5)]])


def line(*points):
    path = Path()
    path.header.frame_id = 'map'
    for x, y in points:
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        path.poses.append(pose)
    return path


def test_refresh_changed_corridor_only():
    ns = f'/road_refresh_{os.getpid()}'
    args = [os.environ['ROAD_MODEL_NODE'], '--ros-args', '-r', f'__ns:={ns}']
    for topic in ['garage_polygons', 'centerlines', 'garage_road_models', 'garage_road_model_markers']:
        args.extend(['-r', f'/{topic}:={ns}/{topic}'])

    rclpy.init()
    node = rclpy.create_node('map_input', namespace=ns)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    roads = node.create_publisher(Polygons, 'garage_polygons', qos)
    lines = node.create_publisher(LaneCenterPaths, 'centerlines', qos)
    markers, received, models = [], [], []
    node.create_subscription(RoadModelArray, 'garage_road_models', models.append, qos)
    node.create_subscription(MarkerArray, 'garage_road_model_markers', markers.append, qos)
    node.create_subscription(LaneCenterPaths, 'centerlines', received.append, qos)

    def wait_for(predicate):
        deadline = time.monotonic() + 8
        while not predicate():
            assert process.poll() is None
            assert time.monotonic() < deadline, '等待道路节点更新超时'
            rclpy.spin_once(node, timeout_sec=0.05)

    def expect_models(expected):
        wait_for(lambda: models and [(r.source_index, r.centerlines)
                                     for r in models[-1].roads] == expected)
        return models[-1]

    vertical, horizontal, unchanged = rectangle(6, 10), rectangle(0, 16), rectangle(30, 46)
    old = line((8, 0), (8, 5))
    manual = line((30, 2), (46, 2))
    process = subprocess.Popen(args)
    try:
        lines.publish(LaneCenterPaths(paths=[old, manual]))
        roads.publish(Polygons(polygons=[vertical, unchanged]))
        wait_for(lambda: markers and sum(m.ns == 'centerline' and len(m.points) == 2
                                        for m in markers[-1].markers) == 2)
        expect_models([(0, [old]), (1, [manual])])

        # 旧竖线完全落在新横路中。改形和换序同时发生，另一条人工线应保留。
        roads.publish(Polygons(polygons=[unchanged, horizontal]))
        wait_for(lambda: received and manual in received[-1].paths and old not in received[-1].paths)
        fitted, = [p for p in received[-1].paths if p != manual]
        assert abs(fitted.poses[-1].pose.position.x - fitted.poses[0].pose.position.x) > 15
        before = expect_models([(0, [manual]), (1, [fitted])])

        # 人工短线替换自动线。即使端边不变，也要原样发布新线并递增版本。
        new = line((4, 2), (12, 2))
        new.header.stamp.sec = 42
        new.poses[0].pose.orientation.z = 0.6
        new.poses[0].pose.orientation.w = 0.8
        lines.publish(LaneCenterPaths(paths=[manual, new]))
        wait_for(lambda: markers and any(m.ns == 'centerline' and m.points[0].x == 4
                                        for m in markers[-1].markers))
        after = expect_models([(0, [manual]), (1, [new])])
        assert after.revision > before.revision
        assert before.roads[1].start_cap == after.roads[1].start_cap
        assert before.roads[1].end_cap == after.roads[1].end_cap

        # 中间的三角形能匹配人工线，但无法建模。后一个通道仍使用原下标和自己的两条线。
        triangle = Polygon(points=rectangle(20, 26).points[:3])
        extra = line((4, 3), (12, 3))
        lines.publish(LaneCenterPaths(paths=[new, line((22, 1), (25, 1)), manual, extra]))
        expect_models([(0, [manual]), (1, [new, extra])])
        roads.publish(Polygons(polygons=[unchanged, triangle, horizontal]))
        expect_models([(0, [manual]), (2, [new, extra])])

        # 删除通道和中心线后，发布结果中也要同步删除。
        roads.publish(Polygons(polygons=[horizontal]))
        wait_for(lambda: received[-1].paths == [new, extra])
        expect_models([(0, [new, extra])])
        lines.publish(LaneCenterPaths(paths=[new]))
        expect_models([(0, [new])])
        roads.publish(Polygons())
        wait_for(lambda: not received[-1].paths)
        expect_models([])
        roads.publish(Polygons(polygons=[horizontal]))
        wait_for(lambda: received[-1].paths)
        assert received[-1].paths == [fitted]
        expect_models([(0, [fitted])])
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
