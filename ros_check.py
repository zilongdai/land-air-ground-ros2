"""Headless ROS 2 smoke test. Start real publishers and subscribers in isolation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

import rclpy
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from land_air_ground.node import GroundPlanner


def check(scenario, output):
    namespace = '/test_' + scenario
    rclpy.init(args=['--ros-args', '-r', '__ns:=' + namespace,
                     '-p', 'scenario:=' + scenario, '-p', 'output_dir:=' + str(output)])
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        source = GroundPlanner()
        nodes.append(source)
        listener = Node('check_subscriber')
        nodes.append(listener)
        for node in nodes:
            executor.add_node(node)
        messages = {}
        static = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topics = {
            'map': (OccupancyGrid, static), 'metrics': (String, static),
            'baseline_path': (RosPath, static), 'planned_path': (RosPath, static),
            'scene': (MarkerArray, 1), 'vehicles': (MarkerArray, 1),
        }

        def receiver(name):
            def save(message):
                messages[name] = message
            return save

        for name, (kind, qos) in topics.items():
            listener.create_subscription(kind, 'ground/' + name, receiver(name), qos)
        until = monotonic() + 15
        while set(messages) != set(topics) and monotonic() < until:
            executor.spin_once(timeout_sec=.1)
        missing = set(topics) - set(messages)
        if missing:
            raise RuntimeError(f'{scenario} timed out on {sorted(missing)}')
        grid = messages['map']
        assert grid.info.width == (150 if scenario == 'g1' else 120)
        assert len(grid.data) == grid.info.width * grid.info.height
        assert len(messages['vehicles'].markers) == (6 if scenario == 'g1' else 12)
        assert len(messages['scene'].markers) > 6
        for name in ['baseline_path', 'planned_path']:
            assert messages[name].header.frame_id == 'map'
            assert len(messages[name].poses) > 100
        stats = json.loads(messages['metrics'].data)
        if scenario == 'g1':
            assert stats['G1_grid']['corners'] == 17
            assert abs(stats['G1_hybrid']['length_m'] - 31.2) < .001
        else:
            assert abs(stats['G2_position']['yaw_error_deg'] - 82.5) < .001
            assert stats['G2_pose']['yaw_error_deg'] < .001
        print(f'PASS {scenario}: all six topics received and checked.')
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    with TemporaryDirectory() as folder:
        for group in ('g1', 'g2'):
            check(group, Path(folder))
