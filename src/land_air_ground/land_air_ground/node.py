"""ROS 2 entry point for planning, publishing and time-indexed reference replay."""
import json
import math
from pathlib import Path
from time import monotonic

import rclpy
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from .benchmark import run
from .display import map_message, path_message, scene_message, vehicle_message
from .figure import save_svg
from .simulate import MAPS


class GroundPlanner(Node):
    def __init__(self):
        super().__init__('ground_planner')
        scenario = self.declare_parameter('scenario', 'g1').value
        self.speed = self.declare_parameter('speed', 1.0).value
        self.loop = self.declare_parameter('loop', True).value
        root = self.declare_parameter('output_dir', str(Path.home() / 'land_air_results')).value
        if not math.isfinite(self.speed) or self.speed <= 0:
            raise ValueError('speed must be finite and positive')
        output, self.data, summary = run(scenario, root)
        scene = MAPS[0 if scenario == 'g1' else 1]
        try:
            save_svg(output / (scenario + '.svg'), scene, self.data)
        except OSError as error:
            self.get_logger().warning(f'Could not export SVG: {error}')
        self.get_logger().info(f'Exported trajectories and metrics to {output}')
        for name, stats in summary.items():
            self.get_logger().info(
                f"{name}: length={stats['length_m']:.3f} m, "
                f"clearance={stats['clearance_m']:.3f} m, "
                f"terminal yaw={stats['yaw_deg']:.2f} deg")
            if not name.endswith('_fit'):
                self.get_logger().info(
                    f"{name}: search={stats['median_ms']:.2f} ms, "
                    f"postprocess={stats['postprocess_median_ms']:.2f} ms, "
                    f"complete planning={stats['total_median_ms']:.2f} ms")

        self.duration = max(t['t_s'][-1] for name,t in self.data.items()
                            if 't_s' in t and not name.endswith('_fit'))
        stamp = self.get_clock().now().to_msg()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'ground/map', latched)
        self.map_pub.publish(map_message(scene, stamp))
        self.stats_pub = self.create_publisher(String, 'ground/metrics', latched)
        self.stats_pub.publish(String(data=json.dumps(summary, allow_nan=False)))
        self.path_pubs = []
        topics = ({'baseline_path':'G1_grid','traditional_path':'G1_traditional',
                   'planned_path':'G1_hybrid','grid_fitted_path':'G1_grid_fit',
                   'traditional_fitted_path':'G1_traditional_fit'} if scenario=='g1'
                  else {'baseline_path':'G2_position','planned_path':'G2_pose'})
        for topic, name in topics.items():
            publisher = self.create_publisher(RosPath, 'ground/' + topic, latched)
            publisher.publish(path_message(self.data[name], stamp))
            self.path_pubs.append(publisher)

        self.scene_pub = self.create_publisher(MarkerArray, 'ground/scene', 1)
        self.car_pub = self.create_publisher(MarkerArray, 'ground/vehicles', 1)
        self.background = scene_message(scene, self.data)
        self.started = None
        self.create_timer(1.0, self.publish_background)
        self.create_timer(.05, self.update)

    def publish_background(self):
        self.scene_pub.publish(self.background)

    def update(self):
        now = monotonic()
        if self.started is None:
            if not self.car_pub.get_subscription_count():
                return
            self.publish_background()
            self.started = now + 1.0
        elapsed = max(0.0, now-self.started) * self.speed
        if self.loop and elapsed >= self.duration + 3.0*self.speed:
            self.started = now
            elapsed = 0.0
        self.car_pub.publish(vehicle_message(self.data, min(elapsed, self.duration)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GroundPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

