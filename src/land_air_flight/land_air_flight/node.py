"""ROS 2 RViz visualization of both numerical flight experiments."""
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as PathMsg
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .benchmark import run, save
from .voxel import layer_colors, surface_grid


def point(x):
    return Point(x=float(x[0]), y=float(x[1]), z=float(x[2]))


def color(rgb, alpha=1.0):
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(alpha))


BLUE = (0.07, 0.22, 0.35)
ORANGE = (0.94, 0.47, 0.09)


class FlightDemo(Node):
    def __init__(self):
        super().__init__("land_air_flight")
        self.declare_parameter("scenario", "g3")
        self.declare_parameter("output_dir", "air_results")
        self.declare_parameter("repeat", 3)
        self.declare_parameter("playback_rate", 1.0)
        self.declare_parameter("show_inflated", False)
        self.declare_parameter("loop", True)
        self.scenario = self.get_parameter("scenario").value
        if self.scenario not in ("g3", "g4"):
            raise ValueError("scenario must be g3 or g4")
        self.get_logger().info("Running both flight planners and validating trajectories...")
        experiment = run(int(self.get_parameter("repeat").value))
        self.world, self.results, self.summary, self.data, _ = experiment
        save(Path(self.get_parameter("output_dir").value), *experiment)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.scene_pub = self.create_publisher(MarkerArray, "/air/scene", qos)
        self.path_pub = self.create_publisher(PathMsg, "/air/planned_path", qos)
        self.base_pub = self.create_publisher(PathMsg, "/air/baseline_path", qos)
        self.vehicle_pub = self.create_publisher(MarkerArray, "/air/vehicles", 10)
        self.metrics_pub = self.create_publisher(String, "/air/metrics", qos)
        self.phase_pub = self.create_publisher(String, "/air/status", 10)
        self.base = self.data["astar" if self.scenario == "g3" else "initial_time"]
        self.proposed = self.data["lazy_theta" if self.scenario == "g3" else "adjusted_time"]
        self.send_static()
        self.start = time.monotonic()
        self.create_timer(0.05, self.animate)
        self.get_logger().info(f"Scenario {self.scenario}, output saved in {self.get_parameter('output_dir').value}")

    def marker(self, ns, ident, kind, rgb, scale, alpha=1.0):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = ident
        m.type, m.action = kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = map(float, scale)
        m.color = color(rgb, alpha)
        return m

    def line(self, ns, ident, pts, rgb, width, lines=False):
        m = self.marker(ns, ident, Marker.LINE_LIST if lines else Marker.LINE_STRIP, rgb, (width, 0, 0))
        m.points = [point(q) for q in pts]
        return m

    def path(self, samples):
        path = PathMsg()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for row in samples:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position = point(row[1:4])
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def send_static(self):
        w = self.world
        res = w.p.resolution
        markers = []
        palette = layer_colors(w) / 255.0
        voxels = self.marker("physical_voxels", 0, Marker.CUBE_LIST, (1, 1, 1), (res,)*3)
        for q in np.argwhere(w.raw):
            voxels.points.append(point(w.point(q)))
            voxels.colors.append(color(palette[q[2]]))
        markers.append(voxels)
        markers.append(self.line("voxel_edges", 0, surface_grid(w),
                                 (0.18, 0.21, 0.26), 0.012, True))
        if self.get_parameter("show_inflated").value:
            inflated = self.marker("inflated_voxels", 0, Marker.CUBE_LIST, (0.7, 0.16, 0.45), (res,)*3, 0.055)
            inflated.points = [point(w.point(q)) for q in np.argwhere(w.blocked & ~w.raw)]
            markers.append(inflated)
        grid = []
        X,Y,_ = w.size
        for x in np.arange(0, X+res/2, res):
            grid.extend([(x,0,0),(x,Y,0)])
        for y in np.arange(0, Y+res/2, res):
            grid.extend([(0,y,0),(X,y,0)])
        markers.append(self.line("floor_grid", 0, grid, (0.84, 0.87, 0.89), 0.018, True))
        endpoints = [(w.start, "Start", (0.0, 0.40, 0.31)),
                     (w.goal, "Goal", (0.68, 0.09, 0.30))]
        for i, (q, label, rgb) in enumerate(endpoints):
            p = w.point(q)
            m = self.marker("endpoints",i,Marker.SPHERE,rgb,(0.36,)*3)
            m.pose.position = point(p)
            markers.append(m)
            text = self.marker("labels",i,Marker.TEXT_VIEW_FACING,rgb,(0,0,0.45))
            text.pose.position = point(p+[0,0,0.55])
            text.text = label
            markers.append(text)
        if self.scenario == "g3":
            for i,(key,rgb) in enumerate((("astar",ORANGE),("lazy_theta",BLUE))):
                markers.append(self.line("raw_search",i,self.results[key]["raw"],rgb,0.025))
            markers.append(self.line("smooth_baseline",0,self.base[:,1:4],ORANGE,0.085))
        markers.append(self.line("smooth_proposed",0,self.proposed[:,1:4],BLUE,0.10))
        self.scene_pub.publish(MarkerArray(markers=markers))
        self.path_pub.publish(self.path(self.proposed))
        self.base_pub.publish(self.path(self.base))
        self.metrics_pub.publish(String(data=json.dumps(self.summary, ensure_ascii=False)))

    def animate(self):
        elapsed = (time.monotonic()-self.start)*float(self.get_parameter("playback_rate").value)
        end = max(self.base[-1,0], self.proposed[-1,0])
        if self.get_parameter("loop").value:
            elapsed %= end+2.0
        markers = []
        status = {}
        for i,(data,rgb,name) in enumerate(((self.base,ORANGE,"Baseline"),(self.proposed,BLUE,"Proposed"))):
            t = min(elapsed, data[-1,0])
            p = np.array([np.interp(t,data[:,0],data[:,j]) for j in range(1,4)])
            yaw = np.interp(t,data[:,0],np.unwrap(np.arctan2(data[:,5],data[:,4])))
            body = self.marker("platforms",i,Marker.CUBE,rgb,(1.0,0.65,0.28))
            body.pose.position = point(p)
            body.pose.orientation.z, body.pose.orientation.w = float(np.sin(yaw/2)), float(np.cos(yaw/2))
            markers.append(body)
            for j,angle in enumerate((np.pi/4,3*np.pi/4,5*np.pi/4,7*np.pi/4)):
                rotor = p + np.array([0.83*np.cos(angle+yaw),0.83*np.sin(angle+yaw),0.12])
                m = self.marker("rotors",i*4+j,Marker.CYLINDER,rgb,(0.42,0.42,0.055))
                m.pose.position = point(rotor)
                markers.append(m)
                markers.append(self.line("arms",i*4+j,[p,rotor],rgb,0.065))
            label = self.marker("vehicle_labels",i,Marker.TEXT_VIEW_FACING,rgb,(0,0,0.35))
            label.pose.position = point(p+[0,0,0.7+0.4*i])
            label.text = f"{name}  {t:.1f}s"
            markers.append(label)
            status[name] = {"time_s": float(t), "position_m": p.tolist(),
                            "thrust_N": float(np.interp(t,data[:,0],data[:,12])),
                            "tilt_deg": float(np.interp(t,data[:,0],data[:,13]))}
        self.vehicle_pub.publish(MarkerArray(markers=markers))
        self.phase_pub.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FlightDemo()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
