"""Convert freshly planned trajectories to ROS messages in the map frame."""
from math import cos, sin, radians

import numpy as np
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from .simulate import CENTER, FRONT, HALF, L, REAR, RES
from .figure import BLUE, INK, ORANGE, draw


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def pose(x, y, z=0.0, yaw=0.0):
    return Pose(position=point(x, y, z),
                orientation=Quaternion(z=sin(yaw / 2), w=cos(yaw / 2)))


def marker(group, idx, kind, location, scale, color, alpha=1.0):
    rgb = tuple(int(color[i:i+2], 16) / 255.0 for i in (1, 3, 5))
    return Marker(header=Header(frame_id='map'), ns=group, id=idx, type=kind,
                  action=Marker.ADD, pose=location,
                  scale=Vector3(x=float(scale[0]), y=float(scale[1]), z=float(scale[2])),
                  color=ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=alpha))


def samples(data):
    # Use every grid vertex, including both orientations at each corner.
    # Reduce only the display payload for continuous trajectories.
    if 'kappa_per_m' not in data:
        arc = data['s_m']
        return np.unique(np.r_[0, np.where(np.diff(arc) == 0)[0],
                               np.where(np.diff(arc) == 0)[0] + 1, len(arc) - 1])
    return np.unique(np.r_[np.arange(0, len(data['x_m']), 5),len(data['x_m'])-1])


def path_message(data, stamp):
    header = Header(frame_id='map', stamp=stamp)
    path = Path(header=header)
    for i in samples(data):
        location = pose(data['x_m'][i], data['y_m'][i], yaw=radians(data['yaw_deg'][i]))
        path.poses.append(PoseStamped(header=header, pose=location))
    return path


def map_message(scene, stamp):
    (width, height), _, _, obstacles = scene
    msg = OccupancyGrid(header=Header(frame_id='map', stamp=stamp))
    msg.info.resolution = RES
    msg.info.width = round(width / RES)
    msg.info.height = round(height / RES)
    msg.info.origin = pose(0, 0)
    cells = np.zeros((msg.info.height, msg.info.width), dtype=np.int8)
    for x, y, u, v in obstacles:
        cells[round(y / RES):round(v / RES), round(x / RES):round(u / RES)] = 100
    msg.data = cells.ravel().tolist()
    return msg


class Rviz:
    """Batch segments by layer. Keep the same namespace/id pairs on every replay."""
    def __init__(self):
        self.items = []
        self.counts = {}

    def add(self, group, kind, location, scale, color):
        idx = self.counts.get(group, 0)
        item = marker(group, idx, kind, location, scale, color)
        self.counts[group] = idx + 1
        self.items.append(item)
        return item

    def lines(self, group, segments, size, color, z):
        item = self.add(group, Marker.LINE_LIST, pose(0, 0), (size, 0, 0), color)
        item.points = [p for x, y, u, v in segments for p in (point(x, y, z), point(u, v, z))]

    def curve(self, group, points, size, color, z):
        item = self.add(group, Marker.LINE_STRIP, pose(0, 0), (size, 0, 0), color)
        item.points = [point(x, y, z) for x, y in points]

    def box(self, group, bounds, color):
        x, y, u, v = bounds
        self.add(group, Marker.CUBE, pose((x+u)/2, (y+v)/2, .2), (u-x, v-y, .4), color)

    def disc(self, group, x, y, radius, color, z):
        self.add(group, Marker.CYLINDER, pose(x, y, z), (2*radius, 2*radius, .012), color)

    def label(self, group, x, y, text, size, color):
        self.add(group, Marker.TEXT_VIEW_FACING, pose(x, y, .50), (0, 0, size), color).text = text


def scene_message(scene, trajectories):
    canvas = Rviz()
    draw(canvas, scene, trajectories)
    return MarkerArray(markers=canvas.items)


def vehicle_message(trajectories, elapsed):
    items = []
    for name, data in trajectories.items():
        # Map displays raw searches; replay the improved trajectory in G1.
        if 't_s' not in data or name.endswith('_fit'):
            continue
        # np.interp holds each car at its own terminal pose until the next loop.
        x, y, heading, steer = [np.interp(elapsed, data['t_s'], data[key])
                                for key in ('x_m', 'y_m', 'yaw_deg', 'steering_deg')]
        a = radians(heading)
        c, s = cos(a), sin(a)
        color = ORANGE if name == 'G2_position' else BLUE
        height = .48 if name == 'G2_position' else .26

        def local_pose(dx, dy, dz, rotation=0.0):
            return pose(x+c*dx-s*dy, y+s*dx+c*dy, height+dz, a+rotation)

        items.append(marker(name, 1, Marker.CUBE, local_pose(CENTER, 0, 0),
                            (FRONT + REAR, HALF*2, .10), color, .58))
        items.append(marker(name, 2, Marker.ARROW, local_pose(0, 0, .09),
                            (1.48, .15, .24), color))
        # Schematic front axle uses the equivalent single-track steering angle.
        for i, (axle, side) in enumerate([(0, -1), (0, 1), (L, -1), (L, 1)]):
            location = local_pose(axle, side*(HALF-.09), .07, radians(steer) if axle else 0.)
            items.append(marker(name, i+3, Marker.CUBE, location, (.38, .12, .07), INK))
    return MarkerArray(markers=items)

