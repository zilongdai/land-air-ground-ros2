"""Convert freshly planned trajectories to ROS messages in the map frame."""
from math import cos, sin, radians

import numpy as np
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from .simulate import CENTER, FRONT, HALF, L, REAR, RES

BLUE = (0.02, 0.32, 0.65)
ORANGE = (0.86, 0.32, 0.08)
INK = (0.12, 0.19, 0.25)
SLATE = (0.52, 0.61, 0.68)
GREEN = (0.03, 0.54, 0.36)


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def pose(x, y, z=0.0, yaw=0.0):
    return Pose(position=point(x, y, z),
                orientation=Quaternion(z=sin(yaw / 2), w=cos(yaw / 2)))


def marker(group, idx, kind, location, scale, rgb, alpha=1.0):
    return Marker(header=Header(frame_id='map'), ns=group, id=idx, type=kind,
                  action=Marker.ADD, pose=location,
                  scale=Vector3(x=float(scale[0]), y=float(scale[1]), z=float(scale[2])),
                  color=ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=alpha))


def samples(data):
    # Use every grid vertex, including both orientations at each corner.
    # Reduce only the display payload for continuous trajectories.
    if 't_s' not in data:
        arc = data['s_m']
        return np.unique(np.r_[0, np.where(np.diff(arc) == 0)[0],
                               np.where(np.diff(arc) == 0)[0] + 1, len(arc) - 1])
    return np.arange(0, len(data['x_m']), 5)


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


def scene_message(scene, trajectories):
    (width, height), start, goal, boxes = scene
    items = []
    border = marker('boundary', 0, Marker.LINE_STRIP, pose(0, 0), (.06, 0, 0), SLATE)
    border.points = [point(x, y, .02) for x, y in
                     [(0, 0), (width, 0), (width, height), (0, height), (0, 0)]]
    items.append(border)
    for i, (x, y, u, v) in enumerate(boxes):
        items.append(marker('obstacles', i, Marker.CUBE, pose((x+u)/2, (y+v)/2, .2),
                            (u-x, v-y, .4), SLATE))

    # Orange dashes remain distinguishable where the two plans coincide.
    for name, data in trajectories.items():
        baseline = name in ('G1_grid', 'G2_position')
        kind = Marker.LINE_LIST if baseline else Marker.LINE_STRIP
        curve = marker(name, 0, kind, pose(0, 0), (.10 if baseline else .14, 0, 0),
                       ORANGE if baseline else BLUE)
        if baseline:
            for i in range(len(data['s_m'])-1):
                if data['s_m'][i] % .76 < .46:
                    for j in (i, i+1):
                        curve.points.append(point(data['x_m'][j], data['y_m'][j], .09))
        else:
            curve.points = [point(data['x_m'][i], data['y_m'][i], .06) for i in samples(data)]
        items.append(curve)
    for idx, (x, y) in enumerate((start, goal)):
        items.append(marker('endpoints', idx, Marker.CYLINDER, pose(x, y, .12),
                            (.44, .44, .12), GREEN if idx == 0 else INK))
    labels = (['Grid A*', 'Hybrid A*'] if 'G1_grid' in trajectories else
              ['Position only', 'Position + yaw (90 deg)'])
    for i, label in enumerate(labels):
        item = marker('legend', i, Marker.TEXT_VIEW_FACING,
                      pose(width * (.27 + .46*i), height + .9, .5), (0, 0, .59),
                      ORANGE if i == 0 else BLUE)
        item.text = label
        items.append(item)
    return MarkerArray(markers=items)


def vehicle_message(trajectories, elapsed):
    items = []
    for name, data in trajectories.items():
        if 't_s' not in data:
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
