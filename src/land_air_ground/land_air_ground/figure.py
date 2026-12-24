"""Metric drawing shared by RViz and the standalone vector figure."""
from math import ceil
from xml.sax.saxutils import escape

import numpy as np

from .simulate import FRONT, HALF, L, REAR, RES

INK, MUTED = '#23394e', '#50677a'
BLUE, ORANGE = '#1553b7', '#e0540b'
TEAL = '#008575'
GREEN, RED, WHITE = '#007650', '#b12455', '#ffffff'
# Fill, fine hatch and outline. Colour identifies an obstacle, not a cost.
PALETTE = (
    ('#74bfb7', '#a0d6ce', '#246d6b'),
    ('#f1c36c', '#f9dc9f', '#905c17'),
    ('#ac9ad5', '#c9bbe6', '#604b91'),
    ('#e1959b', '#f1b9bb', '#984554'),
)


def frame(canvas, width, height):
    # Use finite grid lines in map coordinates, including the real cell spacing.
    fine, major = [], []
    for vertical, extent in ((True, width), (False, height)):
        for i in range(1, round(extent / RES)):
            v = i * RES
            line = (v, 0, v, height) if vertical else (0, v, width, v)
            (major if abs(v - round(v)) < 1e-8 else fine).append(line)
    canvas.lines('cells', fine, .012, '#e9eef2', -.03)
    canvas.lines('metres', major, .026, '#c4d1db', -.015)
    canvas.curve('boundary', [(0, 0), (width, 0), (width, height),
                              (0, height), (0, 0)], .055, INK, .005)
    ticks = []
    for x in range(0, width + 1, 2):
        ticks.append((x, 0, x, -.16))
        canvas.label('axes', x, -.54, str(x), .46, MUTED)
    for y in range(0, height + 1, 2):
        ticks.append((0, y, -.16, y))
        canvas.label('axes', -.55, y, str(y), .46, MUTED)
    canvas.lines('axes', ticks, .045, INK, .01)
    canvas.label('axes', width / 2, -1.26, 'x (m)', .55, INK)
    canvas.label('axes', -.50, height + 1, 'y (m)', .52, INK)


def obstacle(canvas, index, bounds):
    x, y, u, v = bounds
    fill, hatch, edge = PALETTE[index % len(PALETTE)]
    canvas.box('obstacles', bounds, fill)
    # Clip 45-degree hatching to the actual obstacle footprint.
    lines = []
    for i in range(1, ceil((u-x + v-y) / .56)):
        d = i * .56
        left, right = max(x, u-d), min(u, u-d + v-y)
        if right > left:
            lines.append((left, y+left-u+d, right, y+right-u+d))
    canvas.lines('hatching', lines, .035, hatch, .41)
    canvas.curve('outlines', [(x, y), (u, y), (u, v), (x, v), (x, y)], .065, edge, .42)
    cx, cy = (x+u)/2, (y+v)/2
    canvas.disc('badges', cx, cy, .55, edge, .44)
    canvas.label('obstacle_ids', cx, cy, str(index+1), .61, WHITE)


def legend(canvas, width, height, group):
    if group == 'G1':
        y = height + 1
        for x,label,color in [(1.0,'Grid A*',ORANGE),(10.0,'Traditional Hybrid A*',TEAL),
                              (21.0,'Improved Hybrid A*',BLUE)]:
            canvas.lines('legend',[(x,y,x+1.5,y)],.13,color,.04)
            canvas.label('legend',x+4.8,y,label,.44,INK)
        x=width-2.5
        canvas.lines('scale',[(x-1,-1.05,x+1,-1.05)]+
                     [(t,-1.15,t,-.95) for t in (x-1,x,x+1)],.06,INK,.04)
        canvas.label('scale',x,-1.5,'2 m',.44,INK)
        return
    base, plan = 'Improved: position', 'Improved: pose'
    y = height + 1
    canvas.label('legend', 2, y, group, .66, INK)
    canvas.lines('legend', [(3.35, y-.38, 3.35, y+.38)], .04, '#b7c5d0', .02)
    x = width * .22
    canvas.lines('legend', [(x+i*.62, y, x+i*.62+.4, y) for i in range(3)], .14, ORANGE, .04)
    canvas.label('legend', x+3.94, y, base, .55, INK)
    x = width * .54
    canvas.lines('legend', [(x, y, x+1.65, y)], .16, BLUE, .04)
    canvas.label('legend', x+4.12, y, plan, .55, INK)
    x = width - 2.5
    canvas.lines('scale', [(x-1, y-.21, x+1, y-.21)] +
                 [(t, y-.26, t, y-.03) for t in (x-1, x, x+1)], .06, INK, .04)
    canvas.label('scale', x, y+.28, '2 m', .46, INK)


def dashed(data):
    """Split at exact dash boundaries and keep every turn within each dash."""
    s, x, y = (data[key] for key in ('s_m', 'x_m', 'y_m'))
    # Duplicate arc lengths mark grid corners. Sample continuous curves at 5 cm.
    indices = np.where(np.diff(s) == 0)[0] if 'kappa_per_m' not in data else np.arange(0, len(s), 5)
    vertices = s[indices]
    lines = []
    for a in np.arange(0, s[-1], .72):
        b = min(a+.45, s[-1])
        values = np.r_[a, vertices[(vertices > a) & (vertices < b)], b]
        xs, ys = np.interp(values, s, x), np.interp(values, s, y)
        lines.extend(zip(xs[:-1], ys[:-1], xs[1:], ys[1:]))
    return lines


def draw(canvas, scene, trajectories, *, snapshots=False):
    (width, height), start, goal, boxes = scene
    group = 'G1' if 'G1_grid' in trajectories else 'G2'
    base, plan = (('G1_grid', 'G1_hybrid') if group == 'G1' else ('G2_position', 'G2_pose'))
    frame(canvas, width, height)
    for i, bounds in enumerate(boxes):
        obstacle(canvas, i, bounds)
    legend(canvas, width, height, group)

    data = trajectories[plan]
    points = list(zip(data['x_m'][::5], data['y_m'][::5]))
    canvas.curve(plan, points, .17, BLUE, .06)
    if group == 'G1':
        canvas.lines('G1_traditional', dashed(trajectories['G1_traditional']), .14,TEAL,.075)
    canvas.lines(base, dashed(trajectories[base]), .12, ORANGE, .09)
    for (x, y), label, color in ((start, 'Start', GREEN), (goal, 'Goal', RED)):
        if snapshots and label == 'Goal':
            canvas.snapshots(trajectories, goal)
            return
        canvas.disc('endpoint_rims', x, y, .39, WHITE, .11)
        canvas.disc('endpoints', x, y, .31, color, .135)
        canvas.disc('endpoint_centres', x, y, .12, WHITE, .16)
        offset = .98 if label == 'Goal' and group == 'G2' else -.97
        canvas.label('end_labels', x, y+offset, label, .56, color)
    if group == 'G2':
        # Requested yaw of the constrained case, anchored at the goal abscissa.
        x, y = goal
        canvas.lines('target_yaw', [(x, y+1.45, x, y+3.18), (x-.23, y+2.8, x, y+3.18),
                                    (x+.23, y+2.8, x, y+3.18)], .085, BLUE, .04)
        canvas.label('target_yaw', x+1.47, y+2.44, '90 deg', .50, BLUE)


class Svg:
    """Draw in metres with equal axis scales and upright, editable labels."""
    def __init__(self, width, height):
        self.height = height
        w, h = width+3, height+4
        self.parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="-1.8 -2 {w} {h}" '
            f'width="{w*48}" height="{h*48}" font-family="Arial, sans-serif">',
            f'<rect x="-1.8" y="-2" width="{w}" height="{h}" fill="white"/>',
        ]

    def vehicle(self, data, distance, color, dx, dy):
        """A snapshot about the rear axle, using the same bicycle model as RViz."""
        s = data['s_m']
        if distance is not None and distance >= s[-1]:
            return
        i = -1 if distance is None else int(np.searchsorted(s, distance))
        x, y, yaw, steer = (float(data[k][i]) for k in
                            ('x_m', 'y_m', 'yaw_deg', 'steering_deg'))
        angle_text = str(round(yaw, 2) or 0.0)
        # SVG y points down, so positive map yaw and steering rotate negatively.
        self.parts.append(
            f'<g class="vehicle" transform="translate({x:.6f} {self.height-y:.6f}) '
            f'rotate({-yaw:.6f})"><title>s = {s[i]:.2f} m, yaw = {angle_text}°</title>'
            f'<rect x="{-REAR}" y="{-HALF}" width="{FRONT+REAR}" height="{2*HALF}" '
            f'fill="white" fill-opacity=".77" stroke="{color}" stroke-width=".055"/>'
            f'<rect x="{-REAR}" y="{-HALF}" width="{FRONT+REAR}" height="{2*HALF}" '
            f'fill="{color}" fill-opacity=".16"/>')
        for axle, angle in ((0., 0.), (L, steer)):
            for side in (-1, 1):
                self.parts.append(
                    f'<rect x="-.19" y="-.06" width=".38" height=".12" rx=".025" '
                    f'fill="{INK}" transform="translate({axle} {side*(HALF-.09)}) '
                    f'rotate({-angle:.6f})"/>')
        self.parts.append(
            f'<path d="M0 -.07 H1.06 V-.22 L1.48 0 L1.06 .22 V.07 H0 Z" fill="{color}"/>'
            f'<circle r=".09" fill="white" stroke="{color}" stroke-width=".055"/></g>')
        self.parts.append(
            f'<text class="yaw" x="{x+dx:.4f}" y="{self.height-y-dy+.17:.4f}" '
            f'text-anchor="middle" font-size=".51" font-weight="600" fill="{color}">'
            f'ψ = {angle_text}°</text>')

    def snapshots(self, trajectories, goal):
        # Arc length (m) and label offsets tuned to the two fixed layouts.
        # None uses the actual final sample, not the requested goal pose.
        if 'G1_hybrid' in trajectories:
            for s, dx, dy in [(4, -1.12, 1.55), (8, .9, 1.22), (12, -.78, -2.16),
                              (16, .5, -1.25), (21, .42, -1.36), (25, .52, 1.22),
                              (None, 1.22, 1.35)]:
                self.vehicle(trajectories['G1_hybrid'], s, BLUE, dx, dy)
            label_offset = (-1.22, -1.29)
        else:
            self.vehicle(trajectories['G2_pose'], 6, BLUE, -1.82, .78)
            self.vehicle(trajectories['G2_position'], 13, ORANGE, -.12, 1.21)
            self.vehicle(trajectories['G2_pose'], 13, BLUE, 1.10, -1.29)
            self.vehicle(trajectories['G2_position'], None, ORANGE, 3.22, .26)
            self.vehicle(trajectories['G2_pose'], None, BLUE, 0, 2.33)
            label_offset = (-1.58, 1.04)
        x, y = goal
        self.disc('goal', x, y, .19, WHITE, 0)
        self.disc('goal', x, y, .13, RED, 0)
        self.label('goal', x+label_offset[0], y+label_offset[1], 'Goal', .56, RED)

    def lines(self, group, segments, size, color, z):
        path = ''.join(f'M{x:.4f} {self.height-y:.4f}L{u:.4f} {self.height-v:.4f}'
                       for x, y, u, v in segments)
        self.parts.append(f'<path d="{path}" stroke="{color}" stroke-width="{size}"/>')

    def curve(self, group, points, size, color, z):
        coords = ' '.join(f'{x:.4f},{self.height-y:.4f}' for x, y in points)
        self.parts.append(f'<polyline points="{coords}" stroke="{color}" fill="none" '
                          f'stroke-linejoin="round" stroke-width="{size}"/>')

    def box(self, group, bounds, color):
        x, y, u, v = bounds
        self.parts.append(f'<rect x="{x}" y="{self.height-v}" width="{u-x}" '
                          f'height="{v-y}" fill="{color}"/>')

    def disc(self, group, x, y, radius, color, z):
        self.parts.append(f'<circle cx="{x}" cy="{self.height-y}" r="{radius}" fill="{color}"/>')

    def label(self, group, x, y, text, size, color):
        weight = 400 if group == 'axes' else 600
        self.parts.append(f'<text x="{x}" y="{self.height-y+.35*size:.4f}" text-anchor="middle" '
                          f'font-size="{size}" font-weight="{weight}" fill="{color}">'
                          f'{escape(text)}</text>')


def save_svg(path, scene, trajectories, *, snapshots=True):
    canvas = Svg(*scene[0])
    draw(canvas, scene, trajectories, snapshots=snapshots)
    path.write_text('\n'.join(canvas.parts + ['</svg>', '']), encoding='utf-8')

