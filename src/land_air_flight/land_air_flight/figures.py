"""Publication-quality SVG and 300 dpi PNG from actual experiment arrays."""
from pathlib import Path
from .voxel import layer_colors
from xml.sax.saxutils import escape
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont

BLUE, ORANGE, INK, GRAY, LIGHT = "#12649c", "#c26627", "#253442", "#687985", "#e4e9ec"


class Canvas:
    def __init__(self, width, height):
        self.w, self.h, self.scale = width, height, 3
        self.svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">', '<rect width="100%" height="100%" fill="white"/>']
        self.image = Image.new("RGB", (width*self.scale, height*self.scale), "white")
        self.draw = ImageDraw.Draw(self.image)

    def xy(self, p):
        return tuple(round(x*self.scale) for x in p)

    def line(self, points, color=INK, width=1, dash=False):
        points = list(points)
        if len(points) < 2:
            return
        if dash:
            # Draw fixed-length dashed polyline in both vector and raster.
            phase = 0.0
            for a, b in zip(points, points[1:]):
                a, b = np.array(a), np.array(b)
                dist = np.linalg.norm(b-a)
                if dist < 1e-10:
                    continue
                at = 0.0
                while at < dist:
                    step = min(dist-at, (6 if phase < 6 else 10)-phase)
                    if phase < 6:
                        self.line([a+(b-a)*at/dist, a+(b-a)*(at+step)/dist], color, width)
                    at += step
                    phase = (phase+step) % 10
            return
        path = " ".join(f"{x:.3f},{y:.3f}" for x,y in points)
        self.svg.append(f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round" stroke-linecap="round"/>')
        self.draw.line([self.xy(p) for p in points], fill=color, width=max(1, round(width*self.scale)), joint="curve")

    def polygon(self, pts, color, stroke=None, width=1):
        pts = list(pts)
        self.svg.append(f'<polygon points="{" ".join(f"{x:.3f},{y:.3f}" for x,y in pts)}" fill="{color}" stroke="{stroke or "none"}" stroke-width="{width}"/>')
        self.draw.polygon([self.xy(p) for p in pts], fill=color)
        if stroke:
            self.line(pts+[pts[0]], stroke, width)

    def circle(self, p, radius, color, stroke="white"):
        x,y = p
        self.svg.append(f'<circle cx="{x}" cy="{y}" r="{radius}" fill="{color}" stroke="{stroke}" stroke-width="1.5"/>')
        self.draw.ellipse([self.xy((x-radius,y-radius)), self.xy((x+radius,y+radius))], fill=color, outline=stroke, width=2*self.scale)

    def text(self, p, label, size=15, color=INK, anchor="start", bold=False):
        x,y = p
        font_name = "Arial"
        weight = ' font-weight="600"' if bold else ""
        self.svg.append(f'<text x="{x}" y="{y}" font-family="Arial, sans-serif" font-size="{size}" fill="{color}" text-anchor="{anchor}" dominant-baseline="middle"{weight}>{escape(str(label))}</text>')
        fonts = (["C:/Windows/Fonts/arialbd.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"] if bold else
                 ["C:/Windows/Fonts/arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"])
        font = next((ImageFont.truetype(f, size*self.scale) for f in fonts if Path(f).exists()), None)
        self.draw.text(self.xy(p), str(label), font=font, fill=color, anchor={"start":"lm","middle":"mm","end":"rm"}[anchor])

    def save(self, output, name):
        (output/(name+".svg")).write_text("\n".join(self.svg+["</svg>"]), encoding="utf-8")
        self.image.save(output/(name+".png"), dpi=(300,300))


def hex_color(rgb):
    return "#" + "".join(f"{round(component):02x}" for component in rgb)


def draw_voxels(canvas, world, project, top_view):
    # Project only exposed faces of occupied cubes. In this camera octant
    # increasing x, decreasing y and increasing z are nearer the viewer.
    raw = world.raw
    palette = layer_colors(world)
    faces = [
        ((0, 0, 1), ((0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)), 1.0),
        ((1, 0, 0), ((1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)), .80),
        ((0, -1, 0), ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)), .94),
    ]
    visible = []
    padded = np.pad(raw, 1)
    for normal, corners, light in faces[:1 if top_view else 3]:
        slices = tuple(slice(1 + d, 1 + d + n) for d, n in zip(normal, raw.shape))
        for x, y, z in np.argwhere(raw & ~padded[slices]).tolist():
            visible.append((x - y + z, x, y, z, corners, light))
    step = world.p.resolution
    for _, x, y, z, corners, light in sorted(visible, key=lambda face: face[0]):
        vertices = [project(((x+i)*step, (y+j)*step, (z+k)*step)) for i,j,k in corners]
        rgb = palette[z] * light
        canvas.polygon(vertices, hex_color(rgb), hex_color(.66*rgb), .5)


def render_map(world, top_view=False):
    width, border = 1240, 36
    angle = math.radians(0 if top_view else 17)
    elevation = math.radians(90 if top_view else 50)
    ca, sa = math.cos(angle), math.sin(angle)
    ce, se = math.cos(elevation), math.sin(elevation)
    X, Y, _ = world.size
    Z = world.boxes[:, 1, 2].max()
    scale = (width - 2*border) / (X*ca + Y*sa)
    height = math.ceil(2*border + scale*((X*sa+Y*ca)*se+Z*ce))
    c = Canvas(width, height)

    def project(point):
        x, y, z = point
        return (border + scale*(x*ca + y*sa),
                border + scale*((x*sa + (Y-y)*ca)*se + (Z-z)*ce))

    step = world.p.resolution
    for x in np.arange(0, X+step/2, step):
        c.line([project((x,0,0)), project((x,Y,0))], "#d8dee4", .75)
    for y in np.arange(0, Y+step/2, step):
        c.line([project((0,y,0)), project((X,y,0))], "#d8dee4", .75)
    draw_voxels(c, world, project, top_view)
    return c, project


def map_variants(output, world, results):
    # Reuse the projected geometry for each variant. White casings make
    # overflight visible above the walls, even in the vertical projection.
    for top_view in (False, True):
        base, project = render_map(world, top_view)
        variants = ([("01_voxel_map_top", None), ("07_plan_view", "adjusted"),
                     ("09_g4_plan_view", "shared")] if top_view else
                    [("01_voxel_map", None), ("02_raw_paths", "raw"),
                     ("03_smoothed_paths", "adjusted"), ("08_g4_flight", "shared")])
        for name, mode in variants:
            c = Canvas(base.w, base.h)
            c.image.paste(base.image)
            c.svg = base.svg.copy()
            if mode:
                methods = ["lazy_theta"] if mode == "shared" else ["lazy_theta", "astar"]
                paths = []
                for method in methods:
                    record = results[method]
                    xyz = record["raw"] if mode == "raw" else record["adjusted"][:, 1:4]
                    paths.append([project(p) for p in xyz])
                for path in paths:
                    c.line(path, "white", 7)
                c.line(paths[0], "#123758", 4.1)
                if len(paths) == 2:
                    c.line(paths[1], "#f07716", 3.4, True)
                    legend(c, [("3D A*", "#f07716", True),
                               ("3D Lazy Theta*", "#123758", False)], 44, 16)
            for index, label, color in [(world.start, "Start", "#00664e"),
                                        (world.goal, "Goal", "#ae174c")]:
                x, y = project(world.point(index))
                c.circle((x,y), 9, color)
                offset = (0, -24) if top_view else ((-18, -23) if index == world.start else (-30, 12))
                c.text((x+offset[0], y+offset[1]), label, 17, color, "middle", True)
            c.save(output, name)


def legend(c, entries, x, y):
    for label,color,dashed in entries:
        c.line([(x,y),(x+28,y)],color,2.3,dashed)
        c.text((x+36,y),label,14)
        x += 36+len(label)*7.7+30


def plot(c, box, series, xlabel, ylabel, limit=None, ymin=0, ymax=None, trials=False):
    x,y,w,h=box
    xs=np.concatenate([a for a,b,_,_ in series])
    ys=np.concatenate([b for a,b,_,_ in series])
    xmax=float(max(xs))
    if ymax is None:
        ymax=float(max(max(ys),limit or 0))*1.12
    if ymax<=ymin:
        ymax=ymin+1
    def transform(a,b):
        return (x+w*a/xmax,y+h-h*(b-ymin)/(ymax-ymin))
    if trials:
        count = int(xmax)
        xmax = count + 1
        ticks = range(1, count+1, max(1, math.ceil(count/15)))
    else:
        ticks = np.linspace(0, xmax, 6)
    for xx in ticks:
        p=transform(xx,ymin)
        c.line([(p[0],y),(p[0],y+h)],LIGHT,0.7)
        c.text((p[0],y+h+16),str(xx) if trials else f"{xx:.1f}",12,GRAY,"middle")
    for k in range(5):
        yy=ymin+(ymax-ymin)*k/4
        p=transform(0,yy)
        c.line([(x,p[1]),(x+w,p[1])],LIGHT,0.7)
        c.text((x-9,p[1]),f"{yy:.1f}" if ymax<25 else f"{yy:.0f}",12,GRAY,"end")
    c.line([(x,y),(x+w,y),(x+w,y+h),(x,y+h),(x,y)],"#778590",0.9)
    if limit is not None:
        c.line([transform(0,limit),transform(xmax,limit)],GRAY,1.2,True)
    for a,b,color,dashed in series:
        points = [transform(xx,yy) for xx,yy in zip(a,b)]
        c.line(points,color,2,dashed)
        if trials and len(points) <= 60:
            for point in points:
                c.circle(point, 4.5, color)
    c.text((x,y-13),ylabel,14,INK,bold=True)
    c.text((x+w/2,y+h+37),xlabel,13,INK,"middle")


def make_figures(output, world, results, summary, data, timing):
    output=Path(output)
    map_variants(output, world, results)
    c=Canvas(1040,490)
    legend(c,[("3D A*",ORANGE,True),("3D Lazy Theta*",BLUE,False),("Safety margin",GRAY,True)],75,25)
    for k, ylabel, col, limit in [(0,"Altitude / m",3,None),(1,"Body clearance / m",14,world.p.margin)]:
        series=[]
        for method,color,ds in (("astar",ORANGE,True),("lazy_theta",BLUE,False)):
            A=data[method]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(A[:,1:4],axis=0),axis=1))]
            series.append((s[::3],A[::3,col],color,ds))
            # Include final sample, omitted by some stride lengths.
            series[-1]=(np.r_[series[-1][0],s[-1]],np.r_[series[-1][1],A[-1,col]],color,ds)
        plot(c,(72+k*510,95,440,300),series,"Path arc length / m",ylabel,limit)
    c.save(output,"04_altitude_clearance")
    c=Canvas(1040,790)
    legend(c,[("Initial time",ORANGE,True),("Adjusted time",BLUE,False),("Constraint",GRAY,True)],75,25)
    p=world.p
    for i,(ylabel,col,limit) in enumerate([("Speed / (m/s)",10,p.max_speed),
                     ("Acceleration / (m/s²)",11,p.max_acceleration),
                     ("Total thrust / N",12,p.mass*p.gravity*p.thrust_ratio),
                     ("Tilt angle / deg",13,p.max_tilt_deg)]):
        series=[]
        for method,color,ds in (("initial_time",ORANGE,True),("adjusted_time",BLUE,False)):
            A=data[method]
            selected=np.unique(np.r_[np.arange(0,len(A),3),len(A)-1])
            series.append((A[selected,0],A[selected,col],color,ds))
        plot(c,(72+(i%2)*510,90+(i//2)*365,440,275),series,"Flight time / s",ylabel,limit)
    c.save(output,"05_time_constraints")
    for key, label, name in [
        ("search_ms", "Search time / ms", "06_search_time"),
        ("planning_ms", "Total planning time / ms", "10_planning_time"),
    ]:
        c = Canvas(960, 420)
        legend(c, [("3D A*", ORANGE, True), ("3D Lazy Theta*", BLUE, False)], 355, 27)
        series = []
        for method, color, dashed in (("astar", ORANGE, True), ("lazy_theta", BLUE, False)):
            values = [trial[key] for trial in timing[method]]
            series.append((np.arange(1, len(values)+1), values, color, dashed))
        plot(c, (74, 66, 852, 300), series, "Trial", label, trials=True)
        c.save(output, name)
