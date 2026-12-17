"""Publication-quality SVG and 300 dpi PNG from actual experiment arrays."""
from pathlib import Path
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


def grid_scene(c, world, origin, scale, paths=(), subtitle=None):
    X,Y,Z = world.size
    res = world.p.resolution
    def project(p):
        x,y,z = p
        return (origin[0]+scale*(x-0.78*y), origin[1]-scale*(0.32*x+0.42*y+0.92*z))

    def seg(a,b,color=LIGHT,width=0.65):
        c.line([project(a), project(b)],color,width)

    # Boundary is the room envelope, shown as an outline and gridded back planes.
    for y in np.arange(0,Y+res/2,res):
        seg((0,y,0),(X,y,0))
    for x in np.arange(0,X+res/2,res):
        seg((x,0,0),(x,Y,0))
    for z in np.arange(0,Z+0.1,2):
        seg((X,0,z),(X,Y,z),"#d8e6e9",0.7)
        seg((0,Y,z),(X,Y,z),"#d8e6e9",0.7)
    for x in range(0,int(X)+1,2):
        seg((x,Y,0),(x,Y,Z),"#e0e8ea",0.7)
    for y in range(0,int(Y)+1,2):
        seg((X,y,0),(X,y,Z),"#e0e8ea",0.7)
    for a,b in [((0,0,0),(X,0,0)),((X,0,0),(X,Y,0)),((X,Y,0),(0,Y,0)),((0,Y,0),(0,0,0)),
                ((X,0,0),(X,0,Z)),((0,Y,0),(0,Y,Z)),((X,Y,0),(X,Y,Z)),
                ((X,0,Z),(X,Y,Z)),((X,Y,Z),(0,Y,Z))]:
        seg(a,b,"#8198a8",1.2)
    for lo,hi in sorted(world.boxes,key=lambda box: float(np.sum(box[:, :2])),reverse=True):
        x,y,z=lo; u,v,h=hi
        top = "#8acfa5" if h<4 else "#69bb91" if h<5.5 else "#4ea488"
        c.polygon([project(q) for q in [(x,y,z),(u,y,z),(u,y,h),(x,y,h)]],"#438875","#336d61",0.8)
        c.polygon([project(q) for q in [(x,y,z),(x,v,z),(x,v,h),(x,y,h)]],"#327862","#2a6658",0.8)
        c.polygon([project(q) for q in [(x,y,h),(u,y,h),(u,v,h),(x,v,h)]],top,"#367c67",0.8)
        for xx in np.arange(x,u+res/2,res):
            seg((xx,y,z),(xx,y,h),"#76b29c",0.45)
            seg((xx,y,h),(xx,v,h),"#3b9478",0.5)
        for yy in np.arange(y,v+res/2,res):
            seg((x,yy,z),(x,yy,h),"#69a68f",0.45)
            seg((x,yy,h),(u,yy,h),"#3b9478",0.5)
        for zz in np.arange(z,h+res/2,res):
            seg((x,y,zz),(u,y,zz),"#76b29c",0.45)
            seg((x,y,zz),(x,v,zz),"#69a68f",0.45)
    for path,color,dashed in paths:
        pts=[project(q) for q in path]
        c.line(pts,"white",4.5)
        c.line(pts,color,2.4,dashed)
    for voxel,label,color in ((world.start,"Start",BLUE),(world.goal,"Goal","#8b417e")):
        pt=world.point(voxel)
        seg((pt[0],pt[1],0),pt,color,0.9)
        p=project(pt)
        c.circle(p,4.7,color)
        c.text((p[0]+7,p[1]-10),label,13,color,bold=True)
    for axis,point in (("x / m",(X+1,0,0)),("y / m",(0,Y+1,0)),("z / m",(X,Y,Z+0.55))):
        c.text(project(point),axis,12,GRAY)
    for n in range(0,int(X)+1,5):
        p=project((n,0,0))
        c.text((p[0],p[1]+12),n,10,GRAY,"middle")
    for n in range(5,int(Y)+1,5):
        p=project((0,n,0))
        c.text((p[0]-9,p[1]+6),n,10,GRAY,"end")
    for n in range(2,int(Z)+1,2):
        p=project((X,Y,n))
        c.text((p[0]+6,p[1]),n,10,GRAY)


def legend(c, entries, x, y):
    for label,color,dashed in entries:
        c.line([(x,y),(x+28,y)],color,2.3,dashed)
        c.text((x+36,y),label,14)
        x += 36+len(label)*7.7+30


def plot(c, box, series, xlabel, ylabel, limit=None, ymin=0, ymax=None):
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
    for k in range(6):
        xx=xmax*k/5
        p=transform(xx,ymin)
        c.line([(p[0],y),(p[0],y+h)],LIGHT,0.7)
        c.text((p[0],y+h+16),f"{xx:.1f}",12,GRAY,"middle")
    for k in range(5):
        yy=ymin+(ymax-ymin)*k/4
        p=transform(0,yy)
        c.line([(x,p[1]),(x+w,p[1])],LIGHT,0.7)
        c.text((x-9,p[1]),f"{yy:.1f}" if ymax<25 else f"{yy:.0f}",12,GRAY,"end")
    c.line([(x,y),(x+w,y),(x+w,y+h),(x,y+h),(x,y)],"#778590",0.9)
    if limit is not None:
        c.line([transform(0,limit),transform(xmax,limit)],GRAY,1.2,True)
    for a,b,color,dashed in series:
        c.line([transform(xx,yy) for xx,yy in zip(a,b)],color,2,dashed)
    c.text((x,y-13),ylabel,14,INK,bold=True)
    c.text((x+w/2,y+h+37),xlabel,13,INK,"middle")


def make_figures(output, world, results, summary, data, timing):
    output=Path(output)
    c=Canvas(1050,740)
    c.text((35,28),"Shared 3D voxel environment",22,INK,bold=True)
    c.text((35,56),"22 × 17 × 12 m   |   voxel resolution 0.5 m",15,GRAY)
    grid_scene(c,world,(405,650),23)
    c.text((38,715),"Physical obstacles shown; planning uses inflated occupied voxels and room boundary.",14,GRAY)
    c.save(output,"01_voxel_map")
    for key,name in (("raw","02_raw_paths"),("adjusted","03_smoothed_paths")):
        c=Canvas(1050,740)
        c.text((35,28),"3D path search comparison" if key=="raw" else "Quintic Bézier flight trajectories",22,INK,bold=True)
        legend(c,[("3D A*",ORANGE,True),("3D Lazy Theta*",BLUE,False)],35,58)
        paths=[]
        for method,color,dashed in (("astar",ORANGE,True),("lazy_theta",BLUE,False)):
            r=results[method][key]
            paths.append((r if key=="raw" else r[::3,1:4],color,dashed))
        grid_scene(c,world,(405,650),23,paths)
        c.text((38,715),"Path lines are overlaid for visibility. The same 3D map and clearance rules apply.",14,GRAY)
        c.save(output,name)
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
    c=Canvas(1050,450)
    c.text((40,28),"Search time across repeated trials",20,INK,bold=True)
    legend(c,[("3D A*",ORANGE,True),("3D Lazy Theta*",BLUE,False)],75,60)
    series=[]
    for method,color,ds in (("astar",ORANGE,True),("lazy_theta",BLUE,False)):
        vals=np.array([r["search_ms"] for r in timing[method]])
        series.append((np.arange(1,len(vals)+1),vals,color,ds))
    plot(c,(90,110,880,270),series,"Repeat index","Search time / ms")
    c.save(output,"06_search_time")
    c=Canvas(920,750)
    c.text((35,25),"Plan view of the 3D flight trajectories",22,INK,bold=True)
    legend(c,[("3D A*",ORANGE,True),("3D Lazy Theta*",BLUE,False)],35,57)
    x0,y0,scale=90,660,34
    def xy(x,y): return (x0+scale*x,y0-scale*y)
    X,Y,_=world.size
    for x in np.arange(0,X+0.25,0.5):
        c.line([xy(x,0),xy(x,Y)],LIGHT,0.6)
    for y in np.arange(0,Y+0.25,0.5):
        c.line([xy(0,y),xy(X,y)],LIGHT,0.6)
    for lo,hi in world.boxes:
        x,y,_=lo; u,v,h=hi
        c.polygon([xy(x,y),xy(u,y),xy(u,v),xy(x,v)],"#9dceb1","#57866a",1.1)
        c.text(xy((x+u)/2,(y+v)/2),f"{h:g} m",12,INK,"middle")
    for method,color,ds in (("astar",ORANGE,True),("lazy_theta",BLUE,False)):
        A=data[method]
        pts=[xy(row[1],row[2]) for row in A[::3]]
        c.line(pts,"white",4.2)
        c.line(pts,color,2.2,ds)
    for q,label,color in ((world.start,"Start",BLUE),(world.goal,"Goal","#8b417e")):
        p=xy(*world.point(q)[:2])
        c.circle(p,5,color)
        c.text((p[0]+9,p[1]-12),label,13,color,bold=True)
    c.line([xy(0,0),xy(X,0),xy(X,Y),xy(0,Y),xy(0,0)],GRAY,1)
    for x in range(0,int(X)+1,2):
        p=xy(x,0); c.text((p[0],p[1]+15),x,12,GRAY,"middle")
    for y in range(0,int(Y)+1,2):
        p=xy(0,y); c.text((p[0]-10,p[1]),y,12,GRAY,"end")
    c.text((465,700),"x / m",14,INK,"middle")
    c.text((30,90),"y / m",14,INK)
    c.text((35,731),"Obstacle labels show heights. See altitude and clearance curves for vertical separation.",13,GRAY)
    c.save(output,"07_plan_view")
