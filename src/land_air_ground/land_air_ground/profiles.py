"""Publication-style vector state curves using only the Python standard library and NumPy."""
from xml.sax.saxutils import escape
import numpy as np
from .simulate import V


def save_profiles(path, trajectories):
    g1 = 'G1_grid' in trajectories
    series = ([('G1_grid_fit','栅格 A*（拟合）','#BE4B17','8 4'),
               ('G1_traditional_fit','传统 Hybrid A*（拟合）','#13836D','10 4 2 4'),
               ('G1_hybrid','改进 Hybrid A*','#005790','')] if g1 else
              [('G2_position','改进法（仅位置）','#BE4B17','8 4'),
               ('G2_pose','改进法（位置与航向）','#005790','')])
    key,xmax,step = ('s_m',32,4) if g1 else ('t_s',18,2)
    panels = [('yaw_deg','航向角 / (°)',(-105,105) if g1 else (-15,105),
               [-90,-45,0,45,90] if g1 else [0,30,60,90],[]),
              ('steering_deg','前轮转角 / (°)',(-36,36),[-30,-15,0,15,30],[-30,30]),
              ('speed_mps','速度 / (m/s)',(0,2.5),[0,1,2],[V])]
    ink,grid='#182534','#D6E0E7'
    parts=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 735" '
           'width="900" height="735" font-family="Times New Roman, Noto Sans CJK SC, sans-serif">',
           '<rect width="900" height="735" fill="white"/>']

    def line(x,y,u,v,color,width=1,dash=''):
        parts.append(f'<line x1="{x}" y1="{y}" x2="{u}" y2="{v}" stroke="{color}" '
                     f'stroke-width="{width}" stroke-dasharray="{dash}"/>')

    def label(x,y,value,align='middle',angle=0):
        parts.append(f'<text x="{x}" y="{y}" font-size="19" dominant-baseline="middle" '
                     f'text-anchor="{align}" transform="rotate({angle} {x} {y})" fill="{ink}">'
                     f'{escape(str(value))}</text>')

    for i,(_,title,color,dash) in enumerate(series):
        x=(68,318,650)[i] if g1 else (96,470)[i]
        line(x,24,x+33,24,color,3,dash)
        label(x+40,24,title,'start')
    line(355,54,390,54,'#667580',1.5,'6 4')
    label(397,54,'约束边界','start')
    for j,(field,title,(lo,hi),ticks,limits) in enumerate(panels):
        left, top, width, height = 105,82+j*207,765,169
        def xy(a,b):
            return left+a*width/xmax,top+(hi-b)*height/(hi-lo)
        for a in range(0,xmax+1,step):
            x,_=xy(a,0)
            line(x,top,x,top+height,grid,.75)
            label(x,top+height+15,a)
        for b in ticks:
            _,y=xy(0,b)
            line(left,y,left+width,y,grid,.75)
            label(left-11,y,b,'end')
        for b in limits:
            _,y=xy(0,b)
            line(left,y,left+width,y,'#667580',1.3,'6 4')
        parts.append(f'<rect x="{left}" y="{top}" width="{width}" height="{height}" '
                     f'fill="none" stroke="{ink}" stroke-width="1.4"/>')
        label(29,top+height/2,title,angle=-90)
        for name,_,color,dash in series:
            data=trajectories[name]
            indices=np.unique(np.r_[np.arange(0,len(data[key]),3),len(data[key])-1])
            points=' '.join(f'{x:.3f},{y:.3f}' for x,y in
                            (xy(a,b) for a,b in zip(data[key][indices],data[field][indices])))
            parts.append(f'<polyline points="{points}" fill="none" stroke="{color}" '
                         f'stroke-width="2.8" stroke-dasharray="{dash}" stroke-linejoin="round"/>')
    label(487,719,'路径弧长 s / m' if g1 else '时间 t / s')
    path.write_text('\n'.join(parts+['</svg>']),encoding='utf-8')
