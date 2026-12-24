"""Reconstruct paths, apply speed limits, measure clearance and record timings."""
from .simulate import ( grid, traditional, LOCAL, YAW, DA, DK, N, DS, V, ACC, BRAKE,
                      LAT, DELTA, RATE, L, HL, HALF, CENTER, FRONT, REAR, TOL)
import math
import numpy as np

def grid_samples(nodes):
    points = np.asarray(nodes)
    delta = np.diff(points,axis=0)
    theta = np.arctan2(delta[:,1],delta[:,0])
    jump = np.diff(np.unwrap(theta))
    jumps = np.abs(jump)>1e-7
    samples = []
    arc = 0.
    for p,d,a in zip(points,delta,theta):
        length = np.linalg.norm(d)
        for f in np.linspace(0,1,1+math.ceil(length/.01)):
            samples.append([arc+length*f,*(p+d*f),a])
        arc += length
    return np.array(samples).T,dict(corners=int(jumps.sum()),max_jump_deg=float(np.degrees(abs(jump).max())))

def reconstruct(nodes):
    data = [[nodes[0][0],nodes[0][1],0.,0.]]
    for (x,y,h,j),(_,_,_,k) in zip(nodes,nodes[1:]):
        c,s = YAW[h]
        for dx,dy,a,q in LOCAL[j,k]:
            data.append([x+c*dx-s*dy,y+s*dx+c*dy,h*DA+a,q])
    x,y,psi,kappa = np.asarray(data).T
    return np.arange(len(x))*DS,x,y,np.unwrap(psi),kappa


def reconstruct_constant(nodes):
    """Duplicate the arc coordinate at steering jumps; retain both curvatures."""
    data = [[0., nodes[0][0], nodes[0][1], 0., 0.]]
    for i, ((x,y,h,j),(_,_,_,k)) in enumerate(zip(nodes,nodes[1:])):
        c,s = YAW[h]
        if j != k:
            data.append([i*N*DS,x,y,h*DA,DK*k])
        for n,(dx,dy,a,q) in enumerate(LOCAL[k,k],1):
            data.append([(i*N+n)*DS,x+c*dx-s*dy,y+s*dx+c*dy,h*DA+a,q])
    a,x,y,psi,kappa = np.asarray(data).T
    return a,x,y,np.unwrap(psi),kappa

def speed_profile(k):
    # Constant acceleration on each 1 cm interval. Both endpoint speeds
    # obey each adjacent interval's conservative lateral and steering limits.
    peak = np.maximum(abs(k[:-1]),abs(k[1:]))
    d_k = np.abs(np.diff(k))/DS
    vlim = np.minimum(V,np.sqrt(LAT/np.maximum(peak,1e-12)))
    vlim = np.minimum(vlim,RATE/(L*np.maximum(d_k,1e-12)))
    # Suppress brief re-acceleration between consecutive steering transitions.
    window = np.lib.stride_tricks.sliding_window_view(np.pad(vlim,N//2,mode='edge'),N)
    speed = window.min(axis=1)
    speed[0] = speed[-1] = 0.
    for i in range(1,len(speed)):
        speed[i] = min(speed[i],math.sqrt(speed[i-1]**2+2*ACC*DS))
    for i in range(len(speed)-2,-1,-1):
        speed[i] = min(speed[i],math.sqrt(speed[i+1]**2+2*BRAKE*DS))
    dt = 2*DS/(speed[:-1]+speed[1:])
    a = np.diff(speed)/dt
    t = np.r_[0.,np.cumsum(dt)]
    delta = np.arctan(L*k)
    rate = L*np.diff(k)/DS*speed[:-1]/(1+(L*k[:-1])**2)
    vsup = np.maximum(speed[:-1],speed[1:])
    assert a.min()>=-BRAKE-1e-8 and a.max()<=ACC+1e-8 and speed.max()<=V+1e-8
    assert max(peak*vsup**2)<=LAT+1e-8 and max(L*d_k*vsup)<=RATE+1e-8
    assert max(abs(delta))<=DELTA and speed[-1]==0 and k[-1]==0
    return t,speed,np.r_[a,0],delta,np.r_[rate,0]

def separation(scene,x,y,psi):
    # Minimum Euclidean distance between two disjoint rectangles:
    # check both sets of vertices against the other rectangle in its own frame.
    (w,b),_,_,boxes = scene
    c,s = np.cos(psi),np.sin(psi)
    u,v = x+CENTER*c,y+CENTER*s
    ex,ey = HL*abs(c)+HALF*abs(s),HL*abs(s)+HALF*abs(c)
    best = np.minimum.reduce([u-ex,w-u-ex,v-ey,b-v-ey])
    for x0,y0,x1,y1 in boxes:
        dx,dy = u-(x0+x1)/2,v-(y0+y1)/2
        a,d = (x1-x0)/2,(y1-y0)/2
        sep = np.maximum.reduce([abs(dx)-ex-a,abs(dy)-ey-d,
            abs(dx*c+dy*s)-HL-a*abs(c)-d*abs(s),
            abs(dy*c-dx*s)-HALF-a*abs(s)-d*abs(c)])
        assert sep.min()>0, 'Envelope intersection'
        for i in (-1,1):
            for j in (-1,1):
                px,py = dx+i*HL*c-j*HALF*s,dy+i*HL*s+j*HALF*c
                dist = np.hypot(np.maximum(abs(px)-a,0),np.maximum(abs(py)-d,0))
                best = np.minimum(best,dist)
                px,py = dx+i*a,dy+j*d
                dist = np.hypot(np.maximum(abs(px*c+py*s)-HL,0),
                                np.maximum(abs(py*c-px*s)-HALF,0))
                best = np.minimum(best,dist)
    assert best.min()>0
    return best

def analyse(name,func,scene,path,n):
    metrics = dict(expanded=n)
    if func is grid:
        (s,x,y,yaw),extra = grid_samples(path)
        metrics.update(extra)
    elif func is traditional:
        s,x,y,yaw,k = reconstruct_constant(path)
    else:
        s,x,y,yaw,k = reconstruct(path)
    clearance = separation(scene,x,y,yaw)
    err = math.hypot(x[-1]-scene[2][0],y[-1]-scene[2][1])
    assert err<=TOL
    metrics.update(length_m=s[-1],terminal_x=x[-1],terminal_y=y[-1],position_error_m=err,
                   yaw_deg=np.degrees(yaw[-1]),clearance_m=min(clearance),
                   min_clearance_s=s[clearance.argmin()])
    columns = dict(s_m=s,x_m=x,y_m=y,yaw_deg=np.degrees(yaw),clearance_m=clearance)
    if func is not grid:
        delta = np.arctan(L*k)
        jumps = (np.diff(s)==0) & (abs(np.diff(k))>1e-8)
        metrics.update(corners=0,curvature_jumps=int(jumps.sum()),
                       peak_curvature=max(abs(k)),peak_steering_deg=np.degrees(max(abs(delta))),
                       steering_variation_deg=np.degrees(sum(abs(np.diff(delta)))))
        columns.update(kappa_per_m=k,steering_deg=np.degrees(delta))
    if func is not grid and func is not traditional:
        t,v,a,steer,rate = speed_profile(k)
        ay = k*v**2
        columns.update(t_s=t,speed_mps=v,accel_mps2=a,lateral_mps2=ay,kappa_per_m=k,
                       steering_deg=np.degrees(steer),steering_rate_dps=np.degrees(rate))
        metrics.update(time_s=t[-1],peak_v=v.max(),end_v=v[-1],min_ax=a.min(),max_ax=a.max(),
                       peak_lateral=max(abs(ay)),peak_curvature=max(abs(k)),
                       peak_steering_deg=np.degrees(max(abs(steer))),
                       peak_rate_dps=np.degrees(max(abs(rate))))
        if name.startswith('G2'):
            metrics['yaw_error_deg']=abs((metrics['yaw_deg']-90+180)%360-180)
        if name=='G2_pose':
            assert metrics['yaw_error_deg']<=3.75+1e-6
    return metrics, columns


def analyse_fit(scene, x, y, yaw, k):
    """Shared post-processing metrics for the two discontinuous baselines."""
    s = np.arange(len(x))*DS
    gap = separation(scene,x,y,yaw)
    err = math.hypot(x[-1]-scene[2][0],y[-1]-scene[2][1])
    assert err<=TOL and gap.min()>=.2
    t,v,a,delta,rate = speed_profile(k)
    ay = k*v**2
    columns = dict(s_m=s,x_m=x,y_m=y,yaw_deg=np.degrees(yaw),clearance_m=gap,
                   t_s=t,speed_mps=v,accel_mps2=a,lateral_mps2=ay,kappa_per_m=k,
                   steering_deg=np.degrees(delta),steering_rate_dps=np.degrees(rate))
    metrics = dict(length_m=s[-1],position_error_m=err,yaw_deg=np.degrees(yaw[-1]),
                   clearance_m=gap.min(),time_s=t[-1],peak_v=v.max(),end_v=v[-1],
                   min_ax=a.min(),max_ax=a.max(),peak_lateral=max(abs(ay)),
                   peak_curvature=max(abs(k)),peak_steering_deg=np.degrees(max(abs(delta))),
                   peak_rate_dps=np.degrees(max(abs(rate))),
                   steering_variation_deg=np.degrees(sum(abs(np.diff(delta)))))
    return metrics,columns

