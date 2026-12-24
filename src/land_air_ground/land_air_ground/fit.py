"""Fit a steerable trajectory to either discontinuous G1 baseline.

The search remains unchanged. The fit uses only the original grid nodes,
the vehicle model and the obstacle map. Distances in m, angles in radians.
"""
import numpy as np
from .simulate import MAPS,L,HALF,HL,CENTER,DELTA,DS,GAP
from .evaluate import separation, analyse_fit

SCENE = MAPS[0]
KNOT = .4
FIT_STEP = .05


def projected_gaps(x,y,angle):
    c,s = np.cos(angle),np.sin(angle)
    cx,cy = x + CENTER*c, y + CENTER*s
    ex = HL*abs(c)+HALF*abs(s)
    ey = HL*abs(s)+HALF*abs(c)
    w,h = SCENE[0]
    gaps = [cx-ex, w-cx-ex, cy-ey, h-cy-ey]
    for x0,y0,x1,y1 in SCENE[3]:
        dx,dy = cx-(x0+x1)/2,cy-(y0+y1)/2
        a,b = (x1-x0)/2,(y1-y0)/2
        gaps.append(np.maximum.reduce([
            abs(dx)-ex-a, abs(dy)-ey-b,
            abs(c*dx+s*dy)-HL-a*abs(c)-b*abs(s),
            abs(c*dy-s*dx)-HALF-a*abs(s)-b*abs(c)]))
    return np.minimum.reduce(gaps)


def basis(intervals,ds):
    # Piecewise linear curvature. Both endpoint wheels point straight ahead.
    n = round(KNOT/ds)
    u = np.arange(intervals*n+1)/n
    B = np.maximum(0,1-abs(u[:,None]-np.arange(1,intervals)))
    H = np.vstack([np.zeros(intervals-1), np.cumsum((B[1:]+B[:-1])*ds/2,axis=0)])
    # Heading at mid-interval, including the quadratic term.
    M = H[:-1]+(3*B[:-1]+B[1:])*ds/8
    return B,H,M


def integrate(params,matrices,ds):
    B,H,M = matrices
    mid = M@params
    x0,y0 = SCENE[1]
    x = x0+ds*np.r_[0.,np.cumsum(np.cos(mid))]
    y = y0+ds*np.r_[0.,np.cumsum(np.sin(mid))]
    return x,y,H@params,B@params


def fit(nodes):
    nodes = np.asarray(nodes)
    lengths = np.linalg.norm(np.diff(nodes,axis=0),axis=1)
    raw_arc = np.r_[0.,np.cumsum(lengths)]
    intervals = round(raw_arc[-1]/KNOT)
    B,H,M = basis(intervals,FIT_STEP)
    u = np.linspace(0,raw_arc[-1],len(B))
    rx,ry = [np.interp(u,raw_arc,z) for z in nodes.T]
    # Initialize each knot from a local average of the unwrapped reference heading.
    angle = np.unwrap(np.arctan2(*np.diff(nodes,axis=0).T[::-1]))
    headings = np.interp(u,(raw_arc[1:]+raw_arc[:-1])/2,angle)
    avg = np.convolve(np.pad(headings,20,mode='edge'),np.ones(41)/41,mode='valid')
    params = np.gradient(avg,FIT_STEP)[8:-1:8]
    diff = np.diff(np.eye(intervals+1)[:,1:-1],axis=0)
    limit = np.tan(DELTA)/L
    weights = np.ones(len(u))
    weights[-1] = 50

    def residual(p,penalty,derivative=False):
        x,y,a,_ = integrate(p,(B,H,M),FIT_STEP)
        d = projected_gaps(x,y,a)
        violation = np.minimum(0,d-GAP-.015)
        excess = np.maximum(0,abs(p)-limit+.003)
        smooth = 1.5
        r = np.concatenate([(x-rx)*weights,(y-ry)*weights,smooth*(diff@p),
                            penalty*violation,penalty*excess])
        if not derivative:
            return r
        mid = M@p
        jx = np.vstack([np.zeros(len(p)), np.cumsum(-np.sin(mid)[:,None]*M*FIT_STEP,axis=0)])
        jy = np.vstack([np.zeros(len(p)), np.cumsum(np.cos(mid)[:,None]*M*FIT_STEP,axis=0)])
        eps = 1e-6
        grad = [(projected_gaps(x+dx,y+dy,a+da)-d)/eps
                for dx,dy,da in [(eps,0,0),(0,eps,0),(0,0,eps)]]
        jd = grad[0][:,None]*jx+grad[1][:,None]*jy+grad[2][:,None]*H
        jd[violation==0] = 0
        jac = np.vstack([weights[:,None]*jx,weights[:,None]*jy,smooth*diff,
                         penalty*jd,penalty*np.diag(np.sign(p)*(excess>0))])
        return r,jac

    for penalty in (2,10,50):
        for _ in range(45):
            r,j = residual(params,penalty,True)
            step = np.linalg.solve(j.T@j+.01*np.eye(len(params)), -j.T@r)
            for scale in 2.**(-np.arange(14)):
                trial = params+scale*step
                new = residual(trial,penalty)
                if new@new < r@r:
                    params = trial
                    break
            if np.max(abs(scale*step))<1e-6:
                break
    return params




def verify_fitted_reference(params, x, y):
    """Independent 1 mm check, separate from planning-time measurements."""
    fine = integrate(params,basis(len(params)+1,.001),.001)
    assert separation(SCENE,*fine[:3]).min()>=GAP
    assert np.hypot(fine[0][::10]-x,fine[1][::10]-y).max()<.0001


def fit_baseline(nodes, *, validate_fine=True):
    params = fit(nodes)
    result = integrate(params,basis(len(params)+1,DS),DS)
    if validate_fine:
        verify_fitted_reference(params,result[0],result[1])
    return analyse_fit(SCENE,*result),params
