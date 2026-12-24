"""Independent fine-step quadrature of the saved curvature sequences."""
import csv
import json
import numpy as np
from .simulate import MAPS, DK, DA, STEP, L, RATE, LAT, TOL
from .evaluate import separation

def verify(output):
    nodes=json.loads((output/'nodes.json').read_text())
    stats=json.loads((output/'metrics.json').read_text())
    timing_file = output/'timing_full_ms.csv'
    if timing_file.exists():
        with timing_file.open(newline='',encoding='utf-8') as handle:
            timings = list(csv.DictReader(handle))
        assert {row['algorithm'] for row in timings}==set(nodes)
        counts=[]
        for name in nodes:
            rows=[row for row in timings if row['algorithm']==name]
            values=np.array([[float(row[key]) for key in
                              ('search_ms','postprocess_ms','total_ms')] for row in rows])
            assert len(rows)>0 and np.all(values>0)
            assert [int(row['trial']) for row in rows]==list(range(1,len(rows)+1))
            assert np.allclose(values[:,0]+values[:,1],values[:,2],rtol=0,atol=1e-7)
            for prefix,column in (('',0),('postprocess_',1),('total_',2)):
                expected=np.percentile(values[:,column],[25,50,75])
                assert np.allclose(expected,[stats[name][prefix+k] for k in
                                              ('q1_ms','median_ms','q3_ms')])
            counts.append(len(rows))
        assert len(set(counts))==1
        print('Complete planning timings checked:',counts[0],'trials per algorithm')
    for name,(path,_) in nodes.items():
        data=np.genfromtxt(output/(name+'.csv'),delimiter=',',names=True)
        scene=MAPS[int(name[1])-1]
        if name=='G1_grid':
            theta=np.radians(data['yaw_deg'])
            turns=np.flatnonzero(abs(np.diff(theta))>1e-6)
            assert len(turns)==stats[name]['corners']
            assert np.allclose(np.diff(data['s_m'])[turns],0)
            assert np.isclose(np.linalg.norm(np.diff(path,axis=0),axis=1).sum(),stats[name]['length_m'])
            continue
        if name=='G1_traditional':
            # Integrate constant-curvature segments analytically at 1 mm.
            fine = []
            for (x,y,h,_),(_,_,_,k) in zip(path,path[1:]):
                a = np.linspace(0,STEP,601)
                heading = h*DA + k*DK*a
                if k:
                    u = x+(np.sin(heading)-np.sin(h*DA))/(k*DK)
                    v = y-(np.cos(heading)-np.cos(h*DA))/(k*DK)
                else:
                    u = x+a*np.cos(h*DA)
                    v = y+a*np.sin(h*DA)
                fine.append(separation(scene,u,v,heading).min())
            assert min(fine)>=.2
            jumps=(np.diff(data['s_m'])==0)&(abs(np.diff(data['kappa_per_m']))>1e-8)
            assert jumps.sum()==stats[name]['curvature_jumps']
            print(name, 'minimum gap (m)', min(fine))
            continue
        s=np.linspace(0,STEP*(len(path)-1),600*(len(path)-1)+1)
        k=np.interp(s,np.arange(len(path))*STEP,np.array(path)[:,3]*DK)
        def integrate(f):
            return np.r_[0.,np.cumsum((f[1:]+f[:-1])*.0005)]
        yaw=integrate(k)
        x=scene[1][0]+integrate(np.cos(yaw))
        y=scene[1][1]+integrate(np.sin(yaw))
        offset=np.hypot(x[::10]-data['x_m'],y[::10]-data['y_m']).max()
        gap=separation(scene,x,y,yaw).min()
        assert offset<.0001 and gap>.2
        assert np.hypot(x[-1]-scene[2][0],y[-1]-scene[2][1])<=TOL
        assert np.allclose(np.degrees(yaw[::10]),data['yaw_deg'])
        v2=np.interp(s,data['s_m'],data['speed_mps']**2)
        assert max(abs(v2*k))<=LAT+1e-7
        assert max(abs(np.diff(np.arctan(L*k))/.001)*np.sqrt(v2[:-1]))<=RATE+1e-6
        assert abs((2*np.diff(data['s_m'])/(data['speed_mps'][1:]+data['speed_mps'][:-1])).sum()-data['t_s'][-1])<1e-6
        print(name,'max displacement difference (m) %.8f, minimum gap (m) %.8f'%(offset,gap))

    from .fit import basis, integrate
    for name,params in json.loads((output/'fit_curvature.json').read_text()).items():
        params=np.asarray(params)
        data=np.genfromtxt(output/(name+'_fit.csv'),delimiter=',',names=True)
        x,y,yaw,k=integrate(params,basis(len(params)+1,.001),.001)
        gap=separation(MAPS[0],x,y,yaw).min()
        offset=np.hypot(x[::10]-data['x_m'],y[::10]-data['y_m']).max()
        assert gap>=.2 and offset<.0001
        assert np.hypot(x[-1]-MAPS[0][2][0],y[-1]-MAPS[0][2][1])<=TOL
        s=np.arange(len(x))*.001
        v2=np.interp(s,data['s_m'],data['speed_mps']**2)
        assert max(abs(v2*k))<=LAT+1e-7
        assert max(abs(np.diff(np.arctan(L*k))/.001)*np.sqrt(v2[:-1]))<=RATE+1e-3
        print(name+'_fit', 'max displacement difference (m)',offset,'minimum gap (m)',gap)


