"""Forward ground planning on two fixed maps. SI units, radians unless labelled."""
import heapq
from math import sin, cos, hypot, inf, radians


# Obstacles are [xmin, ymin, xmax, ymax]. A is the rear axle midpoint.
MAPS = [
    ((30,16), (2,7), (27,7), [(7,0,9,9),(14,6,16,16),(21,0,23,9)]),
    ((24,16), (2,3), (19,11), [(5,7,8,16),(10,0,12,7),(14,12,16,16),(20,0,24,7)])
]
L, FRONT, REAR, HALF = 1.20, 1.60, 0.40, 0.55
CENTER, HL = (FRONT-REAR)/2, (FRONT+REAR)/2
V, ACC, BRAKE, LAT = 2.2, 0.8, 1.0, 1.0
DELTA, RATE = radians(30), radians(35)
RES, STEP, GAP, TOL = 0.20, 0.60, 0.20, 0.15
DK, DA = radians(7.5)/STEP, radians(3.75)
# Midpoint integration at 1 cm, cached in local coordinates.
N = 60
DS = STEP/N
YAW = [(cos(i*DA),sin(i*DA)) for i in range(96)]

def primitive(k0,k1):
    x = y = 0.
    path = []
    for i in range(1,N+1):
        m = (i-.5)/N
        a = DK*STEP*m*(k0+(k1-k0)*m/2)
        x += DS*cos(a)
        y += DS*sin(a)
        f = i/N
        a = DK*STEP*f*(k0+(k1-k0)*f/2)
        path.append((x,y,a,DK*(k0+(k1-k0)*f)))
    return path

LOCAL = {(j,k):primitive(j,k) for j in range(-2,3) for k in range(-2,3) if abs(j-k)<=1}
def moves():
    result = {}
    for h,(c,s) in enumerate(YAW):
        for j in range(-2,3):
            options = []
            for k in (0,1,-1,2,-2):
                if (j,k) not in LOCAL:
                    continue
                check = [(c*x-s*y,s*x+c*y,cos(h*DA+a),sin(h*DA+a))
                         for x,y,a,_ in LOCAL[j,k][9::10]]
                options.append((k,(h+j+k)%96,check))
            result[h,j] = options
    return result
MOVES = moves()


def constant_moves():
    """Traditional Hybrid A*: each primitive has constant curvature."""
    result = {}
    for h, (c, s) in enumerate(YAW):
        options = []
        for k in (0, 1, -1, 2, -2):
            checks = [(c*x-s*y, s*x+c*y, cos(h*DA+a), sin(h*DA+a))
                      for x, y, a, _ in LOCAL[k,k][9::10]]
            options.append((k, (h+2*k)%96, checks))
        result[h] = options
    return result


CONSTANT_MOVES = constant_moves()

def collision_test(scene):
    (w,b),_,_,obstacles = scene
    boxes = [((x+u)/2,(y+v)/2,(u-x)/2,(v-y)/2) for x,y,u,v in obstacles]
    def free(x,y,c,s):
        # Separation on the four rectangle normals, with a projected clearance.
        x += CENTER*c
        y += CENTER*s
        ac,as_ = abs(c),abs(s)
        ex,ey = HL*ac+HALF*as_+GAP,HL*as_+HALF*ac+GAP
        if x<ex or w-x<ex or y<ey or b-y<ey:
            return False
        for ox,oy,a,d in boxes:
            dx,dy = x-ox,y-oy
            if abs(dx)>ex+a or abs(dy)>ey+d:
                continue
            if abs(c*dx+s*dy)>HL+GAP+ac*a+as_*d:
                continue
            if abs(c*dy-s*dx)>HALF+GAP+as_*a+ac*d:
                continue
            return False
        return True
    return free

def grid(scene):
    _,start,goal,_ = scene
    free = collision_test(scene)
    nodes = [(0.,0,start,0.,None)]
    closed = set()
    best = {start:0.}
    counter = 0
    while nodes:
        _,_,point,g,parent = heapq.heappop(nodes)
        if point in closed:
            continue
        closed.add(point)
        x,y = point
        link = point,parent
        if hypot(x-goal[0],y-goal[1])<=TOL:
            path = []
            while link:
                p,link = link
                path.append(p)
            return path[::-1],len(closed)
        for dx,dy in [(1,0),(1,1),(1,-1),(0,1),(0,-1),(-1,1),(-1,-1),(-1,0)]:
            if not parent and (dx,dy)!=(1,0):
                continue
            nxt = round(x+RES*dx,5),round(y+RES*dy,5)
            step = RES*hypot(dx,dy)
            cost = g+step
            if nxt in closed or cost>=best.get(nxt,inf)-1e-10:
                continue
            c,s = RES*dx/step,RES*dy/step
            if not all(free(x+t*c,y+t*s,c,s) for t in (0,step/3,2*step/3,step)):
                continue
            counter += 1
            best[nxt] = cost
            heapq.heappush(nodes,(cost+hypot(nxt[0]-goal[0],nxt[1]-goal[1]),counter,nxt,cost,link))
    raise RuntimeError('No grid path')

def field(scene):
    # Reverse 8-neighbour Dijkstra guidance for Hybrid A* only.
    (w,b),_,goal,boxes = scene
    nx,ny = round(w/RES),round(b/RES)
    blocked = set()
    for x,y,u,v in boxes:
        for i in range(round(x/RES)-3,round(u/RES)+4):
            for j in range(round(y/RES)-3,round(v/RES)+4):
                blocked.add((i,j))
    target = (round(goal[0]/RES),round(goal[1]/RES))
    dist = {target:0.}
    queue = [(0.,target)]
    while queue:
        g,p = heapq.heappop(queue)
        if g>dist[p]:
            continue
        for dx,dy in [(1,0),(1,1),(1,-1),(0,1),(0,-1),(-1,1),(-1,-1),(-1,0)]:
            x,y = p[0]+dx,p[1]+dy
            if x<0 or y<0 or x>nx or y>ny or (x,y) in blocked:
                continue
            d = g+RES*hypot(dx,dy)
            if d<dist.get((x,y),inf):
                dist[x,y] = d
                heapq.heappush(queue,(d,(x,y)))
    return dist

def hybrid(scene,directed,*,continuous=True):
    _,(x,y),(gx,gy),_ = scene
    free = collision_test(scene)
    guide = field(scene)
    nodes = [(0.,0,x,y,0,0,0.,None)]
    closed,best = set(),{}
    count = 0
    while nodes:
        _,_,x,y,h,j,g,parent = heapq.heappop(nodes)
        key = (round(x/RES),round(y/RES),h,j) if continuous else (round(x/RES),round(y/RES),h)
        if key in closed:
            continue
        closed.add(key)
        link = (x,y,h,j),parent
        if hypot(x-gx,y-gy)<=TOL and j==0 and (not directed or abs(h-24)<=1):
            path = []
            while link:
                p,link = link
                path.append(p)
            return path[::-1],len(closed)
        options = MOVES[h,j] if continuous else CONSTANT_MOVES[h]
        for k,nh,checks in options:
            u,v = x+checks[-1][0],y+checks[-1][1]
            i,l = round(u/RES),round(v/RES)
            key = (i,l,nh,k) if continuous else (i,l,nh)
            cost = g+STEP+.025*abs(k)+.06*abs(k-j)
            if key in closed or cost>=best.get(key,inf)-1e-9:
                continue
            if not all(free(x+dx,y+dy,c,s) for dx,dy,c,s in checks):
                continue
            estimate = guide.get((i,l),hypot(u-gx,v-gy))
            # Both stopping experiments use identical position-based guidance.
            count += 1
            best[key] = cost
            heapq.heappush(nodes,(cost+1.12*estimate,count,u,v,nh,k,cost,link))
    raise RuntimeError('No hybrid path')


def traditional(scene,directed):
    return hybrid(scene,directed,continuous=False)

CASES = [('G1_grid',grid,(MAPS[0],)),('G1_traditional',traditional,(MAPS[0],False)),
         ('G1_hybrid',hybrid,(MAPS[0],False)),
         ('G2_position',hybrid,(MAPS[1],False)),('G2_pose',hybrid,(MAPS[1],True))]

