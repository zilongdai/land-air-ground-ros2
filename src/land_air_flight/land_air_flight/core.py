"""Deterministic voxel search, safe corridors, quintic trajectories and timing."""
import heapq
import itertools
import math
import time
from dataclasses import dataclass

import numpy as np


@dataclass
class Parameters:
    resolution: float = 0.5
    shape: tuple = (80, 44, 24)
    radius: float = 1.25
    margin: float = 0.25
    mass: float = 20.0
    gravity: float = 9.81
    nominal_speed: float = 3.5
    max_speed: float = 6.0
    max_acceleration: float = 7.0
    thrust_ratio: float = 1.6
    max_tilt_deg: float = 30.0
    corridor_padding: float = 2.5
    min_segment_time: float = 0.6


class World:
    def __init__(self, p=None):
        self.p = p or Parameters()
        self.size = np.array(self.p.shape) * self.p.resolution
        # Integer voxel boundaries, placed on a common 0.5 m grid.
        # The outer wall is occupied geometry, not an axes frame.
        self.boxes = np.array([
            [[0, 0, 0], [80, 2, 18]],
            [[0, 42, 0], [80, 44, 18]],
            [[0, 2, 0], [2, 42, 18]],
            [[78, 2, 0], [80, 42, 18]],
            [[14, 2, 0], [18, 42, 8]],
            [[18, 21, 0], [28, 25, 8]],
            [[33, 11, 0], [38, 42, 14]],
            [[46, 2, 0], [51, 30, 14]],
            [[62, 2, 0], [67, 42, 8]],
            [[55, 34, 0], [62, 38, 8]],
        ], dtype=float) * self.p.resolution
        self.start = (7, 16, 5)
        self.goal = (73, 33, 5)
        self.raw = np.zeros(self.p.shape, dtype=bool)
        self.blocked = np.zeros(self.p.shape, dtype=bool)
        grid = np.indices(self.p.shape).transpose(1, 2, 3, 0)
        low = grid * self.p.resolution
        high = low + self.p.resolution
        padding = self.p.radius + self.p.margin
        # A candidate voxel is occupied if any point in its closed cube
        # is within the required stand-off of a physical obstacle.
        self.blocked |= np.any((low <= padding) | (high >= self.size - padding), axis=-1)
        for lo, hi in self.boxes:
            self.raw |= np.all((low >= lo) & (high <= hi), axis=-1)
            delta = np.maximum(np.maximum(lo - high, low - hi), 0.0)
            self.blocked |= np.sum(delta**2, axis=-1) <= padding**2 + 1e-12
        assert self.free(self.start) and self.free(self.goal)
        self.occupied = np.argwhere(self.blocked)

    def free(self, index):
        return all(0 <= x < n for x, n in zip(index, self.p.shape)) and not self.blocked[index]

    def point(self, index):
        return (np.asarray(index, dtype=float) + 0.5) * self.p.resolution

    def clearance(self, points):
        points = np.atleast_2d(points)
        distances = np.min(np.minimum(points, self.size - points), axis=1)
        for lo, hi in self.boxes:
            delta = np.maximum(np.maximum(lo - points, points - hi), 0.0)
            distances = np.minimum(distances, np.linalg.norm(delta, axis=1))
        return distances - self.p.radius

    def visible(self, a, b):
        """Exact centre-to-centre supercover, including tied edge/corner cells."""
        a, b = tuple(a), tuple(b)
        if not self.free(a) or not self.free(b):
            return False
        cur = list(a)
        diff = tuple(y - x for x, y in zip(a, b))
        steps = tuple((d > 0) - (d < 0) for d in diff)
        denom = tuple(abs(d) for d in diff)
        numer = [1, 1, 1]
        while tuple(cur) != b:
            axes = [i for i in range(3) if cur[i] != b[i]]
            first = min(axes, key=lambda i: numer[i] / denom[i])
            tied = [i for i in axes if numer[i] * denom[first] == numer[first] * denom[i]]
            for count in range(1, len(tied) + 1):
                for subset in itertools.combinations(tied, count):
                    test = cur.copy()
                    for axis in subset:
                        test[axis] += steps[axis]
                    if not self.free(tuple(test)):
                        return False
            for axis in tied:
                cur[axis] += steps[axis]
                numer[axis] += 2
        return True


MOVES = []
for offset in itertools.product((-1, 0, 1), repeat=3):
    if not any(offset):
        continue
    axes = [i for i, v in enumerate(offset) if v]
    touched = []
    for k in range(1, len(axes) + 1):
        for subset in itertools.combinations(axes, k):
            touched.append(tuple(offset[i] if i in subset else 0 for i in range(3)))
    MOVES.append((offset, math.sqrt(sum(x*x for x in offset)), touched))


def search(world, lazy=False):
    start, goal = world.start, world.goal
    g = {start: 0.0}
    parent = {start: start}
    closed = set()
    queue = [(math.dist(start, goal), 0.0, start)]
    checks = 0
    cache = {}

    def visible(a, b):
        nonlocal checks
        key = (a, b) if a < b else (b, a)
        if key not in cache:
            checks += 1
            cache[key] = world.visible(a, b)
        return cache[key]

    def neighbors(node):
        for offset, cost, touched in MOVES:
            other = tuple(x + y for x, y in zip(node, offset))
            if all(world.free(tuple(x + y for x, y in zip(node, s))) for s in touched):
                yield other, cost

    tick = time.perf_counter()
    while queue:
        _, old_g, node = heapq.heappop(queue)
        if node in closed or old_g > g[node] + 1e-10:
            continue
        adjacent = list(neighbors(node))
        if lazy and node != start and not visible(parent[node], node):
            candidates = [(g[n] + cost, n) for n, cost in adjacent if n in closed]
            if not candidates:
                raise RuntimeError("Lazy Theta* repair has no closed neighbor")
            g[node], parent[node] = min(candidates)
        if node == goal:
            path = [node]
            while parent[path[-1]] != path[-1]:
                path.append(parent[path[-1]])
            path.reverse()
            elapsed = (time.perf_counter() - tick) * 1000.0
            assert all(world.visible(a, b) for a, b in zip(path, path[1:]))
            return path, {"search_ms": elapsed, "expanded": len(closed) + 1, "long_los_checks": checks}
        closed.add(node)
        for other, cost in adjacent:
            if other in closed:
                continue
            source = parent[node] if lazy else node
            new_g = g[source] + (math.dist(source, other) if lazy else cost)
            if new_g + 1e-10 < g.get(other, math.inf):
                g[other], parent[other] = new_g, source
                heapq.heappush(queue, (new_g + math.dist(other, goal), new_g, other))
    raise RuntimeError("No path in inflated grid")


def shorten(world, path):
    result, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not world.visible(path[i], path[j]):
            j -= 1
        result.append(path[j])
        i = j
    return np.array([world.point(q) for q in result])


def length(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def nearest_pairs(a, b, low, high):
    """Closest point on a segment to each closed axis-aligned voxel."""
    d = b - a
    count = len(low)
    knots = [np.zeros(count), np.ones(count)]
    for axis in range(3):
        if abs(d[axis]) > 1e-12:
            knots.extend([np.clip((low[:, axis] - a[axis])/d[axis], 0, 1),
                          np.clip((high[:, axis] - a[axis])/d[axis], 0, 1)])
    knots = np.sort(np.stack(knots, axis=1), axis=1)
    best = np.full(count, np.inf)
    best_t = np.zeros(count)
    for left, right in zip(knots.T[:-1], knots.T[1:]):
        mid = a + ((left + right)/2)[:, None]*d
        bound = np.clip(mid, low, high)
        active = (mid < low) | (mid > high)
        num = np.sum((bound - a)*d*active, axis=1)
        den = np.sum(d*d*active, axis=1)
        t = np.clip(np.divide(num, den, out=left.copy(), where=den > 0), left, right)
        point = a + t[:, None]*d
        dist = np.sum((point - np.clip(point, low, high))**2, axis=1)
        take = dist < best
        best[take], best_t[take] = dist[take], t[take]
    points = a + best_t[:, None]*d
    return points, np.clip(points, low, high), np.sqrt(best)


def corridors(world, waypoints):
    voxel_low = world.occupied * world.p.resolution
    voxel_high = voxel_low + world.p.resolution
    output = []
    for a, b in zip(waypoints, waypoints[1:]):
        lo = np.maximum(np.minimum(a, b) - world.p.corridor_padding, 0)
        hi = np.minimum(np.maximum(a, b) + world.p.corridor_padding, world.size)
        normals = [*np.eye(3), *(-np.eye(3))]
        bounds = [*hi, *(-lo)]
        mask = np.all((voxel_high >= lo) & (voxel_low <= hi), axis=1)
        low, high = voxel_low[mask], voxel_high[mask]
        line, obstacle, dist = nearest_pairs(a, b, low, high)
        for i in np.argsort(dist):
            n_array = np.asarray(normals)
            min_dot = (np.maximum(n_array, 0) @ low[i] +
                       np.minimum(n_array, 0) @ high[i])
            if np.any(min_dot > np.asarray(bounds) + 1e-9):
                continue
            if dist[i] < 1e-8:
                raise RuntimeError("Corridor seed touches a forbidden voxel")
            n = (obstacle[i] - line[i]) / dist[i]
            bound = float(n @ ((obstacle[i] + line[i])/2))
            normals.append(n)
            bounds.append(bound)
        A, h = np.array(normals), np.array(bounds)
        assert np.all(A @ np.stack([a, b]).T <= h[:, None] + 1e-9)
        output.append((A, h))
    return output


def active_qp(H, f, A, b):
    """Feasible primal active-set solution of a small strictly convex QP."""
    if len(f) == 0:
        return np.empty(0)
    scale = 1 / np.sqrt(np.maximum(np.diag(H), 1e-14))
    H = H * scale[:, None] * scale
    H += np.eye(len(f)) * 1e-10
    f = f * scale
    A = A * scale
    norms = np.linalg.norm(A, axis=1)
    mask = norms > 1e-12
    if np.any(b[~mask] < -1e-8):
        raise RuntimeError("Fixed endpoint outside corridor")
    A, b = A[mask] / norms[mask, None], b[mask] / norms[mask]
    x = np.zeros(len(f))
    if np.any(b < -1e-8):
        raise RuntimeError("Rest-to-rest seed is infeasible")
    active = []
    for _ in range(500):
        grad = H @ x + f
        W = A[active]
        if active:
            mat = np.block([[H, W.T], [W, np.zeros((len(active), len(active)))]])
            result = np.linalg.solve(mat, np.r_[-grad, np.zeros(len(active))])
            step, multipliers = result[:len(x)], result[len(x):]
        else:
            step, multipliers = np.linalg.solve(H, -grad), np.empty(0)
        if np.linalg.norm(step) < 1e-8:
            if not active or min(multipliers) >= -1e-8:
                if np.max(A @ x - b, initial=0) > 1e-6:
                    raise RuntimeError("QP primal residual")
                return x * scale
            del active[int(np.argmin(multipliers))]
            continue
        motion = A @ step
        slack = b - A @ x
        candidates = np.where(motion > 1e-10)[0]
        candidates = [i for i in candidates if i not in active]
        alpha, blocking = 1.0, None
        for i in sorted(candidates, key=lambda j: slack[j]/motion[j]):
            ratio = max(0.0, slack[i]/motion[i])
            if ratio >= 1.0 - 1e-10:
                break
            next_W = A[active + [i]]
            if np.linalg.matrix_rank(next_W, tol=1e-9) == len(active) + 1:
                alpha, blocking = ratio, i
                break
        x += alpha * step
        if blocking is not None:
            active.append(blocking)
    raise RuntimeError("QP active set did not converge")


def quintic(waypoints, durations, corridor):
    segments = len(durations)
    dim = 6 * (segments - 1)

    def control(x):
        v = np.zeros_like(waypoints)
        a = np.zeros_like(waypoints)
        if dim:
            v[1:-1] = x.reshape(-1, 6)[:, :3]
            a[1:-1] = x.reshape(-1, 6)[:, 3:]
        result = []
        for i, T in enumerate(durations):
            p, q = waypoints[i:i+2]
            result.append([p, p + T*v[i]/5, p + 2*T*v[i]/5 + T*T*a[i]/20,
                           q - 2*T*v[i+1]/5 + T*T*a[i+1]/20, q - T*v[i+1]/5, q])
        return np.asarray(result)

    base = control(np.zeros(dim))
    if dim == 0:
        return base
    M = np.stack([control(e) - base for e in np.eye(dim)], axis=-1)
    D = np.diff(np.eye(6), n=3, axis=0)
    gram = np.array([[math.comb(2, j)*math.comb(2, k)/(5*math.comb(4, j+k))
                      for k in range(3)] for j in range(3)])
    H, f, A, b = np.zeros((dim, dim)), np.zeros(dim), [], []
    for i, T in enumerate(durations):
        E = np.einsum("ij,jkd->ikd", D, M[i])
        c = D @ base[i]
        weight = 3600/T**5
        H += 2*weight*np.einsum("ikd,ij,jke->de", E, gram, E)
        f += 2*weight*np.einsum("ikd,ij,jk->d", E, gram, c)
        normals, bounds = corridor[i]
        A.append(np.einsum("ab,ibd->iad", normals, M[i]).reshape(-1, dim))
        b.append((bounds[None, :] - base[i] @ normals.T).ravel())
    x = active_qp(H, f, np.concatenate(A), np.concatenate(b))
    P = control(x)
    assert all(np.max(C @ Q.T - h[:, None]) <= 2e-7 for Q, (C, h) in zip(P, corridor))
    return P


def evaluate(P, u):
    n = len(P) - 1
    basis = np.stack([math.comb(n, k)*u**k*(1-u)**(n-k) for k in range(n+1)], axis=-1)
    return basis @ P


def trajectory(P, durations, n=241):
    times, pos, vel, acc = [], [], [], []
    t = 0.0
    for i, (Q, T) in enumerate(zip(P, durations)):
        u = np.linspace(0, 1, n)
        if i:
            u = u[1:]
        times.append(t + T*u)
        pos.append(evaluate(Q, u))
        vel.append(evaluate(5*np.diff(Q, axis=0)/T, u))
        acc.append(evaluate(20*np.diff(Q, n=2, axis=0)/T**2, u))
        t += T
    return np.concatenate(times), np.vstack(pos), np.vstack(vel), np.vstack(acc)


def subdivide(P, depth=4):
    pieces = [P]
    for _ in range(depth):
        children = []
        for Q in pieces:
            layers = [Q]
            while len(layers[-1]) > 1:
                layers.append((layers[-1][1:] + layers[-1][:-1])/2)
            children.extend([np.array([r[0] for r in layers]),
                             np.array([r[-1] for r in reversed(layers)])])
        pieces = children
    return np.vstack(pieces)


def dynamics(v, a, p):
    b = a + np.array([0, 0, p.gravity])
    return (np.linalg.norm(v, axis=-1), np.linalg.norm(a, axis=-1),
            p.mass*np.linalg.norm(b, axis=-1),
            np.degrees(np.arctan2(np.linalg.norm(b[:, :2], axis=-1), b[:, 2])))


def certify(P, durations, p):
    v = np.vstack([subdivide(5*np.diff(Q, axis=0)/T) for Q, T in zip(P, durations)])
    a = np.vstack([subdivide(20*np.diff(Q, n=2, axis=0)/T**2) for Q, T in zip(P, durations)])
    speed, accel = np.linalg.norm(v, axis=1), np.linalg.norm(a, axis=1)
    b = a + np.array([0, 0, p.gravity])
    thrust = p.mass*np.linalg.norm(b, axis=1)
    tilt = np.degrees(np.arctan2(np.linalg.norm(b[:, :2], axis=1), b[:, 2]))
    bounds = {"speed": float(max(speed)), "acceleration": float(max(accel)),
              "thrust": float(max(thrust)), "tilt": float(max(tilt)),
              "min_vertical_specific_force": float(min(b[:, 2]))}
    valid = (bounds["speed"] <= p.max_speed and bounds["acceleration"] <= p.max_acceleration
             and bounds["thrust"] <= p.mass*p.gravity*p.thrust_ratio
             and bounds["tilt"] <= p.max_tilt_deg and bounds["min_vertical_specific_force"] > 0)
    return bool(valid), bounds


def scale_time(P, durations, p):
    if certify(P, durations, p)[0]:
        return 1.0
    lo, hi = 1.0, 2.0
    while not certify(P, durations*hi, p)[0]:
        hi *= 2
        if hi > 128:
            raise RuntimeError("No feasible time scale")
    for _ in range(36):
        mid = (lo + hi)/2
        if certify(P, durations*mid, p)[0]:
            hi = mid
        else:
            lo = mid
    return hi * 1.0001


def process(world, path, timing=None):
    start = time.perf_counter()
    way = shorten(world, path)
    simplified = time.perf_counter()
    cor = corridors(world, way)
    built = time.perf_counter()
    T = np.maximum(np.linalg.norm(np.diff(way, axis=0), axis=1)/world.p.nominal_speed,
                   world.p.min_segment_time)
    allocated = time.perf_counter()
    P = quintic(way, T, cor)
    optimized = time.perf_counter()
    scale = scale_time(P, T, world.p)
    if timing is not None:
        timing.update(
            simplify_ms=(simplified - start) * 1000,
            corridor_ms=(built - simplified) * 1000,
            initial_time_ms=(allocated - built) * 1000,
            bezier_ms=(optimized - allocated) * 1000,
            retime_ms=(time.perf_counter() - optimized) * 1000,
        )
    return way, cor, P, T, scale
