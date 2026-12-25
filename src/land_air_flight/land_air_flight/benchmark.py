"""Group 3/4 experiments, CSV and JSON data export."""
import argparse
import csv
import json
import platform
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .core import World, search, process, trajectory, dynamics, certify, length


def metrics(world, P, T, samples=None):
    t, pos, vel, acc = trajectory(P, T) if samples is None else samples
    speed, accel, thrust, tilt = dynamics(vel, acc, world.p)
    p = world.p
    clearance = world.clearance(pos)
    violation = np.column_stack((speed > p.max_speed, accel > p.max_acceleration,
                                thrust > p.mass*p.gravity*p.thrust_ratio,
                                tilt > p.max_tilt_deg, acc[:, 2]+p.gravity <= 0))
    valid, bounds = certify(P, T, p)
    dt = np.diff(t)
    violations = violation.any(axis=1)
    # Sample statistics, actual continuous feasibility from derivative hulls.
    duration_est = float(np.sum(dt*(violations[:-1].astype(float)+violations[1:])/2))
    result = {"length_m": length(pos), "time_s": float(t[-1]),
              "minimum_clearance_m": float(min(clearance)),
              "max_speed_mps": float(max(speed)), "max_acceleration_mps2": float(max(accel)),
              "peak_thrust_N": float(max(thrust)), "max_tilt_deg": float(max(tilt)),
              "violating_samples": int(violations.sum()), "samples": int(len(t)),
              "violation_samples_by_constraint": violation.sum(axis=0).tolist(),
              "violation_duration_est_s": duration_est, "certified_feasible": valid,
              "certified_upper_bounds": bounds}
    data = np.column_stack((t, pos, vel, acc, speed, accel, thrust, tilt, clearance, violations))
    return result, data


def continuity(P, T):
    if len(P) <= 1:
        return [0.0, 0.0, 0.0]
    v = 5*np.diff(P, axis=1)/T[:, None, None]
    a = 20*np.diff(P, n=2, axis=1)/T[:, None, None]**2
    return [float(np.max(np.linalg.norm(z[:-1, -1]-z[1:, 0], axis=1))) for z in (P, v, a)]


TIMING_STAGES = ("search", "simplify", "corridor", "initial_time", "bezier",
                 "retime", "sampling", "planning")


def plan_once(world, method):
    # Wall time spans the entire solve, including path validation and sampling.
    start = time.perf_counter()
    path, stats = search(world, lazy=method == "lazy_theta")
    way, cor, P, T, scale = process(world, path, timing=stats)
    sampling = time.perf_counter()
    samples = trajectory(P, T * scale)
    end = time.perf_counter()
    stats["sampling_ms"] = (end - sampling) * 1000
    stats["planning_ms"] = (end - start) * 1000
    return (path, way, cor, P, T, scale, samples), stats


def timing_summary(trials):
    result = {}
    for stage in TIMING_STAGES:
        values = [row[stage + "_ms"] for row in trials]
        q1, median, q3 = np.percentile(values, [25, 50, 75])
        result[stage + "_median_ms"] = float(median)
        result[stage + "_q1_ms"] = float(q1)
        result[stage + "_q3_ms"] = float(q3)
    return result


def run(repeat=10):
    if repeat < 1:
        raise ValueError("repeat must be positive")
    world = World()
    results = {}
    plans = {}
    timing = {"astar": [], "lazy_theta": []}
    # Warm up each complete planner, then alternate execution order.
    for method in timing:
        plan_once(world, method)
    for trial in range(repeat):
        order = ("astar", "lazy_theta") if trial % 2 == 0 else ("lazy_theta", "astar")
        for method in order:
            plan, stats = plan_once(world, method)
            if method in plans:
                assert plan[0] == plans[method][0], "Non-deterministic path"
            plans[method] = plan
            timing[method].append(stats)
    data = {}
    group3 = {}
    for method, (path, way, cor, P, T, scale, samples) in plans.items():
        raw = world.point(path)
        initial, initial_data = metrics(world, P, T)
        final, final_data = metrics(world, P, T*scale, samples)
        assert final["certified_feasible"] and final["minimum_clearance_m"] >= world.p.margin
        errors = continuity(P, T*scale)
        assert max(errors) < 1e-7
        group3[method] = {"raw_length_m": length(raw), "raw_nodes": len(raw),
                          "simplified_length_m": length(way), "waypoints": len(way),
                          **timing_summary(timing[method]),
                          "expanded_nodes": timing[method][0]["expanded"],
                          "long_los_checks": timing[method][0]["long_los_checks"],
                          "trajectory_generated": True, "time_scale": scale,
                          "continuity_error_p_v_a": errors, **final}
        results[method] = {"raw": raw, "waypoints": way, "corridors": cor, "controls": P,
                           "initial_times": T, "adjusted_times": T*scale,
                           "initial": initial_data, "adjusted": final_data}
        data[method] = final_data
        if method == "lazy_theta":
            group4 = {"initial": initial, "adjusted": final, "uniform_time_scale": scale,
                      "initial_segment_times_s": T.tolist(), "adjusted_segment_times_s": (T*scale).tolist(),
                      "continuity_initial": continuity(P, T), "continuity_adjusted": errors,
                      "maximum_position_difference_m": float(np.max(np.linalg.norm(initial_data[:, 1:4]-final_data[:, 1:4], axis=1)))}
            data["initial_time"] = initial_data
            data["adjusted_time"] = final_data
    summary = {"parameters": asdict(world.p), "map_dimensions_m": world.size.tolist(),
               "raw_occupied_voxels": int(world.raw.sum()), "inflated_occupied_voxels": int(world.blocked.sum()),
               "start_m": world.point(world.start).tolist(), "goal_m": world.point(world.goal).tolist(),
               "obstacles_bounds_m": world.boxes.tolist(), "repeats": repeat,
               "environment": {"platform": platform.platform(), "python": platform.python_version(),
                               "numpy": np.__version__, "processor": platform.processor()},
               "group3": group3, "group4": group4}
    return world, results, summary, data, timing


def save(output, world, results, summary, data, timing, figures=True):
    output = Path(output).expanduser()
    output.mkdir(parents=True, exist_ok=True)
    (output/"metrics.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    header = "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,ax_mps2,ay_mps2,az_mps2,speed_mps,accel_mps2,thrust_N,tilt_deg,clearance_m,violation"
    for name, array in data.items():
        np.savetxt(output/(name+"_trajectory.csv"), array, delimiter=",", header=header, comments="", fmt="%.9g")
    controls = {}
    for name, record in results.items():
        for key in ("raw", "waypoints"):
            np.savetxt(output/(name+"_"+key+".csv"), record[key], delimiter=",", header="x_m,y_m,z_m", comments="", fmt="%.9g")
        controls[name] = {"controls": record["controls"].tolist(),
                          "initial_times": record["initial_times"].tolist(),
                          "adjusted_times": record["adjusted_times"].tolist(),
                          "corridors": [{"A": A.tolist(), "b": b.tolist()} for A, b in record["corridors"]]}
    (output/"controls.json").write_text(json.dumps(controls, indent=2), encoding="utf-8")
    np.savez_compressed(output/"voxel_map.npz", raw=world.raw, inflated=world.blocked, resolution=world.p.resolution)
    with (output/"search_repeats.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["method", "repeat", "search_ms", "expanded", "long_los_checks"])
        for name, trials in timing.items():
            for k, r in enumerate(trials, 1):
                writer.writerow([name, k, r["search_ms"], r["expanded"], r["long_los_checks"]])
    with (output/"planning_repeats.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        columns = [stage + "_ms" for stage in TIMING_STAGES]
        writer.writerow(["method", "repeat", *columns])
        for name, trials in timing.items():
            for k, row in enumerate(trials, 1):
                writer.writerow([name, k, *(row[key] for key in columns)])
    with (output/"metrics.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["group", "method", "metric", "value"])
        for group in ("group3", "group4"):
            for method, values in summary[group].items():
                if isinstance(values, dict):
                    for metric, value in values.items():
                        if not isinstance(value, (list, dict)):
                            writer.writerow([group, method, metric, value])
    if figures:
        from .figures import make_figures
        make_figures(output, world, results, summary, data, timing)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeat", type=int, default=10)
    parser.add_argument("--output", default="air_results")
    parser.add_argument("--no-figures", action="store_true")
    args = parser.parse_args()
    experiment = run(args.repeat)
    save(args.output, *experiment, figures=not args.no_figures)
    print(json.dumps({"group3": experiment[2]["group3"], "group4": experiment[2]["group4"]}, indent=2))
    print(f"Saved to {Path(args.output).resolve()}")


if __name__ == "__main__":
    main()
