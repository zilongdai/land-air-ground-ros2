"""Share the same search, speed planning and file export across ROS and CLI."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from .check import verify
from .evaluate import analyse
from .fit import fit_baseline
from .figure import save_svg
from .profiles import save_profiles
from .simulate import CASES, MAPS


def run(scenario, root, repeats=1, warm_up=False):
    if scenario not in ('g1', 'g2', 'all') or repeats < 1:
        raise ValueError('Choose g1, g2 or all, with positive repeat count')
    cases = [case for case in CASES if scenario == 'all' or case[0].lower().startswith(scenario)]
    times = {name: [] for name, _, _ in cases}
    paths = {}
    if warm_up:
        paths = {name: search(*args) for name, search, args in cases}

    for trial in range(repeats):
        offset = trial % len(cases)
        for name, search, args in cases[offset:] + cases[:offset]:
            start = perf_counter_ns()
            result = search(*args)
            times[name].append((perf_counter_ns() - start) / 1e6)
            if name in paths and result != paths[name]:
                raise RuntimeError(f'Paths changed across repetitions for {name}')
            paths[name] = result

    trajectories = {}
    summary = {}
    for name, search, args in cases:
        stats, columns = analyse(name, search, args[0], *paths[name])
        stats['q1_ms'], stats['median_ms'], stats['q3_ms'] = np.percentile(times[name], [25, 50, 75])
        trajectories[name] = columns
        summary[name] = stats

    # Search timings exclude fitting and speed parameterization. Retain raw
    # paths separately from the executable, curvature-fitted references.
    fits = {}
    for name in ('G1_grid', 'G1_traditional'):
        if name not in trajectories:
            continue
        raw = trajectories[name]
        if name == 'G1_grid':
            reference = paths[name][0]
        else:
            index = np.r_[True, np.diff(raw['s_m'])>1e-9]
            reference = np.column_stack((raw['x_m'][index],raw['y_m'][index]))
        start = perf_counter_ns()
        (stats,columns),params = fit_baseline(reference)
        stats['fit_and_speed_ms'] = (perf_counter_ns()-start)/1e6
        fits[name] = params.tolist()
        trajectories[name+'_fit'] = columns
        summary[name+'_fit'] = stats

    run_id = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output = Path(root).expanduser() / scenario / run_id
    output.mkdir(parents=True)
    for name, columns in trajectories.items():
        np.savetxt(output / (name + '.csv'), np.column_stack(list(columns.values())),
                   header=','.join(columns), comments='', delimiter=',', fmt='%.10f')
    with (output / 'timing_ms.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(times.keys())
        writer.writerows(zip(*times.values()))
    for key, value in [('metrics', summary), ('maps', MAPS), ('nodes', paths), ('fit_curvature', fits)]:
        (output / (key + '.json')).write_text(
            json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')
    for group in ('G1','G2'):
        subset = {name:data for name,data in trajectories.items() if name.startswith(group)}
        if subset:
            save_svg(output / (group.lower()+'.svg'), MAPS[int(group[1])-1], subset)
            save_profiles(output / (group.lower()+'_profiles.svg'), subset)
    return output, trajectories, summary


def main():
    parser = argparse.ArgumentParser(description='Ground planning, timing and 1 mm checks')
    parser.add_argument('--scenario', choices=['g1', 'g2', 'all'], default='all')
    parser.add_argument('--output-dir', default=Path.home() / 'land_air_results')
    parser.add_argument('--repeat', type=int, default=20)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('--repeat must be positive')
    output, _, summary = run(args.scenario, args.output_dir, args.repeat, warm_up=True)
    print(json.dumps(summary, indent=2))
    verify(output)
    print(f'Checks passed. Results saved in {output}')


if __name__ == '__main__':
    main()

