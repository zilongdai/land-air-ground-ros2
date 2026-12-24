"""Share the same search, speed planning and file export across ROS and CLI."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from .check import verify
from .evaluate import analyse, reconstruct_constant
from .fit import fit_baseline, verify_fitted_reference
from .figure import save_svg
from .profiles import save_profiles
from .simulate import CASES, MAPS, GAP


def plan_once(name, search, args):
    """Time one complete plan, excluding diagnostic exports and fine-step checks."""
    start = perf_counter_ns()
    result = search(*args)
    searched = perf_counter_ns()
    params = None
    fit_ms = None
    if name in ('G1_grid', 'G1_traditional'):
        if name == 'G1_grid':
            reference = result[0]
        else:
            s,x,y,_,_ = reconstruct_constant(result[0])
            index = np.r_[True,np.diff(s)>1e-9]
            reference = np.column_stack((x[index],y[index]))
        fit_start = perf_counter_ns()
        (stats,columns),params = fit_baseline(reference,validate_fine=False)
        fit_ms = (perf_counter_ns()-fit_start)/1e6
    else:
        stats,columns = analyse(name,search,args[0],*result)
    assert stats['clearance_m']>=GAP and columns['speed_mps'][-1]==0
    ended = perf_counter_ns()
    timing = ((searched-start)/1e6,(ended-searched)/1e6,(ended-start)/1e6)
    return result,stats,columns,params,fit_ms,timing


def add_timing_stats(stats, timings):
    for prefix, column in (('',0),('postprocess_',1),('total_',2)):
        q1,median,q3 = np.percentile(np.asarray(timings)[:,column],[25,50,75])
        stats.update({prefix+'q1_ms':float(q1),prefix+'median_ms':float(median),
                      prefix+'q3_ms':float(q3)})


def run(scenario, root, repeats=1, warm_up=False):
    if scenario not in ('g1', 'g2', 'all') or repeats < 1:
        raise ValueError('Choose g1, g2 or all, with positive repeat count')
    cases = [case for case in CASES if scenario == 'all' or case[0].lower().startswith(scenario)]
    times = {name: [] for name, _, _ in cases}
    fit_times = {name: [] for name, _, _ in cases}
    paths = {}
    plans = {}
    if warm_up:
        for name,search,args in cases:
            paths[name] = plan_once(name,search,args)[0]

    for trial in range(repeats):
        offset = trial % len(cases)
        for name, search, args in cases[offset:] + cases[:offset]:
            result,stats,columns,params,fit_ms,timing = plan_once(name,search,args)
            times[name].append(timing)
            if name in paths and result != paths[name]:
                raise RuntimeError(f'Paths changed across repetitions for {name}')
            paths[name] = result
            if params is not None:
                fit_times[name].append(fit_ms)
            plans[name] = stats,columns,params

    trajectories = {}
    summary = {}
    fits = {}
    for name,search,args in cases:
        stats,columns,params = plans[name]
        add_timing_stats(stats,times[name])
        if params is None:
            trajectories[name] = columns
            summary[name] = stats
        else:
            # Export the raw geometry and validate the final fitted result outside
            # the timer, just as the independent 1 mm audit runs after benchmarking.
            raw_stats,raw_columns = analyse(name,search,args[0],*paths[name])
            add_timing_stats(raw_stats,times[name])
            summary[name] = raw_stats
            trajectories[name] = raw_columns
            verify_fitted_reference(params,columns['x_m'],columns['y_m'])
            fits[name] = params.tolist()
            stats['fit_and_speed_ms'] = float(np.median(fit_times[name]))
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
        writer.writerows([times[name][trial][0] for name in times] for trial in range(repeats))
    with (output / 'timing_full_ms.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['trial','algorithm','search_ms','postprocess_ms','total_ms'])
        writer.writerows([trial+1,name,*times[name][trial]]
                         for trial in range(repeats) for name in times)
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

