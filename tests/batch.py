#!/usr/bin/env python3
"""Run many simulations side by side and judge each one.

A batch file lists stages; the cases of a stage run in parallel, stages run one
after another (build the maps first, then navigate on them):

    stages:
      - name: maps
        cases:
          - {name: map-loop, run: sim map --scene maze-loop --gantry}
      - name: navigation
        cases:
          - name: loop
            run: sim nav --scene maze-loop --goal opposite --timeout 120
            repeat: 5              # run it this many times (default 1)
            input: "w 5\n\n"       # optional: text fed to the run as if typed
            expect: reached        # reached (default), canceled or aborted
            min_clearance: 0.05    # optional: closest approach must be at least this (m)

Each run gets its own ROS domain, so the simulations do not see each other. A
navigation run passes when the goal ends as expected, the robot neither pressed
against anything nor fell, and the simulation kept up with real time. A run whose
simulation fell behind is repeated once, because that says something about the
machine and nothing about the robot.
"""
import argparse
import json
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
STATUS = {4: 'reached', 5: 'canceled', 6: 'aborted'}
ARRIVAL_TOLERANCE = .8   # as in tests/scenarios/nav_goal.py
BASE_DOMAIN = 74         # where interactive runs go when nothing else is set (shared/lib.sh)


def default_first_domain(environment=os.environ):
    """Batches use the domains right after the account's own one (local.conf, or ROS_DOMAIN_ID)."""
    return int(environment.get('ROS_DOMAIN_ID') or BASE_DOMAIN) + 1


def check_domains(first, jobs):
    """Refuse domains whose ports Linux also hands out to other programs (102-214) or that do not exist."""
    last = first + jobs - 1
    if first < 1 or last > 232 or (first <= 214 and last >= 102):
        return (f'ROS domains {first}-{last} are not usable: stay within 1-101 or 215-232. '
                'Lower ROS_DOMAIN in local.conf, --first-domain or --jobs.')
    return None


def expand(spec):
    """Stages as lists of single runs: (stage name, [run, ...])."""
    stages = []
    for stage in spec['stages']:
        runs = []
        for case in stage['cases']:
            for index in range(case.get('repeat', 1)):
                runs.append(dict(case, index=index + 1))
        stages.append((stage.get('name', f'stage {len(stages) + 1}'), runs))
    return stages


def judge(case, result, exit_code):
    """(verdict, reason) for one finished run. Verdicts: pass, fail, invalid."""
    if '--goal' not in case['run']:
        return ('pass', '') if exit_code == 0 else ('fail', f'exit code {exit_code}')
    if result is None:
        return 'fail', 'no result was written'
    if result.get('realtime_ratio_low', 1.) < .9:
        return 'invalid', f"simulation ran at {result['realtime_ratio_low']} of real time"
    expected = case.get('expect', 'reached')
    status = 'timeout' if result.get('timeout') else STATUS.get(result.get('goal_status'), str(result.get('goal_status')))
    if status != expected:
        return 'fail', f'goal {status}, expected {expected}'
    # Navigation once said "reached" a second after setting off, 5 m short of the goal.
    if expected == 'reached' and result.get('final_goal_distance_m', 0.) > ARRIVAL_TOLERANCE:
        return 'fail', f"reported reached, but {result['final_goal_distance_m']:.2f} m from the goal"
    if result.get('contact') in ('collision', 'fell'):
        return 'fail', f"contact: {result['contact']}"
    minimum = case.get('min_clearance')
    if minimum is not None and (result.get('min_clearance_m') is None or result['min_clearance_m'] < minimum):
        return 'fail', f"closest approach {result.get('min_clearance_m')} m, need {minimum} m"
    return 'pass', ''


def read_result(run_root):
    """The nav_goal.json of the one run directory under `run_root`, if there is one."""
    for path in sorted(run_root.glob('*/nav_goal.json')):
        try:
            return json.loads(path.read_text())
        except ValueError:
            return None
    return None


def run_stage(runs, jobs, out, extra, first_domain):
    """Run every case, at most `jobs` at a time, each on a domain nobody else is using."""
    free = list(range(first_domain, first_domain + jobs))
    waiting = list(runs)
    active = []
    finished = []
    while waiting or active:
        while waiting and free:
            case = waiting.pop(0)
            attempt = case.get('attempt', 1)
            folder = out / f"{case['name']}-{case['index']}" / f'try{attempt}'
            folder.mkdir(parents=True, exist_ok=True)
            environment = dict(os.environ, ROS_DOMAIN_ID=str(free[0]), G1_WORKFLOW_LOGS=str(folder), G1_LOCAL_SAID='1')
            log = open(folder / 'output.log', 'w')
            command = case['run'].split()
            if command[0] == 'sim':
                command += ['--headless', *(flag for flag in extra if flag not in command)]
            keys = subprocess.DEVNULL
            if 'input' in case:      # scripted key presses, as for walking a map
                (folder / 'input.txt').write_text(case['input'])
                keys = open(folder / 'input.txt')
            process = subprocess.Popen([str(ROOT / 'g1_slam'), *command], stdout=log, stderr=subprocess.STDOUT,
                                       stdin=keys, env=environment, cwd=ROOT)
            active.append((process, case, free.pop(0), folder, log))
        time.sleep(1)
        for entry in list(active):
            process, case, domain, folder, log = entry
            if process.poll() is None:
                continue
            log.close()
            active.remove(entry)
            free.append(domain)      # only now: the run has let go of its locks
            result = read_result(folder)
            verdict, reason = judge(case, result, process.returncode)
            if verdict == 'invalid' and case.get('attempt', 1) == 1:
                waiting.append(dict(case, attempt=2))
                continue
            finished.append(dict(case=case, verdict=verdict, reason=reason, result=result or {}, folder=str(folder)))
            mark = {'pass': 'ok  ', 'fail': 'FAIL', 'invalid': 'SLOW'}[verdict]
            print(f"  {mark} {case['name']}-{case['index']}  {reason}", flush=True)
    return finished


def summarise(finished):
    """One line per case name: how many passed, time and closest approach."""
    lines, cases = [], {}
    for entry in finished:
        cases.setdefault(entry['case']['name'], []).append(entry)
    for name, entries in cases.items():
        passed = sum(entry['verdict'] == 'pass' for entry in entries)
        times = [e['result']['duration_s'] for e in entries if e['result'].get('duration_s')]
        gaps = [e['result']['min_clearance_m'] for e in entries if e['result'].get('min_clearance_m') is not None]
        brushes = sum(e['result'].get('contact') == 'brush' for e in entries)
        line = f'{name:28s} {passed}/{len(entries)}'
        if times:
            line += f'   time {statistics.median(times):5.1f} s'
        if gaps:
            line += f'   closest {min(gaps):5.2f} / {statistics.median(gaps):5.2f} m (min / median)'
        if brushes:
            line += f'   brushed {brushes}'
        lines.append(line)
        people = [e['result'] for e in entries if e['result'].get('closest_person_m') is not None]
        if people:
            lines.append(f"    people: closest {min(r['closest_person_m'] for r in people):.2f} / "
                         f"{statistics.median(r['closest_person_m'] for r in people):.2f} m (min / median), "
                         f"kept waiting {statistics.median(r['people_waited_s'] for r in people):.1f} s (median, all people together)")
        # How often each true kind of object was named correctly by the detector.
        naming = {}
        for entry in entries:
            for kind, counts in (entry['result'].get('naming') or {}).items():
                for called, count in counts.items():
                    naming.setdefault(kind, {})[called] = naming.setdefault(kind, {}).get(called, 0) + count
        for kind, counts in naming.items():
            total = sum(counts.values())
            share = ', '.join(f'{called} {100 * count // total}%' for called, count in sorted(counts.items(), key=lambda item: -item[1]))
            lines.append(f'    {kind:8s} named: {share}')
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('spec', type=Path, help='batch file (YAML)')
    parser.add_argument('--jobs', type=int, help='simulations at once (default: JOBS in local.conf, else from the batch file, else 8)')
    parser.add_argument('--out', type=Path, help='folder for logs and the summary')
    parser.add_argument('--lite', action='store_true', help='run every navigation case in the lightweight simulator')
    parser.add_argument('--first-domain', type=int, default=default_first_domain(),
                        help='first ROS domain to use (default: the one after your own domain); give a '
                             'second batch running at the same time a range the first does not use')
    parser.add_argument('--only', help='run only the cases whose name contains this text')
    args = parser.parse_args()
    spec = yaml.safe_load(args.spec.read_text())
    jobs = args.jobs or int(os.environ.get('G1_JOBS') or 0) or spec.get('jobs', 8)
    problem = check_domains(args.first_domain, jobs)
    if problem:
        parser.error(problem)
    out = args.out or ROOT / 'sim/generated/batch' / time.strftime('%Y%m%d-%H%M%S')
    out.mkdir(parents=True, exist_ok=True)
    everything = []
    started = time.monotonic()
    for name, runs in expand(spec):
        if args.only:
            runs = [run for run in runs if args.only in run['name']]
        if not runs:
            continue
        print(f'== {name}: {len(runs)} runs, {jobs} at a time, domains {args.first_domain}-{args.first_domain + jobs - 1}', flush=True)
        extra = ['--lite'] if args.lite and name != 'maps' else []
        finished = run_stage(runs, jobs, out, extra, args.first_domain)
        everything.extend(finished)
        if any(entry['verdict'] != 'pass' for entry in finished) and name == 'maps':
            print('a map could not be built; stopping')
            break
    print()
    for line in summarise(everything):
        print(line)
    failed = [entry for entry in everything if entry['verdict'] != 'pass']
    minutes = (time.monotonic() - started) / 60
    print(f'\n{len(everything) - len(failed)} of {len(everything)} runs passed in {minutes:.1f} minutes; logs in {out}')
    (out / 'summary.json').write_text(json.dumps(
        [dict(name=e['case']['name'], index=e['case']['index'], verdict=e['verdict'], reason=e['reason'],
              folder=e['folder'], **{k: e['result'].get(k) for k in
                                     ('goal_status', 'duration_s', 'distance_m', 'min_clearance_m', 'contact')})
         for e in everything], indent=1))
    sys.exit(1 if failed or not everything else 0)


if __name__ == '__main__':
    main()
