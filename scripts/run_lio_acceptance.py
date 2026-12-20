#!/usr/bin/env python3
"""Six independent 0-degree cold starts, separate from the historical GPS queue."""
import argparse
import datetime
import json
from pathlib import Path
import subprocess
import sys

from trial_index import latest_configurations
from verify_lio import verify

ROOT = Path(__file__).resolve().parents[1]
CASES = [(task, lidar) for task in ('forest', 'explore') for lidar in ('avia', 'os1_64', 'mid360')]


def latest_trials(base):
    trials = []
    for path in base.glob('*/record.json'):
        record = json.loads(path.read_text())
        record['folder'] = path.parent
        trials.append(record)
    return latest_configurations(trials)


def summarize(base):
    rows = []
    latest = latest_trials(base)
    for task, lidar in CASES:
        row = dict(task=task, lidar=lidar, passed=False)
        rows.append(row)
        trial = latest.get((task, lidar, 0))
        if trial is None:
            row['reason'] = 'not_run_or_incomplete'
            continue
        folder = trial['folder']
        row.update(reason=trial['reason'], directory=folder.name, attempt=trial.get('attempt', 1))
        try:
            evidence = verify(folder)
            mission = folder/'mission'
            score = json.loads((mission/'evaluation/evaluation.json').read_text())
            corrected = json.loads((mission/'evaluation/evaluation.corrected.v3.json').read_text())
            recording = json.loads((mission/'recording_finalization.json').read_text())
            replay = json.loads((mission/'bag/replay_verification.json').read_text())
            run = json.loads((mission/'run.json').read_text())
            scene = run['scene']
            scenario = (trial['initial_yaw'] == scene['spawn_pose'][5] == 0 and
                        scene['sensor_frame'] == lidar+'_link' and run['task'] == task and
                        scene['world'] == ('warehouse' if task == 'explore' else 'forest_long'))
            row.update(no_gps_verified=evidence['verified'], scenario_verified=scenario,
                       recording=recording['passed'] and recording['byte_identity_verified'] and replay['passed'],
                       task_pass=score['acceptance_pass'] and corrected['acceptance_pass'],
                       tracking_rmse=score['tracking_rmse_m'], clearance=score['minimum_enroute_clearance_m'],
                       coverage=score['coverage'], waypoint_errors=corrected['waypoint_minimum_truth_errors_m'],
                       metrics=evidence['metrics'])
            row['passed'] = bool(trial['flight_attempted'] and trial['acceptance_pass'] and scenario and
                                 row['task_pass'] and row['recording'] and row['no_gps_verified'] and
                                 not (folder/'development_stop.json').exists())
        except (KeyError, ValueError, OSError, IndexError, TypeError) as error:
            row['unverified'] = str(error)
    summary = dict(complete=all(r['passed'] for r in rows), passed=sum(r['passed'] for r in rows), cases=rows)
    (base/'lio_summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'log/lio_acceptance'/datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--report-only', action='store_true')
    mode.add_argument('--resume', action='store_true', help='Run missing trials')
    mode.add_argument('--retry-failed', action='store_true', help='Run missing and failed trials, retaining prior attempts')
    args = parser.parse_args()
    base = args.output.resolve()
    base.mkdir(parents=True, exist_ok=True)
    if not args.report_only:
        if not (args.resume or args.retry_failed) and any(base.iterdir()):
            raise SystemExit('Choose an empty output folder, or use --resume')
        for row in summarize(base)['cases']:
            task, lidar = row['task'], row['lidar']
            if row['passed'] or ('directory' in row and not args.retry_failed):
                continue
            command = [sys.executable, str(ROOT/'scripts/run_autonomy_matrix.py'), '--conditions', '1',
                       '--task', task, '--lidar', lidar, '--output', str(base)]
            if any(base.glob('*/record.json')):
                command.extend(['--resume', '--recheck-passed'])
            print('Running', task, lidar, base, flush=True)
            result = subprocess.run(command, cwd=ROOT)
            latest = latest_trials(base).get((task, lidar, 0))
            if result.returncode not in (0, 1) or not latest or latest['folder'].name == row.get('directory'):
                raise SystemExit('Interrupted before a new trial record was written')
            summarize(base)
    report = summarize(base)
    print(f"{report['passed']}/6 verified. {base}/lio_summary.json", flush=True)
    raise SystemExit(0 if report['complete'] else 1)


if __name__ == '__main__':
    main()
