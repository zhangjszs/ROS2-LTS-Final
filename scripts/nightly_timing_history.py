#!/usr/bin/env python3
"""Collect one advisory timing row per prior, compatible Nightly run (#70)."""
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile


OUT = Path('build/drive_gates')
CONTEXT_KEYS = ('RUNNER_OS', 'RUNNER_ARCH', 'ImageOS', 'ImageVersion', 'ROS_DISTRO')


def timing_context():
    context = {key: os.environ[key] for key in CONTEXT_KEYS}
    context.update(cpu_count=os.cpu_count(), mode='full')
    if not all(context.values()):
        raise ValueError('incomplete runner context')
    if any(os.environ.get(key, '0') != '0' for key in ('QUICK', 'SKIP_BUILD', 'ALLOW_MISSING_TOOLS')):
        raise ValueError('not full gate mode')
    return context


def prior_runs(runs, branch, number):
    selected = {}
    for run in runs:
        if (run['head_branch'] == branch and run['status'] == 'completed'
                and run['event'] in ('schedule', 'workflow_dispatch')
                and run['run_number'] < number):
            selected[run['run_number']] = run
    return [selected[key] for key in sorted(selected)[-10:]]


def timing_row(last, recorded_context, context, run):
    if recorded_context != context or last.get('schema') != 'fsac.drive_gates/v1':
        raise ValueError('incompatible timing context or schema')
    if not isinstance(last['started_at'], str) or not last['started_at']:
        raise ValueError('missing timestamp')
    statuses, seconds = {}, {}
    for gate in last['gates']:
        name, status, value = gate['name'], gate['status'], gate['seconds']
        if (not isinstance(name, str) or not name or name in statuses
                or status not in ('PASS', 'FAIL', 'OBSERVE')
                or type(value) not in (int, float) or not math.isfinite(value) or value < 0):
            raise ValueError('invalid gate sample')
        statuses[name], seconds[name] = status, value
    if not statuses:
        raise ValueError('empty gate sample')
    return dict(started_at=last['started_at'], gates=statuses, gate_seconds=seconds,
                source_run_id=run['id'], source_run_number=run['run_number'])


def gh(*args):
    return subprocess.run(['gh', *args], check=True, capture_output=True, text=True, timeout=20).stdout


def collect(out=OUT):
    out.mkdir(parents=True, exist_ok=True)
    history = out / 'timing-history.jsonl'
    history.write_text('', encoding='utf-8')
    context = timing_context()
    (out / 'timing-context.json').write_text(json.dumps(context), encoding='utf-8')
    repo, branch = os.environ['GITHUB_REPOSITORY'], os.environ['GITHUB_REF_NAME']
    number = int(os.environ['GITHUB_RUN_NUMBER'])
    data = json.loads(gh('api', '--method', 'GET', f'repos/{repo}/actions/workflows/nightly.yml/runs',
                         '-f', f'branch={branch}', '-f', 'status=completed', '-F', 'per_page=30'))
    with history.open('a', encoding='utf-8') as stream:
        for run in prior_runs(data['workflow_runs'], branch, number):
            try:
                with tempfile.TemporaryDirectory() as temp:
                    root = Path(temp)
                    gh('run', 'download', str(run['id']), '-R', repo,
                       '-n', f"gate-timing-{run['id']}", '-D', temp)
                    last = json.loads((root / 'last.json').read_text(encoding='utf-8'))
                    recorded = json.loads((root / 'timing-context.json').read_text(encoding='utf-8'))
                    row = timing_row(last, recorded, context, run)
                stream.write(json.dumps(row, allow_nan=False) + '\n')
            except (OSError, ValueError, KeyError, TypeError, AttributeError, OverflowError, subprocess.SubprocessError) as exc:
                print(f"WARN timing sample {run['id']} unavailable: {type(exc).__name__}")
    print('Timing history collected (advisory; separate from the hard-gate ledger).')


def main():
    try:
        collect()
    except (OSError, ValueError, KeyError, TypeError, AttributeError, OverflowError, subprocess.SubprocessError) as exc:
        print(f'WARN timing history unavailable: {type(exc).__name__}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
