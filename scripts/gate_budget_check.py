#!/usr/bin/env python3
"""Report timing drift without changing drive_gates' hard-gate verdict (#70)."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
from statistics import median


def duration(value):
    return type(value) in (int, float) and math.isfinite(value) and value >= 0


def report(current, history):
    gates = {g['name']: g['seconds'] for g in current['gates'] if duration(g['seconds'])}
    # The producer calls us after appending current. Don't let it train its own baseline.
    if history and history[-1].get('started_at') == current['started_at'] and history[-1].get('gate_seconds') == gates:
        history = history[:-1]
    prior = history[-10:]
    lines = ['Gate timing budget (#70; advisory only)']
    for name, seconds in sorted(gates.items()):
        samples = []
        for row in prior:
            timings = row.get('gate_seconds')
            statuses = row.get('gates')
            if not isinstance(timings, dict) or not isinstance(statuses, dict):
                continue
            value = timings.get(name)
            if statuses.get(name) == 'PASS' and duration(value):
                samples.append(value)
        if len(samples) < 3 or median(samples) <= 0:
            lines.append(f'{name}: insufficient baseline ({len(samples)} healthy samples)')
            continue
        baseline = median(samples)
        state = 'WARN' if seconds > 1.5 * baseline else 'OK'
        lines.append(f'{state} {name}: {seconds:g}s vs median {baseline:g}s ({seconds / baseline:.2f}x; n={len(samples)})')
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--last', type=Path, default=Path('build/drive_gates/last.json'))
    parser.add_argument('--history', type=Path, default=Path('build/drive_gates/history.jsonl'))
    args = parser.parse_args()
    try:
        current = json.loads(args.last.read_text(encoding='utf-8'))
        history = deque(maxlen=11)
        bad = 0
        if args.history.exists():
            with args.history.open(encoding='utf-8') as stream:
                for line in stream:
                    try:
                        row = json.loads(line)
                        if not isinstance(row, dict):
                            raise ValueError('not an object')
                        history.append(row)
                    except ValueError:
                        bad += 1
        if bad:
            print(f'WARN timing history: skipped {bad} malformed rows')
        print('\n'.join(report(current, list(history))))
    except (OSError, ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
        print(f'WARN timing budget unavailable: {exc}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
