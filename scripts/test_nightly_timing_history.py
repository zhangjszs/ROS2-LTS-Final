import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from nightly_timing_history import collect, prior_runs, timing_row


class TimingHistoryTests(unittest.TestCase):
    def run_info(self, number, branch='main', event='schedule', status='completed'):
        return dict(id=100 + number, run_number=number, head_branch=branch, event=event, status=status)

    def test_latest_ten_prior_same_branch_completed(self):
        runs = [self.run_info(n) for n in range(1, 16)]
        runs += [self.run_info(20, branch='other'), self.run_info(19, status='in_progress'),
                 self.run_info(18, event='pull_request')]
        self.assertEqual([r['run_number'] for r in prior_runs(runs, 'main', 16)], list(range(6, 16)))

    def test_compatible_rows_keep_status_and_reject_bad_samples(self):
        ctx = {'mode': 'full'}
        last = dict(schema='fsac.drive_gates/v1', started_at='2026-12-01T00:00:00Z',
                    gates=[dict(name='a', status='PASS', seconds=2), dict(name='b', status='FAIL', seconds=9)])
        row = timing_row(last, ctx, ctx, self.run_info(1))
        self.assertEqual(row['gates'], {'a': 'PASS', 'b': 'FAIL'})
        self.assertEqual(row['gate_seconds'], {'a': 2, 'b': 9})
        with self.assertRaises(ValueError):
            timing_row(last, {'mode': 'quick'}, ctx, self.run_info(1))
        last['gates'][0]['seconds'] = float('inf')
        with self.assertRaises(ValueError):
            timing_row(last, ctx, ctx, self.run_info(1))

    def test_collect_excludes_incompatible_and_keeps_ledger(self):
        env = dict(RUNNER_OS='Linux', RUNNER_ARCH='X64', ImageOS='ubuntu24', ImageVersion='v1',
                   ROS_DISTRO='jazzy', GITHUB_REPOSITORY='o/r', GITHUB_REF_NAME='main', GITHUB_RUN_NUMBER='4')
        runs = [self.run_info(n) for n in range(1, 5)]
        ctx = dict(RUNNER_OS='Linux', RUNNER_ARCH='X64', ImageOS='ubuntu24', ImageVersion='v1',
                   ROS_DISTRO='jazzy', cpu_count=os.cpu_count(), mode='full')

        def fake_gh(*args):
            if args[0] == 'api':
                return json.dumps({'workflow_runs': runs})
            target = Path(args[-1])
            number = int(args[2]) - 100
            if number == 2:
                raise OSError('missing artifact')
            context = dict(ctx, ImageVersion='other') if number == 3 else ctx
            (target / 'timing-context.json').write_text(json.dumps(context))
            (target / 'last.json').write_text(json.dumps(dict(schema='fsac.drive_gates/v1', started_at='t',
                gates=[dict(name='a', status='PASS', seconds=3)])))
            return ''

        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, env, clear=True), patch('nightly_timing_history.gh', fake_gh):
            out = Path(temp)
            ledger = out / 'history.jsonl'
            ledger.write_text('original\n')
            collect(out)
            rows = [json.loads(line) for line in (out / 'timing-history.jsonl').read_text().splitlines()]
            self.assertEqual([row['source_run_number'] for row in rows], [1])
            self.assertEqual(ledger.read_text(), 'original\n')


if __name__ == '__main__':
    unittest.main()
