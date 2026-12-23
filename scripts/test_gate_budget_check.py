"""No ROS required: timing-ledger compatibility and advisory behaviour (#70)."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from gate_budget_check import report


def row(time, secs, status='PASS'):
    return {'started_at': time, 'gates': {'closed-loop-fault': status},
            'gate_seconds': {'closed-loop-fault': secs}}


def current(secs):
    return {'started_at': 'now', 'gates': [{'name': 'closed-loop-fault', 'seconds': secs}]}


class GateBudgetTest(unittest.TestCase):
    def test_slow_failure_alerts_without_training_on_itself(self):
        history = [row('a', 258), row('b', 320), row('c', 300), row('now', 1337, 'FAIL')]
        self.assertIn('WARN closed-loop-fault: 1337s vs median 300s', '\n'.join(report(current(1337), history)))

    def test_exact_threshold_is_ok_and_current_is_excluded(self):
        history = [row('a', 100), row('b', 100), row('c', 100), row('now', 150)]
        self.assertIn('OK closed-loop-fault: 150s vs median 100s (1.50x; n=3)', report(current(150), history))

    def test_legacy_rows_and_failed_samples_do_not_train(self):
        history = [{'gates': {'closed-loop-fault': 'PASS'}}, row('a', 100), row('b', 999, 'FAIL'), row('c', 100)]
        self.assertIn('insufficient baseline (2 healthy samples)', '\n'.join(report(current(500), history)))

    def test_only_previous_ten_runs(self):
        history = [row(str(i), 1) for i in range(20)] + [row(str(i+20), 200) for i in range(10)]
        self.assertIn('OK closed-loop-fault: 250s vs median 200s (1.25x; n=10)', report(current(250), history))

    def test_cli_missing_and_malformed_history_is_advisory(self):
        with tempfile.TemporaryDirectory() as tmp:
            last = Path(tmp) / 'last.json'
            history = Path(tmp) / 'history.jsonl'
            last.write_text(json.dumps(current(1337)))
            history.write_text('broken\n' + '\n'.join(json.dumps(row(str(i), 300)) for i in range(3)))
            command = [sys.executable, str(Path(__file__).with_name('gate_budget_check.py')), '--last', str(last), '--history', str(history)]
            result = subprocess.run(command, capture_output=True, text=True, check=True)
            self.assertIn('skipped 1 malformed', result.stdout)
            self.assertIn('WARN closed-loop-fault', result.stdout)
            last.unlink()
            result = subprocess.run(command, capture_output=True, text=True, check=True)
            self.assertIn('WARN timing budget unavailable', result.stdout)


if __name__ == '__main__':
    unittest.main()
