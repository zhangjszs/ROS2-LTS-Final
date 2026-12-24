"""Run the real finish wrapper without ROS, including failure and stale-file cases."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

GATE = Path(__file__).resolve().parents[1] / "scripts/finish_gate.py"


def sample(kind, negative):
    report = dict(
        schema=f"fsac.{kind}_finish_smoke/v1", enable_finish_event=not negative or kind == "skidpad",
        raw_path_msgs=3, state_msgs=7200, cmd_msgs=3100, cmd_bad_frame=0, cmd_bad_checksum=0,
        finish_event_count=0 if negative else 1, stop_kind=0 if negative else 2,
        stop_active=not negative, can_drive=negative, v_final=0.0,
    )
    if kind == "skidpad":
        report.update(required_laps=3 if negative else 2, profiler_confirmed=True,
                      track_laps=2, matched_reference_points=349 if negative else 325,
                      reference_points=349, max_lateral_dev=0.44, lateral_max_allowed=1.0,
                      stopped=True)
    else:
        report.update(finish_x=75.0, runout_end_m=100.0, crossed=True, x_max=101.0 if negative else 87.0,
                      stopped=not negative, runout_exceeded=negative)
    return report


class FinishGateTest(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name)
        shutil.copy(GATE, self.root)
        self.out = self.root / "evidence with spaces"

    def run_case(self, kind="skidpad", *, pos_rc=0, neg_rc=1, positive=None, negative=None, omit=False):
        script = "acceleration" if kind == "accel" else kind
        # Read the real environment parameters, rather than inferring the case from the directory.
        pos = json.dumps(sample(kind, False) if positive is None else positive)
        neg = json.dumps(sample(kind, True) if negative is None else negative)
        (self.root / f"{script}_finish_smoke.sh").write_text(f"""
set -eu
mkdir -p "$1"
report="$1/{kind}_finish_report.json"
if [ "${{REQUIRED_LAPS:-2}}" = 2 ] && [ "$ENABLE_FINISH_EVENT" = 1 ]; then
    echo '{pos}' > "$report"
    exit {pos_rc}
fi
if [ '{kind}' = skidpad ]; then
    [ "$REQUIRED_LAPS" = 3 ] && [ "$ENABLE_FINISH_EVENT" = 1 ] || exit 8
else
    [ "$ENABLE_FINISH_EVENT" = 0 ] || exit 9
fi
if [ '{omit}' = False ]; then echo '{neg}' > "$report"; fi
exit {neg_rc}
""")
        return subprocess.run(
            [sys.executable, str(self.root / GATE.name), kind, str(self.out)],
            env=dict(os.environ, ENABLE_FINISH_EVENT="0", REQUIRED_LAPS="99"),
            capture_output=True, text=True, timeout=5,
        )

    def test_expected_failures_keep_both_reports(self):
        for kind in ("accel", "skidpad"):
            result = self.run_case(kind)
            self.assertEqual(result.returncode, 0, result.stderr)
            for arm in ("positive", "negative"):
                folder = self.out / arm
                self.assertEqual(json.loads((folder / f"{kind}_finish_report.json").read_text()),
                                 sample(kind, arm == "negative"))
                self.assertEqual(int((folder / "exit-code.txt").read_text()), int(arm == "negative"))

    def test_unrelated_failure_cannot_pass(self):
        for kw in (dict(pos_rc=1), dict(neg_rc=0), dict(neg_rc=124), dict(neg_rc=2),
                   dict(positive={}), dict(negative={}), dict(negative=[])):
            with self.subTest(kw=kw):
                self.assertNotEqual(self.run_case(**kw).returncode, 0)

    def test_previous_report_cannot_mask_missing_data(self):
        self.assertEqual(self.run_case().returncode, 0)
        self.assertNotEqual(self.run_case(omit=True).returncode, 0)

    def test_unhealthy_or_contradictory_data(self):
        for kind in ("accel", "skidpad"):
            for field, wrong in (("state_msgs", 0), ("cmd_msgs", 20), ("raw_path_msgs", 0),
                                 ("cmd_bad_checksum", 1), ("finish_event_count", False),
                                 ("stop_kind", 1), ("stop_active", True), ("finish_event_count", 1),
                                 ("schema", "unrelated"), ("v_final", float("nan"))):
                with self.subTest(kind=kind, field=field):
                    report = sample(kind, True)
                    report[field] = wrong
                    self.assertNotEqual(self.run_case(kind, negative=report).returncode, 0)

    def test_three_laps_needs_completed_drive_without_finish(self):
        for field, wrong in (("required_laps", 2), ("enable_finish_event", False), ("matched_reference_points", 311),
                             ("stopped", False), ("v_final", 5.0), ("profiler_confirmed", False), ("max_lateral_dev", 1.01)):
            with self.subTest(field=field):
                report = sample("skidpad", True)
                report[field] = wrong
                self.assertNotEqual(self.run_case(negative=report).returncode, 0)

    def test_disabled_finish_requires_actual_runout(self):
        for field, wrong in (("x_max", 99), ("runout_exceeded", False), ("enable_finish_event", True),
                             ("stopped", True), ("crossed", False)):
            with self.subTest(field=field):
                report = sample("accel", True)
                report[field] = wrong
                self.assertNotEqual(self.run_case("accel", negative=report).returncode, 0)


if __name__ == "__main__":
    unittest.main()
