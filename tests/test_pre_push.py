#!/usr/bin/env python3
"""Exercise pre-push in isolated Git repos with a mocked full gate (no ROS)."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

HOOK = Path(__file__).resolve().parents[1] / 'scripts' / 'git-hooks' / 'pre-push'


class PrePushTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.repo = self.root / 'repo'
        self.repo.mkdir()
        self.bin = self.root / 'bin'
        self.bin.mkdir()
        for tool in ('bash', 'git', 'grep'):
            (self.bin / tool).symlink_to(shutil.which(tool))
        for tool in ('colcon', 'ros2', 'clang-format', 'cppcheck'):
            stub = self.bin / tool
            stub.write_text('#!/bin/sh\nexit 0\n')
            stub.chmod(0o755)
        self.env = dict(os.environ, PATH=str(self.bin), QUICK='1', SKIP_BUILD='1', ALLOW_MISSING_TOOLS='1',
                        SKIP_SOURCE_WS='1', IGNORE_PKGS='safety_monitor', COLCON_DEFAULTS_FILE='/tmp/foreign.yaml')
        for key in tuple(self.env):
            if key.startswith('GIT_') or key == 'BASH_ENV':
                self.env.pop(key)
        self.git('init', '-q')
        self.git('config', 'user.email', 'test@example.invalid')
        self.git('config', 'user.name', 'Test')
        (self.repo / 'scripts').mkdir()
        self.source = self.repo / 'source'
        self.source.write_text('committed\n')
        self.gate = self.repo / 'scripts/drive_gates.sh'
        self.commit_gate('exit 0\n')

    def git(self, *args):
        return subprocess.check_output(['git', *args], cwd=self.repo, env=self.env, text=True).strip()

    def commit_gate(self, body):
        self.gate.write_text('test "$QUICK$SKIP_BUILD$ALLOW_MISSING_TOOLS" = 000 || exit 9\n' + body)
        self.git('add', '.')
        self.git('commit', '-qm', 'fixture')
        self.head = self.git('rev-parse', 'HEAD')

    def run_hook(self, lines=None):
        zero = '0' * len(self.head)
        if lines is None:
            lines = f'refs/heads/main {self.head} refs/heads/main {zero}\n'
        return subprocess.run(['bash', str(HOOK)], cwd=self.repo, env=self.env,
                              input=lines, text=True, capture_output=True)

    def check_rc(self, expected, lines=None):
        result = self.run_hook(lines)
        self.assertEqual(expected, result.returncode, result.stdout + result.stderr)

    def test_clean_and_forced_full_mode(self):
        self.check_rc(0)

    def test_no_inherited_exclusions_or_overlay_skip(self):
        self.commit_gate('test "$SKIP_SOURCE_WS" = 0 && test "$IGNORE_PKGS" = "hello_world huat_launch" && '
                         'test "$COLCON_DEFAULTS_FILE" = "$PWD/colcon_defaults.yaml" || exit 8\n')
        self.check_rc(0)

    def test_dirty(self):
        self.source.write_text('different\n')
        self.check_rc(1)

    def test_assume_unchanged(self):
        self.git('update-index', '--assume-unchanged', 'source')
        self.source.write_text('different\n')
        self.assertEqual('', self.git('status', '--porcelain'))
        self.check_rc(1)

    def test_skip_worktree(self):
        self.git('update-index', '--skip-worktree', 'source')
        self.source.write_text('different\n')
        self.assertEqual('', self.git('status', '--porcelain'))
        self.check_rc(1)

    def test_index_flag_during_gate(self):
        self.commit_gate('git update-index --assume-unchanged source\nprintf changed > source\n')
        self.check_rc(1)

    def test_non_head(self):
        self.check_rc(1, f'refs/heads/other {"1" * len(self.head)} refs/heads/other {self.head}\n')

    def test_multiple_different_refs(self):
        self.check_rc(1, f'refs/heads/main {self.head} refs/heads/main {self.head}\n'
                         f'refs/heads/other {"1" * len(self.head)} refs/heads/other {self.head}\n')

    def test_deletion(self):
        self.check_rc(0, f'(delete) {"0" * len(self.head)} refs/heads/old {self.head}\n')

    def test_gate_failure_propagates(self):
        self.commit_gate('exit 7\n')
        self.check_rc(7)

    def test_missing_tool(self):
        (self.bin / 'colcon').unlink()
        self.check_rc(1)


class LocalDriveGateTest(unittest.TestCase):
    def test_vehicle_state_lease_and_online_skidpad_failures_are_hard(self):
        # Exercise the actual gate orchestrator, not the ROS nodes; all children are stubs.
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            scripts = root / 'scripts'
            scripts.mkdir()
            (root / 'tests').mkdir()
            # #109 may add the replay gate when the independent PRs are integrated.
            (root / 'tests/test_vehicle_state_replay_fixture.py').write_text(
                'import unittest\nclass Fixture(unittest.TestCase):\n    def test_stub(self): pass\n')
            shutil.copyfile(HOOK.parents[1] / 'drive_gates.sh', scripts / 'drive_gates.sh')
            bin_dir = root / 'bin'
            bin_dir.mkdir()
            for name in ('ros2', 'colcon', 'sleep'):
                path = bin_dir / name
                path.write_text('#!/bin/sh\nexit 0\n')
                path.chmod(0o755)
            for name in ('lint_cpp', 'lint_shell', 'check_cpp20', 'core_standalone_check',
                         'benchmark_regression', 'headless_smoke', 'qos_contract_check',
                         'closed_loop_sim_smoke', 'closed_loop_fault_smoke', 'fault_injection_smoke',
                         'mpc_reject_smoke'):
                (scripts / (name + '.sh')).write_text('exit 0\n')
            (scripts / 'tuning_precheck.py').write_text('raise SystemExit(0)\n')
            (scripts / 'gate_budget_check.py').write_text('raise SystemExit(0)\n')
            (scripts / 'finish_gate.py').write_text(
                'import os, sys\nraise SystemExit(int(os.environ[sys.argv[1] + "_rc"]))\n')
            env = dict(os.environ, PATH=str(bin_dir) + os.pathsep + os.environ['PATH'],
                       QUICK='0', SKIP_BUILD='0', SKIP_SOURCE_WS='0', ALLOW_MISSING_TOOLS='0',
                       IGNORE_PKGS='hello_world huat_launch')
            for key in ('ROS_HOME', 'TMPDIR', 'BASH_ENV', 'ENABLE_FINISH_EVENT', 'REQUIRED_LAPS'):
                env.pop(key, None)
            for lease_rc, skidpad_rc, accel_rc, finish_rc, expected in (
                (0, 0, 0, 0, 0), (7, 0, 0, 0, 1), (0, 9, 0, 0, 1),
                (0, 0, 1, 0, 1), (0, 0, 0, 1, 1),
            ):
                env.update(accel_rc=str(accel_rc), skidpad_rc=str(finish_rc))
                with self.subTest(lease_rc=lease_rc, skidpad_rc=skidpad_rc):
                    (scripts / 'vehicle_state_lease_smoke.sh').write_text(f'exit {lease_rc}\n')
                    (scripts / 'skidpad_closed_loop_gate.sh').write_text(f'exit {skidpad_rc}\n')
                    result = subprocess.run(['bash', str(scripts / 'drive_gates.sh')], cwd=root, env=env,
                                            capture_output=True, text=True, timeout=30)
                    self.assertEqual(result.returncode, expected, result.stdout + result.stderr)
                    ledger = json.loads((root / 'build/drive_gates/last.json').read_text())
                    self.assertEqual(ledger['hard_fail'], expected)
                    gate_rcs = {'vehicle-state-lease': lease_rc, 'skidpad-closed-loop': skidpad_rc,
                                'accel-finish': accel_rc, 'skidpad-finish': finish_rc}
                    for name, rc in gate_rcs.items():
                        gate = next(g for g in ledger['gates'] if g['name'] == name)
                        self.assertEqual((gate['hard'], gate['status'], gate['rc']),
                                         (1, 'FAIL' if rc else 'PASS', rc))
                    self.assertTrue(all(g['status'] == 'PASS' for g in ledger['gates']
                                        if g['name'] not in gate_rcs), result.stdout)


if __name__ == '__main__':
    unittest.main()
