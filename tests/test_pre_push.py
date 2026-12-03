#!/usr/bin/env python3
"""Exercise pre-push in isolated Git repos with a mocked full gate (no ROS)."""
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
        self.env = dict(os.environ, PATH=str(self.bin), QUICK='1', SKIP_BUILD='1', ALLOW_MISSING_TOOLS='1')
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


if __name__ == '__main__':
    unittest.main()
