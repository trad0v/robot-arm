"""Without ROS and Gazebo: which traces are refused, and when the part may be put back."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import pick_trace
import replay

HERE = Path(__file__).resolve().parent
PICK = (HERE / 'pick.txt').read_text()
TIME, PHASE, X, OPENING, FORCE, WRIST, HELD = 0, 1, 2, 5, 6, 10, 11


def changed(column, to, line=100):
    """The recorded pick with another value in one place."""
    rows = [row.split() for row in PICK.splitlines()]
    rows[line][column] = to if isinstance(to, str) else repr(float(rows[line][column]) + to)
    return '\n'.join(' '.join(row) for row in rows) + '\n'


class Traces(unittest.TestCase):
    def test_recorded_pick(self):
        rows = pick_trace.read(PICK)
        self.assertEqual({row[HELD] for row in rows}, {0, 1})
        self.assertIsNone(pick_trace.difference(rows, pick_trace.read(PICK)))

    def test_damaged(self):
        lines = PICK.splitlines()
        damaged = [changed(column, value) for column in range(12) for value in ('inf', '-inf', 'nan', '1e999', 'x')]
        damaged += [changed(HELD, value) for value in ('0.001', '0.999', '2', '-1')]
        damaged += [changed(PHASE, value) for value in ('0', '6', '2.5')]
        damaged += [changed(TIME, value) for value in ('0', '1005.5', '1000', '-10')]          # line 100 is at 1010 ms
        damaged += ['', '\n', '\n'.join([lines[0], '', *lines[1:]]), PICK + '1 2 3\n', PICK + lines[-1] + ' 0\n', PICK + PICK]
        for text in damaged:
            with self.assertRaises(ValueError):
                pick_trace.read(text)

    def test_other_pick(self):
        rows = pick_trace.read(PICK)
        for column, small, large in [(X, 0.001, 0.01), (OPENING, 0.001, 0.01), (FORCE, 0.001, 0.01), (WRIST, 4e-7, 0.0001)]:
            for sign in (1, -1):
                self.assertIsNone(pick_trace.difference(rows, pick_trace.read(changed(column, sign * small))))
                self.assertIsNotNone(pick_trace.difference(rows, pick_trace.read(changed(column, sign * large))))
        for column, value in [(TIME, '1011'), (PHASE, '4'), (HELD, '1')]:
            self.assertIsNotNone(pick_trace.difference(rows, pick_trace.read(changed(column, value))))
        self.assertIsNotNone(pick_trace.difference(rows, rows[:-1]))
        self.assertIsNotNone(pick_trace.difference(rows[:-1], rows))

    def test_command(self):
        with tempfile.TemporaryDirectory() as folder:
            other = Path(folder, 'other.txt')
            for text, like_pick, like_itself in [(PICK, 0, 0), (changed(X, 0.01), 1, 0), (changed(X, 'inf'), 1, 1), (changed(HELD, '0.001'), 1, 1), ('', 1, 1)]:
                other.write_text(text)
                for old, status in [(HERE / 'pick.txt', like_pick), (other, like_itself)]:
                    run = subprocess.run([sys.executable, HERE / 'pick_trace.py', other, old], capture_output=True)
                    self.assertEqual(run.returncode, status, run.stderr)


class PutBack(unittest.TestCase):
    """With a program called gz that writes down how it was called, and answers what the test wants."""
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.calls = self.folder / 'calls'
        self.env = {'PATH': f'{folder.name}:{os.environ["PATH"]}', 'CALLS': str(self.calls)}

    def answer(self, text, status=0):
        gz = self.folder / 'gz'
        gz.write_text(f'#!/bin/sh\necho "$@" >> "$CALLS"\necho "{text}"\nexit {status}\n')
        gz.chmod(0o755)

    def test_dry_runs_leave_the_part_alone(self):
        self.answer('data: true')
        broken = self.folder / 'broken.txt'
        broken.write_text(changed(X, 'inf'))
        for options, status in [(['--check'], 0), (['--help'], 0), (['--speed', '7'], 2), (['--trace', str(broken)], 2),
                                (['--trace', str(self.folder / 'none.txt')], 2), (['--no-such-option'], 2)]:
            run = subprocess.run([sys.executable, HERE / 'replay.py', *options], env={**os.environ, **self.env}, capture_output=True)
            self.assertEqual(run.returncode, status, (options, run.stderr))
        self.assertFalse(self.calls.exists())

    def test_put_back(self):
        with mock.patch.dict(os.environ, self.env):
            self.answer('data: true')
            replay.put_back()
            self.assertIn('/world/bench/set_pose/blocking', self.calls.read_text())
            self.assertIn('x: 0.25, y: 0.05, z: 0.01755', self.calls.read_text())
            # An empty answer is a no: gz does not print a Boolean that is false.
            for text in ('', 'data: false', 'Service call timed out', 'data: true or not'):
                self.answer(text)
                with self.assertRaises(SystemExit) as stop:
                    replay.put_back()
                self.assertIn('did not put the part back', str(stop.exception))

    def test_no_gazebo(self):
        with mock.patch.dict(os.environ, {'PATH': str(self.folder)}), self.assertRaises(SystemExit):
            replay.put_back()


if __name__ == '__main__':
    unittest.main()
