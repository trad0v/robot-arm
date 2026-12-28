"""Without Gazebo: which traces are refused, what counts as the same pick, and that a dry run moves nothing."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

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
        damaged = [changed(column, value) for column in range(12) for value in ('inf', '-inf', 'nan', '1e999', 'x', '1_0', '\uff11')]
        damaged += [changed(HELD, value) for value in ('0.001', '0.999', '2', '-1')]
        damaged += [changed(PHASE, value) for value in ('0', '6', '2.5')]
        damaged += [changed(TIME, value) for value in ('0', '1005.5', '1000', '1020', '-10')]  # line 100 is at 1010 ms
        damaged += ['', '\n', PICK + PICK, *('\n'.join(some) for some in [
            [lines[0], '', *lines[1:]], [*lines[:100], *lines[101:]], lines[:-1],              # an empty line, one missing, no end
            [*lines[:-1], lines[-1] + ' 0'], [*lines[:-1], lines[-1].rsplit(' ', 1)[0]]])]     # 13 and 11 numbers
        for text in damaged:
            with self.assertRaises(ValueError):
                pick_trace.read(text)

    def test_other_pick(self):
        rows = pick_trace.read(PICK)
        last_digit = [0, 0, *4 * [0.001], 0.01, *4 * [4e-7], 0]                                # in which two compilers may differ
        more = [10, 1, *4 * [0.01], 0.03, *4 * [0.0001], 1]
        for column, (name, _) in enumerate(pick_trace.COLUMNS):
            for sign in (1, -1):
                other = [list(row) for row in rows]
                other[100][column] = rows[100][column] + sign * last_digit[column]
                self.assertIsNone(pick_trace.difference(rows, other))
                other[100][column] = rows[100][column] + sign * more[column]
                self.assertIn(name + ' at', pick_trace.difference(rows, other))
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

    def test_compilers(self):
        """compare.py, with programs in the place of the compilers. They "compile" a program that prints a text."""
        checks = 'PASS one\nPASS two\nALL PASSED\n'
        rounded, damaged, half_held = changed(X, 0.001), changed(X, 'inf'), changed(HELD, '0.001')
        for by_gcc, by_ftlc, told in [(PICK, PICK, None), (PICK, rounded, None), (PICK, changed(X, 0.01), 'differ'), (damaged, damaged, 'damaged'),
                                      (half_held, half_held, 'damaged'), (PICK, changed(HELD, '1'), 'differ'), (PICK, '', 'damaged')]:
            with tempfile.TemporaryDirectory() as folder:
                for name, trace in [('gcc', by_gcc), ('ftlc', by_ftlc)]:
                    Path(folder, name + '.pick').write_text(trace)
                    Path(folder, name + '.tests').write_text(checks)
                    compiler = Path(folder, name)
                    compiler.write_text('#!/bin/sh\n[ "$1" = --version ] && { echo; exit; }\ncase "$*" in *sample.c*) text=$0.pick;; *) text=$0.tests;; esac\n'
                                        'for out; do :; done\nprintf "#!/bin/sh\\ncat %s\\n" "$text" > "$out"\nchmod +x "$out"\n')
                    compiler.chmod(0o755)
                run = subprocess.run([sys.executable, HERE / 'compare.py', HERE.parent, Path(folder, 'ftlc'), folder],
                                     env={**os.environ, 'PATH': f'{folder}:{os.environ["PATH"]}'}, capture_output=True, text=True)
                self.assertEqual(run.returncode, 0 if told is None else 1, run.stderr)
                self.assertIn(told or '2 checks passed with both', run.stdout + run.stderr)

    def test_squeeze(self):
        """The fingers in Gazebo push as hard as those in the trace. Their targets lie 1 mm inside the part, so without a limit they would push harder."""
        limits = [float(joint.find('axis/limit/effort').text) for joint in ET.parse(HERE / 'arm.sdf').iter('joint') if joint.get('name') in ('left', 'right')]
        self.assertEqual(limits, 2 * [max(row[FORCE] for row in pick_trace.read(PICK))])


class PutBack(unittest.TestCase):
    """With a program called gz that writes down how it was called, and answers what the test wants."""
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.calls = self.folder / 'calls'
        self.env = {'PATH': f'{folder.name}:{os.environ["PATH"]}', 'CALLS': str(self.calls)}

    def answer(self, create, remove='data: true'):
        gz = self.folder / 'gz'
        gz.write_text(f'#!/bin/sh\necho "$@" >> "$CALLS"\ncase "$*" in */remove/*) echo "{remove}";; *) echo "{create}";; esac\n')
        gz.chmod(0o755)

    def test_dry_runs_leave_the_part_alone(self):
        self.answer('data: true')
        broken = self.folder / 'broken.txt'
        broken.write_text(changed(X, 'inf'))
        ways = [[sys.executable, HERE / 'replay.py']]
        if 'ROS_DISTRO' in os.environ:                         # replay.sh needs ROS. If it is loaded already, the gz of this test stays the first one
            ways.append(['bash', HERE / 'replay.sh'])
        for way in ways:
            for options, status in [(['--check'], 0), (['--help'], 0), (['--speed', '7'], 2), (['--trace', str(broken)], 2),
                                    (['--trace', str(self.folder / 'none.txt')], 2), (['--no-such-option'], 2)]:
                run = subprocess.run([*way, *options], env={**os.environ, **self.env}, capture_output=True)
                self.assertEqual(run.returncode, status, (way, options, run.stderr))
        self.assertFalse(self.calls.exists())

    def test_put_back(self):
        with mock.patch.dict(os.environ, self.env):
            for there in ('data: true', 'data: false'):        # or has it been deleted?
                self.answer('data: true', there)
                replay.put_back([])
            calls = self.calls.read_text()
            self.assertLess(calls.index('/world/bench/remove/blocking'), calls.index('/world/bench/create/blocking'))
            self.assertIn('<pose>0.25 0.05 0.01755 0 0 0</pose>', calls)
            # An empty answer is a no: gz does not print a Boolean that is false.
            for text in ('', 'data: false', 'Service call timed out', 'data: true or not'):
                self.answer(text)
                with self.assertRaises(SystemExit) as stop:
                    replay.put_back([])
                self.assertIn('did not put the part back', str(stop.exception))

    def test_stopped(self):
        """The part still goes back. But if Gazebo has ended, one call is enough, and its version is not to blame."""
        with mock.patch.dict(os.environ, self.env):
            self.answer('data: true')
            replay.put_back([True])
            self.assertIn('/create/', self.calls.read_text())
            self.calls.unlink()
            self.answer('', remove='')
            with self.assertRaises(SystemExit) as stop:
                replay.put_back([True])
            self.assertEqual(str(stop.exception), replay.STOPPED)
            self.assertNotIn('/create/', self.calls.read_text())

    def test_no_gazebo(self):
        with mock.patch.dict(os.environ, {'PATH': str(self.folder)}), self.assertRaises(SystemExit):
            replay.put_back([])


if __name__ == '__main__':
    unittest.main()
