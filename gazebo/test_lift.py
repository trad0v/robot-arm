"""Picks in a row in Gazebo, with the real contacts, but without a window and without the sensors.

Run `source env.bash` and then `python3 test_lift.py`. It takes about a minute and a half and leaves a running bench alone.
"""
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix

HERE = Path(__file__).resolve().parent
JOINTS = ('yaw', 'shoulder', 'elbow', 'wrist', 'left', 'right')
ENV = dict(os.environ, GZ_PARTITION=f'arm_test_lift_{os.getpid()}', ROS_DOMAIN_ID=str(50 + os.getpid() % 50))
failed = 0


def check(name, ok, seen):
    global failed
    failed += not ok
    print(f'{"PASS" if ok else "FAIL"} {name}  [{seen}]', flush=True)


def main():
    signal.signal(signal.SIGTERM, lambda *_: sys.exit('stopped'))      # and not without stopping Gazebo
    with tempfile.TemporaryDirectory() as folder:
        # Without the sensors, Gazebo needs no graphics.
        world = ET.parse(HERE / 'arm.sdf')
        for parent in world.iter():
            for part in list(parent):
                if part.tag == 'sensor' or 'sensors' in part.get('filename', ''):
                    parent.remove(part)
        world.write(Path(folder, 'arm.sdf'))
        poses, log = Path(folder, 'poses'), Path(folder, 'log')
        with open(poses, 'w') as poses_out, open(log, 'w') as log_out:
            def start(*command, out=log_out):
                return subprocess.Popen(command, env=ENV, stdout=out, stderr=log_out, start_new_session=True)

            bridge = Path(get_package_prefix('ros_gz_bridge'), 'lib/ros_gz_bridge/parameter_bridge')
            running = [
                start('gz', 'sim', '-s', '-r', str(Path(folder, 'arm.sdf'))),
                start(str(bridge), '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/arm/gz/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                      *(f'/arm/gz/cmd/{joint}@std_msgs/msg/Float64]gz.msgs.Double' for joint in JOINTS)),
                start('gz', 'topic', '-e', '--json-output', '-t', '/world/bench/dynamic_pose/info', out=poses_out)]
            try:
                run_all(poses, log, Path(folder))
            finally:
                for process in reversed(running):
                    os.killpg(process.pid, signal.SIGTERM)
                for process in running:
                    try:
                        process.wait(5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)


def run_all(poses, log, folder):
    def messages(since=0):
        """The poses of all links and of the part by their names, for every message since then."""
        for line in poses.read_text().splitlines()[since:]:
            try:
                yield {pose['name']: pose for pose in json.loads(line)['pose']}
            except ValueError:                                 # the last line may be half written
                pass

    def heights(since=0):
        return [1000 * message['test_piece']['position']['z'] for message in messages(since) if 'test_piece' in message]

    def now():
        return len(poses.read_text().splitlines())

    def place(message, link):
        return [1000 * message[link]['position'].get(axis, 0) for axis in 'xyz']     # a 0 is left out

    def service(name, kind, request):
        return subprocess.run(['gz', 'service', '-s', '/world/bench/' + name, '--timeout', '5000', '--reqtype', 'gz.msgs.' + kind,
                               '--reptype', 'gz.msgs.Boolean', '--req', request], env=ENV, capture_output=True, text=True).stdout.strip() == 'data: true'

    def replay(*options, **more):
        return subprocess.run([sys.executable, HERE / 'replay.py', *options], env={**ENV, **more}, capture_output=True, text=True, timeout=300)

    def pick(name, *options, **more):
        since = now()
        run = replay(*options, **more)
        time.sleep(1)
        seen = heights(since)
        dropped = any(height < before - 2 and height > lying + 1 for before, height in zip(seen, seen[1:]))    # seen on the way down
        check(f'{name}: the part is back in its place at once, and the hand lifts it and holds it',
              run.returncode == 0 and min(seen) < lying + 1 and not dropped and seen[-1] > lying + 60,
              f'lowest {min(seen):.1f} mm, at the end {seen[-1]:.1f} mm{", dropped" if dropped else ""} {run.stderr[-300:]}')

    def stays(name, runs, codes, says=''):
        """These replays leave the part in the hand."""
        since = now()
        done = [replay(*options) for options in runs]
        time.sleep(0.5)
        still = heights(since)
        check(name, [run.returncode for run in done] == codes and says in done[-1].stderr and min(still) > lying + 60,
              f'exit {[run.returncode for run in done]}, lowest {min(still):.1f} mm, {done[-1].stderr.strip().splitlines()[-1]}')

    end = time.monotonic() + 60
    while not heights():
        if time.monotonic() > end:
            sys.exit('Gazebo does not run:\n' + log.read_text()[-3000:])
        time.sleep(0.2)
    lying, start = heights()[-1], next(messages())
    fallen = service('set_pose/blocking', 'Pose', 'name: "test_piece", position: {x: 0.3, y: -0.15, z: 0.02}, orientation: {x: 0.7071, w: 0.7071}')
    time.sleep(0.5)
    check('before the first pick, the part lies on its side in another place', fallen and heights()[-1] < lying - 1, f'{heights()[-1]:.1f} mm')
    pick('first pick')
    (folder / 'broken.txt').write_text((HERE / 'pick.txt').read_text() + 'inf\n')
    stays('a dry run, --help, a wrong speed and a damaged trace leave it in the hand',
          [['--check'], ['--help'], ['--speed', '7'], ['--trace', str(folder / 'broken.txt')]], [0, 0, 2, 2])

    slow = folder / 'gz'                                       # the part goes back late: the trace has to begin after that
    slow.write_text(f'#!/bin/sh\nsleep 3\nexec {shutil.which("gz")} "$@"\n')
    slow.chmod(0o755)
    pick('second pick, at full speed and with a slow gz', '--speed', '1', PATH=f'{folder}:{ENV["PATH"]}')

    service('control', 'WorldControl', 'pause: true')
    stays('Gazebo is paused: the replay gives up, and leaves it in the hand', [[]], [1], 'press Play')
    service('control', 'WorldControl', 'pause: false')

    since, down = now(), 0
    broken_off = subprocess.Popen([sys.executable, HERE / 'replay.py'], env=ENV, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    while broken_off.poll() is None and down < 140:            # of 144 mm
        time.sleep(0.1)
        down = place(start, 'hand')[2] - min(place(message, 'hand')[2] for message in messages(since))
    time.sleep(1)                                              # the hand closes around the part
    broken_off.send_signal(signal.SIGINT)
    said = broken_off.communicate(timeout=10)[1]
    check('a replay is broken off while the hand is around the part', broken_off.returncode == 1 and said.startswith('Stopped') and 'Traceback' not in said,
          f'{down:.0f} mm down, exit {broken_off.returncode} {said.strip()[-200:]}')
    pick('third pick, after that')

    removed = service('remove/blocking', 'Entity', 'name: "test_piece", type: MODEL')
    time.sleep(0.5)
    since = now()
    run = replay()
    time.sleep(0.5)
    after = list(messages(since))
    away = math.dist(place(after[-1], 'finger_left'), place(start, 'finger_left'))
    down = place(after[0], 'hand')[2] - min(place(message, 'hand')[2] for message in after)
    check('the part cannot be put back: the replay says so, and the arm stays at its start',
          removed and run.returncode == 1 and 'did not put the part back' in run.stderr and away < 2 and down < 1,
          f'{away:.2f} mm from there, {down:.2f} mm down on the way {run.stderr.strip()[-200:]}')


if __name__ == '__main__':
    main()
    print('ALL PASSED' if not failed else f'{failed} FAILED')
    sys.exit(bool(failed))
