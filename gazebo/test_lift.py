"""Picks in a row in Gazebo, with the real contacts, but without a window and without the sensors.

Run `source env.bash` and then `python3 test_lift.py`. It takes about two minutes and leaves a running bench alone.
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
    for ending in (signal.SIGTERM, signal.SIGHUP):             # not without stopping Gazebo
        signal.signal(ending, lambda *_: sys.exit('stopped'))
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

            running = [start('gz', 'sim', '-s', '-r', str(Path(folder, 'arm.sdf'))),
                       start('gz', 'topic', '-e', '--json-output', '-t', '/world/bench/dynamic_pose/info', out=poses_out)]
            try:
                end = time.monotonic() + 60
                while '\n' not in poses.read_text():
                    if time.monotonic() > end:
                        sys.exit('Gazebo does not run:\n' + log.read_text()[-3000:])
                    time.sleep(0.2)
                # The bridge starts last, as in start.sh. Together with Gazebo, some of the joints may never get a command.
                bridge = Path(get_package_prefix('ros_gz_bridge'), 'lib/ros_gz_bridge/parameter_bridge')
                running.append(start(str(bridge), '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/arm/gz/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                                     *(f'/arm/gz/cmd/{joint}@std_msgs/msg/Float64]gz.msgs.Double' for joint in JOINTS)))
                run_all(poses, Path(folder), running)
            finally:
                for process in reversed(running):
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGTERM)
                for process in running:
                    try:
                        process.wait(5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)


def run_all(poses, folder, running):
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

    def begin(**more):
        running.append(subprocess.Popen([sys.executable, HERE / 'replay.py'], env={**ENV, **more}, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                        text=True, start_new_session=True))
        return running[-1]

    def pick(name, *options, **more):
        since, old = now(), list(messages())[-1]['test_piece']['id']
        run = replay(*options, **more)
        time.sleep(1)
        seen = [message for message in messages(since) if 'test_piece' in message]
        first = next((i for i, message in enumerate(seen) if message['test_piece']['id'] != old), -1)    # the part is made anew here
        away = math.dist(place(seen[first], 'hand'), place(start, 'hand'))
        back, end = (place(seen[i], 'test_piece')[2] for i in (first, -1))
        check(f'{name}: the arm goes to its start, the part is put back, and the hand lifts it and holds it',
              run.returncode == 0 and away < 15 and abs(back - lying) < 1 and end > lying + 60,
              f'{away:.1f} mm from the start, put back at {back:.1f} mm, at the end {end:.1f} mm {run.stderr[-300:]}')

    def stays(name, runs, codes, says=''):
        """These replays leave the part in the hand."""
        since = now()
        done = [replay(*options) for options in runs]
        time.sleep(0.5)
        still = heights(since)
        check(name, [run.returncode for run in done] == codes and says in done[-1].stderr and min(still) > lying + 60,
              f'exit {[run.returncode for run in done]}, lowest {min(still):.1f} mm, {done[-1].stderr.strip().splitlines()[-1]}')

    lying, start = heights()[-1], next(messages())
    fallen = service('set_pose/blocking', 'Pose', 'name: "test_piece", position: {x: 2, z: 0.1}, orientation: {x: 0.7071, w: 0.7071}')
    end = time.monotonic() + 10
    while heights()[-1] > -100 and time.monotonic() < end:
        time.sleep(0.1)
    check('before the first pick, the part falls beside the table', fallen and heights()[-1] < -100, f'{heights()[-1]:.0f} mm')
    pick('first pick, as setup.sh begins it', '--autoplay')
    (folder / 'broken.txt').write_text((HERE / 'pick.txt').read_text() + 'inf\n')
    stays('a dry run, --help, a wrong speed and a damaged trace leave it in the hand',
          [['--check'], ['--help'], ['--speed', '7'], ['--trace', str(folder / 'broken.txt')]], [0, 0, 2, 2])

    slow, called = folder / 'gz', folder / 'called'            # the part goes back late: the trace has to begin after that
    waits = f'#!/bin/sh\n: > {called}\nsleep 2\nexec {shutil.which("gz")} "$@"\n'
    slow.write_text(waits)
    slow.chmod(0o755)
    late = {'PATH': f'{folder}:{ENV["PATH"]}'}
    pick('second pick, at full speed and with a slow gz', '--speed', '1', **late)

    service('control', 'WorldControl', 'pause: true')
    stays('Gazebo is paused: the replay gives up, and leaves it in the hand', [[]], [1], 'press Play')
    service('control', 'WorldControl', 'pause: false')

    def broken_off(name, ending, reached, wait=0, **more):
        since = now()
        run = begin(**more)
        while run.poll() is None and not reached(since):
            time.sleep(0.1)
        time.sleep(wait)
        if run.poll() is None:
            os.killpg(run.pid, ending)                         # all programs in a terminal get its Ctrl-C, gz as well
        said = run.communicate(timeout=20)[1]
        check(f'a replay is broken off while {name}', run.returncode == 1 and said.startswith('Stopped') and 'Traceback' not in said,
              f'exit {run.returncode} {said.strip()[-200:]}')

    def down(since):                                           # the hand goes 144 mm down
        return place(start, 'hand')[2] - min((place(message, 'hand')[2] for message in messages(since)), default=math.inf) > 140

    called.unlink()
    broken_off('gz puts the part back', signal.SIGINT, lambda since: called.exists(), **late)
    check('and gz has put it back all the same', abs(heights()[-1] - lying) < 1, f'at {heights()[-1]:.1f} mm')
    # The terminal is closed. On its way back the hand closes, and may knock the part over.
    broken_off('the open hand is around the part', signal.SIGHUP, down)
    pick('third pick, after that and with a slow gz', '--speed', '1', **late)
    broken_off('the hand holds the part', signal.SIGTERM, down, wait=1)      # as start.sh does when Gazebo has ended
    # On a slow computer, the part could be back before the arm has left its place.
    slowed = service('set_physics', 'Physics', 'max_step_size: 0.001, real_time_factor: 0.2')
    pick('fourth pick, in a slow Gazebo', '--speed', '1')
    check('Gazebo was slow, and is as fast as before again', slowed and service('set_physics', 'Physics', 'max_step_size: 0.001, real_time_factor: 1'), '')

    since = now()
    first = begin()
    time.sleep(2)
    second = replay()
    first.wait(60)
    check('a second replay at the same time says that the first is still running, and does not disturb it',
          first.returncode == 0 and second.returncode == 1 and 'still running' in second.stderr and heights()[-1] > lying + 60,
          f'exit {first.returncode} and {second.returncode}, at the end {heights()[-1]:.1f} mm {second.stderr.strip()[-200:]}')

    slow.write_text('#!/bin/sh\n')                             # what gz says if Gazebo refuses: nothing
    since = now()
    run = replay(**late)
    time.sleep(0.5)
    after = list(messages(since))
    away = math.dist(place(after[-1], 'hand'), place(start, 'hand'))
    down = place(after[0], 'hand')[2] - min(place(message, 'hand')[2] for message in after)
    check('the part cannot be put back: the replay says so, and the arm stays at its start',
          run.returncode == 1 and 'did not put the part back' in run.stderr and away < 2 and down < 1,
          f'{away:.2f} mm from there, {down:.2f} mm down on the way {run.stderr.strip()[-200:]}')

    slow.write_text(waits)
    called.unlink(missing_ok=True)

    def ended(_):                                              # the window is closed, and start.sh ends the replay
        if called.exists():
            running[0].terminate()
        return called.exists()

    broken_off('Gazebo should put the part back, but has ended', signal.SIGTERM, ended, **late)


if __name__ == '__main__':
    main()
    print('ALL PASSED' if not failed else f'{failed} FAILED')
    sys.exit(bool(failed))
