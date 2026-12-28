"""Two picks in a row in Gazebo, with the real contacts, but without a window and without the sensors.

Run `source env.bash` and then `python3 test_lift.py`. It takes about a minute and leaves a running bench alone.
"""
import json
import os
from pathlib import Path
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
                run_all(poses, log, Path(folder, 'broken.txt'))
            finally:
                for process in reversed(running):
                    os.killpg(process.pid, signal.SIGTERM)
                for process in running:
                    try:
                        process.wait(5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)


def run_all(poses, log, broken):
    def messages(since=0):
        """The poses of all links and of the part by their names, for every message since then."""
        for line in poses.read_text().splitlines()[since:]:
            try:
                yield {pose['name']: pose for pose in json.loads(line)['pose']}
            except ValueError:                                 # the last line may be half written
                pass

    def heights(since=0):
        return [1000 * message['test_piece']['position']['z'] for message in messages(since) if 'test_piece' in message]

    def service(name, kind, request):
        return subprocess.run(['gz', 'service', '-s', f'/world/bench/{name}/blocking', '--timeout', '5000', '--reqtype', 'gz.msgs.' + kind,
                               '--reptype', 'gz.msgs.Boolean', '--req', request], env=ENV, capture_output=True, text=True).stdout.strip() == 'data: true'

    def replay(*options):
        return subprocess.run([sys.executable, HERE / 'replay.py', *options], env=ENV, capture_output=True, text=True, timeout=300)

    end = time.monotonic() + 60
    while not heights():
        if time.monotonic() > end:
            sys.exit('Gazebo does not run:\n' + log.read_text()[-3000:])
        time.sleep(0.2)
    lying = heights()[-1]
    fallen = service('set_pose', 'Pose', 'name: "test_piece", position: {x: 0.3, y: -0.15, z: 0.02}, orientation: {x: 0.7071, w: 0.7071}')
    time.sleep(0.5)
    check('before the first pick, the part lies on its side in another place', fallen and heights()[-1] < lying - 1, f'{heights()[-1]:.1f} mm')
    for number in ('first', 'second'):
        since = len(poses.read_text().splitlines())
        run = replay()
        time.sleep(1)
        seen = heights(since)
        back = next((i for i, height in enumerate(seen) if height < lying + 1), 0)
        dropped = any(height < lying + 60 for height in seen[:back])     # it was on the way down for a while
        check(f'{number} pick: the part is back in its place at once, and the hand lifts it and holds it',
              run.returncode == 0 and min(seen) < lying + 1 and not dropped and seen[-1] > lying + 60,
              f'lowest {min(seen):.1f} mm, at the end {seen[-1]:.1f} mm{", dropped" if dropped else ""} {run.stderr[-300:]}')
        broken.write_text((HERE / 'pick.txt').read_text() + 'inf\n')
        since = len(poses.read_text().splitlines())
        codes = [replay(*options).returncode for options in (['--check'], ['--help'], ['--speed', '7'], ['--trace', str(broken)])]
        time.sleep(0.5)
        still = heights(since)
        check('a dry run, --help, a wrong speed and a damaged trace leave it in the hand', codes == [0, 0, 2, 2] and min(still) > lying + 60,
              f'exit {codes}, lowest {min(still):.1f} mm')
    removed = service('remove', 'Entity', 'name: "test_piece", type: MODEL')
    time.sleep(0.5)
    since = len(poses.read_text().splitlines())
    run = replay()
    time.sleep(0.5)
    after = list(messages(since))
    moved = max(abs(message[link]['orientation'].get(axis, 0) - after[0][link]['orientation'].get(axis, 0))
                for message in after for link in after[0] for axis in 'xyzw')
    check('the part cannot be put back: the replay says so, and the arm does not move',
          removed and run.returncode == 1 and 'did not put the part back' in run.stderr and moved < 0.001, f'{moved:.6f} {run.stderr.strip()[-200:]}')


if __name__ == '__main__':
    main()
    print('ALL PASSED' if not failed else f'{failed} FAILED')
    sys.exit(bool(failed))
