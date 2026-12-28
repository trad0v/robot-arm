"""Play the simulated C controller reference on Gazebo command topics only."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xml.etree.ElementTree as ET

import pick_trace

HERE = Path(__file__).resolve().parent
JOINTS = ('yaw', 'shoulder', 'elbow', 'wrist', 'left', 'right')
HOME = (0.3, 1.4, -1.7, -1.27)
STOPPED = 'Stopped. The arm stays at its last target.'


def samples(path):
    for row in pick_trace.read(path.read_text()):
        # Positive openings are per finger. All six Gazebo coordinates are relative to home.
        angles = tuple(q - q0 for q, q0 in zip(row[7:11], HOME))
        # The trace has the measured opening. That only touches an object, so each finger goes 1 mm further to squeeze it.
        jaw = (row[5] - 2.0 * row[11] - 10.0) / 2000
        if not -0.005 <= jaw <= 0.037 or any(abs(q) > 1.2 for q in angles):
            raise ValueError('Sample outside bench envelope')
        yield row[0] / 1000.0, (*angles, jaw, jaw)


def put_back(stopped):
    """Make the part anew, in its place in arm.sdf. After a pick the hand still holds it, and the next replay would begin by dropping it.
    A part that is only moved keeps its speed: if it was falling, it would go through the table."""
    world = ET.parse(HERE / 'arm.sdf')
    part = ET.tostring(world.find(".//model[@name='test_piece']"), encoding='unicode')
    try:
        for action, kind, request in (('remove', 'Entity', 'name: "test_piece", type: MODEL'),     # refused if it is gone already
                                      ('create', 'EntityFactory', 'sdf: ' + json.dumps(f'<sdf version="{world.getroot().get("version")}">{part}</sdf>'))):
            # Without /blocking, Gazebo says yes before it has done anything. In a session of its own, gz does not get Ctrl-C.
            answer = subprocess.run(['gz', 'service', '-s', f'/world/bench/{action}/blocking', '--timeout', '5000',
                                     '--reqtype', 'gz.msgs.' + kind, '--reptype', 'gz.msgs.Boolean', '--req', request],
                                    capture_output=True, text=True, timeout=30, start_new_session=True).stdout.strip()
            if stopped and not answer:                         # Gazebo has ended, too: it will not answer the next call either
                break
    except (OSError, subprocess.TimeoutExpired) as error:
        answer = str(error)
    if answer != 'data: true':
        raise SystemExit(STOPPED if stopped else f'Gazebo did not put the part back ({answer or "refused"}), so the pick does not begin. '
                         'Is another Gazebo still running? This needs version 8.10 or newer.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, default=HERE / 'pick.txt')
    parser.add_argument('--speed', type=float, default=0.25)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--autoplay', action='store_true', help='Allow startup time and wait 3 seconds before motion')
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 1:
        parser.error('Choose a speed between 0.05 and 1')
    try:
        trace = list(samples(args.trace))
    except (OSError, ValueError) as error:
        parser.error(f'{args.trace}: {error}')
    print(f'{len(trace)} samples, {trace[-1][0]:.2f} simulated seconds', flush=True)
    if args.check:
        return
    # Two replays at once would pull the arm to and fro. This name is free again as soon as the program ends, however it ends.
    only_one = socket.socket(socket.AF_UNIX)
    try:
        only_one.bind('\0arm_bench_replay_' + os.environ.get('ROS_DOMAIN_ID', '0'))
    except OSError:
        raise SystemExit('Another replay is still running.')
    # Ctrl-C, start.sh and a closed terminal only leave a note for spin(). Otherwise Python or ROS breaks off in the middle of a call:
    # with a traceback, or in such a way that the next replay may not hear the bridge.
    stopped = []
    for ending in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        if (ending, signal.getsignal(ending)) != (signal.SIGHUP, signal.SIG_IGN):      # nohup ignores SIGHUP, and start.sh SIGINT
            signal.signal(ending, lambda *_: stopped.append(True))
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Float64
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('arm_bench_replay')
    try:
        commands = [node.create_publisher(Float64, '/arm/gz/cmd/' + name, 1) for name in JOINTS]
        clock = {}                                             # the simulated time in the first message, and now
        joints = {}

        def tick(msg):
            clock['now'] = msg.clock.sec + msg.clock.nanosec * 1e-9
            clock.setdefault('first', clock['now'])

        def send(positions):
            for pub, pos in zip(commands, positions):
                pub.publish(Float64(data=pos))

        def spin():
            rclpy.spin_once(node, timeout_sec=0.1)
            if stopped:
                raise SystemExit(STOPPED)

        def wait_for(ready, seconds, otherwise):
            deadline = time.monotonic() + seconds
            while not ready():
                if time.monotonic() > deadline:
                    raise SystemExit(otherwise)
                spin()

        node.create_subscription(Clock, '/clock', tick, qos_profile_sensor_data)
        node.create_subscription(JointState, '/arm/gz/joint_states',
                                 lambda msg: joints.update(zip(msg.name, msg.position)), qos_profile_sensor_data)
        no_bench = 'No active bench. Start Gazebo and its bridge, and press Play. If they run already, try again.'
        # The clock has to move, too: a paused Gazebo would pull the part out of the hand, and then nothing would happen.
        wait_for(lambda: clock and clock['now'] != clock['first'] and set(JOINTS) <= set(joints)
                 and all(pub.get_subscription_count() for pub in commands), 120 if args.autoplay else 20, no_bench)
        # First the arm goes to its start, with the part if it holds one. After an interrupted replay, the hand may stand where the part belongs.
        send(trace[0][1])
        wait_for(lambda: all(abs(joints[name] - to) < 0.02 for name, to in zip(JOINTS[:4], trace[0][1])), 20,
                 'The arm does not get to its start. Is something else moving it? If not, restart Gazebo.')
        put_back(stopped)
        if args.autoplay:
            print('Bench connected. Starting the simulated pick in 3 seconds.', flush=True)
            ready = time.monotonic() + 3
            while time.monotonic() < ready:
                spin()
        clock.clear()                                          # it is older than the call that put the part back
        wait_for(lambda: clock, 20, no_bench)
        start = prev = clock['now']
        last_update = time.monotonic()
        for when, positions in trace:
            while (clock['now'] - start) * args.speed < when:
                spin()
                if clock['now'] < prev:
                    raise SystemExit('Simulation reset. Restart the replay.')
                if clock['now'] > prev:
                    prev, last_update = clock['now'], time.monotonic()
                if time.monotonic() - last_update > 30:
                    raise SystemExit('Gazebo clock stopped.')
            send(positions)
        time.sleep(0.2)
        print('Trace sent. Check contact and lift in Gazebo.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
