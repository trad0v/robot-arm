"""Play the simulated C controller reference on Gazebo command topics only."""
import argparse
import math
from pathlib import Path
import time

JOINTS = ('yaw', 'shoulder', 'elbow', 'wrist', 'left', 'right')
HOME = (0.3, 1.4, -1.7, -1.27)


def samples(path):
    last = -1
    for line in path.read_text().splitlines():
        row = list(map(float, line.split()))
        if len(row) != 12 or not all(map(math.isfinite, row)) or row[0] <= last:
            raise ValueError('Expected ordered 12-column C controller samples')
        last = row[0]
        # Positive openings are per finger. All six Gazebo coordinates are relative to home.
        angles = tuple(q - q0 for q, q0 in zip(row[7:11], HOME))
        # The trace has the measured opening. That only touches an object, so each finger goes 1 mm further to squeeze it.
        jaw = (row[5] - (2.0 if row[11] else 0.0) - 10.0) / 2000
        if not -0.005 <= jaw <= 0.037 or any(abs(q) > 1.2 for q in angles):
            raise ValueError('Sample outside bench envelope')
        yield row[0] / 1000.0, (*angles, jaw, jaw)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, default=Path(__file__).with_name('pick.txt'))
    parser.add_argument('--speed', type=float, default=0.25)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--autoplay', action='store_true', help='Allow startup time and wait 3 seconds before motion')
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 1:
        parser.error('Choose a speed between 0.05 and 1')
    trace = list(samples(args.trace))
    if not trace:
        parser.error('Empty trace')
    print(f'{len(trace)} samples, {trace[-1][0]:.2f} simulated seconds', flush=True)
    if args.check:
        return
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    rclpy.init(args=[])
    node = rclpy.create_node('arm_bench_replay')
    try:
        commands = [node.create_publisher(Float64, '/arm/gz/cmd/' + name, 1) for name in JOINTS]
        clock = [None]
        joints = set()

        def tick(msg):
            clock[0] = msg.clock.sec + msg.clock.nanosec * 1e-9

        node.create_subscription(Clock, '/clock', tick, qos_profile_sensor_data)
        node.create_subscription(JointState, '/arm/gz/joint_states',
                                 lambda msg: joints.update(msg.name), qos_profile_sensor_data)
        deadline = time.monotonic() + (120 if args.autoplay else 20)
        while clock[0] is None or not set(JOINTS) <= joints or any(not p.get_subscription_count() for p in commands):
            if time.monotonic() > deadline:
                raise SystemExit('No active bench. Start Gazebo and its bridge, and press Play.')
            rclpy.spin_once(node, timeout_sec=0.1)
        if args.autoplay:
            print('Bench connected. Starting the simulated pick in 3 seconds.', flush=True)
            ready = time.monotonic() + 3
            while time.monotonic() < ready:
                rclpy.spin_once(node, timeout_sec=0.1)
        start = clock[0]
        prev = start
        last_update = time.monotonic()
        for when, positions in trace:
            while (clock[0] - start) * args.speed < when:
                rclpy.spin_once(node, timeout_sec=0.1)
                if clock[0] < prev:
                    raise SystemExit('Simulation reset. Restart the replay.')
                if clock[0] > prev:
                    prev, last_update = clock[0], time.monotonic()
                if time.monotonic() - last_update > 30:
                    raise SystemExit('Gazebo clock stopped.')
            for pub, pos in zip(commands, positions):
                pub.publish(Float64(data=pos))
        time.sleep(0.2)
        print('Trace sent. Check contact and lift in Gazebo.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
