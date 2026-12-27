"""Check the running bench without sending motion commands."""
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image, PointCloud2, JointState, CameraInfo
from rosgraph_msgs.msg import Clock

rclpy.init(args=[])
node = rclpy.create_node('wrist_check')
pending = set()


def watch(kind, topic, describe):
    pending.add(topic)

    def accept(msg):
        if topic in pending:
            print('Received', topic, describe(msg), flush=True)
            pending.remove(topic)

    node.create_subscription(kind, topic, accept, qos)


watch(Clock, '/clock', lambda m: str(m.clock.sec) + ' s')
watch(JointState, '/arm/gz/joint_states', lambda m: ', '.join(m.name))
watch(Image, '/arm/gz/camera/image_raw', lambda m: f'{m.width} × {m.height} {m.encoding}')
watch(CameraInfo, '/arm/gz/camera/camera_info', lambda m: f'fx = {m.k[0]:.2f}')
watch(PointCloud2, '/arm/gz/lidar/points', lambda m: f'{m.width*m.height} points')
try:
    deadline = time.monotonic() + 12
    while pending and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
finally:
    node.destroy_node()
    rclpy.shutdown()
if pending:
    sys.exit('No messages on ' + ', '.join(sorted(pending)) + '. Check Play, rendering and enabled bridges.')
