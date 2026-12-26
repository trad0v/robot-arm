"""Godot wrist streams to ROS 2. Use --check without ROS for a wire test."""
import argparse
import math
import socket
import struct

HEADER = struct.Struct('<II14f')
RGB_BYTES = 160 * 120 * 3
GRID = struct.Struct('<256f')
FOCAL = 8.0 / math.tan(math.radians(34))
CAM_F = 80.0 / math.tan(math.radians(41))


def receive(client, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = client.recv(n - len(buf))
        if not chunk:
            raise EOFError
        buf.extend(chunk)
    return bytes(buf)


def read_frame(client):
    ms, mask, *poses = HEADER.unpack(receive(client, HEADER.size))
    if mask not in (1, 2, 3) or not all(map(math.isfinite, poses)):
        raise ValueError('Bad frame header')
    rgb = receive(client, RGB_BYTES) if mask & 1 else None
    ranges = GRID.unpack(receive(client, GRID.size)) if mask & 2 else None
    return ms, poses, rgb, ranges


def cloud_bytes(ranges):
    """Convert radial distances in mm to optical-frame XYZ in metres."""
    result = bytearray(256 * 12)
    for i, r in enumerate(ranges):
        x = (i % 16 - 7.5) / FOCAL
        y = (i // 16 - 7.5) / FOCAL
        z = r * 0.001 / math.sqrt(x*x + y*y + 1)
        struct.pack_into('<fff', result, i*12, z*x, z*y, z)
    return bytes(result)


def ros_sink():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as qos
    from std_msgs.msg import Header
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    rclpy.init(args=[])
    node = rclpy.create_node('godot_wrist', namespace='/arm/sim')
    camera = node.create_publisher(Image, 'camera/image_raw', qos)
    info = node.create_publisher(CameraInfo, 'camera/camera_info', qos)
    lidar = node.create_publisher(PointCloud2, 'lidar/points', qos)
    broadcaster = TransformBroadcaster(node)
    fields = [PointField(name=c, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, c in enumerate('xyz')]
    calibration = CameraInfo(width=160, height=120, distortion_model='plumb_bob', d=[0.0]*5,
        k=[CAM_F, 0., 79.5, 0., CAM_F, 59.5, 0., 0., 1.],
        r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
        p=[CAM_F, 0., 79.5, 0., 0., CAM_F, 59.5, 0., 0., 0., 1., 0.])

    def publish(ms, poses, rgb, ranges):
        stamp = node.get_clock().now().to_msg()
        for i, data in enumerate((rgb, ranges)):
            if data is None:
                continue
            child = ('sim_wrist_rgb_optical', 'sim_wrist_lidar_optical')[i]
            tf = TransformStamped()
            tf.header = Header(stamp=stamp, frame_id='arm_base')
            tf.child_frame_id = child
            pos, rot = tf.transform.translation, tf.transform.rotation
            values = poses[7*i:7*i+7]
            pos.x, pos.y, pos.z = (v/1000 for v in values[:3])
            rot.x, rot.y, rot.z, rot.w = values[3:]
            broadcaster.sendTransform(tf)
            head = Header(stamp=stamp, frame_id=child)
            if i == 0:
                calibration.header = head
                info.publish(calibration)
                camera.publish(Image(header=head, width=160, height=120, encoding='rgb8',
                                     is_bigendian=0, step=480, data=rgb))
            else:
                lidar.publish(PointCloud2(header=head, width=16, height=16, fields=fields,
                              is_bigendian=False, point_step=12, row_step=192,
                              data=cloud_bytes(ranges), is_dense=all(map(math.isfinite, ranges))))
        rclpy.spin_once(node, timeout_sec=0.0)

    def close():
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return publish, close, rclpy.ok


def check(ms, poses, rgb, ranges):
    for q in (poses[3:7], poses[10:14]):
        assert abs(math.hypot(*q) - 1) < 1e-5
    if ranges:
        points = struct.iter_unpack('<fff', cloud_bytes(ranges))
        for r, point in zip(ranges, points):
            assert math.isnan(r) or abs(1000*math.hypot(*point)-r) < 0.001
    print(f'{ms} ms   RGB {len(rgb or b"")} B   ToF {len(ranges or [])} rays', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='validate packets without ROS')
    parser.add_argument('--frames', type=int, default=0, help='exit after N frames')
    args = parser.parse_args()
    sink, close, running = (check, lambda: None, lambda: True) if args.check else ros_sink()
    count = 0
    try:
        with socket.create_server(('127.0.0.1', 9732)) as server:
            server.settimeout(0.5)
            print('Listening for Godot on localhost port 9732', flush=True)
            while running():
                try:
                    client, _ = server.accept()
                except socket.timeout:
                    continue
                with client:
                    client.settimeout(0.5)
                    while running():
                        try:
                            # A paused replay deliberately sends nothing.
                            if not client.recv(1, socket.MSG_PEEK):
                                break
                        except socket.timeout:
                            continue
                        except ConnectionError:
                            break
                        try:
                            frame = read_frame(client)
                        except (EOFError, ConnectionError, socket.timeout, ValueError):
                            break
                        sink(*frame)
                        count += 1
                        if count == args.frames:
                            return
    except KeyboardInterrupt:
        pass
    finally:
        close()


if __name__ == '__main__':
    main()
