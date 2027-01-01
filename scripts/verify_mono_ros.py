#!/usr/bin/env python3
"""Run the installed ROS 1 or ROS 2 driver against a loopback-only Agent."""
import argparse
import collections
import os
import pathlib
import signal
import subprocess
import tempfile
import time

from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import CompressedImage, Image
from prism_ros_msgs.msg import CameraFrameMetadata
from prism_ros_msgs.srv import GetExposure, SetCameraExposure, SetExposureLimits, ControlStreams
from verify_rklocal_ros2 import MockAgent

ROS1 = os.environ['ROS_VERSION'] == '1'
if ROS1:
    import rospy
else:
    import rclpy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('binary')
    parser.add_argument('fixtures', type=pathlib.Path)
    parser.add_argument('profile', choices=('mono', 'color'))
    args = parser.parse_args()
    mono = args.profile == 'mono'
    minimum = 30 if mono else 50
    images = [(args.fixtures / f'{i}.jpg').read_bytes() for i in range(4)]
    if ROS1:
        rospy.init_node('prism_camera_check', anonymous=True)
    else:
        rclpy.init()
        node = rclpy.create_node('prism_camera_check')
    token = 'test-only'
    mock = MockAgent('', network_token=token, model=5 if mono else 1, images=images)
    params = dict(transport='network', network_host='127.0.0.1',
                  network_port=mock.listener.getsockname()[1], device_serial='MOCK',
                  network_token_env='PRISM_TEST_TOKEN', camera_fps=10,
                  navigation_enabled='false', gnss_raw_enabled='false',
                  camera_enabled='false', board_imu_enabled='false')
    command = [args.binary] + ([] if ROS1 else ['--ros-args'])
    for key, value in params.items():
        command.extend([f'_{key}:={value}'] if ROS1 else ['-p', f'{key}:={value}'])
    messages = collections.defaultdict(dict)
    subscriptions = []
    idle = False

    def diagnostics(msg):
        nonlocal idle
        idle = any(item.hardware_id == 'MOCK' and item.message.split(';', 1)[0] == 'idle'
                   for item in msg.status)

    # Endpoint discovery alone can precede the SDK handshake and control queue.
    diagnostic_sub = (rospy.Subscriber('/diagnostics', DiagnosticArray, diagnostics, queue_size=4)
                      if ROS1 else node.create_subscription(
                          DiagnosticArray, '/diagnostics', diagnostics, 4))

    def subscribe(key, topic, msg_type):
        def callback(msg):
            s = msg.header.stamp
            stamp = s.to_nsec() if ROS1 else s.sec * 10**9 + s.nanosec
            messages[stamp][key] = msg
        name = '/prism/' + topic
        sub = (rospy.Subscriber(name, msg_type, callback, queue_size=8) if ROS1
               else node.create_subscription(msg_type, name, callback, 8))
        subscriptions.append(sub)

    def ready():
        return all(s.get_num_connections() if ROS1 else node.count_publishers(s.topic_name)
                   for s in subscriptions)

    def wait(predicate):
        deadline = time.monotonic() + 25
        while not predicate():
            if mock.error:
                raise mock.error
            assert process.poll() is None, 'driver exited'
            assert time.monotonic() < deadline, (mock.commands, list(messages)[-3:])
            if ROS1:
                time.sleep(.02)
            else:
                rclpy.spin_once(node, timeout_sec=.05)

    def call(kind, name, **values):
        topic = '/prism/' + name
        if ROS1:
            rospy.wait_for_service(topic, timeout=10)
            return rospy.ServiceProxy(topic, kind)(**values)
        client = node.create_client(kind, topic)
        try:
            assert client.wait_for_service(timeout_sec=10), topic
            future = client.call_async(kind.Request(**values))
            wait(future.done)
            return future.result()
        finally:
            node.destroy_client(client)

    subscribe('metadata', 'camera/metadata', CameraFrameMetadata)
    for i in range(4):
        subscribe(f'jpeg{i}', f'camera{i}/image/compressed', CompressedImage)
        if mono:
            subscribe(f'mono{i}', f'camera{i}/image_mono', Image)
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, PRISM_TEST_TOKEN=token))
        try:
            wait(lambda: idle and ready())
            if not mono:
                names = (rospy.get_published_topics() if ROS1 else node.get_topic_names_and_types())
                assert not any(n.startswith('/prism/camera') and n.endswith('/image_mono')
                               for n, _ in names)
            for us in (minimum, minimum - 1):
                before = (mock.commands[0x35], mock.commands[0x37])
                reply = call(SetExposureLimits, 'camera/set_exposure_limits',
                             min_exposure_time_us=us, max_exposure_time_us=30000,
                             min_gain_x1024=1024, max_gain_x1024=8192)
                assert reply.success == (us == minimum), reply.message
                for i in range(4):
                    reply = call(SetCameraExposure, 'camera/set_exposure',
                                 camera_index=i, automatic=False,
                                 exposure_time_us=us, gain_x1024=1024)
                    assert reply.success == (us == minimum), reply.message
                if us < minimum:
                    assert before == (mock.commands[0x35], mock.commands[0x37])
            reply = call(GetExposure, 'camera/get_exposure')
            assert reply.success and reply.min_exposure_time_us == minimum, reply.message
            assert list(reply.manual_exposure_time_us) == [minimum] * 4
            for cycle in range(2):
                first = mock.frame_id
                reply = call(ControlStreams, 'streams/control', command='start',
                             camera=True, board_imu=False, lidar=False)
                assert reply.success, reply.message

                def complete():
                    return [(stamp, group) for stamp, group in list(messages.items())
                            if len(group) == len(subscriptions) and
                            group['metadata'].host_frame_id > first]

                wait(lambda: len(complete()) >= 4)
                reply = call(ControlStreams, 'streams/control', command='stop',
                             camera=True, board_imu=False, lidar=False)
                assert reply.success, reply.message
                for stamp, group in complete():
                    meta = group['metadata']
                    assert stamp > 0 and meta.host_frame_id == meta.carrier_frame_id
                    assert list(meta.exposure_us) == [minimum] * 4
                    for i in range(4):
                        jpeg = group[f'jpeg{i}']
                        assert jpeg.format == 'jpeg' and bytes(jpeg.data) == images[i]
                        if mono:
                            raw = group[f'mono{i}']
                            assert raw.header.frame_id == jpeg.header.frame_id
                            assert (raw.encoding, raw.width, raw.height, raw.step) == (
                                'mono8', 1280, 1024, 1280)
                            assert bytes(raw.data) == bytes([40 * (i + 1)]) * (1280 * 1024)
            assert mock.acks and all(n == 1 for n in mock.acks.values())
            print('PASS', args.profile, minimum, 'us, four cameras, two cycles,',
                  len(mock.acks), 'unique ACKs')
        except BaseException:
            log.seek(0)
            print(log.read()[-3500:])
            raise
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            if not ROS1:
                node.destroy_node()
                rclpy.shutdown()
        assert mock.error is None, repr(mock.error)
        assert process.returncode in (0, -signal.SIGINT), process.returncode


if __name__ == '__main__':
    main()
