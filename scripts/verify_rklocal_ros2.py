#!/usr/bin/env python3
"""Run inside either RK-local Docker image; never opens a real device socket.

Exercises the published ARM64 SDK + ROS node over a temporary Unix socket:
camera identity/metadata, one IMU, GNSS/RTK polling, stream restart, exactly
one video ACK, and rejection of same-host clock synchronization.
Synthetic JPEG markers test transport, not image decoding or sensor accuracy.
"""
import collections
import os
import pathlib
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time

def put(data, offset, value, fmt="I"):
    struct.pack_into("<" + fmt, data, offset, value)


def status(size, version=1):
    data = bytearray(size)
    struct.pack_into("<HH", data, 0, version, size)
    return data


def sentence(body, extended=False):
    crc = 0
    for byte in body.encode("ascii"):
        crc ^= byte
        if extended:
            for _ in range(8):
                crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return (("#" if extended else "$") + body +
            (f"*{crc:08X}" if extended else f"*{crc:02X}")).encode("ascii")


def receive(conn, size):
    data = bytearray()
    while len(data) < size:
        part = conn.recv(size - len(data))
        if not part:
            raise EOFError()
        data.extend(part)
    return data


class MockAgent:
    def __init__(self, path, *, network_token=None, model=1, images=None):
        self.model = model
        self.images = images
        self.exposures = [1000 + i for i in range(4)]
        self.minimum = 30 if self.model == 5 else 50
        self.network_token = network_token
        self.listener = socket.socket(socket.AF_UNIX if network_token is None else socket.AF_INET, socket.SOCK_STREAM)
        self.listener.bind(path if network_token is None else ('127.0.0.1', 0))
        self.listener.listen(1)
        self.acks = collections.Counter()
        self.commands = collections.Counter()
        self.hello_profiles = []
        self.frame_id = 0
        self.error = None
        self.streaming = False
        self.empty_observations = False
        self.observation_sequence = 0
        self.speed_mode = 1
        self.bad_speed_readback = False
        self.drop_speed_reply = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def send(self, kind, sequence, payload):
        self.conn.sendall(struct.pack("<6sBBHII", b"DIBULI", 1, kind, 0,
                                      sequence, len(payload)) + payload)

    def dispatch(self, kind, seq, data):
        self.commands[kind] += 1
        if self.network_token is not None and kind in (0x3A, 0x44, 0x3D, 0x40):
            time.sleep(.04)  # bounded network RTT; reproduce control/read starvation
        if kind == 1:
            self.hello_profiles.append(data[4:20].rstrip(b'\0').decode('ascii'))
            body = bytearray(108)
            struct.pack_into("<HHI", body, 0, 1, 18, 8 * 1024 * 1024)  # wire header size, not runtime ABI
            body[8:19] = b"prism-agent"
            body[40:45] = b"1.4.2"
            body[92:97] = b"0.5.4"
            self.send(0x81, seq, body)
        elif kind == 4:
            body = status(256, 5)
            put(body, 4, 6)  # online, synchronized; no USB host connected
            body[9:16] = bytes([1, 4, 1, 1, 1, 0, 15])
            struct.pack_into("<HH", body, 20, 800, 30)
            body[32:36] = b"MOCK"
            body[255] = self.model
            self.send(0x85, seq, body)
        elif kind in (6, 7):
            self.streaming = kind == 6
            body = bytearray(20)
            struct.pack_into("<BBHIII", body, 0, int(self.streaming), 4, 10 if self.network_token else 30,
                             1280, 1024, 44)
            self.send(0x88, seq, body)
        elif kind in (8, 9):
            self.streaming = kind == 8
            body = bytearray(12)
            struct.pack_into("<BBHI", body, 0, int(self.streaming), 1, 800, 44)
            self.send(0x8A, seq, body)
        elif kind in (0x34, 0x35):
            if kind == 0x35:
                mask = struct.unpack_from("<I", data, 4)[0]
                for i in range(4):
                    if mask & (2 << i):
                        us = struct.unpack_from("<I", data, 12 + i * 4)[0]
                        assert us >= self.minimum
                        self.exposures[i] = us
            self.send(0xB3, seq, struct.pack("<HHIBBH8I", 3, 44, 63, 0, 100, 0,
                                            *self.exposures, *([1024] * 4)))
        elif kind in (0x36, 0x37):
            if kind == 0x37:
                self.minimum = struct.unpack_from("<I", data, 8)[0]
                assert self.minimum >= (30 if self.model == 5 else 50)
            self.send(0xB4, seq, struct.pack("<HH6I", 2, 28, 15, self.minimum,
                                            30000, 30000, 1024, 8192))
        elif kind == 0x3A:
            body = status(104, 5)
            put(body, 28, 20000)
            self.send(0xB6, seq, body)
        elif kind == 0x44:
            if data[4] == 1:  # raw GNSS uses the same command with a distinct request flag
                body = status(48, 2)
                put(body, 16, int(time.monotonic() * 1000), 'Q')
                put(body, 24, 1, 'Q')
                put(body, 32, 1, 'Q')
                self.send(0xBB, seq, body)
                return
            body = status(32)
            now_ms = int(time.monotonic() * 1000)
            put(body, 16, now_ms, "Q")
            put(body, 24, 2 if self.empty_observations else 1, "Q")
            if not self.empty_observations:
                fixtures = [
                    sentence("GNGGA,120000.1,3100.0000,N,12100.0000,E,5,12,0.8,20,M,10,M,,"),
                    sentence("GNGST,120000.1,0.03,0.04,0.02,0,0.03,0.02,0.05"),
                    sentence("ADRNAVA,COM1,GPS,FINE,2437,388818100,0,0,18,0;SOL_COMPUTED,NARROW_INT,31,121,20,10,WGS84,0.03,0.02,0.05,0,0,0,20,18,0,0,0,0,0,0,0,0,0,0,0,0,0,0", True),
                ]
                for value in fixtures:
                    self.observation_sequence += 1
                    body.extend(struct.pack("<QQH6x", self.observation_sequence, now_ms, len(value)))
                    body.extend(value)
                put(body, 8, self.observation_sequence, "Q")
            self.send(0xBB, seq, body)
        elif kind == 0x3D:
            body = status(56)
            put(body, 4, 3)
            put(body, 8, 0xFFFFFFFF)
            put(body, 12, 0xFFFFFFFF)
            self.send(0xB8, seq, body)
        elif kind == 0x40:
            body = status(100)
            put(body, 4, 7)
            body[32] = 4
            self.send(0xB9, seq, body)
        elif kind in (0x4C, 0x4D):
            assert len(data)==12 and data[4]==2
            assert 1 <= struct.unpack_from("<I", data, 8)[0] <= 10000
            assert data[5] in ((0,) if kind==0x4C else (1,2))
            if kind==0x4D:
                self.speed_mode=data[5]
            if self.drop_speed_reply:
                return
            body=status(16)
            body[4]=2
            body[5]=0 if self.bad_speed_readback else self.speed_mode
            put(body,8,35)
            self.send(0xC2,seq,body)
        elif kind == 0x0A:
            self.acks[struct.unpack_from("<I", data, 4)[0]] += 1
        elif kind != 0x0C:
            raise AssertionError(f"unexpected command {kind:#x}")

    def samples(self):
        self.frame_id += 1
        timestamp = 1788541200000000 + self.frame_id * 100000
        samples = 80 if self.network_token is not None else 1
        for i in range(samples):
            imu = bytearray(44)
            put(imu, 2, 128, "H")
            put(imu, 4, ((self.frame_id - 1) * samples + i + 1) & 0xffff)
            put(imu, 8, timestamp + i * 1250, "Q")
            put(imu, 24, 1000)
            self.send(0x89, 900, imu)
        meta = bytearray(84)
        meta[0:2] = bytes([1, 4])
        put(meta, 4, self.frame_id)
        put(meta, 8, self.frame_id)
        put(meta, 24, timestamp * 1000, "Q")
        for camera in range(4):
            put(meta, 32 + 4 * camera, self.exposures[camera])
        self.send(0x8C, 901, meta)
        for camera in range(4):
            jpeg = self.images[camera] if self.images else bytes([255, camera, 217])
            chunk = bytearray(36 + len(jpeg))
            struct.pack_into("<BBHIIIIIIQ", chunk, 0, camera, 2, 3, 1280,
                             1024, self.frame_id, len(jpeg), 0, len(jpeg), timestamp)
            chunk[36:] = jpeg
            self.send(0x8B, 902 + camera, chunk)

    def run(self):
        try:
            import select
            self.conn, _ = self.listener.accept()
            with self.conn:
                if self.network_token is not None:
                    self.conn.settimeout(5)
                    auth = bytearray()
                    while len(auth) < 4096 and not auth.endswith(b'\n'):
                        auth.extend(receive(self.conn, 1))
                    valid = auth == ('PRISM-NET/4 ' + self.network_token + '\n').encode()
                    auth[:] = b'\0' * len(auth)
                    # The deployed gateway rejects with a three-byte line.
                    self.conn.sendall(b'OK 10\n' if valid else b'NO\n')
                    if not valid:
                        return
                    self.conn.settimeout(None)
                next_sample = time.monotonic()
                while True:
                    readable, _, _ = select.select([self.conn], [], [], 0.01)
                    if readable:
                        header = receive(self.conn, 18)
                        magic, version, kind, _, seq, size = struct.unpack("<6sBBHII", header)
                        assert magic == b"DIBULI" and version == 1 and size < 1048576
                        self.dispatch(kind, seq, receive(self.conn, size))
                    if self.streaming and time.monotonic() >= next_sample:
                        self.samples()
                        next_sample = time.monotonic() + 0.1
        except (EOFError, BrokenPipeError, ConnectionResetError):
            pass
        except BaseException as error:
            self.error = error
        finally:
            self.listener.close()


def main():
    import argparse
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from prism_ros_msgs.msg import BatchIMUMessage
    from prism_ros_msgs.msg import CameraFrameMetadata, GnssTimingStatus, TimeSyncRtkStatus
    from prism_ros_msgs.srv import (
        ControlStreams, SyncSystemTime, ControlRtk, SetCorsConfiguration,
        SetTimeSyncPort, GetReceiverPosition, GetLidarSpeed, SetLidarSpeed,
    )

    parser = argparse.ArgumentParser()
    parser.add_argument('--mono', action='store_true')
    args = parser.parse_args()
    exposures = [30, 31, 32, 33] if args.mono else [1000, 1001, 1002, 1003]
    rclpy.init(args=[])
    node = rclpy.create_node("prism_rklocal_mock_test")
    counts = collections.Counter()
    subscriptions = []

    def camera_received(camera, message):
        assert bytes(message.data) == bytes([255, camera, 217]), "camera identity swapped"
        counts[f"camera{camera}"] += 1

    def metadata_received(message):
        assert list(message.exposure_us) == exposures
        assert message.host_frame_id == message.carrier_frame_id
        counts["metadata"] += 1

    subscriptions.append(node.create_subscription(
        CameraFrameMetadata, "/prism/camera/metadata", metadata_received,
        qos_profile_sensor_data))
    for camera in range(4):
        subscriptions.append(node.create_subscription(
            CompressedImage, f"/prism/camera{camera}/image/compressed",
            lambda msg, camera=camera: camera_received(camera, msg), 10))
    for kind, topic, name, qos in (
        (BatchIMUMessage, "/prism/imu0/batch", "imu0", qos_profile_sensor_data),
        (GnssTimingStatus, "/prism/gnss/timing", "gnss", 10),
        (TimeSyncRtkStatus, "/prism/rtk/status", "rtk", 10),
    ):
        subscriptions.append(node.create_subscription(
            kind, topic, lambda msg, key=name: counts.update([key]), qos))

    def spin_until(check, timeout=45):
        deadline = time.monotonic() + timeout
        while not check() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert check(), f"timeout; counts={dict(counts)}"

    def call(kind, name, request):
        client = node.create_client(kind, name)
        assert client.wait_for_service(timeout_sec=20), name
        future = client.call_async(request)
        spin_until(future.done)
        result = future.result()
        node.destroy_client(client)
        return result

    with tempfile.TemporaryDirectory(prefix="prism-ros-mock-") as directory:
        path = str(pathlib.Path(directory) / "stream.sock")
        mock = MockAgent(path, model=5 if args.mono else 1)
        mock.exposures = list(exposures)
        command = ["/opt/prism-ros2/lib/prism_ros_driver/prism_ros_driver_node",
                   "--ros-args", "-p", f"rklocal_socket:={path}",
                   "-p", "lidar_model:=mid360s"]
        # A file avoids blocking the driver on a full subprocess pipe.
        with tempfile.TemporaryFile(mode="w+") as output:
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT)
            try:
                keys = [f"camera{i}" for i in range(4)] + ["imu0", "metadata", "gnss", "rtk"]
                spin_until(lambda: all(counts[key] >= 3 for key in keys))
                request = SyncSystemTime.Request()
                request.confirm = True
                result = call(SyncSystemTime, "/prism/system/sync_time", request)
                assert not result.success and "RK-local" in result.message, result.message
                assert mock.commands[0x0D] == 0 and mock.commands[0x0E] == 0
                # Active capture must not be silently stopped to change speed.
                speed=SetLidarSpeed.Request()
                speed.confirm, speed.mode, speed.timeout_ms=True, 2, 5000
                result=call(SetLidarSpeed,"/prism/lidar/set_speed",speed)
                assert not result.success and "stop all capture" in result.message
                query=GetLidarSpeed.Request()
                query.timeout_ms=3000
                result=call(GetLidarSpeed,"/prism/lidar/get_speed",query)
                assert not result.success and "stop all capture" in result.message
                assert mock.commands[0x4C]==0 and mock.commands[0x4D]==0
                # Unconfirmed mutating requests must not reach the SDK/Agent.
                for service, name in (
                    (ControlRtk, "/prism/rtk/control"),
                    (SetCorsConfiguration, "/prism/rtk/set_cors"),
                    (SetTimeSyncPort, "/prism/system/set_timesync_port"),
                    (SetLidarSpeed, "/prism/lidar/set_speed"),
                ):
                    result = call(service, name, service.Request())
                    assert not result.success, name
                for rtk in (False, True):
                    request = GetReceiverPosition.Request()
                    request.rtk = rtk
                    result = call(GetReceiverPosition, "/prism/rtk/get_receiver_position", request)
                    assert result.success, result.message
                    assert result.status.valid and result.status.quality == (4 if rtk else 5)
                    assert result.status.covariance_valid
                    if rtk:
                        assert not result.status.timestamp_valid, "GPST must not become UTC without offset"
                mock.empty_observations = True
                for rtk in (False, True):
                    request = GetReceiverPosition.Request()
                    request.rtk = rtk
                    result = call(GetReceiverPosition, "/prism/rtk/get_receiver_position", request)
                    assert result.success, result.message
                    assert not result.status.valid, "empty receiver data must not invent a fix"
                for action in ("stop", "start", "restart", "stop"):
                    request = ControlStreams.Request()
                    request.command, request.camera, request.board_imu = action, True, True
                    result = call(ControlStreams, "/prism/streams/control", request)
                    assert result.success, result.message
                    if action != "stop":
                        previous = counts["camera0"]
                        spin_until(lambda: counts["camera0"] >= previous + 3)
                result=call(GetLidarSpeed,"/prism/lidar/get_speed",query)
                assert result.success and result.mode==1 and result.model==2 and result.device_type==35
                for value in (0,10001):
                    query.timeout_ms=value
                    result=call(GetLidarSpeed,"/prism/lidar/get_speed",query)
                    assert not result.success and "timeout_ms" in result.message
                query.timeout_ms=3000
                speed.confirm=False
                result=call(SetLidarSpeed,"/prism/lidar/set_speed",speed)
                assert not result.success and "confirm" in result.message
                speed.confirm=True
                for value in (0,3,255):
                    speed.mode=value
                    assert not call(SetLidarSpeed,"/prism/lidar/set_speed",speed).success
                assert mock.commands[0x4D]==0
                for value in (2,1):
                    speed.mode=value
                    result=call(SetLidarSpeed,"/prism/lidar/set_speed",speed)
                    assert result.success and result.mode==value
                    result=call(GetLidarSpeed,"/prism/lidar/get_speed",query)
                    assert result.success and result.mode==value
                # A device response is not success unless it validates.
                before=mock.commands[0x4D]
                mock.bad_speed_readback=True
                speed.mode=2
                result=call(SetLidarSpeed,"/prism/lidar/set_speed",speed)
                assert not result.success and result.mode==0
                assert mock.commands[0x4D]==before+1, "must not retry an ambiguous write"
                mock.bad_speed_readback=False
                result=call(GetLidarSpeed,"/prism/lidar/get_speed",query)
                assert result.success and result.mode==2
                # A write may take effect even when its response is lost.
                before=mock.commands[0x4D]
                mock.drop_speed_reply=True
                speed.mode, speed.timeout_ms=1, 100
                result=call(SetLidarSpeed,"/prism/lidar/set_speed",speed)
                assert not result.success and result.mode==0
                assert mock.commands[0x4D]==before+1
                mock.drop_speed_reply=False
                result=call(GetLidarSpeed,"/prism/lidar/get_speed",query)
                assert result.success and result.mode==1
                assert mock.acks and all(count == 1 for count in mock.acks.values()), mock.acks
                assert mock.error is None, mock.error
                print("PASS RK-local ROS2 mock:", "mono" if args.mono else "color", dict(counts),
                      "video ACKs:", len(mock.acks), "no duplicate ACK or host time-set")
            finally:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                mock.thread.join(timeout=3)
                print("Mock commands:", dict(mock.commands), "mock error:", repr(mock.error))
                output.seek(0)
                print(output.read()[-6000:])
                node.destroy_node()
                rclpy.shutdown()


if __name__ == "__main__":
    main()
