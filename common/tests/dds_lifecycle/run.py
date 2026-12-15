"""Real DDS loopback: normal reader exit, stalled peer, recorder, reconnect.

No SDK calls or hardware access. Requires built prism_ros_msgs and the emitter.
All subprocesses are created/owned here and bounded; outputs are never replaced.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def reader(root, name):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from prism_ros_msgs.msg import BatchIMUMessage
    rclpy.init()
    node = rclpy.create_node('ack_probe_' + name)
    sequences, invalid = [], []

    def receive(msg):
        seq = (msg.timestamp_ns[0] - 1000000000) // 20000000
        lengths = [len(getattr(msg, field)) for field in (
            'timestamp_ns', 'acceleration_x', 'acceleration_y', 'acceleration_z',
            'angular_velocity_x', 'angular_velocity_y', 'angular_velocity_z')]
        if lengths != [16] * 7 or list(msg.timestamp_ns) != [1000000000 + seq*20000000 + i*1250000 for i in range(16)]:
            invalid.append(seq)
        if list(msg.acceleration_x) != [seq] * 16:
            invalid.append(seq)
        sequences.append(seq)

    subscription = node.create_subscription(BatchIMUMessage, '/prism_ack_probe/imu0/batch', receive,
        QoSProfile(depth=8192, reliability=ReliabilityPolicy.RELIABLE))
    deadline = time.monotonic() + 85
    try:
        while time.monotonic() < deadline and not (root/(name + '.stop')).exists():
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
        (root/(name + '.json')).write_text(json.dumps(dict(sequences=sequences, invalid=invalid)))


def controller(args):
    root = Path(args.output).resolve()
    root.mkdir(exist_ok=False)
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert os.environ.get('ROS_DOMAIN_ID') == '217'
    children, handles, evidence = [], [], {}

    def launch(name, command):
        handle = (root/(name + '.log')).open('x')
        handles.append(handle)
        process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT)
        children.append(process)
        return process

    def new_reader(name):
        return launch(name, [sys.executable, __file__, '--reader', name, '--output', str(root)])

    def status():
        lines = (root/'publisher.log').read_text().splitlines()
        rows = [json.loads(line) for line in lines if line.startswith('{') and line.endswith('}')]
        return rows[-1] if rows else {}

    def until(label, predicate, seconds=12):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            value = status()
            if predicate(value):
                evidence[label] = value
                return value
            assert publisher.poll() is None, 'publisher exited: ' + str(publisher.returncode)
            time.sleep(.05)
        raise AssertionError(label + ' timed out: ' + str(status()))

    def stop_reader(name, process):
        (root/(name + '.stop')).touch()
        assert process.wait(timeout=8) == 0

    success = False
    try:
        recorder = new_reader('recorder')
        consumer = new_reader('consumer')
        publisher = launch('publisher', [str(Path(args.binary).resolve()), str(root)])
        until('two_readers', lambda s: s.get('subscribers') == 2)
        (root/'start').touch()
        baseline = until('healthy', lambda s: s.get('sent', 0) >= 80)
        assert baseline['timeouts'] == 0
        # Stop the entire test peer, including its DDS threads, to force missing
        # ACKs while the independent recorder remains live. This is NOT hardware.
        consumer.send_signal(signal.SIGSTOP)
        failed = until('peer_stalled', lambda s: s.get('unconfirmed') == 1)
        time.sleep(3)
        held = status()
        evidence['during_stall'] = held
        assert held['sent'] - failed['sent'] >= 65, held
        assert 1 <= held['timeouts'] - baseline['timeouts'] <= 6, held
        assert held['deferred'] > failed['deferred']
        consumer.send_signal(signal.SIGCONT)
        until('recovered', lambda s: s.get('unconfirmed') == 0 and s.get('confirmed', 0) > held['confirmed'])
        stop_reader('consumer', consumer)
        one = until('recorder_only', lambda s: s.get('subscribers') == 1 and s.get('unconfirmed') == 0)
        until('recording_continues', lambda s: s.get('sent', 0) >= one['sent']+60)
        stop_reader('recorder', recorder)
        zero = until('no_readers', lambda s: s.get('subscribers') == 0 and s.get('unconfirmed') == 0)
        until('inactive', lambda s: s.get('inactive', 0) >= zero['inactive']+20)
        reconnected = new_reader('reconnected')
        again = until('reconnected', lambda s: s.get('subscribers') == 1 and s.get('unconfirmed') == 0)
        until('reconnected_stream', lambda s: s.get('confirmed', 0) >= again['confirmed']+60)
        stop_reader('reconnected', reconnected)
        (root/'stop').touch()
        assert publisher.wait(timeout=8) == 0
        # Verify all samples received by the continuously running recorder,
        # including throughout the stalled/closed other subscriber, are ordered.
        for name in ('recorder', 'consumer', 'reconnected'):
            result = json.loads((root/(name+'.json')).read_text())
            seq = result['sequences']
            assert len(seq) >= 50 and not result['invalid'], (name, result)
            assert all(b == a+1 for a, b in zip(seq, seq[1:])), (name, seq)
            evidence[name+'_data'] = dict(count=len(seq), first=seq[0], last=seq[-1], gaps=0, invalid=0)
        success = True
    finally:
        for child in children:
            if child.poll() is None:
                child.send_signal(signal.SIGCONT)
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=5)
        for handle in handles:
            handle.close()
        evidence['passed'] = success
        (root/'result.json').write_text(json.dumps(evidence, indent=2))
        print(json.dumps(evidence, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--reader')
    parser.add_argument('--output', required=True)
    parser.add_argument('--binary')
    args = parser.parse_args()
    if args.reader:
        reader(Path(args.output), args.reader)
    else:
        controller(args)
