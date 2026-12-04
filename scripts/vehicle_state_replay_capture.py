#!/usr/bin/env python3
"""Export recorded ROS1/ROS2 vehicle states using externally verified step windows."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys


BACKENDS = {
    'ros1-eskf': ('ros1', 'autodrive_msgs/HUAT_InsP2', 'autodrive_msgs/HUAT_CarState'),
    'ros1-mapper': ('ros1', 'autodrive_msgs/HUAT_InsP2', 'autodrive_msgs/HUAT_CarState'),
    'ros2-ins': ('ros2', 'common_msgs/msg/HuatASENSING', 'common_msgs/msg/HuatCarstate'),
}


def sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def bag_hashes(path):
    paths = [path] if path.is_file() else sorted(p for p in path.rglob('*') if p.is_file())
    if not paths:
        raise ValueError('bag has no files')
    return {str(p.name if path.is_file() else p.relative_to(path)): sha256(p) for p in paths}


def finite(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('nonfinite or invalid state field')
    return float(value)


def normalize(state, backend, azimuth_deg, frame_id, input_msg):
    if state.header.frame_id != frame_id:
        raise ValueError('unexpected state frame')
    x, y, theta = (finite(getattr(state.car_state, k)) for k in ('x', 'y', 'theta'))
    if abs(theta) > math.pi + 1e-6:
        raise ValueError('unexpected source heading range')
    if backend == 'ros1-mapper' and finite(input_msg.Vd) != 0:
        # Mapper V is a 3-D norm; do not pretend it is horizontal on nonplanar input.
        raise ValueError('mapper V is not comparable to planar speed with nonzero Vd')
    speed = finite(state.v if backend == 'ros2-ins' else state.V)
    if speed < 0:
        raise ValueError('negative reported speed')
    rotation = math.radians(finite(azimuth_deg) - 90)
    c, s = math.cos(rotation), math.sin(rotation)
    return dict(east_m=finite(c * x + s * y), north_m=finite(-s * x + c * y),
                heading_rad=math.remainder(theta - rotation, math.tau), speed_mps=speed)


def read_bag(path, backend, input_topic, state_topic, storage):
    side, input_type, state_type = BACKENDS[backend]
    wanted = {input_topic: input_type, state_topic: state_type}
    if side == 'ros1':
        import rosbag
        with rosbag.Bag(str(path), 'r') as bag:
            for topic, msg, stamp in bag.read_messages(topics=list(wanted)):
                if msg._type != wanted[topic]:
                    raise ValueError('unexpected ROS1 message type: ' + msg._type)
                yield stamp.to_nsec(), topic, msg
    else:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                    rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        for topic, expected in wanted.items():
            if topic in types and types[topic] != expected:
                raise ValueError('unexpected ROS2 message type: ' + types[topic])
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(wanted)))
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            if topic in wanted:
                yield stamp, topic, deserialize_message(data, get_message(wanted[topic]))


def collect(records, windows, backend, azimuth, frame_id, input_topic, state_topic):
    if not isinstance(windows, list) or not windows:
        raise ValueError('missing step windows')
    previous_step, previous_end = -1, -1
    for w in windows:
        step, start, end = w['step'], w['start_ns'], w['end_ns']
        if (any(type(n) is not int for n in (step, start, end)) or step <= previous_step
                or start < 0 or start < previous_end or end <= start
                or type(w['capture_complete']) is not bool):
            raise ValueError('invalid or overlapping step windows')
        previous_step, previous_end = step, end
    rows, gaps = [], []
    iterator = iter(records)
    current = next(iterator, None)
    previous_stamp = -1
    for w in windows:
        inputs, states = [], []
        while current is not None and current[0] < w['end_ns']:
            stamp, topic, msg = current
            if stamp < previous_stamp:
                raise ValueError('bag timestamps are not monotonic')
            previous_stamp = stamp
            if stamp < w['start_ns']:
                raise ValueError('input or output outside declared windows')
            if topic == input_topic:
                inputs.append((stamp, msg))
            elif topic == state_topic:
                states.append((stamp, msg))
            current = next(iterator, None)
        step = w['step']
        if not w['capture_complete'] or len(inputs) != 1 or len(states) > 1:
            gaps.append(dict(step=step, reason='incomplete capture or ambiguous input/output count'))
            continue
        if states and states[0][0] < inputs[0][0]:
            gaps.append(dict(step=step, reason='output precedes recorded input'))
            continue
        state = None
        if states:
            try:
                state = normalize(states[0][1], backend, azimuth, frame_id, inputs[0][1])
            except (ValueError, AttributeError, OverflowError) as exc:
                gaps.append(dict(step=step, reason=str(exc)))
                continue
        rows.append(dict(step=step, state=state))
    if current is not None:
        raise ValueError('input or output after declared windows')
    return rows, gaps


def check_case_windows(case, windows):
    if case.get('schema') != 'fsac.vehicle_state_replay_case/v1' or case.get('frame') != 'enu':
        raise ValueError('invalid case schema or frame')
    if [row['step'] for row in case['expected']] != [row['step'] for row in windows]:
        raise ValueError('capture windows must cover exactly the frozen expected steps')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('bag', type=Path)
    parser.add_argument('windows', type=Path, help='verified capture-side step windows JSON')
    parser.add_argument('config', type=Path, help='frozen effective config snapshot')
    parser.add_argument('--storage', default='', help='ROS2 bag storage plugin (auto by default)')
    args = parser.parse_args()
    try:
        windows_hash = sha256(args.windows)
        config_hash = sha256(args.config)
        meta = json.loads(args.windows.read_text(encoding='utf-8'))
        case_hash = sha256(args.case)
        check_case_windows(json.loads(args.case.read_text(encoding='utf-8')), meta['windows'])
        if meta['case_sha256'] != case_hash:
            raise ValueError('window manifest does not match frozen case')
        backend = meta['backend']
        side = BACKENDS[backend][0]
        if meta['input_topic'] == meta['state_topic']:
            raise ValueError('input and state topics must differ')
        for key in ('input_topic', 'state_topic', 'frame_id', 'source_revision', 'command', 'environment', 'alignment_evidence'):
            if not isinstance(meta[key], str) or not meta[key].strip():
                raise ValueError('missing manifest field: ' + key)
        if len(meta['source_revision']) != 40 or any(c not in '0123456789abcdef' for c in meta['source_revision']):
            raise ValueError('invalid source_revision')
        azimuth = finite(meta['standard_azimuth_deg'])
        if abs(azimuth) > 360:
            raise ValueError('invalid initial azimuth')
        hashes = bag_hashes(args.bag)
        records = read_bag(args.bag, backend, meta['input_topic'], meta['state_topic'], args.storage)
        rows, gaps = collect(records, meta['windows'], backend, azimuth, meta['frame_id'],
                             meta['input_topic'], meta['state_topic'])
        if (bag_hashes(args.bag) != hashes or sha256(args.case) != case_hash
                or sha256(args.windows) != windows_hash or sha256(args.config) != config_hash):
            raise ValueError('capture evidence changed during export')
        trace = dict(schema='fsac.vehicle_state_replay_trace/v1', ros_version=side, frame='enu',
                     kind='adapter', case_sha256=case_hash, source_revision=meta['source_revision'],
                     config_sha256=config_hash, command=meta['command'], environment=meta['environment'],
                     backend=backend, windows_sha256=windows_hash, bag_files_sha256=hashes,
                     alignment_evidence=meta['alignment_evidence'], samples=rows, capture_gaps=gaps)
        print(json.dumps(trace, indent=2, allow_nan=False))
        return 3 if gaps else 0
    except (OSError, ValueError, KeyError, TypeError, AttributeError, ImportError, RuntimeError, OverflowError) as exc:
        print(f'vehicle_state_replay_capture: {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
