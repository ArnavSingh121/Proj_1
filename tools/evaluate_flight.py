#!/usr/bin/env python3
# Scores recorded flights: how far RTAB-Map's pose was from the simulator's ground truth, how much of the
# time its odometry tracked, and how much map it built. Reads each flight's bag (tools/flight_recorder.py)
# and writes, into the flight's folder:
#   evaluation.json   the numbers below, plus the limits it was checked against and the result
#   trajectory.csv    per odometry sample: time, true x y z, estimated x y z (aligned), error
# Several flights print one table to compare repeated runs. A drone flight has no ground truth: only its
# tracking and map are scored.
#   odometry   /rtabmap/odom against /uav/odom: ATE RMSE / mean / max (m), heading RMSE (deg), drift at the end
#   map path   RTAB-Map's optimized keyframe poses (poses.txt, from its database at landing) against /uav/odom.
#              Not /rtabmap/mapPath: all its poses carry the time of the message, not their own.
#   tracking   share of odometry messages with a pose, times it lost track, longest stretch without a pose.
#              A drone flight on the ZED's own odometry (use_zed_odometry:=true) has no /rtabmap/odom: its
#              tracking comes from the ZED's status topic, and its odometry from /zed/zed_node/odom.
#   map        known / occupied / free area of map.yaml, and the share of the warehouse seen
# Usage: tools/evaluate_flight.py [flight ...] [--check] [--max-odom-ate 1.2] [--max-map-ate 0.35]
#                                 [--min-tracked 95] [--min-known 40]           (make evaluate FLIGHT=...)
#        A flight is a folder, a folder name in $FLIGHT_RECORDINGS (default ~/flight_recordings), `latest`
#        (the default) or `all`. --check exits 1 if any flight misses a limit.
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import flight_eval  # noqa: E402
import map_tools  # noqa: E402

TRUTH = '/uav/odom'
ODOM = '/rtabmap/odom'
ZED_ODOM = '/zed/zed_node/odom'  # keeps publishing, frozen, while the ZED has lost track
ZED_STATUS = '/zed/zed_node/pose/status'  # zed_msgs/PosTrackStatus, no header


def zed_tracking_ok(data):
    """Whether a serialized PosTrackStatus says the ZED's odometry tracked (odometry_status OK = 0). Read from
    the bytes, so zed_msgs need not be installed: a 4-byte CDR header, then odometry_status (uint8)."""
    return data[4] == 0


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def pose_row(t, pose):
    q = pose.orientation
    return (t, pose.position.x, pose.position.y, pose.position.z,
            map_tools.yaw_from_quaternion(q.x, q.y, q.z, q.w))


def read_bag(bag_dir):
    """(truth, odometry, tracking stamps, valid flags, the topic tracking comes from or None) from a recorded
    flight's bag. The odometry is RTAB-Map's, or else the ZED's."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    with open(os.path.join(bag_dir, 'metadata.yaml')) as f:
        storage = 'mcap' if 'storage_identifier: mcap' in f.read() else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in (TRUTH, ODOM, ZED_ODOM, ZED_STATUS) if t in types]
    # Only these topics are read from storage: the camera images stay on disk.
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted if t != ZED_STATUS}
    truth, odom, stamps, valid = [], [], [], []
    zed_odom, zed_stamps, zed_valid = [], [], []
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic == ZED_STATUS:
            zed_stamps.append(t * 1e-9)  # no header: the time it was recorded
            zed_valid.append(zed_tracking_ok(data))
            continue
        msg = deserialize_message(data, classes[topic])
        if topic == TRUTH:
            truth.append(pose_row(stamp(msg.header), msg.pose.pose))
        elif topic == ZED_ODOM:
            zed_odom.append(pose_row(stamp(msg.header), msg.pose.pose))
        else:
            q = msg.pose.pose.orientation
            ok = flight_eval.odometry_valid((q.x, q.y, q.z, q.w), msg.pose.covariance[0])
            stamps.append(stamp(msg.header))
            valid.append(ok)
            if ok:
                odom.append(pose_row(stamp(msg.header), msg.pose.pose))
    truth.sort()
    if stamps or not zed_odom:
        return truth, odom, stamps, valid, ODOM if ODOM in types else None
    # Without a status (recorded before it was), the ZED's frozen poses do not tell when it lost track.
    return truth, sorted(zed_odom), zed_stamps, zed_valid, ZED_STATUS if zed_stamps else None


def evaluate(folder, limits, bag_reader=read_bag):
    """The evaluation of one flight folder, also written to its evaluation.json and trajectory.csv."""
    result = {'flight': os.path.basename(folder)}
    bag = os.path.join(folder, 'bag')
    if not os.path.exists(os.path.join(bag, 'metadata.yaml')):
        result['error'] = 'no closed recording (bag/metadata.yaml)'
        return result
    truth_rows, odom, stamps, valid, tracking_topic = bag_reader(bag)
    if tracking_topic:
        result['tracking'] = {**flight_eval.tracking(stamps, valid), 'source': tracking_topic}
    if truth_rows:
        a = np.array(truth_rows)
        truth = (a[:, 0], a[:, 1:4], a[:, 4])
        result['odometry'] = flight_eval.trajectory_error(truth, odom)
        result['map_path'] = flight_eval.trajectory_error(truth, flight_eval.read_poses(folder) or [])
    else:
        result['ground_truth'] = False  # a drone flight
    result['map'] = flight_eval.map_summary(folder, map_tools.WAREHOUSE if truth_rows else None)

    per_sample = (result.get('odometry') or {}).pop('per_sample', None)
    if result.get('map_path'):
        result['map_path'].pop('per_sample')
    if per_sample:
        with open(os.path.join(folder, 'trajectory.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time', 'true_x', 'true_y', 'true_z', 'est_x', 'est_y', 'est_z', 'error_m'])
            w.writerows([f'{v:.4f}' for v in row] for row in per_sample)
    if truth_rows:
        failures = flight_eval.check(result, limits)
        result['limits'] = limits
        result['failures'] = failures
        result['result'] = 'FAIL' if failures else 'pass'
    with open(os.path.join(folder, 'evaluation.json'), 'w') as f:
        json.dump(result, f, indent=2)
        f.write('\n')
    return result


def flight_folders(names, root):
    """Folder paths for the flights named on the command line (`all`: every flight in `root`, oldest first)."""
    folders = []
    for name in names:
        if name == 'all':
            folders += sorted(os.path.join(root, d) for d in os.listdir(root)
                              if d != 'latest' and os.path.isdir(os.path.join(root, d, 'bag')))
            continue
        path = name if os.path.isdir(name) else os.path.join(root, name)
        if not os.path.isdir(path):
            raise SystemExit(f'error: no flight {name!r} in {root}')
        folders.append(os.path.realpath(path))
    return folders


def main(argv=None):
    p = argparse.ArgumentParser(description='Score recorded flights against the ground truth.')
    p.add_argument('flights', nargs='*', default=['latest'])
    p.add_argument('--check', action='store_true', help='exit 1 if any flight misses a limit')
    L = flight_eval.LIMITS
    p.add_argument('--max-odom-ate', type=float, default=L['max_odom_ate_m'])
    p.add_argument('--max-map-ate', type=float, default=L['max_map_ate_m'])
    p.add_argument('--min-tracked', type=float, default=L['min_tracked_percent'])
    p.add_argument('--min-known', type=float, default=L['min_known_m2'])
    args = p.parse_args(argv)
    limits = {'max_odom_ate_m': args.max_odom_ate, 'max_map_ate_m': args.max_map_ate,
              'min_tracked_percent': args.min_tracked, 'min_known_m2': args.min_known}
    root = os.path.expanduser(os.environ.get('FLIGHT_RECORDINGS', '~/flight_recordings'))
    folders = flight_folders(args.flights, root)
    if not folders:
        raise SystemExit(f'error: no recorded flights in {root}')

    results = []
    for folder in folders:
        r = evaluate(folder, limits)
        results.append(r)
        verdict = r.get('error') or '; '.join(r.get('failures') or []) or r.get('result', 'no ground truth')
        print(f'{folder}: {verdict}')
    print()
    print(flight_eval.table(results))
    if len(results) > 1:
        ates = [r['odometry']['ate_rmse_m'] for r in results if r.get('odometry')]
        if len(ates) > 1:
            print(f'\nodometry ATE over {len(ates)} runs: mean {np.mean(ates):.3f} m, '
                  f'std {np.std(ates):.3f} m, worst {max(ates):.3f} m')
    failed = [r for r in results if r.get('error') or r.get('result') == 'FAIL']
    return 1 if args.check and failed else 0


if __name__ == '__main__':
    sys.exit(main())
