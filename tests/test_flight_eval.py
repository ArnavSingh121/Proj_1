# Flights are scored against the ground truth (tools/flight_eval.py, tools/evaluate_flight.py), and the
# sim test flies the same route every time (sim/flight_route.py).
import json
import math

import numpy as np
import pytest

import evaluate_flight
import flight_eval
import flight_route
import map_tools


def truth_of(points, dt=0.1):
    """Ground truth sampled every dt along `points` [(x, y, z, yaw)], as flight_eval expects it."""
    a = np.array(points, float)
    return np.arange(len(a)) * dt, a[:, :3], a[:, 3]


def square(n=200, side=4.0):
    """A closed square flown at 1.5 m, facing the way it flies."""
    pts = []
    for i in range(n):
        s = 4 * side * i / n
        leg, d = int(s // side), s % side
        x, y = [(d, 0), (side, d), (side - d, side), (0, side - d)][leg]
        pts.append((x, y, 1.5, leg * math.pi / 2))
    return pts


def moved(points, yaw, dx, dy, dz=0.0):
    """`points` in another frame: turned by `yaw` about z, then shifted."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * x - s * y + dx, s * x + c * y + dy, z + dz, w + yaw) for x, y, z, w in points]


def estimate_of(points, dt=0.1):
    return [(i * dt, *p) for i, p in enumerate(points)]


def test_a_perfect_estimate_in_another_frame_has_no_error():
    """Odometry starts at its own origin: the frame difference alone is not an error."""
    pts = square()
    r = flight_eval.trajectory_error(truth_of(pts), estimate_of(moved(pts, 2.0, -3.0, 7.0, 0.4)))
    assert r['ate_rmse_m'] == pytest.approx(0, abs=1e-6)
    assert r['yaw_rmse_deg'] == pytest.approx(0, abs=1e-4)
    assert r['end_drift_m'] == pytest.approx(0, abs=1e-6)
    assert r['path_m'] == pytest.approx(16 * 199 / 200, rel=1e-6)
    assert r['samples'] == 200


def test_a_constant_offset_vanishes_but_a_growing_drift_does_not():
    pts = square()
    drifting = [(x + 0.002 * i, y, z, w) for i, (x, y, z, w) in enumerate(pts)]  # 0.4 m by the end
    r = flight_eval.trajectory_error(truth_of(pts), estimate_of(drifting))
    assert 0.05 < r['ate_rmse_m'] < r['ate_max_m'] < 0.4
    assert r['end_drift_m'] == pytest.approx(0.398, abs=1e-3)
    assert r['drift_percent'] == pytest.approx(100 * 0.398 / r['path_m'], abs=0.01)


def test_noise_shows_up_as_its_rms():
    rng = np.random.default_rng(1)
    pts = square(2000)
    noisy = [(x + rng.normal(0, .05), y + rng.normal(0, .05), z + rng.normal(0, .05), w) for x, y, z, w in pts]
    r = flight_eval.trajectory_error(truth_of(pts), estimate_of(noisy))
    assert r['ate_rmse_m'] == pytest.approx(.05 * math.sqrt(3), rel=0.1)


def test_a_drone_that_never_took_off_scores_its_jitter_not_a_turn():
    """With no path to fit, a best-fit rotation would fit the noise; the start pose aligns instead."""
    rng = np.random.default_rng(2)
    still = [(rng.normal(0, .003), rng.normal(0, .003), 0.0, 0.1) for _ in range(300)]
    est = moved([(x + .001, y - .002, z, w) for x, y, z, w in still], 1.2, 4.0, -2.0)
    r = flight_eval.trajectory_error(truth_of(still), estimate_of(est))
    assert r['path_m'] > 0 and r['drift_percent'] is None
    assert r['yaw_rmse_deg'] == pytest.approx(0, abs=1e-6)
    assert r['ate_max_m'] < 0.01


def test_estimates_are_compared_with_the_truth_at_their_own_time():
    """Odometry at 15 Hz, truth at 10 Hz: the truth is interpolated, heading through +-180 deg included."""
    pts = [(0.1 * i, 0, 1, math.remainder(3.0 + 0.01 * i, 2 * math.pi)) for i in range(100)]
    truth = truth_of(pts)
    est = [(t, 0.1 * t / 0.1, 0, 1, math.remainder(3.0 + 0.01 * t / 0.1, 2 * math.pi))
           for t in np.arange(0, 9.85, 1 / 15)]
    r = flight_eval.trajectory_error(truth, est)
    assert r['ate_max_m'] < 1e-6 and r['yaw_rmse_deg'] < 1e-4


def test_no_truth_is_made_up_outside_the_recording_or_across_a_gap():
    times, xyz, yaw = np.array([0., .1, .2, 5., 5.1]), np.zeros((5, 3)), np.zeros(5)
    assert flight_eval.interpolate(times, xyz, yaw, 0.05) is not None
    assert flight_eval.interpolate(times, xyz, yaw, 0.0) is not None
    assert flight_eval.interpolate(times, xyz, yaw, -1) is None
    assert flight_eval.interpolate(times, xyz, yaw, 2.0) is None  # inside the 4.8 s gap
    assert flight_eval.interpolate(times, xyz, yaw, 9.0) is None
    assert flight_eval.trajectory_error((times, xyz, yaw), [(3.0, 0, 0, 0, 0)]) is None


@pytest.mark.parametrize('quaternion, cov, ok', [
    ((0, 0, 0, 1), 0.01, True),
    ((0, 0, .7071068, .7071068), 0.01, True),
    ((0, 0, 0, 0), 9999, False),  # RTAB-Map's null pose while lost
    ((0, 0, 0, 1), 9999, False),
    ((0, 0, 0, 0), 0.01, False),
])
def test_lost_odometry_is_recognized(quaternion, cov, ok):
    assert flight_eval.odometry_valid(quaternion, cov) == ok


def test_tracking_counts_losses_and_the_longest_stretch_without_a_pose():
    stamps = [0, .1, .2, .3, .4, .5, .6, .7, .8, 2.0]
    valid = [True, True, False, False, True, True, False, True, True, True]
    t = flight_eval.tracking(stamps, valid)
    assert t == {'messages': 10, 'tracked_percent': 70.0, 'lost_count': 2, 'longest_gap_s': 1.2}
    assert flight_eval.tracking([], [])['tracked_percent'] == 0.0
    assert flight_eval.tracking([0, 1], [False, False])['lost_count'] == 1


def test_map_summary_reads_the_saved_map(tmp_path):
    # 20 x 10 cells of 0.5 m around the start: 10 x 5 m, half free, a quarter occupied, a quarter unknown.
    data = [0] * 100 + [100] * 50 + [-1] * 50
    map_tools.save(str(tmp_path / 'map'), 20, 10, data, 0.5, (-5.0, -2.5, 0.0))
    s = flight_eval.map_summary(str(tmp_path))
    assert s['known_m2'] == 37.5 and s['free_m2'] == 25.0 and s['occupied_m2'] == 12.5
    x0, x1, y0, y1 = map_tools.WAREHOUSE
    assert s['area_seen_percent'] == pytest.approx(100 * 37.5 / ((x1 - x0) * (y1 - y0)), abs=0.1)
    assert 'area_seen_percent' not in flight_eval.map_summary(str(tmp_path), bounds=None)
    assert flight_eval.map_summary(str(tmp_path / 'none')) is None


def good_result():
    return {'odometry': {'ate_rmse_m': 0.1}, 'map_path': {'ate_rmse_m': 0.05},
            'tracking': {'tracked_percent': 100.0}, 'map': {'known_m2': 80.0}}


def test_check_passes_a_good_flight_and_names_each_missed_limit():
    assert flight_eval.check(good_result()) == []
    bad = good_result()
    bad['odometry']['ate_rmse_m'] = 2.0
    bad['tracking']['tracked_percent'] = 50.0
    bad['map'] = None
    failures = flight_eval.check(bad)
    assert len(failures) == 3
    assert any('odometry error 2.0 m' in f for f in failures)
    assert any('tracked 50.0%' in f for f in failures)
    assert 'no saved map' in failures
    assert flight_eval.check({}) and len(flight_eval.check({})) == 4


def test_table_has_a_row_per_flight_and_tolerates_missing_parts():
    rows = flight_eval.table([dict(good_result(), flight='a', result='pass'), {'flight': 'b', 'map': None}])
    lines = rows.splitlines()
    assert len(lines) == 3 and lines[0].split()[0] == 'flight'
    assert lines[1].split()[0] == 'a' and lines[1].split()[-1] == 'pass'
    assert lines[2].split()[0] == 'b' and set(lines[2].split()[1:]) == {'-'}


# ---- evaluate_flight.py on a fake recording ----

def fake_flight(tmp_path, drift=0.0):
    folder = tmp_path / '2026-12-10_12-00-00'
    (folder / 'bag').mkdir(parents=True)
    (folder / 'bag' / 'metadata.yaml').write_text('storage_identifier: sqlite3\n')
    map_tools.save(str(folder / 'map'), 200, 200, [0] * 40000, 0.05, (-5.0, -5.0, 0.0))  # 100 m2 free
    pts = square()
    truth = [(0.1 * i, *p) for i, p in enumerate(pts)]
    odom = [(0.1 * i, x + drift * i, y, z, w) for i, (x, y, z, w) in enumerate(moved(pts, 1.0, 2.0, 3.0))]
    stamps = [t for t, *_ in odom]
    # RTAB-Map's keyframes, as save_map_db.py exports them: TUM format with an id column.
    with open(folder / 'poses.txt', 'w') as f:
        f.write('#timestamp x y z qx qy qz qw id\n')
        for i, (t, x, y, z, w) in enumerate(odom[::10]):
            f.write(f'{t:.6f} {x:.6f} {y:.6f} {z:.6f} 0 0 {math.sin(w / 2):.6f} {math.cos(w / 2):.6f} {i + 1}\n')

    def reader(bag):
        assert bag == str(folder / 'bag')
        return truth, odom, stamps, [True] * len(odom), evaluate_flight.ODOM
    return folder, reader


def test_evaluate_writes_its_verdict_and_the_trajectory_next_to_the_flight(tmp_path):
    folder, reader = fake_flight(tmp_path)
    r = evaluate_flight.evaluate(str(folder), flight_eval.LIMITS, bag_reader=reader)
    assert r['result'] == 'pass' and r['failures'] == []
    assert r['odometry']['ate_rmse_m'] < 1e-3 and r['map_path']['samples'] == 20
    assert r['map']['known_m2'] == 100.0
    saved = json.loads((folder / 'evaluation.json').read_text())
    assert saved['result'] == 'pass' and saved['limits'] == flight_eval.LIMITS
    assert 'per_sample' not in saved['odometry']
    csv_lines = (folder / 'trajectory.csv').read_text().splitlines()
    assert csv_lines[0].startswith('time,true_x') and len(csv_lines) == 201


def test_map_poses_are_read_from_poses_txt_with_their_own_times(tmp_path):
    (tmp_path / 'poses.txt').write_text('#timestamp x y z qx qy qz qw id\n'
                                        '2.5 1 2 3 0 0 0.7071068 0.7071068 7\n'
                                        '1.0 0 0 1.5 0 0 0 1 1\n')
    rows = flight_eval.read_poses(str(tmp_path))
    assert [r[0] for r in rows] == [1.0, 2.5]  # in time order
    assert rows[1][1:4] == (1.0, 2.0, 3.0) and rows[1][4] == pytest.approx(math.pi / 2)
    assert flight_eval.read_poses(str(tmp_path / 'none')) is None


def test_evaluate_fails_a_drifting_flight(tmp_path):
    folder, reader = fake_flight(tmp_path, drift=0.03)  # 6 m by the end
    r = evaluate_flight.evaluate(str(folder), flight_eval.LIMITS, bag_reader=reader)
    assert r['result'] == 'FAIL' and any('odometry error' in f for f in r['failures'])


def test_a_drone_flight_without_ground_truth_is_not_judged(tmp_path):
    folder, _ = fake_flight(tmp_path)
    r = evaluate_flight.evaluate(str(folder), flight_eval.LIMITS,
                                 bag_reader=lambda bag: ([], [], [0, 1], [True, False], evaluate_flight.ODOM))
    assert r['ground_truth'] is False and 'result' not in r
    assert r['tracking']['tracked_percent'] == 50.0
    assert 'area_seen_percent' not in r['map']  # not the sim warehouse


def test_evaluate_explains_an_unfinished_recording(tmp_path):
    (tmp_path / 'cut' / 'bag').mkdir(parents=True)
    assert 'no closed recording' in evaluate_flight.evaluate(str(tmp_path / 'cut'), flight_eval.LIMITS)['error']


def test_flights_are_found_by_folder_name_latest_or_all(tmp_path):
    for name in ('2026-12-10_10-00-00', '2026-12-10_09-00-00'):
        (tmp_path / name / 'bag').mkdir(parents=True)
    (tmp_path / 'latest').symlink_to('2026-12-10_10-00-00')
    root = str(tmp_path)
    assert evaluate_flight.flight_folders(['all'], root) == [
        str(tmp_path / '2026-12-10_09-00-00'), str(tmp_path / '2026-12-10_10-00-00')]
    assert evaluate_flight.flight_folders(['latest'], root) == [str((tmp_path / '2026-12-10_10-00-00').resolve())]
    with pytest.raises(SystemExit, match='no flight'):
        evaluate_flight.flight_folders(['nope'], root)


# ---- The sim test's route ----

MOVES = flight_route.segments()


def test_route_starts_and_ends_at_the_start_point_facing_east():
    assert flight_route.setpoint(MOVES, 0) == (0.0, 0.0, flight_route.ALTITUDE, 0.0)
    x, y, z, yaw = flight_route.setpoint(MOVES, flight_route.duration(MOVES) + 5)
    assert (x, y, z) == (0.0, 0.0, flight_route.ALTITUDE)
    assert math.remainder(yaw, 2 * math.pi) == pytest.approx(0, abs=1e-9)


def test_route_moves_or_turns_never_both_and_never_faster_than_allowed():
    for seconds, start, end in MOVES:
        moved_m = math.dist(start[:3], end[:3])
        turned = abs(end[3] - start[3])
        assert not (moved_m and turned)
        assert moved_m / seconds <= flight_route.SPEED + 1e-9
        assert turned / seconds <= flight_route.YAW_RATE + 1e-9


def test_route_faces_the_way_it_flies():
    for seconds, start, end in MOVES:
        if start[:2] != end[:2]:
            heading = math.atan2(end[1] - start[1], end[0] - start[0])
            assert math.remainder(start[3] - heading, 2 * math.pi) == pytest.approx(0, abs=1e-9)


def test_route_setpoints_are_continuous():
    """No jumps for PX4 to chase: consecutive setpoints at 20 Hz are a few cm apart."""
    last = flight_route.setpoint(MOVES, 0)
    for i in range(1, int(flight_route.duration(MOVES) * 20) + 40):
        now = flight_route.setpoint(MOVES, i / 20)
        assert math.dist(last[:3], now[:3]) < 0.03 and abs(now[3] - last[3]) < 0.02
        last = now


def test_route_stays_in_the_open_floor_of_the_warehouse():
    """Shelves start 1 m east of the start and a pole stands at (-1, -2.5): the route keeps clear of both."""
    xs = [p[0] for _, s, e in MOVES for p in (s, e)]
    ys = [p[1] for _, s, e in MOVES for p in (s, e)]
    assert max(xs) <= 0.0 and min(xs) >= -7.0 and max(ys) <= 0.0 and min(ys) >= -6.0
    for seconds, start, end in MOVES:  # distance from the pole to each leg
        a, b, p = np.array(start[:2]), np.array(end[:2]), np.array([-1.0, -2.5])
        t = 0 if (a == b).all() else np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        assert np.linalg.norm(a + t * (b - a) - p) >= 0.9
    assert flight_route.length(MOVES) == pytest.approx(22.0)


def write_bag(path, messages):
    """A sqlite3 bag of `messages` [(topic, type, seconds, serialized bytes)], as the recorder writes it."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    for topic, kind in sorted({(m[0], m[1]) for m in messages}):
        writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type=kind, serialization_format='cdr'))
    for topic, _, seconds, data in messages:
        writer.write(topic, data, int(seconds * 1e9))
    del writer  # closes the bag and writes metadata.yaml


def zed_status(odometry_status):
    """A serialized zed_msgs/PosTrackStatus: CDR header, odometry_status, spatial_memory_status (OFF)."""
    return b'\x00\x01\x00\x00' + bytes([odometry_status, 3])


def test_zed_status_bytes_are_read_as_zed_msgs_serializes_them():
    msgs = pytest.importorskip('zed_msgs.msg')
    from rclpy.serialization import serialize_message
    for status in (0, 1, 2):
        data = serialize_message(msgs.PosTrackStatus(odometry_status=status, spatial_memory_status=3))
        assert evaluate_flight.zed_tracking_ok(data) is (status == 0)
        assert data[:6] == zed_status(status)


def test_a_flight_on_the_zed_odometry_is_tracked_by_its_status(tmp_path):
    """use_zed_odometry:=true: no /rtabmap/odom, and the ZED's odometry freezes rather than saying it is lost."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    messages = []
    for i in range(10):
        odom = Odometry()
        odom.header.stamp.sec, odom.pose.pose.position.x, odom.pose.pose.orientation.w = 100 + i, 0.5 * i, 1.0
        messages.append((evaluate_flight.ZED_ODOM, 'nav_msgs/msg/Odometry', 100 + i, serialize_message(odom)))
        lost = i in (4, 5)
        messages.append((evaluate_flight.ZED_STATUS, 'zed_msgs/msg/PosTrackStatus', 100 + i, zed_status(2 if lost else 0)))
    write_bag(tmp_path / 'bag', messages)
    truth, odom, stamps, valid, topic = evaluate_flight.read_bag(str(tmp_path / 'bag'))
    assert truth == [] and topic == evaluate_flight.ZED_STATUS
    assert [round(r[1], 1) for r in odom] == [0.5 * i for i in range(10)]
    assert valid == [i not in (4, 5) for i in range(10)]
    r = evaluate_flight.evaluate(str(tmp_path), flight_eval.LIMITS)
    assert r['tracking']['source'] == evaluate_flight.ZED_STATUS
    assert r['tracking']['tracked_percent'] == 80.0


def test_without_a_status_the_zed_odometry_is_not_scored_for_tracking(tmp_path):
    """Recorded before pose/status was: the frozen poses do not tell when the ZED lost track."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    write_bag(tmp_path / 'bag', [(evaluate_flight.ZED_ODOM, 'nav_msgs/msg/Odometry', 1, serialize_message(odom))])
    assert evaluate_flight.read_bag(str(tmp_path / 'bag'))[4] is None
    assert 'tracking' not in evaluate_flight.evaluate(str(tmp_path), flight_eval.LIMITS)
