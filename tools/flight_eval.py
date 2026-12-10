# How well a flight was localized and mapped, without ROS: used by evaluate_flight.py (and the tests).
# The estimate (RTAB-Map's odometry or its map path) is compared with the simulator's ground truth at the
# same instants. Both start in their own frame (odometry at the takeoff point, Gazebo at the world origin),
# so the estimate is first moved onto the truth by the rigid motion that fits best (Horn/Umeyama, no scale),
# as in the usual absolute trajectory error (ATE). Drift is measured the other way: aligned at the start only,
# the error at the end of the flight, as a share of the distance flown.
import math
import os

import numpy as np

import map_tools

# RTAB-Map's odometry publishes a null pose with this covariance when it has lost track.
LOST_COVARIANCE = 9999.0
# Ground truth further apart than this (s) is a gap: no truth is interpolated across it.
MAX_TRUTH_GAP = 0.5
# Odometry messages further apart than this (s) count as a stretch without odometry.
MAX_ODOM_GAP = 1.0


def odometry_valid(quaternion, covariance_xx):
    """False for the null pose RTAB-Map's odometry publishes while lost (or anything not a rotation)."""
    norm = math.sqrt(sum(q * q for q in quaternion))
    return abs(norm - 1.0) < 0.01 and covariance_xx < LOST_COVARIANCE


def interpolate(times, xyz, yaw, t):
    """Truth (x, y, z, yaw) at time t, linear between the two samples around it; None outside or in a gap."""
    i = int(np.searchsorted(times, t))
    if i == 0 or i == len(times):
        if i < len(times) and times[i] == t:
            return (*xyz[i], yaw[i])
        return None
    t0, t1 = times[i - 1], times[i]
    if t1 - t0 > MAX_TRUTH_GAP:
        return None
    a = (t - t0) / (t1 - t0)
    p = xyz[i - 1] + a * (xyz[i] - xyz[i - 1])
    dyaw = math.remainder(yaw[i] - yaw[i - 1], 2 * math.pi)
    return (*p, yaw[i - 1] + a * dyaw)


def match(truth, estimate):
    """Pairs each estimate sample with the truth at its time. truth: (times, xyz Nx3, yaw); estimate:
    list of (t, x, y, z, yaw). Returns (times, est_xyz, est_yaw, truth_xyz, truth_yaw) arrays."""
    times, xyz, yaw = truth
    rows = []
    for t, x, y, z, w in estimate:
        g = interpolate(times, xyz, yaw, t)
        if g is not None:
            rows.append((t, x, y, z, w, *g))
    if not rows:
        return None
    a = np.array(rows)
    return a[:, 0], a[:, 1:4], a[:, 4], a[:, 5:8], a[:, 8]


def best_fit(est, truth):
    """Rotation R and translation t that move `est` (Nx3) closest to `truth` (least squares, no scale)."""
    mu_e, mu_t = est.mean(axis=0), truth.mean(axis=0)
    cov = (truth - mu_t).T @ (est - mu_e) / len(est)
    u, _, vt = np.linalg.svd(cov)
    s = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s[2, 2] = -1  # a rotation, never a reflection
    r = u @ s @ vt
    return r, mu_t - r @ mu_e


def start_fit(est, est_yaw, truth, truth_yaw):
    """Rotation about z and translation that put the first estimate on the first truth (heading included)."""
    dyaw = truth_yaw[0] - est_yaw[0]
    c, s = math.cos(dyaw), math.sin(dyaw)
    r = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return r, truth[0] - r @ est[0]


MIN_REACH_M = 1.0  # flights that never got this far from their start (e.g. never took off) have no shape
                   # to fit the alignment to, and their path length is mostly jitter


def path_length(xyz):
    return float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()) if len(xyz) > 1 else 0.0


def trajectory_error(truth, estimate):
    """Errors of an estimated trajectory against the truth, in meters and degrees. None if nothing matches."""
    m = match(truth, estimate)
    if m is None or len(m[0]) < 3:
        return None
    times, est, est_yaw, gt, gt_yaw = m
    flown = path_length(gt)
    went_somewhere = float(np.linalg.norm(gt - gt[0], axis=1).max()) >= MIN_REACH_M
    r0, t0 = start_fit(est, est_yaw, gt, gt_yaw)
    r, t = best_fit(est, gt) if went_somewhere else (r0, t0)
    aligned = est @ r.T + t
    err = np.linalg.norm(aligned - gt, axis=1)
    yaw_offset = math.atan2(r[1, 0], r[0, 0])
    yaw_err = np.array([math.remainder(e + yaw_offset - g, 2 * math.pi) for e, g in zip(est_yaw, gt_yaw)])
    end_drift = float(np.linalg.norm(r0 @ est[-1] + t0 - gt[-1]))
    return {
        'samples': len(times),
        'seconds': round(float(times[-1] - times[0]), 1),
        'path_m': round(flown, 2),
        'ate_rmse_m': round(float(np.sqrt((err ** 2).mean())), 3),
        'ate_mean_m': round(float(err.mean()), 3),
        'ate_max_m': round(float(err.max()), 3),
        'yaw_rmse_deg': round(math.degrees(float(np.sqrt((yaw_err ** 2).mean()))), 2),
        'end_drift_m': round(end_drift, 3),
        'drift_percent': round(100 * end_drift / flown, 2) if went_somewhere else None,
        'per_sample': [(float(a), *map(float, g), *map(float, e), float(d))
                       for a, g, e, d in zip(times, gt, aligned, err)],
    }


def tracking(stamps, valid):
    """How much of the flight the odometry tracked: the share of its messages with a pose, the number of
    times it lost track, and the longest stretch without a pose (lost, or no message at all)."""
    if not stamps:
        return {'messages': 0, 'tracked_percent': 0.0, 'lost_count': 0, 'longest_gap_s': None}
    lost = sum(1 for a, b in zip([True] + valid, valid) if a and not b)
    longest, last_good = 0.0, stamps[0]
    for t, ok in zip(stamps, valid):
        if ok:
            longest = max(longest, t - last_good)
            last_good = t
    longest = max(longest, stamps[-1] - last_good)
    return {'messages': len(stamps), 'tracked_percent': round(100 * sum(valid) / len(valid), 1),
            'lost_count': lost, 'longest_gap_s': round(longest, 2)}


def read_poses(folder):
    """RTAB-Map's optimized poses from the flight's poses.txt (saved from its database at landing, TUM format:
    timestamp x y z qx qy qz qw [id]), as (t, x, y, z, yaw) rows; None if there is no such file."""
    path = os.path.join(folder, 'poses.txt')
    if not os.path.exists(path):
        return None
    rows = []
    with open(path) as f:
        for line in f:
            v = line.split()
            if len(v) >= 8 and not line.startswith('#'):
                t, x, y, z, qx, qy, qz, qw = map(float, v[:8])
                rows.append((t, x, y, z, map_tools.yaw_from_quaternion(qx, qy, qz, qw)))
    return sorted(rows)


def map_summary(folder, bounds=map_tools.WAREHOUSE):
    """Size of the flight's saved 2D map (map.yaml), and how much of `bounds` it has seen; None if no map."""
    path = os.path.join(folder, 'map.yaml')
    if not os.path.exists(path):
        return None
    width, height, data, resolution, origin = map_tools.load(path)
    known, occupied, free = map_tools.grid_stats(data)
    summary = {'known_m2': round(known * resolution ** 2, 1), 'occupied_m2': round(occupied * resolution ** 2, 1),
               'free_m2': round(free * resolution ** 2, 1)}
    if bounds is not None:
        _, seen, area = map_tools.block_coverage(data, width, resolution, origin[:2], bounds)
        summary['area_seen_percent'] = round(100 * seen / area, 1)
    return summary


# What `evaluate_flight.py --check` (and `make sim-test`) require of a simulated flight, unless overridden.
# Set from 6 sim-test flights of the same route (2026-12-10): odometry 0.39-0.93 m (mean 0.66), map
# 0.12-0.25 m (mean 0.19), tracked 99.1-99.3%, ~156 m2. Visual odometry varies a lot from run to run,
# so its limit catches a clear regression only; the map, which is what we deliver, is held tighter.
LIMITS = {
    'max_odom_ate_m': 1.2,       # visual odometry, best-fit ATE RMSE
    'max_map_ate_m': 0.35,       # RTAB-Map's optimized poses (poses.txt)
    'min_tracked_percent': 95.0,  # visual odometry messages with a pose
    'min_known_m2': 40.0,        # 2D map
}


def check(result, limits=LIMITS):
    """The limits a flight's evaluation misses, as sentences; empty when it passes."""
    failures = []
    odom, path, track, grid = result.get('odometry'), result.get('map_path'), result.get('tracking'), result.get('map')
    if odom is None:
        failures.append('no odometry to compare with the ground truth')
    elif odom['ate_rmse_m'] > limits['max_odom_ate_m']:
        failures.append(f"odometry error {odom['ate_rmse_m']} m > {limits['max_odom_ate_m']} m")
    if path is None:
        failures.append('no map path to compare with the ground truth')
    elif path['ate_rmse_m'] > limits['max_map_ate_m']:
        failures.append(f"map pose error {path['ate_rmse_m']} m > {limits['max_map_ate_m']} m")
    if track is None or track['tracked_percent'] < limits['min_tracked_percent']:
        failures.append(f"odometry tracked {track['tracked_percent'] if track else 0}% of the time "
                        f"< {limits['min_tracked_percent']}%")
    if grid is None:
        failures.append('no saved map')
    elif grid['known_m2'] < limits['min_known_m2']:
        failures.append(f"map {grid['known_m2']} m2 < {limits['min_known_m2']} m2")
    return failures


COLUMNS = [  # (heading, getter) of the comparison table
    ('flight', lambda r: r['flight']),
    ('time s', lambda r: r.get('odometry', {}).get('seconds')),
    ('path m', lambda r: r.get('odometry', {}).get('path_m')),
    ('odom ATE m', lambda r: r.get('odometry', {}).get('ate_rmse_m')),
    ('max m', lambda r: r.get('odometry', {}).get('ate_max_m')),
    ('yaw deg', lambda r: r.get('odometry', {}).get('yaw_rmse_deg')),
    ('drift %', lambda r: r.get('odometry', {}).get('drift_percent')),
    ('tracked %', lambda r: r.get('tracking', {}).get('tracked_percent')),
    ('lost', lambda r: r.get('tracking', {}).get('lost_count')),
    ('map ATE m', lambda r: r.get('map_path', {}).get('ate_rmse_m')),
    ('map poses', lambda r: r.get('map_path', {}).get('samples')),
    ('map m2', lambda r: r.get('map', {}).get('known_m2')),
    ('result', lambda r: r.get('result', '')),
]


def table(results):
    """A plain-text table with one row per evaluated flight, to compare repeated runs."""
    def cell(v):
        return '-' if v is None else str(v)
    rows = [[h for h, _ in COLUMNS]] + [[cell(get({k: v for k, v in r.items() if v is not None}))
                                         for _, get in COLUMNS] for r in results]
    widths = [max(len(row[i]) for row in rows) for i in range(len(COLUMNS))]
    return '\n'.join('  '.join(c.ljust(w) if i == 0 else c.rjust(w) for i, (c, w) in enumerate(zip(row, widths)))
                     for row in rows)
