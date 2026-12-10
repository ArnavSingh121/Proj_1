# The fixed route `make sim-test` flies, as setpoints over time, without ROS (used by sim_test_flight.py and
# the tests). Every run flies exactly the same path at the same speeds, so runs can be compared.
#
# A 6 x 5 m rectangle in the open floor west and south of the start point of default_warehouse (shelves
# start 1 m east of it, so the route stays clear of them), 1.5 m up, facing the way it flies. It turns on the
# spot at each corner, slowly enough for visual odometry, and ends back at the start facing the shelves it
# saw at takeoff, so RTAB-Map can close the loop. The route starts in a hover at ALTITUDE: the climb before it
# is not timed (sim_test_flight.py waits until the drone is up), as our x500_depth hovers at ~85% thrust (the
# 3D lidar adds 0.83 kg) and its climb takes a varying time. Coordinates: MAVROS local ENU (x east, y north, z up),
# from the takeoff point; yaw 0 = east, which is how PX4 spawns the drone.
import math

ALTITUDE = 1.5
CORNERS = [(0.0, 0.0), (-6.0, 0.0), (-6.0, -5.0), (0.0, -5.0), (0.0, 0.0)]
SPEED = 0.4       # m/s along each leg
YAW_RATE = math.radians(15)  # rad/s when turning on the spot
HOVER = 3.0       # s still at the start and at the end
FINAL_YAW = 0.0   # end facing east, as at takeoff


def segments(corners=CORNERS, altitude=ALTITUDE, final_yaw=FINAL_YAW):
    """The route as a list of (seconds, start, end) moves; start/end are (x, y, z, yaw). Each move changes
    either the position (along a straight line) or the heading (on the spot), never both."""
    x, y = corners[0]
    pose = (x, y, altitude, 0.0)
    moves = []

    def go(target, seconds):
        nonlocal pose
        if seconds > 0:  # e.g. no turn needed
            moves.append((seconds, pose, target))
        pose = target

    go(pose, HOVER)
    for nx, ny in corners[1:]:
        heading = math.atan2(ny - pose[1], nx - pose[0])
        turn = math.remainder(heading - pose[3], 2 * math.pi)
        go((pose[0], pose[1], altitude, pose[3] + turn), abs(turn) / YAW_RATE)
        go((nx, ny, altitude, pose[3]), math.hypot(nx - pose[0], ny - pose[1]) / SPEED)
    turn = math.remainder(final_yaw - pose[3], 2 * math.pi)
    go((pose[0], pose[1], altitude, pose[3] + turn), abs(turn) / YAW_RATE)
    go(pose, HOVER)
    return moves


def duration(moves):
    return sum(s for s, _, _ in moves)


def setpoint(moves, t):
    """(x, y, z, yaw) to fly to at `t` seconds after the start; the last pose once the route is done."""
    for seconds, start, end in moves:
        if t < seconds:
            a = t / seconds
            return tuple(s + a * (e - s) for s, e in zip(start, end))
        t -= seconds
    return moves[-1][2]


def length(moves):
    """Distance flown along the route, in meters."""
    return sum(math.dist(s[:3], e[:3]) for _, s, e in moves)
