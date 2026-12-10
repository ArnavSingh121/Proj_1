#!/usr/bin/env python3
# Flies the fixed route of sim/flight_route.py once, with nobody at the controls, for `make sim-test`:
# arms PX4 in Offboard mode through MAVROS, streams the route's setpoints, then lands and waits for the
# disarm (which is when tools/flight_recorder.py saves the flight). Exits 0 once landed and disarmed,
# 1 if PX4 would not arm, the drone strays from the route, or it does not land in time.
# Needs the sim started with NO_GCS=true (no ground station), MAVROS (sim/mavros.launch.py) and sim time.
# Usage: python3 sim/sim_test_flight.py [--ros-args -p use_sim_time:=true]
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flight_route  # noqa: E402

RATE = 20.0        # setpoints per second (PX4 leaves Offboard below 2)
TAKEOFF_TIMEOUT = 60  # s (sim time) to climb to the route's altitude
UP = 0.15          # m below the altitude that counts as up
MAX_STRAY = 1.5    # m between the drone and its setpoint before the flight is called off
FACING = math.radians(5)  # heading error that counts as facing the route's start before it begins
TURN_TIMEOUT = 30  # s (sim time) to turn to the route's start heading once up
LAND_TIMEOUT = 90  # s (sim time) for landing and the automatic disarm
ON_GROUND = 1      # mavros_msgs/ExtendedState.LANDED_STATE_ON_GROUND


class RouteFlight(Node):
    def __init__(self):
        super().__init__('sim_test_flight')
        self.state = State()
        self.landed = None
        self.position = None
        self.yaw = None
        self.moves = flight_route.segments()
        self.setpoints = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(ExtendedState, '/mavros/extended_state', self.on_extended, 10)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose, qos_profile_sensor_data)
        self.arming = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode = self.create_client(SetMode, '/mavros/set_mode')

    def on_state(self, msg):
        self.state = msg

    def on_extended(self, msg):
        self.landed = msg.landed_state

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.position = (p.x, p.y, p.z)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds):
        """Spins for `seconds` of the node's clock (sim time); a paused sim also pauses this."""
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, condition, seconds, what):
        """Spins until `condition()`, for at most `seconds` of wall time (the sim may not be running yet)."""
        deadline = time.monotonic() + seconds
        while rclpy.ok() and not condition():
            if time.monotonic() > deadline:
                raise RuntimeError(f'timed out waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.1)

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            return None
        future = client.call_async(request)
        self.wait_until(future.done, 10, client.srv_name)
        return future.result()

    def send(self, x, y, z, yaw):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.setpoints.publish(msg)

    def stream(self, seconds, pose):
        """Sends `pose` at RATE for `seconds` of sim time."""
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            self.send(*pose)
            self.spin_for(1 / RATE)

    def fly(self):
        self.wait_until(lambda: self.state.connected, 120, 'MAVROS to connect to PX4')
        self.wait_until(lambda: self.position is not None, 60, "PX4's local position")
        self.wait_until(lambda: self.landed == ON_GROUND, 60, 'PX4 to report the drone on the ground')
        home = (self.position[0], self.position[1])
        first = flight_route.setpoint(self.moves, 0.0)
        start = (home[0] + first[0], home[1] + first[1], first[2], first[3])
        # Climb facing whichever way PX4 thinks it faces: on the ground the drone cannot turn, so a heading
        # error of even a few degrees winds up its yaw and roll control until a motor saturates and,
        # at ~85% hover thrust, it never lifts off. It turns to the route's heading once up.
        climb = start[:3] + (self.yaw,)
        self.stream(2.0, climb)  # PX4 enters Offboard only once setpoints are already arriving

        deadline = time.monotonic() + 60
        while not (self.state.armed and self.state.mode == 'OFFBOARD'):
            if time.monotonic() > deadline:
                raise RuntimeError(f'PX4 did not arm in Offboard (mode {self.state.mode}, '
                                   f'armed {self.state.armed}); see the pxh> log')
            if self.state.mode != 'OFFBOARD':
                self.call(self.set_mode, SetMode.Request(custom_mode='OFFBOARD'))
            if not self.state.armed:
                self.call(self.arming, CommandBool.Request(value=True))
            self.stream(1.0, climb)
        # The climb is not part of the timed route: how long it takes varies (see flight_route.py).
        self.get_logger().info(f'Armed: climbing to {start[2]} m')
        end = self.now() + TAKEOFF_TIMEOUT
        while self.position[2] < start[2] - UP:
            if self.now() > end:
                raise RuntimeError(f'the drone did not climb to {start[2]} m in {TAKEOFF_TIMEOUT} s '
                                   f'(at {self.position[2]:.2f} m)')
            self.stream(0.5, climb)
        self.turn_to(climb, start[3])
        self.get_logger().info(f'Up: flying the route ({flight_route.length(self.moves):.0f} m, '
                               f'{flight_route.duration(self.moves):.0f} s of sim time)')

        t0 = self.now()
        while rclpy.ok():
            t = self.now() - t0
            x, y, z, yaw = flight_route.setpoint(self.moves, t)
            target = (home[0] + x, home[1] + y, z, yaw)
            self.send(*target)
            stray = math.dist(self.position, target[:3])
            if stray > MAX_STRAY:
                at = ', '.join(f'{v:.1f}' for v in self.position)
                raise RuntimeError(f'drone {stray:.1f} m from its setpoint at t={t:.0f} s: at ({at}), setpoint '
                                   f"({', '.join(f'{v:.1f}' for v in target[:3])}), mode {self.state.mode}")
            if t > flight_route.duration(self.moves):
                break
            self.spin_for(1 / RATE)

        self.get_logger().info('Route done: landing')
        self.call(self.set_mode, SetMode.Request(custom_mode='AUTO.LAND'))
        end = self.now() + LAND_TIMEOUT
        while rclpy.ok() and self.state.armed:
            if self.now() > end:
                raise RuntimeError('the drone did not land and disarm in time')
            self.spin_for(0.5)
        # Disarmed, PX4 goes back to the mode it was asked for, Offboard, and with no setpoints streaming that
        # fails its arming checks (offboard_control_signal_lost): leave it in Hold, as the sim starts.
        self.call(self.set_mode, SetMode.Request(custom_mode='AUTO.LOITER'))
        self.get_logger().info('Landed and disarmed')

    def turn_to(self, pose, yaw):
        """Turns on the spot at the route's yaw rate from `pose` to `yaw`, then waits until the drone faces it."""
        turn = math.remainder(yaw - pose[3], 2 * math.pi)
        t0 = self.now()
        while (t := self.now() - t0) < abs(turn) / flight_route.YAW_RATE:
            self.send(*pose[:3], pose[3] + math.copysign(flight_route.YAW_RATE * t, turn))
            self.spin_for(1 / RATE)
        end = self.now() + TURN_TIMEOUT
        while abs(math.remainder(yaw - self.yaw, 2 * math.pi)) > FACING:
            if self.now() > end:
                raise RuntimeError(f'the drone did not turn to {math.degrees(yaw):.0f} deg in {TURN_TIMEOUT} s '
                                   f'(at {math.degrees(self.yaw):.0f} deg)')
            self.stream(0.5, pose[:3] + (yaw,))

    def abort(self):
        """Lands wherever the drone is, so a failed run never leaves it flying."""
        if self.state.armed:
            self.call(self.set_mode, SetMode.Request(custom_mode='AUTO.LAND'))


def main():
    rclpy.init()
    node = RouteFlight()
    try:
        node.fly()
        return 0
    except RuntimeError as e:
        node.get_logger().error(str(e))
        node.abort()
        return 1
    except KeyboardInterrupt:
        node.abort()
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
