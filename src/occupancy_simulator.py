#!/usr/bin/env python3
# occupancy_simulator.py
# Simulates per-room occupancy and energy cost for the SEM_ROBOT demo.
#
# Publishes:
#   /occupancy/<wp>   std_msgs/Bool   - room occupied flag, flips every 30-60 s
#   /energy_cost      std_msgs/Float32 - cumulative wasted energy (kWh)
#                     increments while any unoccupied room has its light on
#
# Terminal output:
#   Prints a formatted status table every time any room flips, and also
#   prints the running energy cost whenever it changes noticeably.
#
# github : adityawardhanm

import random
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from prb import WAYPOINTS

# ANSI colours used for terminal output
_R  = '\033[91m'   # red   - unoccupied + light on  (wasting energy)
_G  = '\033[92m'   # green - occupied   + light on  (correct)
_Y  = '\033[93m'   # yellow- occupied   + light off (needs attention)
_B  = '\033[94m'   # blue  - unoccupied + light off (correct)
_W  = '\033[97m'   # white
_RST= '\033[0m'

# Simulated watt draw per room while light is on (W)
LIGHT_WATTS = 60.0
# Tick period in seconds
TICK_PERIOD = 0.5


class OccupancySimulator(Node):
    def __init__(self):
        super().__init__('occupancy_simulator')

        self._state: dict[str, bool] = {}   # True = occupied
        self._light: dict[str, bool] = {}   # True = light on  (set by robot)
        self._pubs:  dict[str, any]  = {}
        self._next_flip: dict[str, float] = {}

        now = self.get_clock().now().nanoseconds * 1e-9
        for wp in WAYPOINTS:
            self._state[wp] = random.random() < 0.5
            self._light[wp] = False  # all lights start off
            self._pubs[wp]  = self.create_publisher(Bool, f'/occupancy/{wp}', 10)
            self._next_flip[wp] = now + random.uniform(30.0, 60.0)

        # Cumulative wasted energy in Wh (light on + room empty)
        self._wasted_wh: float = 0.0
        self._energy_pub = self.create_publisher(Float32, '/energy_cost', 10)

        # Subscribe to /light/<wp> so we know what the robot has done
        for wp in WAYPOINTS:
            self.create_subscription(
                Bool, f'/light/{wp}',
                lambda msg, w=wp: self._light_cb(w, msg), 10)

        # 2 Hz tick
        self.create_timer(TICK_PERIOD, self._tick)

        self._print_header()
        self.get_logger().info('OccupancySimulator ready.')

    # ------------------------------------------------------------------
    def _light_cb(self, wp: str, msg: Bool):
        self._light[wp] = bool(msg.data)

    # ------------------------------------------------------------------
    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        flipped = []

        for wp in WAYPOINTS:
            if now >= self._next_flip[wp]:
                self._state[wp] = not self._state[wp]
                self._next_flip[wp] = now + random.uniform(30.0, 60.0)
                flipped.append(wp)

            msg = Bool()
            msg.data = self._state[wp]
            self._pubs[wp].publish(msg)

        # Accumulate wasted energy: unoccupied room + light on
        for wp in WAYPOINTS:
            if not self._state[wp] and self._light[wp]:
                # TICK_PERIOD seconds of a LIGHT_WATTS bulb
                self._wasted_wh += (LIGHT_WATTS * TICK_PERIOD) / 3600.0

        cost_msg = Float32()
        cost_msg.data = self._wasted_wh
        self._energy_pub.publish(cost_msg)

        if flipped:
            self._print_status(flipped)
        elif self._wasted_wh > 0 and int(now) % 10 == 0:
            # Also re-print status every ~10 s so cost drift is visible
            self._print_status([])

    # ------------------------------------------------------------------
    def _print_header(self):
        sep = '─' * 72
        sys.stdout.write(
            f'\n{_W}{"SEM-ROBOT  Occupancy & Energy Monitor":^72}{_RST}\n'
            f'{sep}\n'
            f'{"Room":<26} {"Occupied":^10} {"Light":^10} {"Status":<24}\n'
            f'{sep}\n'
        )
        sys.stdout.flush()

    def _print_status(self, flipped: list[str]):
        sep  = '─' * 72
        tag  = '  ← FLIPPED' if flipped else ''
        sys.stdout.write(f'\n{sep}\n')
        for wp in WAYPOINTS:
            occ   = self._state[wp]
            light = self._light[wp]
            if occ and light:
                colour, status = _G, 'OK  (light ON,  occupied)'
            elif not occ and not light:
                colour, status = _B, 'OK  (light OFF, empty)'
            elif occ and not light:
                colour, status = _Y, 'WARN (light OFF, occupied!)'
            else:
                colour, status = _R, 'WASTE (light ON,  empty!)'
            marker = ' ◄' if wp in flipped else ''
            sys.stdout.write(
                f'{colour}{wp:<26}{_RST}'
                f' {"YES" if occ else "NO":^10}'
                f' {"ON"  if light else "OFF":^10}'
                f' {colour}{status}{marker}{_RST}\n'
            )
        sys.stdout.write(
            f'{sep}\n'
            f'{_W}Cumulative wasted energy: {self._wasted_wh:>8.4f} Wh'
            f'  ({self._wasted_wh/1000:.6f} kWh){tag}{_RST}\n'
        )
        sys.stdout.flush()


def main():
    rclpy.init()
    node = OccupancySimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
