#!/usr/bin/env python3
import random
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from rclpy.qos import QoSProfile, DurabilityPolicy

from prb import WAYPOINTS

LIGHT_WATTS = 60.0
TICK_PERIOD = 0.5


class OccupancySimulator(Node):
    def __init__(self):
        super().__init__('occupancy_simulator')

        self._state: dict[str, bool] = {}
        self._light: dict[str, bool] = {}
        self._pubs:  dict[str, any]  = {}
        self._next_flip: dict[str, float] = {}

        now = self.get_clock().now().nanoseconds * 1e-9
        for wp in WAYPOINTS:
            self._state[wp] = random.random() < 0.5
            self._light[wp] = False
            self._pubs[wp]  = self.create_publisher(Bool, f'/occupancy/{wp}', 10)
            self._next_flip[wp] = now + random.uniform(30.0, 60.0)

        self._watts: dict[str, float] = {wp: LIGHT_WATTS for wp in WAYPOINTS}
        self._wasted_wh: float = 0.0
        self._energy_pub = self.create_publisher(Float32, '/energy_cost', 10)

        _latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for wp in WAYPOINTS:
            self.create_subscription(
                Float32, f'/room_watts/{wp}',
                lambda msg, w=wp: self._watts.__setitem__(w, msg.data), _latch)

        for wp in WAYPOINTS:
            self.create_subscription(
                Bool, f'/light/{wp}',
                lambda msg, w=wp: self._light_cb(w, msg), 10)

        self.create_timer(TICK_PERIOD, self._tick)

        self._print_header()
        self.get_logger().info('OccupancySimulator ready.')

    def _light_cb(self, wp: str, msg: Bool):
        self._light[wp] = bool(msg.data)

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

        for wp in WAYPOINTS:
            if not self._state[wp] and self._light[wp]:
                self._wasted_wh += (self._watts[wp] * TICK_PERIOD) / 3600.0

        cost_msg = Float32()
        cost_msg.data = self._wasted_wh
        self._energy_pub.publish(cost_msg)

        if flipped:
            self._print_status(flipped)
        elif self._wasted_wh > 0 and int(now) % 10 == 0:
            self._print_status([])

    def _print_header(self):
        sep = '─' * 72
        sys.stdout.write(
            f'\n{"SEM-ROBOT  Occupancy & Energy Monitor":^72}\n'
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
                status = 'OK  (light ON,  occupied)'
            elif not occ and not light:
                status = 'OK  (light OFF, empty)'
            elif occ and not light:
                status = 'WARN (light OFF, occupied!)'
            else:
                status = 'WASTE (light ON,  empty!)'
            marker = ' ◄' if wp in flipped else ''
            sys.stdout.write(
                f'{wp:<26}'
                f' {"YES" if occ else "NO":^10}'
                f' {"ON"  if light else "OFF":^10}'
                f' {status}{marker}\n'
            )
        sys.stdout.write(
            f'{sep}\n'
            f'Cumulative wasted energy: {self._wasted_wh:>8.4f} Wh'
            f'  ({self._wasted_wh/1000:.6f} kWh){tag}\n'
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
