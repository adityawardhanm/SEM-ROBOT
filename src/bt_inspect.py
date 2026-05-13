#!/usr/bin/env python3
# bt_inspect.py
# Inspect-leg of the behaviour tree.
# On arrival at a waypoint, read the latest occupancy value from the per-room
# topic published by occupancy_simulator and the current light state from the
# blackboard. Updates the blackboard so the Act leg can decide what to do.
# github : adityawardhanm

import py_trees
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


# Per-room latched occupancy cache. occupancy_simulator publishes /occupancy/<wp>
# and we keep one subscription per waypoint so reads are instantaneous.
class OccupancyCache:
    def __init__(self, node: Node, waypoints):
        self.node = node
        self._state = {wp: False for wp in waypoints}
        self._subs = {}
        for wp in waypoints:
            topic = f'/occupancy/{wp}'
            self._subs[wp] = node.create_subscription(
                Bool, topic, lambda msg, w=wp: self._cb(w, msg), 10)

    def _cb(self, wp, msg: Bool):
        self._state[wp] = bool(msg.data)

    def get(self, wp) -> bool:
        return self._state.get(wp, False)


class ReadOccupancy(py_trees.behaviour.Behaviour):
    """Read latest occupancy for current_waypoint from the cache onto the blackboard."""

    def __init__(self, name: str, node: Node, cache: OccupancyCache):
        super().__init__(name=name)
        self.node = node
        self.cache = cache
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='current_waypoint', access=py_trees.common.Access.READ)
        self.bb.register_key(key='occupied', access=py_trees.common.Access.WRITE)

    def update(self) -> py_trees.common.Status:
        wp = self.bb.current_waypoint
        occupied = self.cache.get(wp)
        self.bb.occupied = occupied
        self.node.get_logger().info(f'[{wp}] occupancy = {occupied}')
        return py_trees.common.Status.SUCCESS


class ReadLightState(py_trees.behaviour.Behaviour):
    """Read the simulated light state for current_waypoint from blackboard storage.

    Light state is robot-local and persisted across visits in a dict on the
    blackboard so we can detect lights-left-on between sweeps.
    """

    def __init__(self, name: str, node: Node):
        super().__init__(name=name)
        self.node = node
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='current_waypoint', access=py_trees.common.Access.READ)
        self.bb.register_key(key='light_states', access=py_trees.common.Access.READ)
        self.bb.register_key(key='light_on', access=py_trees.common.Access.WRITE)

    def update(self) -> py_trees.common.Status:
        wp = self.bb.current_waypoint
        states = self.bb.light_states
        light_on = bool(states.get(wp, False))
        self.bb.light_on = light_on
        self.node.get_logger().info(f'[{wp}] light_on = {light_on}')
        return py_trees.common.Status.SUCCESS


def build_inspect_subtree(node: Node, cache: OccupancyCache) -> py_trees.behaviour.Behaviour:
    seq = py_trees.composites.Sequence(name='Inspect', memory=True)
    seq.add_children([
        ReadOccupancy(name='ReadOccupancy', node=node, cache=cache),
        ReadLightState(name='ReadLightState', node=node),
    ])
    return seq
