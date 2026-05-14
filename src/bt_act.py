#!/usr/bin/env python3
# bt_act.py
# Act-leg of the behaviour tree.
# Decide light state for the current waypoint based on occupancy:
#   occupied + on  -> noop
#   empty    + off -> noop
#   occupied + off -> turn on
#   empty    + on  -> turn off (energy saving)
# github : adityawardhanm

import py_trees
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class IsOccupied(py_trees.behaviour.Behaviour):
    def __init__(self, name: str):
        super().__init__(name=name)
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='occupied', access=py_trees.common.Access.READ)

    def update(self):
        return (py_trees.common.Status.SUCCESS
                if self.bb.occupied else py_trees.common.Status.FAILURE)


class IsNotOccupied(py_trees.behaviour.Behaviour):
    def __init__(self, name: str):
        super().__init__(name=name)
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='occupied', access=py_trees.common.Access.READ)

    def update(self):
        return (py_trees.common.Status.SUCCESS
                if not self.bb.occupied else py_trees.common.Status.FAILURE)


class IsLightOn(py_trees.behaviour.Behaviour):
    def __init__(self, name: str):
        super().__init__(name=name)
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='light_on', access=py_trees.common.Access.READ)

    def update(self):
        return (py_trees.common.Status.SUCCESS
                if self.bb.light_on else py_trees.common.Status.FAILURE)


class IsLightOff(py_trees.behaviour.Behaviour):
    def __init__(self, name: str):
        super().__init__(name=name)
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='light_on', access=py_trees.common.Access.READ)

    def update(self):
        return (py_trees.common.Status.SUCCESS
                if not self.bb.light_on else py_trees.common.Status.FAILURE)


class _SetLight(py_trees.behaviour.Behaviour):
    """Update the simulated light state for current_waypoint and log it.

    We also publish to /light/<wp> so other nodes (e.g. an RViz visualiser
    or dashboard) can listen, but the source of truth is the blackboard.
    """

    def __init__(self, name: str, node: Node, target: bool):
        super().__init__(name=name)
        self.node = node
        self.target = target
        self._pubs = {}
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='current_waypoint', access=py_trees.common.Access.READ)
        self.bb.register_key(key='light_states', access=py_trees.common.Access.WRITE)
        self.bb.register_key(key='light_on', access=py_trees.common.Access.WRITE)

    def _publisher(self, wp):
        if wp not in self._pubs:
            self._pubs[wp] = self.node.create_publisher(Bool, f'/light/{wp}', 10)
        return self._pubs[wp]

    def update(self):
        wp = self.bb.current_waypoint
        # blackboard.light_states is a shared dict - mutate then reassign so
        # py_trees treats it as written.
        states = dict(self.bb.light_states)
        states[wp] = self.target
        self.bb.light_states = states
        self.bb.light_on = self.target

        msg = Bool()
        msg.data = self.target
        self._publisher(wp).publish(msg)

        verb = 'ON' if self.target else 'OFF'
        self.node.get_logger().info(f'[{wp}] turning light {verb}')
        return py_trees.common.Status.SUCCESS


class TurnLightOn(_SetLight):
    def __init__(self, name: str, node: Node):
        super().__init__(name=name, node=node, target=True)


class TurnLightOff(_SetLight):
    def __init__(self, name: str, node: Node):
        super().__init__(name=name, node=node, target=False)


def build_act_subtree(node: Node) -> py_trees.behaviour.Behaviour:
    selector = py_trees.composites.Selector(name='LightManagement', memory=False)

    occ_on_noop = py_trees.composites.Sequence(name='Occ+On=Noop', memory=True)
    occ_on_noop.add_children([IsOccupied('IsOccupied?'), IsLightOn('IsLightOn?')])

    empty_off_noop = py_trees.composites.Sequence(name='Empty+Off=Noop', memory=True)
    empty_off_noop.add_children([IsNotOccupied('IsNotOccupied?'), IsLightOff('IsLightOff?')])

    occ_turn_on = py_trees.composites.Sequence(name='Occ+Off=TurnOn', memory=True)
    occ_turn_on.add_children([IsOccupied('IsOccupied?2'), TurnLightOn('TurnLightOn', node)])

    empty_turn_off = py_trees.composites.Sequence(name='Empty+On=TurnOff', memory=True)
    empty_turn_off.add_children([IsNotOccupied('IsNotOccupied?2'), TurnLightOff('TurnLightOff', node)])

    selector.add_children([occ_on_noop, empty_off_noop, occ_turn_on, empty_turn_off])

    root = py_trees.composites.Sequence(name='Act', memory=True)
    root.add_child(selector)
    return root
