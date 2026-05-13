#!/usr/bin/env python3
# prb.py
# Builds the PlanSys2 planning problem for one patrol sweep:
#   - Adds the robot + waypoint instances
#   - Asserts bidirectional connections
#   - Randomly picks a start waypoint, a critical_energy waypoint, and a
#     different high_energy waypoint
#   - Sets the goal: every waypoint visited (and implicitly priorities cleared,
#     since visit_critical / visit_high are the only ways to visit those)
# github : adityawardhanm

import random

import rclpy
from rclpy.node import Node

from plansys2_msgs.srv import (
    AddProblemGoal,
    AddProblemInstance,
    AddProblemPredicate,
    ClearProblem,
)


# Waypoint coordinates (map frame) - keep in sync with config/waypoints.yaml.
WAYPOINTS = {
    'top_left_room':       (5.028,  1.546),
    'top_right_room':      (5.586, -2.869),
    'center_room':         (-2.587, 3.259),
    'center_storage_room': (1.221,  2.937),
    'bottom_left_room':    (-6.281, 3.329),
    'bottom_right_room':   (-6.214, -1.379),
}

# Doorway adjacencies between rooms - declared one way, asserted both ways.
CONNECTIONS = {
    ('bottom_left_room', 'bottom_right_room'),
    ('bottom_left_room', 'center_room'),
    ('center_room', 'top_left_room'),
    ('center_room', 'center_storage_room'),
    ('top_left_room', 'top_right_room'),
    ('top_left_room', 'center_storage_room'),
}


class ProblemSetup(Node):
    def __init__(self):
        super().__init__('problem_setup')

        # Service clients into PlanSys2's problem_expert.
        self._cli_add_instance = self.create_client(
            AddProblemInstance, '/problem_expert/add_problem_instance')
        self._cli_add_predicate = self.create_client(
            AddProblemPredicate, '/problem_expert/add_problem_predicate')
        self._cli_add_goal = self.create_client(
            AddProblemGoal, '/problem_expert/add_problem_goal')
        self._cli_clear = self.create_client(
            ClearProblem, '/problem_expert/clear_problem')

        self._wait_for_services()

    def _wait_for_services(self):
        for client in (self._cli_add_instance, self._cli_add_predicate,
                       self._cli_add_goal, self._cli_clear):
            while not client.wait_for_service(timeout_sec=10.0):
                self.get_logger().info(f'Waiting for {client.srv_name} ...')

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is None:
            self.get_logger().error(
                f'Service call to {client.srv_name} failed: {future.exception()}')
        return future.result()

    # PlanSys2 problem_expert services accept structured instance/predicate
    # messages. Field names differ slightly between distros, so we set the
    # common ones defensively.
    def _add_instance(self, name: str, type_: str):
        req = AddProblemInstance.Request()
        inst = req.instance
        if hasattr(inst, 'name'):
            inst.name = name
        if hasattr(inst, 'type'):
            inst.type = type_
        return self._call(self._cli_add_instance, req)

    def _add_predicate(self, predicate: str):
        """predicate is a PDDL-style string, e.g. '(robot_at turtlebot wp1)'."""
        req = AddProblemPredicate.Request()
        pred = req.predicate
        # plansys2_msgs/Node has a 'node_type' (PREDICATE=3) and a list of params.
        tokens = predicate.strip().strip('()').split()
        if not tokens:
            return None
        name, params = tokens[0], tokens[1:]
        if hasattr(pred, 'node_type'):
            pred.node_type = 3  # PREDICATE
        if hasattr(pred, 'name'):
            pred.name = name
        if hasattr(pred, 'parameters'):
            for p in params:
                param = type(pred).__call__ if False else None  # placeholder
                # Build a parameter Node - re-import to avoid hard dep at import time.
                from plansys2_msgs.msg import Node as PNode
                pn = PNode()
                pn.node_type = 5  # PARAMETER
                pn.name = p
                pred.parameters.append(pn)
        return self._call(self._cli_add_predicate, req)

    def _add_goal(self, goal: str):
        req = AddProblemGoal.Request()
        if hasattr(req, 'tree') and hasattr(req.tree, 'nodes'):
            # PlanSys2 expects a parsed tree - fall back to a string field
            # if the service exposes one for convenience.
            pass
        if hasattr(req, 'goal'):
            req.goal = goal
        return self._call(self._cli_add_goal, req)

    def setup(self):
        """Clear, populate, and goal the problem. Returns (start, critical, high)."""
        self._call(self._cli_clear, ClearProblem.Request())

        wp_names = list(WAYPOINTS.keys())
        start_wp = random.choice(wp_names)
        critical_wp, high_wp = random.sample(wp_names, 2)

        # Instances.
        self._add_instance('turtlebot', 'robot')
        for wp in wp_names:
            self._add_instance(wp, 'waypoint')

        # Initial state predicates.
        self._add_predicate(f'(robot_at turtlebot {start_wp})')
        for a, b in CONNECTIONS:
            self._add_predicate(f'(connected {a} {b})')
            self._add_predicate(f'(connected {b} {a})')

        self._add_predicate('(critical_energy_active)')
        self._add_predicate(f'(critical_energy_at {critical_wp})')
        self._add_predicate('(high_energy_active)')
        self._add_predicate(f'(high_energy_at {high_wp})')

        # Goal: every waypoint visited. Priority predicates can only be
        # cleared via visit_critical / visit_high, so this implicitly
        # forces the priority ordering encoded in domain.pddl.
        visited_terms = ' '.join(f'(visited {wp})' for wp in wp_names)
        self._add_goal(f'(and {visited_terms})')

        self.get_logger().info(
            f'Problem setup: start={start_wp} critical={critical_wp} high={high_wp}')
        return start_wp, critical_wp, high_wp


def main():
    rclpy.init()
    node = ProblemSetup()
    try:
        node.setup()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
