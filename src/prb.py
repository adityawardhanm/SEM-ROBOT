#!/usr/bin/env python3
import random

import rclpy
from rclpy.node import Node

from plansys2_msgs.srv import AddProblemGoal, AffectNode, AffectParam, ClearProblemKnowledge
from plansys2_msgs.msg import Node as PNode, Param, Tree


WAYPOINTS = {
    'top_left_room':       (5.396,  1.829),
    'top_right_room':      (5.896, -2.571),
    'center_room':         (-2.904,  3.029),
    'center_storage_room': (1.596,   2.929),
    'bottom_left_room':    (-6.904,  3.929),
    'bottom_right_room':   (-5.804, -1.271),
}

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

        self._cli_add_instance = self.create_client(AffectParam, '/problem_expert/add_problem_instance')
        self._cli_add_predicate = self.create_client(AffectNode, '/problem_expert/add_problem_predicate')
        self._cli_add_goal = self.create_client(AddProblemGoal, '/problem_expert/add_problem_goal')
        self._cli_clear = self.create_client(ClearProblemKnowledge, '/problem_expert/clear_problem_knowledge')
        self._wait_for_services()

    def _wait_for_services(self):
        for client in (self._cli_add_instance, self._cli_add_predicate, self._cli_add_goal, self._cli_clear):
            while not client.wait_for_service(timeout_sec=10.0):
                self.get_logger().info(f'Waiting for {client.srv_name} ...')

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()
        if result is None:
            self.get_logger().error(
                f'!!! Service call to {client.srv_name} failed: {future.exception()}')
        return result

    def _add_instance(self, name: str, type_: str):
        req = AffectParam.Request()
        req.param.name = name
        req.param.type = type_
        resp = self._call(self._cli_add_instance, req)
        if resp is None or not resp.success:
            self.get_logger().error(f'!!! add_instance FAILED: {name} ({type_})'
                                    + (f' — {resp.error_info}' if resp else ''))
        else:
            self.get_logger().debug(f'>>> add_instance OK: {name} ({type_})')
        return resp

    def _add_predicate(self, predicate: str):
        tokens = predicate.strip().strip('()').split()
        if not tokens:
            return None
        name, params = tokens[0], tokens[1:]
        req = AffectNode.Request()
        req.node.node_type = PNode.PREDICATE
        req.node.name = name
        for p in params:
            param = Param()
            param.name = p
            req.node.parameters.append(param)
        resp = self._call(self._cli_add_predicate, req)
        if resp is None or not resp.success:
            self.get_logger().error(f'!!! add_predicate FAILED: {predicate}' + (f' — {resp.error_info}' if resp else ''))
        else:
            self.get_logger().debug(f'>>> add_predicate OK: {predicate}')
        return resp

    def _add_goal(self, goal: str):
        req = AddProblemGoal.Request()
        tree = Tree()
        inner = goal.strip()
        if inner.startswith('(and '):
            inner = inner[5:-1]
        elif inner.startswith('('):
            inner = inner[1:-1]

        pred_strs = []
        depth = 0
        start = 0
        for i, ch in enumerate(inner):
            if ch == '(':
                if depth == 0:
                    start = i
                depth += 1
            elif ch == ')':
                depth -= 1
                if depth == 0:
                    pred_strs.append(inner[start:i + 1])

        if not pred_strs:
            self.get_logger().error('_add_goal: could not parse goal expression')
            return None
        and_node = PNode()
        and_node.node_type = PNode.AND
        and_node.node_id = 0
        and_node.children = list(range(1, len(pred_strs) + 1))
        tree.nodes.append(and_node)

        for idx, ps in enumerate(pred_strs):
            tokens = ps.strip().strip('()').split()
            pnode = PNode()
            pnode.node_type = PNode.PREDICATE
            pnode.node_id = idx + 1
            pnode.name = tokens[0]
            for arg in tokens[1:]:
                param = Param()
                param.name = arg
                pnode.parameters.append(param)
            tree.nodes.append(pnode)

        req.tree = tree
        self.get_logger().info(f'>>> _add_goal: tree has {len(tree.nodes)} nodes '
                               f'({len(pred_strs)} sub-goals)')
        resp = self._call(self._cli_add_goal, req)
        if resp is None or not resp.success:
            self.get_logger().error(f'!!! add_goal FAILED'
                                    + (f' — {resp.error_info}' if resp else ''))
        else:
            self.get_logger().info('>>> add_goal OK')
        return resp

    def setup(self, start_wp: str | None = None):
        self._call(self._cli_clear, ClearProblemKnowledge.Request())

        wp_names = list(WAYPOINTS.keys())
        if start_wp and start_wp in wp_names:
            remaining = [w for w in wp_names if w != start_wp]
            critical_wp, high_wp = random.sample(remaining, 2)
        else:
            start_wp, critical_wp, high_wp = random.sample(wp_names, 3)
        self._add_instance('turtlebot', 'robot')
        for wp in wp_names:
            self._add_instance(wp, 'waypoint')

        self._add_predicate(f'(robot_at turtlebot {start_wp})')
        for a, b in CONNECTIONS:
            self._add_predicate(f'(connected {a} {b})')
            self._add_predicate(f'(connected {b} {a})')

        self._add_predicate('(phase_critical)')
        self._add_predicate(f'(critical_energy_at {critical_wp})')
        self._add_predicate(f'(high_energy_at {high_wp})')

        visited_terms = ' '.join(f'(visited {wp})' for wp in wp_names)
        self._add_goal(f'(and {visited_terms})')

        self.get_logger().info(
            f'>>> Problem setup complete: start={start_wp} '
            f'critical={critical_wp} high={high_wp}')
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
