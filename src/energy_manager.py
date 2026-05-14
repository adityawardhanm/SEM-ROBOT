#!/usr/bin/env python3
# energy_manager.py
# Top-level controller for the SEM_ROBOT.
#
# Design note (from design.md): PlanSys2 Python ActionExecutorClient lifecycle
# is unreliable, so we skip it entirely. This node:
#   1. Sets up the PDDL problem via prb.ProblemSetup
#   2. Calls /planner/get_plan and parses the action sequence
#   3. Drives the BT directly: Navigate → Inspect → Act per waypoint
#   4. Mirrors effects back into PlanSys2 problem expert after each visit
#   5. After a full sweep, clears visited predicates and re-plans (continuous patrol)
#
# Terminal output: prints a coloured sweep summary table after each waypoint
# and a full sweep report at the end.
#
# github : adityawardhanm

import sys
import time

import rclpy
from rclpy.node import Node

import py_trees

# plansys2 Humble API changes:
#   RemoveProblemPredicate -> AffectNode  (/problem_expert/remove_problem_predicate)
#   GetPlan.Request now requires domain + problem strings (fetch from experts first)
from plansys2_msgs.srv import (
    AffectNode,
    GetDomain,
    GetPlan,
    GetProblem,
)
from plansys2_msgs.msg import Node as PNode, Param
from std_msgs.msg import Float32

from prb import ProblemSetup, WAYPOINTS, CONNECTIONS
from bt_navigate import build_navigate_subtree
from bt_inspect import OccupancyCache, build_inspect_subtree
from bt_act import build_act_subtree

# ANSI
_G   = '\033[92m'
_R   = '\033[91m'
_Y   = '\033[93m'
_C   = '\033[96m'
_W   = '\033[97m'
_RST = '\033[0m'
_B   = '\033[94m'

TICK_HZ  = 5.0
NAV_TIMEOUT = 180.0


class EnergyManager(Node):
    def __init__(self):
        super().__init__('energy_manager')

        # Problem setup node (creates its own ROS 2 node internally)
        self.problem = ProblemSetup()

        self._planner = self.create_client(GetPlan, '/planner/get_plan')
        self._remove_predicate = self.create_client(
            AffectNode, '/problem_expert/remove_problem_predicate')
        self._get_domain = self.create_client(
            GetDomain, '/domain_expert/get_domain')
        self._get_problem = self.create_client(
            GetProblem, '/problem_expert/get_problem')

        self.get_logger().info('>>> Waiting for /planner/get_plan ...')
        self._planner.wait_for_service()

        # Subscribe to energy cost published by occupancy_simulator
        self._energy_cost: float = 0.0
        self.create_subscription(Float32, '/energy_cost',
                                 lambda m: setattr(self, '_energy_cost', m.data), 10)

        # Shared py_trees blackboard
        bb = py_trees.blackboard.Client(name='energy_manager')
        bb.register_key(key='current_waypoint', access=py_trees.common.Access.WRITE)
        bb.register_key(key='current_coords',   access=py_trees.common.Access.WRITE)
        bb.register_key(key='occupied',         access=py_trees.common.Access.WRITE)
        bb.register_key(key='light_on',         access=py_trees.common.Access.WRITE)
        bb.register_key(key='light_states',     access=py_trees.common.Access.WRITE)
        bb.light_states = {wp: False for wp in WAYPOINTS}
        self.bb = bb

        self._occupancy_cache = OccupancyCache(self, list(WAYPOINTS.keys()))
        self._tree = self._build_tree()

        # Per-sweep results accumulator
        self._sweep_log: list[dict] = []
        self._sweep_num: int = 0

    # ---------------------------------------------------------------
    def _build_tree(self) -> py_trees.trees.BehaviourTree:
        root = py_trees.composites.Sequence(name='VisitWaypoint', memory=True)
        root.add_children([
            build_navigate_subtree(self),
            build_inspect_subtree(self, self._occupancy_cache),
            build_act_subtree(self),
        ])
        tree = py_trees.trees.BehaviourTree(root=root)
        tree.setup(timeout=15.0)
        return tree

    # ---------------------------------------------------------------  planning
    def _get_plan(self) -> list:
        # Humble GetPlan requires explicit domain + problem PDDL strings.
        dom_fut = self._get_domain.call_async(GetDomain.Request())
        rclpy.spin_until_future_complete(self, dom_fut)
        dom_resp = dom_fut.result()

        prob_fut = self._get_problem.call_async(GetProblem.Request())
        rclpy.spin_until_future_complete(self, prob_fut)
        prob_resp = prob_fut.result()

        if dom_resp is None or not dom_resp.success:
            self.get_logger().error('!!! Could not fetch domain from domain_expert')
            return []
        self.get_logger().info(f'>>> Domain fetched ({len(dom_resp.domain)} chars)')

        if prob_resp is None or not prob_resp.success:
            self.get_logger().error('!!! Could not fetch problem from problem_expert')
            return []
        self.get_logger().info(f'>>> Problem fetched ({len(prob_resp.problem)} chars)')

        self.get_logger().info(f'DOMAIN:\n{dom_resp.domain}')
        self.get_logger().info(f'PROBLEM:\n{prob_resp.problem}')
        # Always log a brief problem summary to spot missing goal/instances
        prob_lines = prob_resp.problem.splitlines()
        has_goal   = any(':goal' in l for l in prob_lines)
        has_init   = any(':init' in l for l in prob_lines)
        has_obj    = any(':objects' in l for l in prob_lines)
        self.get_logger().info(
            f'>>> Problem check — :objects={has_obj} :init={has_init} :goal={has_goal}')
        if not has_goal:
            self.get_logger().error('!!! Problem has no :goal section — planner will fail')

        req = GetPlan.Request()
        req.domain = dom_resp.domain
        req.problem = prob_resp.problem
        future = self._planner.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)
        if not future.done():
            self.get_logger().warning('!!! Planner timed out after 20 s — will use fallback order')
            return []
        resp = future.result()
        if resp is None or not resp.success:
            self.get_logger().error('!!! Planner returned no plan')
            return []
        self.get_logger().info(f'>>> Plan received: {len(resp.plan.items)} actions')
        return list(resp.plan.items)

    @staticmethod
    def _extract_waypoint_order(plan_items) -> list[str]:
        """Pull the waypoint from every visit_* action in plan order.

        visit_* actions are now in-place: (visit_critical ?bot ?loc) — 3 tokens.
        'move' actions are pure transit and are ignored here.
        """
        order = []
        for item in plan_items:
            action = item.action.strip().strip('()')
            tokens = action.split()
            if not tokens:
                continue
            verb = tokens[0]
            if verb in ('visit_critical', 'visit_high', 'visit_waypoint'):
                if len(tokens) >= 3:
                    order.append(tokens[2])
        return order

    # --------------------------------------------------------------- problem sync
    def _remove_pred(self, predicate: str) -> None:
        if not self._remove_predicate.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning(f'!!! remove_pred: service unavailable, skipping {predicate}')
            return
        tokens = predicate.strip().strip('()').split()
        if not tokens:
            return
        req = AffectNode.Request()
        req.node.node_type = PNode.PREDICATE
        req.node.name = tokens[0]
        for arg in tokens[1:]:
            param = Param()
            param.name = arg
            req.node.parameters.append(param)
        future = self._remove_predicate.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        resp = future.result()
        if resp is None or not resp.success:
            self.get_logger().error(f'!!! remove_pred FAILED: {predicate}'
                                    + (f' — {resp.error_info}' if resp else ''))
        else:
            self.get_logger().debug(f'>>> remove_pred OK: {predicate}')

    def _mark_visited(self, wp: str, critical_wp: str, high_wp: str):
        self.problem._add_predicate(f'(visited {wp})')
        if wp == critical_wp:
            self._remove_pred('(phase_critical)')
            self._remove_pred(f'(critical_energy_at {wp})')
            self.problem._add_predicate('(phase_high)')
        if wp == high_wp:
            self._remove_pred('(phase_high)')
            self._remove_pred(f'(high_energy_at {wp})')
            self.problem._add_predicate('(phase_normal)')

    def _reset_sweep(self, wp_names: list[str]):
        for wp in wp_names:
            self._remove_pred(f'(visited {wp})')

    # ---------------------------------------------------------------  BT driving
    def _tick_until_done(self, timeout_s: float = NAV_TIMEOUT) -> bool:
        deadline = time.time() + timeout_s
        interval = 1.0 / TICK_HZ
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.0)
            self._tree.tick()
            status = self._tree.root.status
            if status == py_trees.common.Status.SUCCESS:
                return True
            if status == py_trees.common.Status.FAILURE:
                return False
            time.sleep(interval)
        self.get_logger().error('BT timed out')
        return False

    def _visit(self, wp: str, priority: str) -> dict:
        self.bb.current_waypoint = wp
        self.bb.current_coords   = WAYPOINTS[wp]
        self._tree.root.stop(py_trees.common.Status.INVALID)

        t0 = time.time()
        ok = self._tick_until_done()
        elapsed = time.time() - t0

        light = self.bb.light_states.get(wp, False)
        occ   = self.bb.occupied

        result = {
            'wp':       wp,
            'priority': priority,
            'occupied': occ,
            'light_on': light,
            'ok':       ok,
            'elapsed':  elapsed,
            'energy_wh': self._energy_cost,
        }
        self._print_waypoint_result(result)
        return result

    # ---------------------------------------------------------------  terminal output
    def _print_sweep_header(self, sweep_num: int, start_wp: str,
                            critical_wp: str, high_wp: str):
        sep = '═' * 78
        sys.stdout.write(
            f'\n{_W}{sep}{_RST}\n'
            f'{_C}  SWEEP #{sweep_num}   '
            f'start={start_wp}   '
            f'{_R}critical={critical_wp}{_C}   '
            f'{_Y}high={high_wp}{_RST}\n'
            f'{_W}{sep}{_RST}\n'
            f'{"Waypoint":<28} {"Priority":<12} {"Occ":^5} '
            f'{"Light":^6} {"Action":<20} {"Time":>6}\n'
            f'{"─"*78}\n'
        )
        sys.stdout.flush()

    def _print_waypoint_result(self, r: dict):
        occ_s   = f'{_G}YES{_RST}' if r['occupied']  else f'{_B}NO {_RST}'
        light_s = f'{_G}ON {_RST}' if r['light_on']  else f'{_B}OFF{_RST}'
        ok_s    = f'{_G}OK{_RST}'  if r['ok']        else f'{_R}FAIL{_RST}'

        if r['occupied'] and r['light_on']:
            action_s = f'{_G}light kept ON{_RST}'
        elif not r['occupied'] and not r['light_on']:
            action_s = f'{_B}light kept OFF{_RST}'
        elif r['occupied'] and not r['light_on']:
            action_s = f'{_Y}turned light ON{_RST}'
        else:
            action_s = f'{_R}turned light OFF{_RST}'

        pri_colour = {
            'critical': _R,
            'high':     _Y,
            'normal':   _W,
        }.get(r['priority'], _W)

        sys.stdout.write(
            f'{r["wp"]:<28} '
            f'{pri_colour}{r["priority"]:<12}{_RST} '
            f'{occ_s} '
            f'{light_s} '
            f'{action_s:<20}  '
            f'{r["elapsed"]:>5.1f}s  [{ok_s}]\n'
        )
        sys.stdout.flush()

    def _print_sweep_summary(self, sweep_log: list[dict]):
        sep = '═' * 78
        total_energy = self._energy_cost
        lights_fixed  = sum(1 for r in sweep_log
                            if (not r['occupied'] and r['light_on'] is False
                                and r['ok']))
        failures = sum(1 for r in sweep_log if not r['ok'])

        sys.stdout.write(
            f'\n{"─"*78}\n'
            f'{_W}  Sweep complete.  '
            f'Waypoints visited: {len(sweep_log)}   '
            f'Failures: {_R if failures else _G}{failures}{_RST}   '
            f'Lights corrected: {_G}{lights_fixed}{_RST}\n'
            f'  Cumulative wasted energy: {_R}{total_energy:.4f} Wh{_RST}'
            f'  ({total_energy/1000:.6f} kWh)\n'
            f'{_W}{sep}{_RST}\n\n'
        )
        sys.stdout.flush()

    @staticmethod
    def _fallback_order(wp_names: list[str], critical_wp: str, high_wp: str) -> list[str]:
        others = [w for w in wp_names if w not in (critical_wp, high_wp)]
        return [critical_wp, high_wp] + others

    # ---------------------------------------------------------------  main loop
    def run(self):
        wp_names = list(WAYPOINTS.keys())
        try:
            while rclpy.ok():
                self._sweep_num += 1
                self._sweep_log  = []

                start_wp, critical_wp, high_wp = self.problem.setup()
                self._print_sweep_header(
                    self._sweep_num, start_wp, critical_wp, high_wp)

                plan_items = self._get_plan()
                order      = self._extract_waypoint_order(plan_items)
                if not order:
                    order = self._fallback_order(wp_names, critical_wp, high_wp)
                    self.get_logger().warning(
                        f'!!! Using fallback order: {" -> ".join(order)}')
                self.get_logger().info(f'>>> Waypoint order: {" -> ".join(order)}')

                sys.stdout.write(
                    f'{_C}  Plan order: {" → ".join(order)}{_RST}\n\n')
                sys.stdout.flush()

                for wp in order:
                    if wp == critical_wp:
                        priority = 'critical'
                    elif wp == high_wp:
                        priority = 'high'
                    else:
                        priority = 'normal'

                    result = self._visit(wp, priority)
                    self._sweep_log.append(result)
                    self._mark_visited(wp, critical_wp, high_wp)

                self._print_sweep_summary(self._sweep_log)
                self._reset_sweep(wp_names)
                time.sleep(1.0)

        except KeyboardInterrupt:
            pass


def main():
    rclpy.init()
    node = EnergyManager()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
