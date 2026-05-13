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

from plansys2_msgs.srv import (
    AddProblemGoal,
    AddProblemInstance,
    AddProblemPredicate,
    ClearProblem,
    GetPlan,
    RemoveProblemPredicate,
)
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
            RemoveProblemPredicate, '/problem_expert/remove_problem_predicate')

        self.get_logger().info('Waiting for /planner/get_plan ...')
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
        req = GetPlan.Request()
        future = self._planner.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        resp = future.result()
        if resp is None or not resp.success:
            self.get_logger().error('Planner returned no plan')
            return []
        return list(resp.plan.items)

    @staticmethod
    def _extract_waypoint_order(plan_items) -> list[str]:
        """Pull the destination wp from every visit_* action in plan order."""
        order = []
        for item in plan_items:
            action = item.action.strip().strip('()')
            tokens = action.split()
            if not tokens:
                continue
            verb = tokens[0]
            if verb in ('visit_critical', 'visit_high', 'visit_waypoint'):
                if len(tokens) >= 4:
                    order.append(tokens[3])
        return order

    # --------------------------------------------------------------- problem sync
    def _remove_pred(self, predicate: str) -> None:
        if not self._remove_predicate.wait_for_service(timeout_sec=2.0):
            return
        req = RemoveProblemPredicate.Request()
        if hasattr(req, 'predicate'):
            req.predicate = predicate
        future = self._remove_predicate.call_async(req)
        rclpy.spin_until_future_complete(self, future)

    def _mark_visited(self, wp: str, critical_wp: str, high_wp: str):
        self.problem._add_predicate(f'(visited {wp})')
        if wp == critical_wp:
            self._remove_pred('(critical_energy_active)')
            self._remove_pred(f'(critical_energy_at {wp})')
        if wp == high_wp:
            self._remove_pred('(high_energy_active)')
            self._remove_pred(f'(high_energy_at {wp})')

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
                    self.get_logger().error('Empty plan – aborting sweep')
                    time.sleep(2.0)
                    continue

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
