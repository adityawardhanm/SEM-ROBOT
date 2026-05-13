#!/usr/bin/env python3
# bt_navigate.py
# Navigate-leg of the behaviour tree.
# Sends a NavigateToPose goal to Nav2 for the current waypoint coords on
# the blackboard and waits for the result.
# github : adityawardhanm

import math

import py_trees
import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class NavigateToPoseBT(py_trees.behaviour.Behaviour):
    """Send the robot to (x, y) read from the blackboard via Nav2."""

    def __init__(self, name: str, node: rclpy.node.Node):
        super().__init__(name=name)
        self.node = node
        self._client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key='current_waypoint', access=py_trees.common.Access.READ)
        self.bb.register_key(key='current_coords', access=py_trees.common.Access.READ)

        self._goal_future = None
        self._result_future = None
        self._goal_handle = None
        self._sent = False

    def initialise(self) -> None:
        # New tick cycle for this leg - reset state.
        self._goal_future = None
        self._result_future = None
        self._goal_handle = None
        self._sent = False

    def _build_goal(self) -> NavigateToPose.Goal:
        x, y = self.bb.current_coords
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        # Identity orientation - Nav2 will plan to (x, y) with yaw 0.
        pose.pose.orientation.w = 1.0

        goal = NavigateToPose.Goal()
        goal.pose = pose
        return goal

    def update(self) -> py_trees.common.Status:
        if not self._sent:
            if not self._client.wait_for_server(timeout_sec=1.0):
                self.node.get_logger().warn('navigate_to_pose action server not available yet')
                return py_trees.common.Status.RUNNING

            wp_name = self.bb.current_waypoint
            self.node.get_logger().info(f'Navigating to {wp_name} {self.bb.current_coords}')
            self._goal_future = self._client.send_goal_async(self._build_goal())
            self._sent = True
            return py_trees.common.Status.RUNNING

        if self._goal_handle is None:
            if not self._goal_future.done():
                return py_trees.common.Status.RUNNING
            self._goal_handle = self._goal_future.result()
            if self._goal_handle is None or not self._goal_handle.accepted:
                self.node.get_logger().error('Nav2 rejected the goal')
                return py_trees.common.Status.FAILURE
            self._result_future = self._goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        if not self._result_future.done():
            return py_trees.common.Status.RUNNING

        result_wrapper = self._result_future.result()
        if result_wrapper is None:
            return py_trees.common.Status.FAILURE

        # status 4 == SUCCEEDED in action_msgs.GoalStatus
        if result_wrapper.status == 4:
            self.node.get_logger().info(f'Arrived at {self.bb.current_waypoint}')
            return py_trees.common.Status.SUCCESS

        self.node.get_logger().warn(f'Nav2 finished with status {result_wrapper.status}')
        return py_trees.common.Status.FAILURE

    def terminate(self, new_status: py_trees.common.Status) -> None:
        # Cancel any in-flight goal if we stop mid-flight (e.g. tree reset).
        if new_status == py_trees.common.Status.INVALID and self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:
                pass


def build_navigate_subtree(node: rclpy.node.Node) -> py_trees.behaviour.Behaviour:
    """Single-behaviour subtree wrapper - returned so the parent BT can plug it in."""
    return NavigateToPoseBT(name='Navigate', node=node)
