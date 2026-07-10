#!/usr/bin/env python3
"""
Kinesthetic teaching script for j2s7s300.

Connects to an already-running move_group via the MoveGroup action.
No MoveItPy instance — uses the action interface directly.

Workflow:
  1. Calls /set_torque_mode true  — arm goes compliant
  2. 's' + Enter to save current pose
  3. 'q' + Enter when done
  4. Calls /set_torque_mode false — arm returns to position control
  5. Plans and executes each saved pose via MoveGroup action

Requirements:
  - kinova_j2s7s300_moveit_config robot.launch.py running (use_gripper:=none)

Usage:
  source ~/gen2_ws/install/setup.bash
  python3 teach_and_play.py
"""

import math
import signal
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    JointConstraint,
    WorkspaceParameters,
    MoveItErrorCodes,
)
from builtin_interfaces.msg import Duration


JOINT_NAMES = [
    'joint_1', 'joint_2', 'joint_3',
    'joint_4', 'joint_5', 'joint_6', 'joint_7',
]

PLANNING_GROUP  = 'manipulator'
VELOCITY_SCALE  = 0.08
ACCEL_SCALE     = 0.05
PLANNING_TIME   = 10.0
# Joint position tolerance (rad) for goal constraint
JOINT_TOLERANCE = 0.01


class TeachNode(Node):
    def __init__(self):
        super().__init__('teach_and_play')
        self._positions = None
        self._lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', self._cb, 10)
        self._torque_client = self.create_client(SetBool, '/set_torque_mode')
        self._move_group_client = ActionClient(self, MoveGroup, '/move_action')

    def _cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINT_NAMES):
            with self._lock:
                self._positions = [pos[j] for j in JOINT_NAMES]

    def get_joints(self, timeout=3.0):
        with self._lock:
            self._positions = None
        deadline = time.time() + timeout
        while True:
            with self._lock:
                if self._positions is not None:
                    return list(self._positions)
            if time.time() > deadline:
                raise RuntimeError('Timed out waiting for /joint_states')
            time.sleep(0.05)

    def set_torque_mode(self, enable: bool, timeout=5.0) -> bool:
        if not self._torque_client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error('/set_torque_mode service not available!')
            return False
        req = SetBool.Request()
        req.data = enable
        future = self._torque_client.call_async(req)
        deadline = time.time() + timeout
        while not future.done():
            if time.time() > deadline:
                self.get_logger().error('set_torque_mode timed out!')
                return False
            time.sleep(0.05)
        res = future.result()
        if res.success:
            print(f'  {res.message}')
        else:
            print(f'  ERROR: {res.message}')
        return res.success

    def plan_and_execute(self, joint_positions: list, timeout=30.0) -> bool:
        if not self._move_group_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/move_action not available!')
            return False

        # Build joint constraints
        constraints = Constraints()
        for name, pos in zip(JOINT_NAMES, joint_positions):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = pos
            jc.tolerance_above = JOINT_TOLERANCE
            jc.tolerance_below = JOINT_TOLERANCE
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        # Build motion plan request
        request = MotionPlanRequest()
        request.group_name = PLANNING_GROUP
        request.goal_constraints = [constraints]
        request.num_planning_attempts = 5
        request.allowed_planning_time = PLANNING_TIME
        request.max_velocity_scaling_factor = VELOCITY_SCALE
        request.max_acceleration_scaling_factor = ACCEL_SCALE
        request.workspace_parameters = WorkspaceParameters()
        request.workspace_parameters.header.frame_id = 'link_base'
        request.workspace_parameters.min_corner.x = -2.0
        request.workspace_parameters.min_corner.y = -2.0
        request.workspace_parameters.min_corner.z = -2.0
        request.workspace_parameters.max_corner.x = 2.0
        request.workspace_parameters.max_corner.y = 2.0
        request.workspace_parameters.max_corner.z = 2.0

        # Build MoveGroup goal
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False

        print('  Planning and executing...')
        future = self._move_group_client.send_goal_async(goal)

        # Wait for goal acceptance
        deadline = time.time() + timeout
        while not future.done():
            if time.time() > deadline:
                print('  Timed out waiting for goal acceptance.')
                return False
            time.sleep(0.05)

        goal_handle = future.result()
        if not goal_handle.accepted:
            print('  Goal rejected by move_group.')
            return False

        print('  Goal accepted, executing trajectory...')
        result_future = goal_handle.get_result_async()

        while not result_future.done():
            if time.time() > deadline:
                print('  Timed out waiting for execution result.')
                goal_handle.cancel_goal_async()
                return False
            time.sleep(0.1)

        result = result_future.result().result
        code = result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            return True
        else:
            print(f'  MoveIt error code: {code}')
            return False


def main():
    rclpy.init(args=sys.argv)
    node = TeachNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    def shutdown(sig=None, frame=None):
        print('\nInterrupt — returning arm to position control...')
        node.set_torque_mode(False)
        executor.shutdown(wait=False)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, shutdown)

    # Wait for move_group
    print('Waiting for /move_action...')
    if not node._move_group_client.wait_for_server(timeout_sec=10.0):
        print('ERROR: /move_action not available. Is robot.launch.py running?')
        sys.exit(1)
    print('Connected to move_group.')

    # Read start position
    current = node.get_joints()
    print('Start (deg):', [f'{math.degrees(v):.1f}' for v in current])

    # Switch to compliant mode
    print()
    input('Press Enter to switch arm to COMPLIANT mode...')
    if not node.set_torque_mode(True):
        print('Failed to enable torque mode. Exiting.')
        shutdown()
        return

    # Teaching loop
    saved_poses = []
    print()
    print('Commands:')
    print('  s  — save current joint pose')
    print('  q  — done, play back saved poses')
    print()

    while True:
        cmd = input(f'[{len(saved_poses)} saved] > ').strip().lower()

        if cmd == 's':
            joints = node.get_joints()
            saved_poses.append(joints)
            print(f'  Saved pose {len(saved_poses)} (deg):',
                  [f'{math.degrees(v):.1f}' for v in joints])

        elif cmd == 'q':
            if not saved_poses:
                print('No poses saved — quitting.')
                node.set_torque_mode(False)
                shutdown()
            break

        else:
            print('  Type "s" to save or "q" to finish.')

    # Return to position control
    print()
    print(f'Returning to position control with {len(saved_poses)} saved pose(s).')
    if not node.set_torque_mode(False):
        print('WARNING: failed to switch back to position control!')
        shutdown()
        return

    time.sleep(0.5)

    # Plan and execute to each saved pose
    for i, pose in enumerate(saved_poses):
        print(f'\n--- Pose {i+1}/{len(saved_poses)} ---')
        print('Target (deg):', [f'{math.degrees(v):.1f}' for v in pose])

        confirm = input('Execute? [y/N] ').strip().lower()
        if confirm != 'y':
            print('Skipped.')
            continue

        result = node.plan_and_execute(pose)
        print('Done.' if result else 'FAILED.')

    print('\nAll poses done.')
    shutdown()


if __name__ == '__main__':
    main()