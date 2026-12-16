"""Closed-loop RCM check against the mock UR5e started by mock.launch.py.

Streams stamped TargetTipPose delta commands (receding horizon, as an input
device would) towards a list of tip goals, and records from RobotState:
  * tip tracking error at the end of each segment,
  * distance from the fixed reference pivot (robot_space_rcm_position) to the
    instrument shaft line (tool0 origin along the tool0 z axis), i.e. the RCM
    violation, over the whole run,
  * the shaft roll after a roll command.
Writes a CSV trace to $DEMO_OUTPUT_DIR (or a temporary directory) and prints
"[demo] mock RCM check: PASS|FAIL".
"""
import csv
import math
import os
import sys
import tempfile
import time
import uuid

import numpy as np
import rclpy
from rclpy.node import Node
from testbed_msgs.msg import RobotState, TargetTipPose

NAMESPACE = os.environ.get('DEMO_NAMESPACE', 'robot1')
TIP_TOLERANCE = 1.0e-3      # m, final tip error per segment
RCM_TOLERANCE = 1.0e-3      # m, max pivot-to-shaft distance during motion
ROLL_TOLERANCE = 0.02       # rad
# (dx, dy, dz, droll) goals relative to the initial tip, in metres / radians.
GOALS = [
    (0.010, 0.000, 0.000, 0.0),
    (0.010, 0.010, 0.000, 0.0),
    (0.000, 0.010, -0.010, 0.0),
    (0.000, 0.000, 0.000, 0.0),
    (0.000, 0.000, 0.000, 0.3),
]


def shaft_axis(quaternion):
    """Return the tool0 z axis in the base frame from a geometry_msgs quaternion."""
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def vec(point):
    return np.array([point.x, point.y, point.z])


class RcmDemo(Node):
    def __init__(self):
        super().__init__('rcm_demo')
        self.state = None
        self.publisher = self.create_publisher(TargetTipPose, f'/{NAMESPACE}/set_tip_pose', 10)
        self.create_subscription(RobotState, f'/{NAMESPACE}/robot_state', self.on_state, 10)
        self.source_id = f'rcm-demo-{uuid.uuid4().hex[:8]}'
        self.sequence = 0
        self.rows = []
        self.max_rcm_error = 0.0

    def on_state(self, msg):
        self.state = msg
        origin = vec(msg.robot_pose.position)
        axis = shaft_axis(msg.robot_pose.orientation)
        pivot = vec(msg.robot_space_rcm_position)
        offset = pivot - origin
        rcm_error = float(np.linalg.norm(offset - axis * offset.dot(axis)))
        self.max_rcm_error = max(self.max_rcm_error, rcm_error)
        tip = vec(msg.relative_tip_position)
        self.rows.append([time.monotonic(), *tip, rcm_error, msg.relative_pivot_rpy.x])

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send(self, delta, roll, horizon):
        self.sequence += 1
        command = TargetTipPose()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = f'{NAMESPACE}/base_link'
        command.target_delta_position.x, command.target_delta_position.y, command.target_delta_position.z = (
            float(value) for value in delta)
        command.target_delta_roll = float(roll)
        command.movement_time = horizon
        command.sequence = self.sequence
        command.source_id = self.source_id
        self.publisher.publish(command)

    def roll(self):
        return self.state.relative_pivot_rpy.x

    def move_to(self, goal, roll_goal, duration=3.0):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            delta = goal - vec(self.state.relative_tip_position)
            self.send(delta, roll_goal - self.roll(), 0.5)
            self.spin_for(0.1)
        self.spin_for(0.3)
        return float(np.linalg.norm(goal - vec(self.state.relative_tip_position)))


def main():
    rclpy.init()
    node = RcmDemo()
    deadline = time.monotonic() + 60.0
    while node.state is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.state is None:
        print('[demo] no RobotState received within 60 s')
        print('[demo] mock RCM check: FAIL')
        return 1
    node.spin_for(1.0)
    print(f'[demo] initial tip (base frame) = {vec(node.state.robot_space_tip_position).round(4).tolist()}, '
          f'pivot = {vec(node.state.robot_space_rcm_position).round(4).tolist()}')
    ok = True
    for index, (dx, dy, dz, droll) in enumerate(GOALS, start=1):
        goal = np.array([dx, dy, dz])
        error = node.move_to(goal, droll)
        roll_error = abs(node.roll() - droll)
        segment_ok = error < TIP_TOLERANCE and roll_error < ROLL_TOLERANCE
        ok &= segment_ok
        print(f'[demo] goal {index}: tip {(goal * 1000).round(1).tolist()} mm, roll {droll:.2f} rad -> '
              f'tip error {error * 1000:.3f} mm, roll {node.roll():.3f} rad '
              f'({"ok" if segment_ok else "FAIL"})')
    print(f'[demo] max RCM deviation over {len(node.rows)} state samples: {node.max_rcm_error * 1000:.4f} mm')
    ok &= node.max_rcm_error < RCM_TOLERANCE and math.isfinite(node.max_rcm_error)
    output_dir = os.environ.get('DEMO_OUTPUT_DIR') or tempfile.mkdtemp(prefix='rcm_demo_')
    os.makedirs(output_dir, exist_ok=True)
    trace = os.path.join(output_dir, 'rcm_trace.csv')
    with open(trace, 'w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['t', 'tip_dx', 'tip_dy', 'tip_dz', 'rcm_error', 'roll'])
        writer.writerows(node.rows)
    print(f'[demo] trace written to {trace}')
    print(f'[demo] mock RCM check: {"PASS" if ok else "FAIL"}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
