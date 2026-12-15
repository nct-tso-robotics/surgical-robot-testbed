"""Offline closed-loop check of the ROS-free rcm_solvers Python bindings.

Runs the UR5e JointSolver in a simple kinematic simulation (joint velocities
integrated at 100 Hz, pose from the bindings' forward kinematics) and checks
that a 10 mm tip displacement is reached while the pivot stays on the shaft.
"""
import sys

import numpy as np
import pyrcm_solvers as rs

TIP_LOCAL = np.array([0.0, 0.0, 0.3])
PIVOT_LOCAL = np.array([0.0, 0.0, 0.1])
Q0 = [0.1, -1.2, -1.1, -1.4, 1.3, 0.2]  # mock_ur5e.urdf initial joints
DT = 0.01


def quaternion(rotation):
    w = np.sqrt(max(0.0, 1.0 + np.trace(rotation))) / 2.0
    x = np.copysign(np.sqrt(max(0.0, 1 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2])) / 2, rotation[2, 1] - rotation[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - rotation[0, 0] + rotation[1, 1] - rotation[2, 2])) / 2, rotation[0, 2] - rotation[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - rotation[0, 0] - rotation[1, 1] + rotation[2, 2])) / 2, rotation[1, 0] - rotation[0, 1])
    return rs.Quaterniond(w, x, y, z)


def pose_of(kinematics, joints):
    transform = np.asarray(kinematics.calculateFK(list(joints)))
    pose = rs.RobotPose()
    pose.position = transform[:3, 3]
    pose.orientation = quaternion(transform[:3, :3])
    return pose, transform


def main():
    solver = rs.JointSolver(rs.RobotType.UR5E)
    solver.setLocalTipPoint(TIP_LOCAL)
    solver.setLocalPivotPoint(PIVOT_LOCAL)
    kinematics = solver.getRobotKinematics()
    joints = np.array(Q0)
    velocities = np.zeros(6)
    pose, transform = pose_of(kinematics, joints)
    tip0 = transform[:3, :3] @ TIP_LOCAL + transform[:3, 3]
    pivot = transform[:3, :3] @ PIVOT_LOCAL + transform[:3, 3]
    solver.starting(pose)
    delta = np.array([0.0, 0.01, -0.005])
    solver.updateTargetPose(delta, 0.0, 1.0)
    max_rcm = 0.0
    for step in range(200):
        command = np.asarray(solver.update(pose, list(joints), list(velocities), step * DT, DT))
        velocities = command[:6]
        joints = joints + velocities * DT
        pose, transform = pose_of(kinematics, joints)
        origin, axis = transform[:3, 3], transform[:3, 2]
        offset = pivot - origin
        max_rcm = max(max_rcm, float(np.linalg.norm(offset - axis * offset.dot(axis))))
    tip = transform[:3, :3] @ TIP_LOCAL + transform[:3, 3]
    error = float(np.linalg.norm(tip - tip0 - delta))
    print(f'[solver] JointSolver offline: commanded {(delta * 1000).tolist()} mm, '
          f'tip error {error * 1000:.3f} mm, max RCM deviation {max_rcm * 1000:.4f} mm')
    ok = error < 1e-3 and max_rcm < 1e-3
    print(f'[solver] {"OK" if ok else "FAILED"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
