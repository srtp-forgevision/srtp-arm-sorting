"""Vertical Panda grasp poses for the transfer scenes."""

import math

import mujoco
import numpy as np


def arm_pose(model, radius, height):
    """Solve planar 2-DOF shoulder/elbow IK for radius and height (m), returning 7 Panda joint angles (rad) with vertical-down gripper."""
    scratch = mujoco.MjData(model)
    joints = np.array([model.joint(f"panda_joint{i}").qposadr[0] for i in range(1, 8)])
    hand = scratch.body("panda_hand")
    fingertip = np.array([0.0, 0.0, 0.1029])

    def forward(angles):
        shoulder, elbow = angles
        q = np.array([0, shoulder, 0, elbow, 0, shoulder - elbow, math.pi / 4])
        scratch.qpos[joints] = q
        mujoco.mj_kinematics(model, scratch)
        point = hand.xpos + hand.xmat.reshape(3, 3) @ fingertip
        return q, point[[0, 2]]

    angles = np.array([-0.35, -2.1])
    for _ in range(30):
        q, position = forward(angles)
        error = [radius, height] - position
        if np.linalg.norm(error) < 1e-7:
            return q
        eps = 1e-5
        jac = np.column_stack([(forward(angles + delta)[1] - position) / eps
                               for delta in np.eye(2) * eps])
        angles += np.clip(np.linalg.solve(jac, error), -0.2, 0.2)
    raise RuntimeError("The vertical grasp pose is outside the planned workspace.")
