"""Unit tests for the walking pattern generator core (no ROS required).

The closed-loop tests simulate the single rigid body dynamics driven by the planned contact wrenches,
assuming that the swing feet track their setpoints perfectly."""

import numpy as np
import pytest
import qpsolvers

from wbc_ros.biped_walking_pattern_generator import (GRAVITY, Command, Params, PeriodicGait, RigidBodyState,
                                                     BipedWalkingPatternGenerator, matrix_to_quat, matrix_to_rpy,
                                                     quat_to_matrix, rot_z, rpy_to_matrix)

if not qpsolvers.available_solvers:
    pytest.skip("No QP solver backend available for qpsolvers", allow_module_level=True)
SOLVER = "quadprog" if "quadprog" in qpsolvers.available_solvers else qpsolvers.available_solvers[0]

MASS = 25.0
INERTIA = np.diag([1.5, 1.4, 0.2])
BODY_TO_COM = np.array([0.0, 0.0, -0.02])
FEET_Y = 0.09
BASE_HEIGHT = 0.68


def so3_exp(w):
    angle = np.linalg.norm(w)
    if angle < 1e-12:
        return np.eye(3)
    k = w / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def simulate(command_fn, duration, dt=0.01):
    pg = BipedWalkingPatternGenerator(Params(qp_solver=SOLVER, step_width=2 * FEET_Y), MASS, INERTIA, BODY_TO_COM)
    pos, R, v, w = np.array([0.0, 0.0, BASE_HEIGHT]), np.eye(3), np.zeros(3), np.zeros(3)
    feet = [RigidBodyState(np.array([0.0, FEET_Y, 0.0]), np.array([0, 0, 0, 1.0])),
            RigidBodyState(np.array([0.0, -FEET_Y, 0.0]), np.array([0, 0, 0, 1.0]))]
    base = lambda: RigidBodyState(pos.copy(), matrix_to_quat(R), v.copy(), w.copy())
    pg.reset(base(), feet)
    log = []
    for i in range(int(duration / dt)):
        t = i * dt
        out = pg.update(t, base(), feet, command_fn(t), lookahead=dt)
        assert out.mpc_success
        for leg in (0, 1):
            if not out.contacts[leg]:
                feet[leg] = RigidBodyState(out.feet[leg].position.copy(), out.feet[leg].orientation.copy())
        r = R @ BODY_TO_COM
        com, v_com = pos + r, v + np.cross(w, r)
        force, torque = np.zeros(3), np.zeros(3)
        for leg in (0, 1):
            if out.contacts[leg]:
                f = out.wrenches[leg, :3]
                force += f
                torque += np.cross(feet[leg].position - com, f) + out.wrenches[leg, 3:]
        I_w = R @ INERTIA @ R.T
        v_com = v_com + (force / MASS - [0, 0, GRAVITY]) * dt
        com = com + v_com * dt
        w = w + np.linalg.solve(I_w, torque - np.cross(w, I_w @ w)) * dt
        R = so3_exp(w * dt) @ R
        r = R @ BODY_TO_COM
        pos, v = com - r, v_com - np.cross(w, r)
        log.append(np.concatenate([[t], com, rot_z(matrix_to_rpy(R)[2]).T @ v_com, matrix_to_rpy(R),
                                   out.contacts]))
    return np.array(log)


def test_rotation_helpers():
    rpy = np.array([0.1, -0.2, 2.5])
    R = rpy_to_matrix(rpy)
    np.testing.assert_allclose(matrix_to_rpy(R), rpy, atol=1e-12)
    np.testing.assert_allclose(quat_to_matrix(matrix_to_quat(R)), R, atol=1e-12)


def test_gait():
    gait = PeriodicGait(0.5, 0.6)
    assert gait.in_contact(0.0, 0) and gait.in_contact(0.0, 1)       # Starts in double support
    assert gait.in_contact(0.1, 0) and not gait.in_contact(0.1, 1)   # Right foot swings first
    assert not gait.in_contact(0.35, 0) and gait.in_contact(0.35, 1)
    assert gait.time_to_touchdown(0.05, 1) == pytest.approx(0.2)


def test_standing():
    log = simulate(lambda t: None, 1.0)
    np.testing.assert_allclose(log[-1, 1:3], [0.0, 0.0], atol=1e-3)
    np.testing.assert_allclose(log[-1, 3], BASE_HEIGHT + BODY_TO_COM[2], atol=5e-3)


@pytest.mark.parametrize("cmd", [Command(vx=0.4), Command(vy=0.2), Command(vx=0.2, yaw_rate=0.4)])
def test_walking(cmd):
    log = simulate(lambda t: cmd, 4.0)
    np.testing.assert_allclose(log[-50:, 4:6].mean(axis=0), [cmd.vx, cmd.vy], atol=0.05)
    assert log[-1, 9] == pytest.approx(4.0 * cmd.yaw_rate, abs=0.15)
    assert np.abs(log[:, 7:9]).max() < 0.1                             # Roll and pitch stay small
    assert np.abs(log[:, 3] - (BASE_HEIGHT + BODY_TO_COM[2])).max() < 0.03


def test_walk_and_stop():
    log = simulate(lambda t: Command(vx=0.4) if t < 2.0 else Command(), 5.0)
    # Stepping in place: average velocity over one gait period is zero, position is held
    assert np.abs(log[-50:, 4:6].mean(axis=0)).max() < 0.05
    assert np.linalg.norm(log[-1, 1:3] - log[-150, 1:3]) < 0.05
    assert np.abs(log[:, 7:9]).max() < 0.1
