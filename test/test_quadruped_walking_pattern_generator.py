"""Unit tests for the quadruped walking pattern generator core (no ROS required).

The closed-loop tests simulate the single rigid body dynamics driven by the planned contact forces,
assuming that the swing feet track their setpoints perfectly."""

import numpy as np
import pytest
import qpsolvers

from wbc_ros.quadruped_walking_pattern_generator import (BL, BR, FL, FR, GAITS, LEGS, Params, PeriodicGait,
                                                         QuadrupedWalkingPatternGenerator)
from wbc_ros.biped_walking_pattern_generator import (GRAVITY, Command, RigidBodyState, matrix_to_quat, matrix_to_rpy,
                                                     rot_z, wrap_to_pi)

if not qpsolvers.available_solvers:
    pytest.skip("No QP solver backend available for qpsolvers", allow_module_level=True)
SOLVER = "quadprog" if "quadprog" in qpsolvers.available_solvers else qpsolvers.available_solvers[0]

# Roughly a Unitree Go2
MASS = 15.0
INERTIA = np.diag([0.1, 0.25, 0.3])
BODY_TO_COM = np.array([0.01, 0.0, -0.01])
FEET_XY = {FR: (0.19, -0.14), FL: (0.19, 0.14), BR: (-0.19, -0.14), BL: (-0.19, 0.14)}
BASE_HEIGHT = 0.3


def so3_exp(w):
    angle = np.linalg.norm(w)
    if angle < 1e-12:
        return np.eye(3)
    k = w / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def simulate(command_fn, duration, dt=0.01, params=None):
    pg = QuadrupedWalkingPatternGenerator(params or Params(qp_solver=SOLVER), MASS, INERTIA, BODY_TO_COM)
    pos, R, v, w = np.array([0.0, 0.0, BASE_HEIGHT]), np.eye(3), np.zeros(3), np.zeros(3)
    feet = [RigidBodyState(np.array([*FEET_XY[leg], 0.0]), np.array([0, 0, 0, 1.0])) for leg in LEGS]
    base = lambda: RigidBodyState(pos.copy(), matrix_to_quat(R), v.copy(), w.copy())
    pg.reset(base(), feet)
    log = []
    for i in range(int(duration / dt)):
        t = i * dt
        out = pg.update(t, base(), feet, command_fn(t), lookahead=dt)
        assert out.mpc_success
        assert np.all(out.wrenches[:, 3:] == 0.0)
        for leg in LEGS:
            if not out.contacts[leg]:
                assert np.all(out.wrenches[leg] == 0.0)
                feet[leg] = RigidBodyState(out.feet[leg].position.copy(), out.feet[leg].orientation.copy())
        r = R @ BODY_TO_COM
        com, v_com = pos + r, v + np.cross(w, r)
        force, torque = np.zeros(3), np.zeros(3)
        for leg in LEGS:
            if out.contacts[leg]:
                f = out.wrenches[leg, :3]
                force += f
                torque += np.cross(feet[leg].position - com, f)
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


def test_trot_gait():
    gait = PeriodicGait(0.5, 0.6, GAITS["trot"])
    assert all(gait.in_contact(0.0, leg) for leg in LEGS)                     # Starts with all feet in contact
    # At t = 0.1: FL and BR (offset 0.5) are in swing, FR and BL in stance
    assert gait.in_contact(0.1, FR) and gait.in_contact(0.1, BL)
    assert not gait.in_contact(0.1, FL) and not gait.in_contact(0.1, BR)
    # At t = 0.35: the other diagonal pair swings
    assert not gait.in_contact(0.35, FR) and not gait.in_contact(0.35, BL)
    assert gait.in_contact(0.35, FL) and gait.in_contact(0.35, BR)
    assert gait.time_to_touchdown(0.05, FL) == pytest.approx(0.2)


def test_standing():
    log = simulate(lambda t: None, 1.0)
    assert log[:, 10:14].all()                                               # Never lifts a foot
    np.testing.assert_allclose(log[-1, 1:3], [BODY_TO_COM[0], 0.0], atol=1e-3)
    np.testing.assert_allclose(log[-1, 3], BASE_HEIGHT + BODY_TO_COM[2], atol=5e-3)


@pytest.mark.parametrize("cmd", [Command(vx=0.5), Command(vx=-0.3), Command(vy=0.2),
                                 Command(vx=0.3, yaw_rate=0.5), Command(yaw_rate=0.8)])
def test_trotting(cmd):
    log = simulate(lambda t: cmd, 4.0)
    np.testing.assert_allclose(log[-50:, 4:6].mean(axis=0), [cmd.vx, cmd.vy], atol=0.05)
    assert wrap_to_pi(log[-1, 9] - 4.0 * cmd.yaw_rate) == pytest.approx(0.0, abs=0.15)
    assert np.abs(log[:, 7:9]).max() < 0.1                                  # Roll and pitch stay small
    assert np.abs(log[:, 3] - (BASE_HEIGHT + BODY_TO_COM[2])).max() < 0.03


def test_walk_and_stop():
    log = simulate(lambda t: Command(vx=0.5) if t < 2.0 else Command(), 5.0)
    # Stepping in place: average velocity over one gait period is zero, position is held
    assert np.abs(log[-50:, 4:6].mean(axis=0)).max() < 0.05
    assert np.linalg.norm(log[-1, 1:3] - log[-150, 1:3]) < 0.05
    assert np.abs(log[:, 7:9]).max() < 0.1


def test_body_height_and_pitch_command():
    log = simulate(lambda t: Command(base_height=0.25, pitch=0.1), 2.0)
    assert log[-1, 3] == pytest.approx(0.25 + BODY_TO_COM[2], abs=0.01)
    assert log[-1, 8] == pytest.approx(0.1, abs=0.02)


def test_static_walk_gait():
    params = Params(qp_solver=SOLVER, phase_offsets=np.array(GAITS["walk"]), duty_factor=0.8, gait_period=1.0)
    log = simulate(lambda t: Command(vx=0.2), 5.0, params=params)
    assert log[:, 10:14].sum(axis=1).min() >= 3                              # Never fewer than three feet in contact
    np.testing.assert_allclose(log[-100:, 4].mean(), 0.2, atol=0.05)
    assert np.abs(log[:, 7:9]).max() < 0.1


def test_step_width():
    """Footholds use the commanded step width instead of the (narrower) stance at activation."""
    params = Params(qp_solver=SOLVER, step_width=0.36)
    pg = QuadrupedWalkingPatternGenerator(params, MASS, INERTIA, BODY_TO_COM)
    base = RigidBodyState(np.array([0.0, 0.0, BASE_HEIGHT]), np.array([0, 0, 0, 1.0]))
    feet = [RigidBodyState(np.array([*FEET_XY[leg], 0.0]), np.array([0, 0, 0, 1.0])) for leg in LEGS]
    pg.reset(base, feet)
    for leg in LEGS:
        assert pg.nominal_offsets[leg][1] == pytest.approx(0.18 if leg in (FL, BL) else -0.18)
        assert pg.nominal_offsets[leg][0] == pytest.approx(FEET_XY[leg][0] - BODY_TO_COM[0])
    # Closed loop: after a few steps in place, the feet are at the commanded width and the robot stays stable
    log = simulate(lambda t: None, 0.1, params=params)
    assert log[:, 10:14].all()                                               # Standing: feet do not move
    pg.update(0.0, base, feet, Command())
    for t in np.arange(0.0, 0.5, 0.01):
        out = pg.update(t, base, feet, Command())
        for leg in LEGS:
            if not out.contacts[leg]:
                assert pg.swing_target[leg][1] == pytest.approx(0.18 if leg in (FL, BL) else -0.18, abs=1e-6)
    log = simulate(lambda t: Command(vx=0.3), 3.0, params=params)
    np.testing.assert_allclose(log[-50:, 4], 0.3, atol=0.05)
    assert np.abs(log[:, 7:9]).max() < 0.1
