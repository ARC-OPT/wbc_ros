"""Unit tests for the squat generator core (no ROS required)."""

import numpy as np
import pytest

from wbc_ros.squat_generator import SquatGenerator, SquatParams
from wbc_ros.biped_walking_pattern_generator import GRAVITY, RigidBodyState

MASS = 65.0


def make(amplitude=0.1, period=4.0, t0=10.0):
    sg = SquatGenerator(SquatParams(amplitude, period), MASS)
    base = RigidBodyState(np.array([-0.02, 0.0, 1.12]), np.array([0.0, 0.04, 0.0, 0.9992]))
    feet = [RigidBodyState(np.array([0.12, 0.11, 0.2]), np.array([0, 0, 0, 1.0])),
            RigidBodyState(np.array([0.12, -0.11, 0.2]), np.array([0, 0, 0, 1.0]))]
    sg.reset(t0, base, feet)
    return sg, base, feet


def test_trajectory():
    sg, base, feet = make()
    for tau, z in [(0.0, 1.12), (1.0, 1.07), (2.0, 1.02), (4.0, 1.12)]:
        out = sg.update(10.0 + tau, base.position)
        assert out.base.position[2] == pytest.approx(z)
        np.testing.assert_allclose(out.base.position[:2], base.position[:2])
        np.testing.assert_allclose(out.base.orientation, base.orientation)
        for leg in (0, 1):
            np.testing.assert_allclose(out.feet[leg].position, feet[leg].position)
    assert sg.update(10.0, base.position).base.linear_velocity[2] == pytest.approx(0.0)
    # Velocity and acceleration are consistent with the position (finite differences)
    h = 1e-5
    for tau in [0.3, 1.7, 3.1]:
        z = [sg.update(10.0 + tau + d, base.position).base for d in (-h, 0.0, h)]
        assert z[1].linear_velocity[2] == pytest.approx((z[2].position[2] - z[0].position[2]) / (2 * h), abs=1e-6)
        assert z[1].linear_acceleration[2] == pytest.approx(
            (z[2].position[2] - 2 * z[1].position[2] + z[0].position[2]) / h ** 2, abs=1e-3)


def test_wrenches_balance_com():
    sg, base, feet = make()
    com = np.array([0.07, 0.001, 1.32])
    for tau in [0.0, 0.7, 2.0]:
        out = sg.update(10.0 + tau, com)
        assert all(out.contacts)
        force = out.wrenches[:, :3].sum(axis=0)
        np.testing.assert_allclose(force, [0, 0, MASS * (GRAVITY + out.base.linear_acceleration[2])])
        moment = sum(np.cross(feet[leg].position - com, out.wrenches[leg, :3]) + out.wrenches[leg, 3:]
                     for leg in (0, 1))
        np.testing.assert_allclose(moment, 0.0, atol=1e-9)
        # Lateral offset of the feet is compensated by the force distribution, not by foot torques
        assert np.abs(out.wrenches[:, 3]).max() < 1e-9
        assert out.wrenches[0, 2] > out.wrenches[1, 2]                 # CoM slightly left


def test_invalid_params():
    with pytest.raises(ValueError):
        SquatGenerator(SquatParams(period=0.0), MASS)
