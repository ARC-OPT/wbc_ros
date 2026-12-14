"""Simple squat motion generator for bipeds (ROS independent core).

Computes the reference inputs of the whole-body controller (biped_controller.cpp) for a periodic squatting motion:
Both feet stay in contact at their poses measured at reset(), the base keeps its measured orientation and x-y
position and moves along the world z-axis:

    z(tau) = z0 - amplitude / 2 * (1 - cos(2 pi tau / period)),   tau = time since reset

i.e. the base starts at the measured height with zero velocity, reaches its lowest point (z0 - amplitude) after
half a period and returns to z0 after a full period.

The contact wrenches compensate gravity and the vertical acceleration of the motion. The total vertical force is
distributed between the feet with the lever rule (CoM position projected on the line between the feet), so that the
forces do not create a moment about the line between the feet. The remaining moment about the CoM (e.g. due to an
x-offset between CoM and feet) is compensated by foot torques, distributed proportionally to the normal forces.

Conventions as in biped_walking_pattern_generator.py: leg index 0 is left, 1 right, everything in world coordinates,
wrenches w.r.t. the foot frame origins (world aligned), quaternions (x, y, z, w).
"""

from dataclasses import dataclass

import numpy as np

from wbc_ros.biped_walking_pattern_generator import GRAVITY, LEFT, RIGHT, Output, RigidBodyState


@dataclass
class SquatParams:
    amplitude: float = 0.1            # Squat depth, i.e. max. downward displacement of the base [m]
    period: float = 4.0               # Duration of one squat (down and up) [s]


class SquatGenerator:

    def __init__(self, params: SquatParams, mass):
        if params.amplitude < 0.0 or params.period <= 0.0:
            raise ValueError("amplitude must be >= 0 and period > 0")
        self.p = params
        self.mass = mass
        self.initialized = False

    def reset(self, t, base: RigidBodyState, feet: list):
        """Latch the measured base pose and feet poses at time t (call once before update)."""
        self.t0 = t
        self.base0 = RigidBodyState(np.array(base.position, dtype=float), np.array(base.orientation, dtype=float))
        self.feet0 = [RigidBodyState(np.array(f.position, dtype=float), np.array(f.orientation, dtype=float))
                      for f in feet]
        self.initialized = True

    def height_offset(self, t):
        """Vertical displacement of the base w.r.t. its initial height: (position, velocity, acceleration)."""
        w = 2.0 * np.pi / self.p.period
        tau = t - self.t0
        a = 0.5 * self.p.amplitude
        return -a * (1.0 - np.cos(w * tau)), -a * w * np.sin(w * tau), -a * w * w * np.cos(w * tau)

    def update(self, t, com):
        """Compute the WBC references at time t.
        com: Measured (or estimated) CoM position in world coordinates, used to compute the feet torques
        """
        assert self.initialized, "Call reset() first"
        dz, vz, az = self.height_offset(t)
        base = RigidBodyState(
            position=self.base0.position + np.array([0.0, 0.0, dz]),
            orientation=self.base0.orientation.copy(),
            linear_velocity=np.array([0.0, 0.0, vz]),
            linear_acceleration=np.array([0.0, 0.0, az]))
        feet = [RigidBodyState(f.position.copy(), f.orientation.copy()) for f in self.feet0]

        # The CoM moves (approximately) with the base, its vertical acceleration is az
        com = np.asarray(com)
        f_total = self.mass * (GRAVITY + az)
        p_l, p_r = feet[LEFT].position, feet[RIGHT].position
        d = (p_l - p_r)[:2]
        ratio = np.clip(np.dot(com[:2] - p_r[:2], d) / np.dot(d, d), 0.0, 1.0) if np.dot(d, d) > 1e-12 else 0.5
        wrenches = np.zeros((2, 6))
        wrenches[LEFT, 2], wrenches[RIGHT, 2] = ratio * f_total, (1.0 - ratio) * f_total
        torque = -sum(np.cross(feet[leg].position - com, wrenches[leg, :3]) for leg in (LEFT, RIGHT))
        for leg in (LEFT, RIGHT):
            wrenches[leg, 3:] = torque * (wrenches[leg, 2] / f_total if f_total > 0.0 else 0.5)
        return Output(base, feet, [True, True], wrenches)
