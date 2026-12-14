"""Simple walking pattern generator for quadrupeds (ROS independent core).

The pattern generator computes the reference inputs of the whole-body controller (quadruped_controller.cpp):
CoM/base trajectory, feet trajectories, contact states and contact forces. It is the quadruped counterpart of
biped_walking_pattern_generator.py and consists of

 * a periodic gait with configurable phase offsets per leg (default: trot),
 * a Raibert-style foothold planner relative to the nominal (hip) foot positions,
 * a swing foot trajectory (cubic Bezier curves),
 * a convex MPC based on the single rigid body dynamics (SRBD) model with point contacts, see
   Di Carlo et al., "Dynamic Locomotion in the MIT Cheetah 3 Through Convex Model-Predictive Control", IROS 2018.

Conventions:
 * Leg indices follow quadruped_controller.cpp: 0 front right, 1 front left, 2 back right, 3 back left.
 * All positions, velocities and forces are expressed in world coordinates.
 * Contacts are point contacts: the contact wrenches have zero torque.
 * Quaternions are given as (x, y, z, w), Euler angles as (roll, pitch, yaw) with R = Rz(yaw) Ry(pitch) Rx(roll).
"""

from dataclasses import dataclass, field

import numpy as np
import qpsolvers

from wbc_ros.biped_walking_pattern_generator import (GRAVITY, Command, RigidBodyState, bezier, matrix_to_quat,
                                                     matrix_to_rpy, quat_to_matrix, rot_z, rpy_to_matrix,
                                                     skew, swing_trajectory, wrap_to_pi)

FR, FL, BR, BL = 0, 1, 2, 3
LEGS = (FR, FL, BR, BL)
N_LEGS = 4

# Fraction of the swing phase after which the swing target is frozen (avoids jumps of the foot before touchdown)
_FREEZE_SWING_TARGET = 0.75

GAITS = {
    "trot":  [0.0, 0.5, 0.5, 0.0],     # Diagonal pairs (FR+BL, FL+BR)
    "pace":  [0.0, 0.5, 0.0, 0.5],     # Lateral pairs (FR+BR, FL+BL)
    "bound": [0.0, 0.0, 0.5, 0.5],     # Front pair, back pair
    "walk":  [0.0, 0.5, 0.75, 0.25],   # Four beat: FR, BL, FL, BR (use duty_factor >= 0.75)
}


# ---------------------------------------------------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------------------------------------------------

@dataclass
class Params:
    gait_period: float = 0.5          # Duration of one gait cycle [s]
    duty_factor: float = 0.6          # Fraction of the gait cycle a foot is in contact
    phase_offsets: np.ndarray = field(default_factory=lambda: np.array(GAITS["trot"]))  # [FR, FL, BR, BL]
    swing_height: float = 0.08        # Apex height of the swing foot above the lift-off position [m]
    step_width: float = 0.0           # Lateral distance between left and right footholds [m], <= 0: stance at reset
    raibert_gain: float = 0.1         # Velocity feedback gain of the Raibert heuristic [s]
    track_reference: bool = True      # Body setpoint (pose, velocity) from the reference instead of the MPC prediction
    max_foot_offset: float = 0.15     # Max. horizontal distance between foothold and nominal foot position [m]
    mpc_horizon: int = 10             # Number of MPC prediction steps
    mpc_dt: float = 0.05              # Time step of the MPC prediction [s]
    # (roll, pitch, yaw, x, y, z, wx, wy, wz, vx, vy, vz) of the CoM
    state_weights: np.ndarray = field(default_factory=lambda: np.array(
        [20., 20., 5., 10., 10., 40., 1., 1., 1., 10., 10., 5.]))
    # (fx, fy, fz), applied to all feet
    input_weights: np.ndarray = field(default_factory=lambda: np.array([1e-6, 1e-6, 1e-6]))
    mu: float = 0.6                   # Friction coefficient
    qp_solver: str = "quadprog"       # Any QP solver supported by qpsolvers


@dataclass
class Output:
    base: RigidBodyState
    feet: list                        # [FR, FL, BR, BL] RigidBodyState
    contacts: list                    # [FR, FL, BR, BL] bool
    wrenches: np.ndarray              # 4 x 6: (force, torque) per foot, torque is always zero (point contacts)
    mpc_success: bool = True


# ---------------------------------------------------------------------------------------------------------------------
# Gait
# ---------------------------------------------------------------------------------------------------------------------

class PeriodicGait:
    """Periodic gait with a phase offset per leg. A leg is in contact in the first `duty_factor` fraction of its
    cycle. With the default trot offsets and duty_factor >= 0.5, all feet are in contact at t = 0."""

    def __init__(self, period, duty_factor, phase_offsets):
        assert period > 0.0 and 0.0 < duty_factor < 1.0
        assert len(phase_offsets) == N_LEGS
        self.period = period
        self.duty = duty_factor
        self.offsets = np.asarray(phase_offsets, dtype=float)
        self.swing_duration = (1.0 - duty_factor) * period
        self.stance_duration = duty_factor * period

    def phase(self, t, leg):
        return (t / self.period + self.offsets[leg]) % 1.0

    def in_contact(self, t, leg):
        return self.phase(t, leg) < self.duty

    def swing_progress(self, t, leg):
        return np.clip((self.phase(t, leg) - self.duty) / (1.0 - self.duty), 0.0, 1.0)

    def time_to_touchdown(self, t, leg):
        """Time until the end of the current swing phase (only meaningful if the leg is in swing)."""
        return (1.0 - self.phase(t, leg)) * self.period

    def time_since_touchdown(self, t, leg):
        """Time since the begin of the current stance phase (only meaningful if the leg is in contact)."""
        return self.phase(t, leg) * self.period


# ---------------------------------------------------------------------------------------------------------------------
# Single rigid body MPC
# ---------------------------------------------------------------------------------------------------------------------

class SrbdMpc:
    """Convex MPC with the single rigid body dynamics model and point contacts.

    State x = (roll, pitch, yaw, com position, angular velocity, com velocity) in R^12 (world frame),
    input u = (f_FR, f_FL, f_BR, f_BL) in R^12 (world frame contact forces).
    The dynamics are linearized around the reference yaw angle and discretized with explicit Euler:

        x_{k+1} = A_k x_k + B_k u_k + d

    The QP is condensed, i.e. the states are eliminated and only the forces of the feet in contact remain as
    optimization variables. Each contact force is constrained by a friction pyramid and normal force bounds.
    """

    NX, NU = 12, 3 * N_LEGS

    def __init__(self, mass, inertia, params: Params):
        self.mass = mass
        self.inertia = inertia                  # Rotational inertia at the CoM, base frame
        self.N = params.mpc_horizon
        self.dt = params.mpc_dt
        self.q_diag = np.tile(np.asarray(params.state_weights, dtype=float), self.N)
        self.r_diag = np.tile(np.asarray(params.input_weights, dtype=float), N_LEGS * self.N)
        self.f_max = 1.5 * mass * GRAVITY        # Max. normal force per foot
        self.solver = params.qp_solver
        mu = params.mu
        # Friction pyramid C f_local <= 0, f_local in the yaw-aligned frame
        self.C_local = np.array([[1, 0, -mu], [-1, 0, -mu], [0, 1, -mu], [0, -1, -mu]], dtype=float)

    def solve(self, x0, x_ref, yaws, com_traj, feet_traj, contacts):
        """
        x0:        Current state (12)
        x_ref:     Reference states x_1..x_N (N x 12)
        yaws:      Reference yaw angles at the stages 0..N-1 (N), used for linearization
        com_traj:  CoM positions at the stages 0..N-1 (N x 3), used to compute the lever arms of the contact forces
        feet_traj: Foot positions at the stages 0..N-1 (N x 4 x 3)
        contacts:  Contact states at the stages 0..N-1 (N x 4)
        Returns the optimal inputs (N x 12) and predicted states x_1..x_N (N x 12), or (None, None) on failure.
        """
        N, nx, nu, dt = self.N, self.NX, self.NU, self.dt

        # Condensing: X = Sx x0 + Su U + Sd
        Sx = np.zeros((N * nx, nx))
        Su = np.zeros((N * nx, N * nu))
        Sd = np.zeros(N * nx)
        Phi, G, c = np.eye(nx), np.zeros((nx, N * nu)), np.zeros(nx)
        d = np.zeros(nx)
        d[11] = -GRAVITY * dt
        for k in range(N):
            Rz = rot_z(yaws[k])
            A = np.eye(nx)
            A[0:3, 6:9] = dt * Rz.T              # Euler angle rates (small roll/pitch approximation)
            A[3:6, 9:12] = dt * np.eye(3)
            B = np.zeros((nx, nu))
            I_inv = np.linalg.inv(Rz @ self.inertia @ Rz.T)
            for leg in LEGS:
                if contacts[k][leg]:
                    r = feet_traj[k][leg] - com_traj[k]
                    B[6:9, 3 * leg:3 * leg + 3] = dt * I_inv @ skew(r)
                    B[9:12, 3 * leg:3 * leg + 3] = dt / self.mass * np.eye(3)
            Phi = A @ Phi
            G = A @ G
            G[:, k * nu:(k + 1) * nu] += B
            c = A @ c + d
            Sx[k * nx:(k + 1) * nx] = Phi
            Su[k * nx:(k + 1) * nx] = G
            Sd[k * nx:(k + 1) * nx] = c

        # Only the forces of feet in contact are optimization variables
        active = np.repeat(np.asarray(contacts, dtype=bool).reshape(-1), 3)
        if not active.any():
            return None, None
        Su_a = Su[:, active]

        # Cost: (X - X_ref)^T Q (X - X_ref) + U^T R U
        err0 = Sx @ x0 + Sd - np.asarray(x_ref).reshape(-1)
        P = Su_a.T @ (self.q_diag[:, None] * Su_a) + np.diag(self.r_diag[active])
        q = Su_a.T @ (self.q_diag * err0)

        # Friction constraints and bounds
        n_feet = int(active.sum()) // 3
        G_ineq = np.zeros((4 * n_feet, 3 * n_feet))
        lb = np.full(3 * n_feet, -self.f_max)
        ub = np.full(3 * n_feet, self.f_max)
        i = 0
        for k in range(N):
            Rz_T = rot_z(yaws[k]).T
            for leg in LEGS:
                if contacts[k][leg]:
                    G_ineq[4 * i:4 * (i + 1), 3 * i:3 * i + 3] = self.C_local @ Rz_T
                    lb[3 * i + 2] = 0.0
                    i += 1

        u_a = qpsolvers.solve_qp(0.5 * (P + P.T), q, G_ineq, np.zeros(G_ineq.shape[0]), lb=lb, ub=ub,
                                 solver=self.solver)
        if u_a is None:
            return None, None
        U = np.zeros(N * nu)
        U[active] = u_a
        X = Sx @ x0 + Su @ U + Sd
        return U.reshape(N, nu), X.reshape(N, nx)


# ---------------------------------------------------------------------------------------------------------------------
# Pattern generator
# ---------------------------------------------------------------------------------------------------------------------

class QuadrupedWalkingPatternGenerator:
    """Combines gait, Raibert foothold planner, swing trajectories and SRBD-MPC.

    The robot stands (all feet in contact) until the first command is received, afterwards it steps continuously.
    While standing, the reference is the body pose measured at reset() (CoM position, roll, pitch, yaw, height).
    If the commanded linear (angular) velocity is zero, the CoM position (yaw angle) is held at the value latched
    when the robot stopped, otherwise the reference is integrated from the current state.
    """

    def __init__(self, params: Params, mass, inertia, body_to_com):
        self.p = params
        self.mass = mass
        self.inertia = np.asarray(inertia)
        self.body_to_com = np.asarray(body_to_com)
        self.gait = PeriodicGait(params.gait_period, params.duty_factor, params.phase_offsets)
        self.mpc = SrbdMpc(mass, self.inertia, params)
        self.initialized = False

    def set_mass_properties(self, inertia, body_to_com):
        """Update the SRBD model, e.g. computed from the actual joint configuration (call before reset()).
        inertia: Rotational inertia at the CoM (base frame), body_to_com: CoM position in the base frame"""
        self.inertia = np.asarray(inertia)
        self.body_to_com = np.asarray(body_to_com)
        self.mpc.inertia = self.inertia

    def reset(self, base: RigidBodyState, feet: list):
        """Initialize from the measured floating base and feet states [FR, FL, BR, BL] (call once before update)."""
        assert len(feet) == N_LEGS
        R = quat_to_matrix(base.orientation)
        roll, pitch, yaw = matrix_to_rpy(R)
        self.initial_base_height = base.position[2]
        self.ground_z = np.mean([f.position[2] for f in feet])
        com = base.position + R @ self.body_to_com
        self.hold_xy = com[:2].copy()
        # Nominal stance: Horizontal offset of each foot relative to the CoM at activation (yaw-aligned frame).
        # Footholds are planned relative to these, which keeps the stance the robot was standing in
        self.nominal_offsets = [rot_z(yaw).T @ np.array([*(f.position - com)[:2], 0.0]) for f in feet]
        if self.p.step_width > 0.0:
            # Override the lateral offsets, centered around the stance at activation
            center_y = np.mean([o[1] for o in self.nominal_offsets])
            for leg in LEGS:
                side = 1.0 if leg in (FL, BL) else -1.0
                self.nominal_offsets[leg][1] = center_y + side * 0.5 * self.p.step_width
        self.initial_roll, self.initial_pitch = roll, pitch
        self.hold_yaw = yaw
        self.gait_start = None
        self.prev_contacts = [True] * N_LEGS
        self.swing_start = [None] * N_LEGS    # Position at lift-off
        self.swing_target = [None] * N_LEGS   # Position at touchdown
        self.initialized = True

    # -- References ------------------------------------------------------------------------------------------------

    def _reference(self, tau):
        """Reference CoM position, yaw and CoM velocity at time tau (relative to now)."""
        v_b, w = self.v_cmd_body, self.yaw_rate
        yaw0 = self.ref_yaw0
        if abs(w) < 1e-6:
            dxy = rot_z(yaw0)[:2, :2] @ v_b * tau
        else:
            s0, c0 = np.sin(yaw0), np.cos(yaw0)
            s1, c1 = np.sin(yaw0 + w * tau), np.cos(yaw0 + w * tau)
            dxy = np.array([[s1 - s0, c1 - c0], [c0 - c1, s1 - s0]]) @ v_b / w
        yaw = yaw0 + w * tau
        com = np.array([*(self.ref_xy0 + dxy), self.com_height])
        vel = np.array([*(rot_z(yaw)[:2, :2] @ v_b), 0.0])
        return com, yaw, vel

    def _foothold(self, leg, tau_td, v_meas=None):
        """Raibert heuristic: foothold of `leg` for a touchdown at time tau_td (relative to now).
        With v_meas, the velocity feedback term is added. The result is clamped around the nominal foot position."""
        com, yaw, v_ref = self._reference(tau_td)
        com = com + self.com_shift  # Predicted CoM motion, starting at the measured CoM
        Rz = rot_z(yaw)
        nominal = com + Rz @ self.nominal_offsets[leg]
        p = nominal + 0.5 * self.gait.stance_duration * v_ref
        if v_meas is not None:
            p += self.p.raibert_gain * (v_meas - self.v_cmd_world)
        # Centrifugal term for turning
        p += 0.5 * np.sqrt(self.com_height / GRAVITY) * np.cross(v_ref, [0.0, 0.0, self.yaw_rate])
        d = (p - nominal)[:2]
        n = np.linalg.norm(d)
        if n > self.p.max_foot_offset:
            d *= self.p.max_foot_offset / n
        p = np.array([*(nominal[:2] + d), self.ground_z])
        return p

    def _planned_foot_position(self, leg, t_gait, tau, walking, feet_pos):
        """Position of a foot that is in contact at time tau (relative to now)."""
        if not walking:
            return feet_pos[leg]
        tau_td = tau - self.gait.time_since_touchdown(t_gait + tau, leg)  # Touchdown of this stance phase
        if tau_td <= 1e-9:
            return feet_pos[leg]                                          # Current stance phase
        if self.swing_target[leg] is not None and \
                tau_td < self.gait.time_to_touchdown(t_gait, leg) + 0.5 * self.gait.period:
            return self.swing_target[leg]                                 # End of the current swing phase
        return self._foothold(leg, tau_td)                                # Future footholds

    # -- Main update -----------------------------------------------------------------------------------------------

    def update(self, t, base: RigidBodyState, feet: list, cmd: Command = None, lookahead=0.005):
        """Compute the WBC references at time t.
        base:      Measured floating base state (world frame)
        feet:      Measured feet states [FR, FL, BR, BL] (world frame)
        cmd:       Latest command, None if no command has been received yet (robot keeps standing)
        lookahead: Time offset of the returned CoM setpoint, typically the control period [s]
        """
        assert self.initialized, "Call reset() first"
        p, gait = self.p, self.gait
        if cmd is None:
            cmd = Command()
        elif self.gait_start is None:
            self.gait_start = t
        walking = self.gait_start is not None
        t_gait = t - self.gait_start if walking else 0.0

        # Measured CoM state
        R = quat_to_matrix(base.orientation)
        rpy = matrix_to_rpy(R)
        r_com = R @ self.body_to_com
        com = base.position + r_com
        omega = np.asarray(base.angular_velocity)
        v_com = base.linear_velocity + np.cross(omega, r_com)
        feet_pos = [np.asarray(f.position) for f in feet]

        # Command and reference origin (hold position/yaw if the respective command is zero)
        base_height = cmd.base_height if cmd.base_height > 0.0 else self.initial_base_height
        ref_roll, ref_pitch = self.initial_roll + cmd.roll, self.initial_pitch + cmd.pitch
        self.com_height = base_height + (rpy_to_matrix([ref_roll, ref_pitch, 0.0]) @ self.body_to_com)[2]
        self.v_cmd_body = np.array([cmd.vx, cmd.vy])
        self.yaw_rate = cmd.yaw_rate
        self.v_cmd_world = np.array([*(rot_z(rpy[2])[:2, :2] @ self.v_cmd_body), 0.0])
        if np.linalg.norm(self.v_cmd_body) < 1e-3:
            self.ref_xy0 = self.hold_xy
        else:
            self.ref_xy0 = self.hold_xy = com[:2].copy()
        if abs(self.yaw_rate) < 1e-3:
            self.ref_yaw0 = rpy[2] + wrap_to_pi(self.hold_yaw - rpy[2])
        else:
            self.ref_yaw0 = self.hold_yaw = rpy[2]
        self.com_shift = com - self._reference(0.0)[0]

        # Contacts and swing feet
        contacts = [gait.in_contact(t_gait, leg) if walking else True for leg in LEGS]
        feet_out = []
        for leg in LEGS:
            if contacts[leg]:
                self.swing_start[leg] = self.swing_target[leg] = None
                feet_out.append(RigidBodyState(feet_pos[leg].copy(), np.asarray(feet[leg].orientation)))
                continue
            s = gait.swing_progress(t_gait, leg)
            if self.prev_contacts[leg] or self.swing_start[leg] is None:   # Lift-off
                self.swing_start[leg] = feet_pos[leg].copy()
            if self.swing_target[leg] is None or s < _FREEZE_SWING_TARGET:
                self.swing_target[leg] = self._foothold(leg, gait.time_to_touchdown(t_gait, leg), v_meas=v_com)
            pos, vel, acc = swing_trajectory(self.swing_start[leg], self.swing_target[leg], p.swing_height, s,
                                             gait.swing_duration)
            # Point feet: orientation is not controlled by the WBC, pass the measured one
            feet_out.append(RigidBodyState(pos, np.asarray(feet[leg].orientation), vel, np.zeros(3), acc))
        self.prev_contacts = contacts

        # MPC problem
        N, dt = p.mpc_horizon, p.mpc_dt
        x0 = np.concatenate([rpy, com, omega, v_com])
        x_ref, yaws, com_traj = np.zeros((N, 12)), np.zeros(N), np.zeros((N, 3))
        feet_traj, contact_traj = np.zeros((N, N_LEGS, 3)), np.zeros((N, N_LEGS), dtype=bool)
        for k in range(N):
            tau = k * dt
            c_ref, yaws[k], _ = self._reference(tau)
            com_traj[k] = c_ref + self.com_shift
            for leg in LEGS:
                contact_traj[k, leg] = gait.in_contact(t_gait + tau, leg) if walking else True
                if contact_traj[k, leg]:
                    feet_traj[k, leg] = self._planned_foot_position(leg, t_gait, tau, walking, feet_pos)
            c_next, yaw_next, v_next = self._reference((k + 1) * dt)
            x_ref[k] = np.concatenate([[ref_roll, ref_pitch, yaw_next], c_next, [0.0, 0.0, self.yaw_rate], v_next])

        U, X = self.mpc.solve(x0, x_ref, yaws, com_traj, feet_traj, contact_traj)
        success = U is not None
        if success:
            u0, x1 = U[0], X[0]
        else:
            # Fallback: Distribute the weight equally among the feet in contact, track the reference
            u0, x1 = np.zeros(SrbdMpc.NU), x_ref[0]
            n_contacts = max(sum(contacts), 1)
            for leg in LEGS:
                if contacts[leg]:
                    u0[3 * leg + 2] = self.mass * GRAVITY / n_contacts

        # CoM setpoint: Interpolate the MPC prediction at the lookahead time
        alpha = np.clip(lookahead / dt, 0.0, 1.0)
        x_sp = x0 + alpha * (x1 - x0)
        if self.p.track_reference:
            # Pose and velocity setpoint from the reference instead of the MPC prediction (which starts at the
            # measured state and therefore follows any drift), so that the WBC also corrects position errors.
            # The MPC still provides the accelerations (feedforward) and contact forces
            c_ref, yaw_ref, v_ref = self._reference(lookahead)
            x_sp = np.concatenate([[ref_roll, ref_pitch, yaw_ref], c_ref, [0.0, 0.0, self.yaw_rate], v_ref])
        forces = u0.reshape(N_LEGS, 3)
        wrenches = np.zeros((N_LEGS, 6))
        wrenches[:, :3] = forces
        f_total = forces.sum(axis=0)
        tau_total = sum(np.cross(feet_pos[leg] - com, forces[leg]) for leg in LEGS)
        Rz = rot_z(x_sp[2])
        com_acc = f_total / self.mass - np.array([0.0, 0.0, GRAVITY])
        ang_acc = np.linalg.solve(Rz @ self.inertia @ Rz.T, tau_total)

        # Convert the CoM setpoint into a setpoint for the base frame (the WBC body task tracks the base frame)
        R_sp = rpy_to_matrix(x_sp[0:3])
        r = R_sp @ self.body_to_com
        w_sp = x_sp[6:9]
        base_out = RigidBodyState(
            position=x_sp[3:6] - r,
            orientation=matrix_to_quat(R_sp),
            linear_velocity=x_sp[9:12] - np.cross(w_sp, r),
            angular_velocity=w_sp,
            linear_acceleration=com_acc - np.cross(ang_acc, r) - np.cross(w_sp, np.cross(w_sp, r)),
            angular_acceleration=ang_acc)

        return Output(base_out, feet_out, contacts, wrenches, success)
