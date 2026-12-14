"""Simple walking pattern generator for bipeds (ROS independent core).

The pattern generator computes the reference inputs of the whole-body controller (biped_controller.cpp):
CoM/base trajectory, feet trajectories, contact states and contact wrenches. It consists of

 * a periodic, alternating gait (fixed period and duty factor),
 * a Raibert-style foothold planner,
 * a swing foot trajectory (cubic Bezier curves),
 * a convex MPC based on the single rigid body dynamics (SRBD) model, see
   Di Carlo et al., "Dynamic Locomotion in the MIT Cheetah 3 Through Convex Model-Predictive Control", IROS 2018.

Conventions:
 * Leg index 0 is the left leg, 1 the right leg.
 * All positions, velocities and wrenches are expressed in world coordinates.
 * Contact wrenches are expressed w.r.t. the origin of the foot frames (world aligned), which is what the
   contact Jacobians of the whole-body controller use (LOCAL_WORLD_ALIGNED).
 * Quaternions are given as (x, y, z, w), Euler angles as (roll, pitch, yaw) with R = Rz(yaw) Ry(pitch) Rx(roll).
"""

from dataclasses import dataclass, field

import numpy as np
import qpsolvers

GRAVITY = 9.81
LEFT, RIGHT = 0, 1

# Fraction of the swing phase after which the swing target is frozen (avoids jumps of the foot before touchdown)
_FREEZE_SWING_TARGET = 0.75


# ---------------------------------------------------------------------------------------------------------------------
# Rotation helpers
# ---------------------------------------------------------------------------------------------------------------------

def skew(v):
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def rot_z(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rpy_to_matrix(rpy):
    cr, sr = np.cos(rpy[0]), np.sin(rpy[0])
    cp, sp = np.cos(rpy[1]), np.sin(rpy[1])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return rot_z(rpy[2]) @ ry @ rx


def matrix_to_rpy(R):
    return np.array([np.arctan2(R[2, 1], R[2, 2]),
                     np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)),
                     np.arctan2(R[1, 0], R[0, 0])])


def quat_to_matrix(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(R):
    """Rotation matrix to quaternion (x, y, z, w), Shepperd's method."""
    tr = np.trace(R)
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def wrap_to_pi(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


# ---------------------------------------------------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------------------------------------------------

@dataclass
class Params:
    gait_period: float = 0.5          # Duration of one gait cycle (two steps) [s]
    duty_factor: float = 0.6          # Fraction of the gait cycle a foot is in contact (> 0.5: double support phases)
    swing_height: float = 0.06        # Apex height of the swing foot above the lift-off position [m]
    step_width: float = 0.2           # Nominal lateral distance between the feet [m]
    raibert_gain: float = 0.25        # Velocity feedback gain of the Raibert heuristic [s]
    track_reference: bool = True      # Body setpoint (pose, velocity) from the reference instead of the MPC prediction
    max_step_length: float = 0.4      # Max. longitudinal distance between swing foot target and stance foot [m]
    mpc_horizon: int = 10             # Number of MPC prediction steps
    mpc_dt: float = 0.05              # Time step of the MPC prediction [s]
    # (roll, pitch, yaw, x, y, z, wx, wy, wz, vx, vy, vz) of the CoM
    state_weights: np.ndarray = field(default_factory=lambda: np.array(
        [20., 20., 5., 10., 10., 40., 1., 1., 1., 10., 10., 5.]))
    # (fx, fy, fz, tx, ty, tz), applied to both feet
    input_weights: np.ndarray = field(default_factory=lambda: np.array([1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4]))
    mu: float = 0.6                   # Friction coefficient
    foot_half_length: float = 0.03    # Half length of the (rectangular) foot contact surface, x-direction [m]
    foot_half_width: float = 0.02     # Half width of the (rectangular) foot contact surface, y-direction [m]
    qp_solver: str = "quadprog"       # Any QP solver supported by qpsolvers


@dataclass
class Command:
    """Desired motion. Velocities are expressed in the yaw-aligned base frame."""
    vx: float = 0.0
    vy: float = 0.0
    yaw_rate: float = 0.0
    base_height: float = 0.0          # <= 0: keep the base height at activation
    roll: float = 0.0                 # Offset to the roll angle at activation [rad]
    pitch: float = 0.0                # Offset to the pitch angle at activation [rad]


@dataclass
class RigidBodyState:
    position: np.ndarray
    orientation: np.ndarray           # quaternion (x, y, z, w)
    linear_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    linear_acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))
    angular_acceleration: np.ndarray = field(default_factory=lambda: np.zeros(3))


@dataclass
class Output:
    base: RigidBodyState
    feet: list                        # [left, right] RigidBodyState
    contacts: list                    # [left, right] bool
    wrenches: np.ndarray              # 2 x 6: (force, torque) per foot
    mpc_success: bool = True


# ---------------------------------------------------------------------------------------------------------------------
# Gait, footholds, swing trajectories
# ---------------------------------------------------------------------------------------------------------------------

class PeriodicGait:
    """Alternating periodic gait. The left leg has phase offset 0, the right leg 0.5. A leg is in contact
    in the first `duty_factor` fraction of its cycle. At t = 0 both feet are in contact."""

    def __init__(self, period, duty_factor):
        assert period > 0.0 and 0.5 <= duty_factor < 1.0
        self.period = period
        self.duty = duty_factor
        self.swing_duration = (1.0 - duty_factor) * period
        self.stance_duration = duty_factor * period

    def phase(self, t, leg):
        return (t / self.period + 0.5 * leg) % 1.0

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


def bezier(p0, pf, s, duration):
    """Cubic Bezier curve from p0 to pf with zero start/end velocity. Returns position, velocity, acceleration."""
    b, db, ddb = s ** 3 + 3.0 * s ** 2 * (1.0 - s), 6.0 * s * (1.0 - s), 6.0 - 12.0 * s
    return p0 + b * (pf - p0), db * (pf - p0) / duration, ddb * (pf - p0) / duration ** 2


def swing_trajectory(p0, pf, height, s, duration):
    """Swing foot trajectory: Bezier in x-y, two Bezier segments (up/down) in z. s in [0,1] is the swing progress."""
    pos, vel, acc = bezier(p0, pf, s, duration)
    z_apex = p0[2] + height
    if s < 0.5:
        z, dz, ddz = bezier(p0[2], z_apex, 2.0 * s, 0.5 * duration)
    else:
        z, dz, ddz = bezier(z_apex, pf[2], 2.0 * s - 1.0, 0.5 * duration)
    pos[2], vel[2], acc[2] = z, dz, ddz
    return pos, vel, acc


# ---------------------------------------------------------------------------------------------------------------------
# Single rigid body MPC
# ---------------------------------------------------------------------------------------------------------------------

class SrbdMpc:
    """Convex MPC with the single rigid body dynamics model.

    State x = (roll, pitch, yaw, com position, angular velocity, com velocity) in R^12 (world frame),
    input u = (f_left, tau_left, f_right, tau_right) in R^12 (world frame, at the foot frame origins).
    The dynamics are linearized around the reference yaw angle and discretized with explicit Euler:

        x_{k+1} = A_k x_k + B_k u_k + d

    The QP is condensed, i.e. the states are eliminated and only the inputs of the feet in contact remain as
    optimization variables. Each contact wrench is constrained by a friction pyramid, CoP limits (rectangular foot)
    and a torsional friction limit.
    """

    NX, NU = 12, 12

    def __init__(self, mass, inertia, params: Params):
        self.mass = mass
        self.inertia = inertia                  # Rotational inertia at the CoM, base frame
        self.N = params.mpc_horizon
        self.dt = params.mpc_dt
        self.q_diag = np.tile(np.asarray(params.state_weights, dtype=float), self.N)
        self.r_diag = np.tile(np.asarray(params.input_weights, dtype=float), 2 * self.N)
        self.f_max = 3.0 * mass * GRAVITY        # Max. normal force per foot
        self.solver = params.qp_solver

        mu, X, Y = params.mu, params.foot_half_length, params.foot_half_width
        mu_t = mu * min(X, Y)                    # Approximate torsional friction coefficient
        # Wrench constraints C w_local <= 0 with w_local = (fx, fy, fz, tx, ty, tz) in the yaw-aligned foot frame
        self.C_local = np.array([
            [1, 0, -mu, 0, 0, 0], [-1, 0, -mu, 0, 0, 0],      # |fx| <= mu fz
            [0, 1, -mu, 0, 0, 0], [0, -1, -mu, 0, 0, 0],      # |fy| <= mu fz
            [0, 0, -Y, 1, 0, 0], [0, 0, -Y, -1, 0, 0],        # |tx| <= Y fz (CoP in y)
            [0, 0, -X, 0, 1, 0], [0, 0, -X, 0, -1, 0],        # |ty| <= X fz (CoP in x)
            [0, 0, -mu_t, 0, 0, 1], [0, 0, -mu_t, 0, 0, -1]]) # |tz| <= mu_t fz

    def solve(self, x0, x_ref, yaws, com_traj, feet_traj, contacts):
        """
        x0:        Current state (12)
        x_ref:     Reference states x_1..x_N (N x 12)
        yaws:      Reference yaw angles at the stages 0..N-1 (N), used for linearization
        com_traj:  CoM positions at the stages 0..N-1 (N x 3), used to compute the lever arms of the contact forces
        feet_traj: Foot positions at the stages 0..N-1 (N x 2 x 3)
        contacts:  Contact states at the stages 0..N-1 (N x 2)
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
            for leg in (LEFT, RIGHT):
                if contacts[k][leg]:
                    r = feet_traj[k][leg] - com_traj[k]
                    B[6:9, 6 * leg:6 * leg + 3] = dt * I_inv @ skew(r)
                    B[6:9, 6 * leg + 3:6 * leg + 6] = dt * I_inv
                    B[9:12, 6 * leg:6 * leg + 3] = dt / self.mass * np.eye(3)
            Phi = A @ Phi
            G = A @ G
            G[:, k * nu:(k + 1) * nu] += B
            c = A @ c + d
            Sx[k * nx:(k + 1) * nx] = Phi
            Su[k * nx:(k + 1) * nx] = G
            Sd[k * nx:(k + 1) * nx] = c

        # Only the wrenches of feet in contact are optimization variables
        active = np.repeat(np.asarray(contacts, dtype=bool).reshape(-1), 6)
        Su_a = Su[:, active]

        # Cost: (X - X_ref)^T Q (X - X_ref) + U^T R U
        err0 = Sx @ x0 + Sd - np.asarray(x_ref).reshape(-1)
        P = Su_a.T @ (self.q_diag[:, None] * Su_a) + np.diag(self.r_diag[active])
        q = Su_a.T @ (self.q_diag * err0)

        # Wrench constraints and bounds
        n_feet = int(active.sum()) // 6
        G_ineq = np.zeros((10 * n_feet, 6 * n_feet))
        lb = np.full(6 * n_feet, -self.f_max)
        ub = np.full(6 * n_feet, self.f_max)
        i = 0
        for k in range(N):
            Rz_T = rot_z(yaws[k]).T
            for leg in (LEFT, RIGHT):
                if contacts[k][leg]:
                    G_ineq[10 * i:10 * (i + 1), 6 * i:6 * i + 3] = self.C_local[:, 0:3] @ Rz_T
                    G_ineq[10 * i:10 * (i + 1), 6 * i + 3:6 * i + 6] = self.C_local[:, 3:6] @ Rz_T
                    lb[6 * i + 2] = 0.0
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

class BipedWalkingPatternGenerator:
    """Combines gait, Raibert foothold planner, swing trajectories and SRBD-MPC.

    The robot stands (both feet in contact) until the first command is received, afterwards it steps continuously.
    While standing, the reference is the body pose measured at reset() (CoM position, roll, pitch, yaw, height).
    If the commanded linear (angular) velocity is zero, the CoM position (yaw angle) is held at the value latched
    when the robot stopped, otherwise the reference is integrated from the current state.
    """

    def __init__(self, params: Params, mass, inertia, body_to_com):
        self.p = params
        self.mass = mass
        self.inertia = np.asarray(inertia)
        self.body_to_com = np.asarray(body_to_com)
        self.gait = PeriodicGait(params.gait_period, params.duty_factor)
        self.mpc = SrbdMpc(mass, self.inertia, params)
        self.initialized = False

    def set_mass_properties(self, inertia, body_to_com):
        """Update the SRBD model, e.g. computed from the actual joint configuration (call before reset()).
        inertia: Rotational inertia at the CoM (base frame), body_to_com: CoM position in the base frame"""
        self.inertia = np.asarray(inertia)
        self.body_to_com = np.asarray(body_to_com)
        self.mpc.inertia = self.inertia

    def reset(self, base: RigidBodyState, feet: list):
        """Initialize from the measured floating base and feet states (call once before update)."""
        R = quat_to_matrix(base.orientation)
        roll, pitch, yaw = matrix_to_rpy(R)
        self.initial_base_height = base.position[2]
        self.ground_z = 0.5 * (feet[LEFT].position[2] + feet[RIGHT].position[2])
        # Foot orientation relative to the yaw-aligned frame, used to keep the swing feet level
        self.foot_rot_nominal = [rot_z(yaw).T @ quat_to_matrix(f.orientation) for f in feet]
        # Initial reference = measured body pose (CoM position, roll, pitch, yaw), used until a command is received
        com = base.position + R @ self.body_to_com
        self.hold_xy = com[:2].copy()
        # Nominal stance: Offset between the middle of the feet and the CoM at activation (yaw-aligned frame). The
        # robot is not necessarily standing with its feet centered below the (estimated) CoM, placing the feet there
        # would shift the stance and make the robot drift
        feet_mid = 0.5 * (feet[LEFT].position + feet[RIGHT].position)
        self.stance_offset = rot_z(yaw).T @ np.array([*(feet_mid - com)[:2], 0.0])
        self.initial_roll, self.initial_pitch = roll, pitch
        self.hold_yaw = yaw
        self.gait_start = None
        self.prev_contacts = [True, True]
        self.swing_start = [None, None]       # (position, yaw) at lift-off
        self.swing_target = [None, None]      # (position, yaw) at touchdown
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

    def _foothold(self, leg, tau_td, v_meas=None, other_foot=None):
        """Raibert heuristic: foothold of `leg` for a touchdown at time tau_td (relative to now).
        With v_meas, the velocity feedback term is added and the result is clamped relative to `other_foot`."""
        com, yaw, v_ref = self._reference(tau_td)
        com = com + self.com_shift  # Predicted CoM motion, starting at the measured CoM
        Rz = rot_z(yaw)
        side = 1.0 if leg == LEFT else -1.0
        p = com + Rz @ (self.stance_offset + np.array([0.0, side * 0.5 * self.p.step_width, 0.0]))
        p += 0.5 * self.gait.stance_duration * v_ref
        if v_meas is not None:
            p += self.p.raibert_gain * (v_meas - self.v_cmd_world)
        # Centrifugal term for turning
        p += 0.5 * np.sqrt(self.com_height / GRAVITY) * np.cross(v_ref, [0.0, 0.0, self.yaw_rate])
        if other_foot is not None:
            # Clamp relative to the other foot (yaw-aligned frame), so the swing foot never crosses the stance foot
            d = Rz.T @ (p - other_foot)
            w_min, w_max = 0.5 * self.p.step_width, self.p.step_width + self.p.max_step_length
            d[0] = np.clip(d[0], -self.p.max_step_length, self.p.max_step_length)
            d[1] = np.clip(d[1], w_min, w_max) if leg == LEFT else np.clip(d[1], -w_max, -w_min)
            p = other_foot + Rz @ d
        p[2] = self.ground_z
        return p, yaw

    # -- Main update -----------------------------------------------------------------------------------------------

    def update(self, t, base: RigidBodyState, feet: list, cmd: Command = None, lookahead=0.005):
        """Compute the WBC references at time t.
        base:      Measured floating base state (world frame)
        feet:      Measured feet states [left, right] (world frame)
        cmd:       Latest command, None if no command has been received yet (robot keeps standing)
        lookahead: Time offset of the returned CoM setpoint, typically the control period [s]
        """
        assert self.initialized, "Call reset() first"
        p, gait = self.p, self.gait
        if cmd is None:
            # No command yet: Keep the measured body pose at reset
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
        # Commanded roll/pitch are offsets to the orientation at activation (the natural posture of the robot is not
        # necessarily upright, forcing it upright would shift the CoM)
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
        # Offset between measured and reference CoM: Footholds and lever arms are computed from the predicted CoM
        # motion starting at the measured CoM, not from the reference itself (which may be latched elsewhere)
        self.com_shift = com - self._reference(0.0)[0]

        # Contacts and swing feet
        contacts = [gait.in_contact(t_gait, leg) if walking else True for leg in (LEFT, RIGHT)]
        feet_out = []
        for leg in (LEFT, RIGHT):
            other = 1 - leg
            if contacts[leg]:
                self.swing_start[leg] = self.swing_target[leg] = None
                feet_out.append(RigidBodyState(feet_pos[leg].copy(), np.asarray(feet[leg].orientation)))
                continue
            s = gait.swing_progress(t_gait, leg)
            if self.prev_contacts[leg] or self.swing_start[leg] is None:   # Lift-off
                foot_yaw = matrix_to_rpy(quat_to_matrix(feet[leg].orientation) @ self.foot_rot_nominal[leg].T)[2]
                self.swing_start[leg] = (feet_pos[leg].copy(), foot_yaw)
            if self.swing_target[leg] is None or s < _FREEZE_SWING_TARGET:
                self.swing_target[leg] = self._foothold(leg, gait.time_to_touchdown(t_gait, leg),
                                                        v_meas=v_com, other_foot=feet_pos[other])
            (p0, yaw0), (pf, yawf) = self.swing_start[leg], self.swing_target[leg]
            pos, vel, acc = swing_trajectory(p0, pf, p.swing_height, s, gait.swing_duration)
            yawf = yaw0 + wrap_to_pi(yawf - yaw0)
            yaw, yaw_vel, yaw_acc = bezier(yaw0, yawf, s, gait.swing_duration)
            quat = matrix_to_quat(rot_z(yaw) @ self.foot_rot_nominal[leg])
            feet_out.append(RigidBodyState(pos, quat, vel, np.array([0.0, 0.0, yaw_vel]),
                                           acc, np.array([0.0, 0.0, yaw_acc])))
        self.prev_contacts = contacts

        # MPC problem
        N, dt = p.mpc_horizon, p.mpc_dt
        x0 = np.concatenate([rpy, com, omega, v_com])
        x_ref, yaws, com_traj = np.zeros((N, 12)), np.zeros(N), np.zeros((N, 3))
        feet_traj, contact_traj = np.zeros((N, 2, 3)), np.zeros((N, 2), dtype=bool)
        for k in range(N):
            tau = k * dt
            c_ref, yaws[k], _ = self._reference(tau)
            com_traj[k] = c_ref + self.com_shift
            for leg in (LEFT, RIGHT):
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
            u0, x1 = np.zeros(12), x_ref[0]
            for leg in (LEFT, RIGHT):
                if contacts[leg]:
                    u0[6 * leg + 2] = self.mass * GRAVITY / sum(contacts)

        # CoM setpoint: Interpolate the MPC prediction at the lookahead time
        alpha = np.clip(lookahead / dt, 0.0, 1.0)
        x_sp = x0 + alpha * (x1 - x0)
        if self.p.track_reference:
            # Pose and velocity setpoint from the reference instead of the MPC prediction (which starts at the
            # measured state and therefore follows any drift), so that the WBC also corrects position errors.
            # The MPC still provides the accelerations (feedforward) and contact wrenches
            c_ref, yaw_ref, v_ref = self._reference(lookahead)
            x_sp = np.concatenate([[ref_roll, ref_pitch, yaw_ref], c_ref, [0.0, 0.0, self.yaw_rate], v_ref])
        wrenches = u0.reshape(2, 6)
        f_total = wrenches[LEFT, :3] + wrenches[RIGHT, :3]
        tau_total = sum(np.cross(feet_pos[leg] - com, wrenches[leg, :3]) + wrenches[leg, 3:]
                        for leg in (LEFT, RIGHT))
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

    def _planned_foot_position(self, leg, t_gait, tau, walking, feet_pos):
        """Position of a foot that is in contact at time tau (relative to now)."""
        if not walking:
            return feet_pos[leg]
        tau_td = tau - self.gait.time_since_touchdown(t_gait + tau, leg)  # Touchdown of this stance phase
        if tau_td <= 1e-9:
            return feet_pos[leg]                                          # Current stance phase
        if self.swing_target[leg] is not None and tau_td < self.gait.time_to_touchdown(t_gait, leg) + 0.5 * self.gait.period:
            return self.swing_target[leg][0]                              # End of the current swing phase
        return self._foothold(leg, tau_td)[0]                             # Future footholds
