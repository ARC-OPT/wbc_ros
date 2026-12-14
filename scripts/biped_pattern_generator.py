#!/usr/bin/env python3
"""ROS 2 interface of the simple biped walking pattern generator.

Generates the reference inputs (setpoint) for the whole-body controller in biped_controller.cpp.

Subscribed topics:
  ~/control_target       (robot_control_msgs/ControlTarget)  Desired velocity (body_x_dot, body_y_dot, hybrid_theta_dot),
                                                             base height (world_z, <= 0: height at activation) and
                                                             orientation (roll, pitch: offsets to the orientation at
                                                             activation)
  ~/robot_state          (robot_control_msgs/RobotState)     Robot state, only the floating base state (world
                                                             coordinates) is used
  ~/wbc_task_status      (wbc_msgs/BipedTaskStatus)          Task status of the WBC, used to get the current feet poses

Published topics:
  ~/setpoint             (wbc_msgs/BipedControlTarget)       CoM (as base frame setpoint) and feet trajectories,
                                                             contact states and contact wrenches

Parameters: See config/hyper_2_example/hyper_2_controllers.yaml
"""

import time

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Wrench

from robot_control_msgs.msg import ControlTarget, RobotState
from wbc_msgs.msg import BipedControlTarget, BipedTaskStatus

from wbc_ros.ros_conversions import from_ros, to_ros
from wbc_ros.biped_walking_pattern_generator import BipedWalkingPatternGenerator, Command, Params

QOS_BEST_EFFORT_NO_DEPTH = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                      reliability=ReliabilityPolicy.BEST_EFFORT)


class BipedPatternGenerator(LifecycleNode):

    def __init__(self):
        super().__init__("biped_pattern_generator")
        d = Params()
        self.declare_parameter("robot_description", "")
        self.declare_parameter("update_rate", 200.0)
        self.declare_parameter("gait_period", d.gait_period)
        self.declare_parameter("duty_factor", d.duty_factor)
        self.declare_parameter("swing_height", d.swing_height)
        self.declare_parameter("step_width", d.step_width)
        self.declare_parameter("raibert_gain", d.raibert_gain)
        self.declare_parameter("track_reference", d.track_reference)
        self.declare_parameter("max_step_length", d.max_step_length)
        self.declare_parameter("mpc_horizon", d.mpc_horizon)
        self.declare_parameter("mpc_dt", d.mpc_dt)
        self.declare_parameter("state_weights", d.state_weights.tolist())
        self.declare_parameter("input_weights", d.input_weights.tolist())
        self.declare_parameter("mu", d.mu)
        self.declare_parameter("foot_half_length", d.foot_half_length)
        self.declare_parameter("foot_half_width", d.foot_half_width)
        self.declare_parameter("qp_solver", d.qp_solver)
        self.declare_parameter("joint_names", [""])
        # Not given: use the joint positions measured at activation
        self.declare_parameter("joint_position_setpoint", [0.0])
        self.timer = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        get = lambda name: self.get_parameter(name).value
        params = Params(
            gait_period=get("gait_period"), duty_factor=get("duty_factor"), swing_height=get("swing_height"),
            step_width=get("step_width"), raibert_gain=get("raibert_gain"), max_step_length=get("max_step_length"),
            track_reference=get("track_reference"),
            mpc_horizon=get("mpc_horizon"), mpc_dt=get("mpc_dt"),
            state_weights=np.array(get("state_weights")), input_weights=np.array(get("input_weights")),
            mu=get("mu"), foot_half_length=get("foot_half_length"), foot_half_width=get("foot_half_width"),
            qp_solver=get("qp_solver"))
        if len(params.state_weights) != 12 or len(params.input_weights) != 6:
            self.get_logger().error("state_weights must have size 12 and input_weights size 6")
            return TransitionCallbackReturn.FAILURE
        self.update_rate = get("update_rate")

        urdf = get("robot_description")
        if not urdf:
            self.get_logger().error("Parameter robot_description is empty")
            return TransitionCallbackReturn.FAILURE

        # Mass properties of the single rigid body model. Here: whole robot in its neutral configuration, recomputed
        # from the joint configuration at activation (see update())
        self.model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        mass = pin.computeTotalMass(self.model)
        inertia, body_to_com = self.mass_properties(pin.neutral(self.model))
        try:
            self.pattern_generator = BipedWalkingPatternGenerator(params, mass, inertia, body_to_com)
        except Exception as e:
            self.get_logger().error(f"Failed to configure pattern generator: {e}")
            return TransitionCallbackReturn.FAILURE

        # Joint position setpoint (forwarded to the WBC joint position task, usually used for torso and arms).
        # If not given, the joint positions measured at activation are used (see update()): A setpoint that differs
        # from the current posture would cause a jerk at activation
        joint_names = [n for n in get("joint_names") if n]
        self.n_joints = len(joint_names)
        missing = [n for n in joint_names if not self.model.existJointName(n)]
        if missing:
            self.get_logger().error(f"Joints {missing} are not in the robot model")
            return TransitionCallbackReturn.FAILURE
        self.q_idx = [self.model.joints[self.model.getJointId(n)].idx_q for n in joint_names]
        self.joint_position_setpoint_param = list(get("joint_position_setpoint"))
        if len(self.joint_position_setpoint_param) != self.n_joints:
            if self.joint_position_setpoint_param != [0.0]:
                self.get_logger().warn("Size of joint_position_setpoint does not match joint_names, using the joint "
                                       "positions measured at activation")
            self.joint_position_setpoint_param = None
        self.joint_position_setpoint = None

        self.control_target = self.robot_state = self.task_status = None
        self.setpoint_msg = BipedControlTarget()
        self.setpoint_msg.contacts.wrenches = [Wrench(), Wrench()]
        self.setpoint_publisher = self.create_publisher(BipedControlTarget, "~/setpoint", QOS_BEST_EFFORT_NO_DEPTH)
        self.subscriptions_ = [
            self.create_subscription(ControlTarget, "~/control_target",
                                     lambda m: setattr(self, "control_target", m), QOS_BEST_EFFORT_NO_DEPTH),
            self.create_subscription(RobotState, "~/robot_state",
                                     lambda m: setattr(self, "robot_state", m), QOS_BEST_EFFORT_NO_DEPTH),
            self.create_subscription(BipedTaskStatus, "~/wbc_task_status",
                                     lambda m: setattr(self, "task_status", m), QOS_BEST_EFFORT_NO_DEPTH)]
        self.get_logger().info("Pattern generator configured")
        return TransitionCallbackReturn.SUCCESS

    def mass_properties(self, q):
        """Rotational inertia at the CoM and CoM position, both in the base frame, for the configuration q."""
        q = q.copy()
        q[:7] = [0, 0, 0, 0, 0, 0, 1]
        body_to_com = pin.centerOfMass(self.model, self.data, q).copy()
        pin.ccrba(self.model, self.data, q, np.zeros(self.model.nv))
        return self.data.Ig.inertia.copy(), body_to_com

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.pattern_generator.initialized = False
        self.control_target = None
        self.timer = self.create_timer(1.0 / self.update_rate, self.update)
        self.get_logger().info(f"Pattern generator running at {self.update_rate} Hz")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.destroy_timer(self.timer)
        self.timer = None
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        for sub in self.subscriptions_:
            self.destroy_subscription(sub)
        self.destroy_publisher(self.setpoint_publisher)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        return TransitionCallbackReturn.SUCCESS

    def update(self):
        if self.robot_state is None or self.task_status is None:
            self.get_logger().info("Waiting for robot state and WBC task status (feet poses)",
                                   throttle_duration_sec=3.0)
            return

        base = from_ros(self.robot_state.floating_base_state)
        feet = [from_ros(self.task_status.left_foot_feedback), from_ros(self.task_status.right_foot_feedback)]
        pg = self.pattern_generator
        if not pg.initialized:
            q_set = self.joint_position_setpoint_param
            if q_set is None:
                q_set = self.robot_state.joint_state.position
                if len(q_set) != self.n_joints:
                    self.get_logger().error("Size of joint positions in robot state does not match joint_names",
                                            throttle_duration_sec=3.0)
                    return
            self.joint_position_setpoint = np.array(q_set, dtype=float)
            # SRBD model from the measured joint configuration
            q_full = pin.neutral(self.model)
            if len(self.robot_state.joint_state.position) == self.n_joints:
                q_full[self.q_idx] = self.robot_state.joint_state.position
            inertia, body_to_com = self.mass_properties(q_full)
            pg.set_mass_properties(inertia, body_to_com)
            self.get_logger().info(f"SRBD model: mass {pin.computeTotalMass(self.model):.2f} kg, CoM offset "
                                   f"{np.round(body_to_com, 3)}, inertia diag {np.round(np.diag(inertia), 3)}")
            pg.reset(base, feet)

        cmd = None
        if self.control_target is not None:
            c = self.control_target
            cmd = Command(vx=c.body_x_dot, vy=c.body_y_dot, yaw_rate=c.hybrid_theta_dot,
                          base_height=c.world_z, roll=c.roll, pitch=c.pitch)

        start = time.perf_counter()
        out = pg.update(self.get_clock().now().nanoseconds * 1e-9, base, feet, cmd, lookahead=1.0 / self.update_rate)
        elapsed = time.perf_counter() - start
        if not out.mpc_success:
            self.get_logger().warn("MPC failed, using fallback wrench distribution", throttle_duration_sec=1.0)
        if elapsed > 1.0 / self.update_rate:
            self.get_logger().warn(f"Pattern generator update took {1e3 * elapsed:.1f} ms, which is longer than "
                                   f"the update period", throttle_duration_sec=5.0)

        msg = self.setpoint_msg
        to_ros(out.base, msg.body_pose_setpoint)
        to_ros(out.feet[0], msg.left_foot_setpoint)
        to_ros(out.feet[1], msg.right_foot_setpoint)
        msg.joint_position_setpoint.stamp = self.get_clock().now().to_msg()
        # Fixed joint position setpoint (e.g. torso and arms), latched at activation
        msg.joint_position_setpoint.position = self.joint_position_setpoint.tolist()
        msg.joint_position_setpoint.velocity = [0.0] * len(self.joint_position_setpoint)
        msg.joint_position_setpoint.acceleration = [0.0] * len(self.joint_position_setpoint)
        msg.contacts.stamp = msg.joint_position_setpoint.stamp
        msg.contacts.active = [bool(c) for c in out.contacts]
        for w, u in zip(msg.contacts.wrenches, out.wrenches):
            w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z = map(float, u)
        self.setpoint_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BipedPatternGenerator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
