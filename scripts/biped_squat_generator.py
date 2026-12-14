#!/usr/bin/env python3
"""ROS 2 interface of the biped squat generator.

Generates the reference inputs (setpoint) for the whole-body controller in biped_controller.cpp: A periodic squatting
motion of the base along the world z-axis, starting from the body pose measured at activation. Both feet stay in
contact at their measured poses. The joint position setpoint (WBC joint position task, e.g. torso and arms) is the
joint configuration measured at activation, unless the parameter joint_position_setpoint is given.

Subscribed topics:
  ~/robot_state          (robot_control_msgs/RobotState)     Robot state: floating base state (world coordinates) and
                                                             joint positions (order of the parameter joint_names)
  ~/wbc_task_status      (wbc_msgs/BipedTaskStatus)          Task status of the WBC, used to get the current feet poses

Published topics:
  ~/setpoint             (wbc_msgs/BipedControlTarget)       Base and feet setpoints, contact states and wrenches

Parameters: See config/rh5_example/rh5_controllers.yaml
"""

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Wrench

from robot_control_msgs.msg import RobotState
from wbc_msgs.msg import BipedControlTarget, BipedTaskStatus

from wbc_ros.ros_conversions import from_ros, to_ros
from wbc_ros.squat_generator import SquatGenerator, SquatParams

QOS_BEST_EFFORT_NO_DEPTH = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                      reliability=ReliabilityPolicy.BEST_EFFORT)


class BipedSquatGenerator(LifecycleNode):

    def __init__(self):
        super().__init__("biped_squat_generator")
        d = SquatParams()
        self.declare_parameter("robot_description", "")
        self.declare_parameter("update_rate", 200.0)
        self.declare_parameter("amplitude", d.amplitude)
        self.declare_parameter("period", d.period)
        self.declare_parameter("joint_names", [""])
        # Empty: use the joint positions measured at activation
        self.declare_parameter("joint_position_setpoint", [0.0])
        self.timer = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        get = lambda name: self.get_parameter(name).value
        self.update_rate = get("update_rate")

        urdf = get("robot_description")
        if not urdf:
            self.get_logger().error("Parameter robot_description is empty")
            return TransitionCallbackReturn.FAILURE
        self.model = pin.buildModelFromXML(urdf, pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        mass = pin.computeTotalMass(self.model)

        try:
            self.squat_generator = SquatGenerator(SquatParams(amplitude=get("amplitude"), period=get("period")), mass)
        except Exception as e:
            self.get_logger().error(f"Failed to configure squat generator: {e}")
            return TransitionCallbackReturn.FAILURE

        # Index of each joint (order of joint_names, as in the robot state) in the pinocchio configuration vector
        joint_names = [n for n in get("joint_names") if n]
        missing = [n for n in joint_names if not self.model.existJointName(n)]
        if missing:
            self.get_logger().error(f"Joints {missing} are not in the robot model")
            return TransitionCallbackReturn.FAILURE
        self.q_idx = [self.model.joints[self.model.getJointId(n)].idx_q for n in joint_names]

        # Joint position setpoint (forwarded to the WBC joint position task, usually used for torso and arms).
        # None: Use the joint positions measured at activation
        self.joint_position_setpoint = list(get("joint_position_setpoint"))
        if len(self.joint_position_setpoint) != len(joint_names):
            if self.joint_position_setpoint != [0.0]:
                self.get_logger().warn("Size of joint_position_setpoint does not match joint_names, using the joint "
                                       "positions measured at activation")
            self.joint_position_setpoint = None

        self.robot_state = self.task_status = None
        self.setpoint_msg = BipedControlTarget()
        self.setpoint_msg.contacts.wrenches = [Wrench(), Wrench()]
        self.setpoint_msg.joint_position_setpoint.velocity = [0.0] * len(joint_names)
        self.setpoint_msg.joint_position_setpoint.acceleration = [0.0] * len(joint_names)
        self.setpoint_publisher = self.create_publisher(BipedControlTarget, "~/setpoint", QOS_BEST_EFFORT_NO_DEPTH)
        self.subscriptions_ = [
            self.create_subscription(RobotState, "~/robot_state",
                                     lambda m: setattr(self, "robot_state", m), QOS_BEST_EFFORT_NO_DEPTH),
            self.create_subscription(BipedTaskStatus, "~/wbc_task_status",
                                     lambda m: setattr(self, "task_status", m), QOS_BEST_EFFORT_NO_DEPTH)]
        self.get_logger().info(f"Squat generator configured: mass {mass:.2f} kg, amplitude {get('amplitude')} m, "
                               f"period {get('period')} s")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.squat_generator.initialized = False
        self.timer = self.create_timer(1.0 / self.update_rate, self.update)
        self.get_logger().info(f"Squat generator running at {self.update_rate} Hz")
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

    def measured_com(self, base):
        q = pin.neutral(self.model)
        q[:3] = base.position
        q[3:7] = base.orientation
        positions = self.robot_state.joint_state.position
        if len(positions) == len(self.q_idx):
            q[self.q_idx] = positions
        else:
            self.get_logger().warn("Size of joint positions in robot state does not match joint_names, CoM is "
                                   "computed from the neutral joint configuration", throttle_duration_sec=5.0)
        return pin.centerOfMass(self.model, self.data, q)

    def update(self):
        if self.robot_state is None or self.task_status is None:
            self.get_logger().info("Waiting for robot state and WBC task status (feet poses)",
                                   throttle_duration_sec=3.0)
            return

        t = self.get_clock().now().nanoseconds * 1e-9
        base = from_ros(self.robot_state.floating_base_state)
        sg = self.squat_generator
        if not sg.initialized:
            feet = [from_ros(self.task_status.left_foot_feedback), from_ros(self.task_status.right_foot_feedback)]
            sg.reset(t, base, feet)
            q = self.joint_position_setpoint
            if q is None:
                q = self.robot_state.joint_state.position
                if len(q) != len(self.q_idx):
                    self.get_logger().error("Size of joint positions in robot state does not match joint_names",
                                            throttle_duration_sec=3.0)
                    sg.initialized = False
                    return
            self.setpoint_msg.joint_position_setpoint.position = [float(x) for x in q]
        out = sg.update(t, self.measured_com(base))

        msg = self.setpoint_msg
        to_ros(out.base, msg.body_pose_setpoint)
        to_ros(out.feet[0], msg.left_foot_setpoint)
        to_ros(out.feet[1], msg.right_foot_setpoint)
        msg.joint_position_setpoint.stamp = msg.contacts.stamp = self.get_clock().now().to_msg()
        msg.contacts.active = [bool(c) for c in out.contacts]
        for w, u in zip(msg.contacts.wrenches, out.wrenches):
            w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z = map(float, u)
        self.setpoint_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BipedSquatGenerator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
