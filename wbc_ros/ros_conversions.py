"""Conversions between the ROS messages and the data types of the pattern generators."""

import numpy as np

from robot_control_msgs.msg import RigidBodyState as RigidBodyStateMsg

from wbc_ros.biped_walking_pattern_generator import RigidBodyState


def from_ros(msg: RigidBodyStateMsg) -> RigidBodyState:
    p, q, v, w = msg.pose.position, msg.pose.orientation, msg.twist.linear, msg.twist.angular
    return RigidBodyState(np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w]),
                          np.array([v.x, v.y, v.z]), np.array([w.x, w.y, w.z]))


def to_ros(state: RigidBodyState, msg: RigidBodyStateMsg):
    (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z) = map(float, state.position)
    (msg.pose.orientation.x, msg.pose.orientation.y,
     msg.pose.orientation.z, msg.pose.orientation.w) = map(float, state.orientation)
    (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z) = map(float, state.linear_velocity)
    (msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z) = map(float, state.angular_velocity)
    (msg.acceleration.linear.x, msg.acceleration.linear.y,
     msg.acceleration.linear.z) = map(float, state.linear_acceleration)
    (msg.acceleration.angular.x, msg.acceleration.angular.y,
     msg.acceleration.angular.z) = map(float, state.angular_acceleration)
