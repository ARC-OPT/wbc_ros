#ifndef WBC_ROS_ROS_CONVERSIONS_HPP
#define WBC_ROS_ROS_CONVERSIONS_HPP

#include <robot_control_msgs/msg/rigid_body_state.hpp>
#include <robot_control_msgs/msg/joint_command.hpp>
#include <robot_control_msgs/msg/joint_state.hpp>
#include <robot_control_msgs/msg/robot_state.hpp>
#include <robot_control_msgs/msg/contacts.hpp>
#include <wbc_msgs/msg/wbc_timing_stats.hpp>
#include <wbc_msgs/msg/task_status.hpp>
#include <wbc_msgs/msg/quadruped_control_target.hpp>
#include <wbc_msgs/msg/quadruped_task_status.hpp>
#include <wbc_ros/ros_conversions.hpp>

inline void fromROS(const robot_control_msgs::msg::Contacts& in, std::vector<wbc::types::Contact>& out){
    out.resize(in.active.size());
    for(uint i = 0; i < in.active.size(); i++)
        out[i].active = (int)in.active[i];
}			
inline void fromROS(const geometry_msgs::msg::Wrench& in, wbc::types::Wrench& out){
    out.force = Eigen::Vector3d(in.force.x, in.force.y, in.force.z);
    out.torque = Eigen::Vector3d(in.torque.x, in.torque.y, in.torque.z);
}
inline void fromROS(const geometry_msgs::msg::Pose& in, wbc::types::Pose& out){
    out.position = Eigen::Vector3d(in.position.x,in.position.y,in.position.z);
    out.orientation = Eigen::Quaterniond(in.orientation.w,in.orientation.x,in.orientation.y,in.orientation.z);
}
inline void fromROS(const geometry_msgs::msg::Twist& in, wbc::types::Twist& out){
    out.linear = Eigen::Vector3d(in.linear.x,in.linear.y,in.linear.z);
    out.angular = Eigen::Vector3d(in.angular.x,in.angular.y,in.angular.z);
}
inline void fromROS(const geometry_msgs::msg::Accel& in, wbc::types::SpatialAcceleration& out){
    out.linear = Eigen::Vector3d(in.linear.x,in.linear.y,in.linear.z);
    out.angular = Eigen::Vector3d(in.angular.x,in.angular.y,in.angular.z);
}	
inline void fromROS(const robot_control_msgs::msg::JointCommand& in, const std::vector<int>& joint_indices, wbc::types::JointCommand& out){
    out.position.resize(in.position.size());
    out.velocity.resize(in.velocity.size());
    out.acceleration.resize(in.acceleration.size());
    out.effort.resize(in.effort.size());
    for(uint i = 0; i < in.position.size(); i++)
        out.position[joint_indices[i]] = in.position[i];
    for(uint i = 0; i < in.velocity.size(); i++)
        out.velocity[joint_indices[i]] = in.velocity[i];
    for(uint i = 0; i < in.acceleration.size(); i++)
        out.acceleration[joint_indices[i]] = in.acceleration[i];
    for(uint i = 0; i < in.effort.size(); i++)
        out.effort[joint_indices[i]] = in.effort[i];
}
inline void fromROS(const robot_control_msgs::msg::JointState& in, const std::vector<int>& joint_indices, wbc::types::JointState& out){
    assert(joint_indices.size() == in.position.size());
    out.position.resize(in.position.size());
    out.velocity.resize(in.velocity.size());
    out.acceleration.resize(in.velocity.size());
    for(uint i = 0; i < in.position.size(); i++)
        out.position[joint_indices[i]]     = in.position[i];
    for(uint i = 0; i < in.velocity.size(); i++)
        out.velocity[joint_indices[i]]     = in.velocity[i];
    for(uint i = 0; i < in.acceleration.size(); i++)
        out.acceleration[joint_indices[i]] = in.acceleration[i];
}
inline void fromROS(const robot_control_msgs::msg::RigidBodyState& in, wbc::types::RigidBodyState& out){
    fromROS(in.pose,out.pose);
    fromROS(in.twist,out.twist);
    fromROS(in.acceleration,out.acceleration);
}
inline void fromROS(const robot_control_msgs::msg::RobotState& in, const std::vector<int>& joint_indices, wbc::types::JointState &joint_state_out, wbc::types::RigidBodyState& floating_base_state_out){
    fromROS(in.joint_state, joint_indices, joint_state_out);
    fromROS(in.floating_base_state, floating_base_state_out);
}
inline void toROS(const wbc::types::Pose& in, geometry_msgs::msg::Pose& out){
    out.position.x = in.position[0];
    out.position.y = in.position[1];
    out.position.z = in.position[2];
    out.orientation.w = in.orientation.w();
    out.orientation.x = in.orientation.x();
    out.orientation.y = in.orientation.y();
    out.orientation.z = in.orientation.z();
}
inline void toROS(const wbc::types::Twist& in, geometry_msgs::msg::Twist& out){
    out.linear.x = in.linear[0];
    out.linear.y = in.linear[1];
    out.linear.z = in.linear[2];
    out.angular.x = in.angular[0];
    out.angular.y = in.angular[1];
    out.angular.z = in.angular[2];
}
inline void toROS(const wbc::types::SpatialAcceleration& in, geometry_msgs::msg::Accel& out){
    out.linear.x = in.linear[0];
    out.linear.y = in.linear[1];
    out.linear.z = in.linear[2];
    out.angular.x = in.angular[0];
    out.angular.y = in.angular[1];
    out.angular.z = in.angular[2];
}
inline void toROS(const wbc::types::RigidBodyState& in, robot_control_msgs::msg::RigidBodyState& out){
    toROS(in.pose, out.pose);
    toROS(in.twist, out.twist);
    toROS(in.acceleration, out.acceleration);
}
inline void toROS(const wbc::types::JointCommand& in, const std::vector<int>& joint_indices, robot_control_msgs::msg::JointCommand& out){
    out.position.resize(in.position.size());
    out.velocity.resize(in.velocity.size());
    out.acceleration.resize(in.effort.size());
    out.effort.resize(in.effort.size());
    for(uint i = 0; i < in.position.size(); i++)
        out.position[i] = in.position[joint_indices[i]];
    for(uint i = 0; i < in.position.size(); i++)
        out.velocity[i] = in.velocity[joint_indices[i]];
    for(uint i = 0; i < in.acceleration.size(); i++)
        out.acceleration[i] = in.acceleration[joint_indices[i]];
    for(uint i = 0; i < in.effort.size(); i++)
        out.effort[i] = in.effort[joint_indices[i]];
}
inline void toROS(const wbc::types::JointCommand& in, const std::vector<double> &kp, const std::vector<double> &kd, const std::vector<int>& joint_indices, robot_control_msgs::msg::JointCommand& out){
    toROS(in, joint_indices, out);
    out.kp.resize(kp.size());
    out.kd.resize(kd.size());    
    for(uint i = 0; i < kp.size(); i++)
        out.kp[i] = kp[joint_indices[i]]; 
    for(uint i = 0; i < kd.size(); i++)
        out.kd[i] = kd[joint_indices[i]];
}
inline void toROS(const wbc::types::JointState& in, const std::vector<int>& joint_indices, robot_control_msgs::msg::JointState& out){
    out.position.resize(in.position.size());
    out.velocity.resize(in.velocity.size());
    out.acceleration.resize(in.acceleration.size());
    for(uint i = 0; i < in.position.size(); i++)
        out.position[i] = in.position[joint_indices[i]];
    for(uint i = 0; i < in.position.size(); i++)
        out.velocity[i] = in.velocity[joint_indices[i]];
    for(uint i = 0; i < in.acceleration.size(); i++)
        out.acceleration[i] = in.acceleration[joint_indices[i]];
}
inline void toROS(const wbc::types::Pose& pose, const wbc::types::Twist& twist, const wbc::types::SpatialAcceleration& acc, robot_control_msgs::msg::RigidBodyState& out){
    toROS(pose,out.pose);
    toROS(twist,out.twist);
    toROS(acc,out.acceleration);
}		
inline void toROS(const wbc::types::Wrench& in, geometry_msgs::msg::Wrench& out){
    out.force.x = in.force[0];
    out.force.y = in.force[1];
    out.force.z = in.force[2];
    out.torque.x = in.torque[0];
    out.torque.y = in.torque[1];
    out.torque.z = in.torque[2];
}
inline Eigen::VectorXd sortEigen(const std::vector<double>& vect_external, const std::vector<int> &joint_indices){
    Eigen::VectorXd vect_internal(vect_external.size());
    for(uint i = 0; i < vect_external.size(); i++)
        vect_internal[joint_indices[i]] = vect_external[i];
    return vect_internal;
}


#endif  // WBC_ROS_ROS_CONVERSIONS_HPP