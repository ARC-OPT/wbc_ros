#ifndef WBC_ROS_TASK_INTERFACES_HPP
#define WBC_ROS_TASK_INTERFACES_HPP

#include <wbc/core/RobotModel.hpp>
#include <wbc/controllers/CartesianPosPDController.hpp>
#include <wbc/controllers/JointPosPDController.hpp>
#include <wbc/tasks/SpatialAccelerationTask.hpp>
#include <wbc/tasks/CoMAccelerationTask.hpp>
#include <wbc/tasks/JointAccelerationTask.hpp>

#include <wbc_ros/ros_conversions.hpp>
#include <wbc_msgs/msg/task_status.hpp>

class RbsTaskInterface{
    using RigidBodyStateMsg = robot_control_msgs::msg::RigidBodyState;
    using TaskStatusMsg = wbc_msgs::msg::TaskStatus; 

    public:
        wbc::types::RigidBodyState setpoint;
        wbc::types::RigidBodyState feedback;
        wbc::CartesianPosPDController controller;
        wbc::types::SpatialAcceleration ctrl_out;
        wbc::SpatialAccelerationTaskPtr task;
        wbc_msgs::msg::TaskStatus task_status_msg;

        void update(wbc::RobotModelPtr robot_model, const RigidBodyStateMsg& setpoint_msg){
            fromROS(setpoint_msg, setpoint);

            feedback.pose = robot_model->pose(task->tipFrame());
            feedback.twist = robot_model->twist(task->tipFrame());
            feedback.acceleration.setZero();
                
            ctrl_out = controller.update(setpoint.pose, 
                                            setpoint.twist, 
                                            setpoint.acceleration,
                                            feedback.pose,
                                            feedback.twist);                                           
            task->setReference(ctrl_out);
        }
        const TaskStatusMsg& computeTaskStatus(wbc::RobotModelPtr robot_model, const Eigen::VectorXd& qdd_solver_output,  const Eigen::VectorXd& qdd){
            task_status_msg.y_ref.resize(6);
            task_status_msg.y_solution.resize(6);
            task_status_msg.y.resize(6);

            Eigen::VectorXd y_solution = robot_model->spaceJacobian(task->tipFrame())*qdd_solver_output + robot_model->spatialAccelerationBias(task->tipFrame()).vector6d();
            Eigen::VectorXd y = robot_model->spaceJacobian(task->tipFrame())*qdd + robot_model->spatialAccelerationBias(task->tipFrame()).vector6d();
            
            task_status_msg.y_ref = std::vector<double>(task->y_ref.data(), task->y_ref.data() + task->y_ref.size());
            task_status_msg.y_solution = std::vector<double>(y_solution.data(), y_solution.data() + y_solution.size());
            task_status_msg.y = std::vector<double>(y.data(), y.data() + y.size());

            return task_status_msg;
        }
};

class JointPositionTaskInterface{
    using JointCommandMsg = robot_control_msgs::msg::JointCommand;
    using TaskStatusMsg = wbc_msgs::msg::TaskStatus; 

    public:
        wbc::types::JointCommand setpoint;
        wbc::types::JointState feedback;
        wbc::JointPosPDControllerPtr controller;
        wbc::JointAccelerationTaskPtr task;
        std::vector<int> joint_idx_map;
        Eigen::VectorXd ctrl_out;
        wbc_msgs::msg::TaskStatus task_status_msg;
        
        void update(wbc::RobotModelPtr robot_model, const JointCommandMsg& setpoint_msg, const std::vector<int>& joint_idx_map){
            fromROS(setpoint_msg, joint_idx_map, setpoint);
            feedback.position = robot_model->jointState().position;
            feedback.velocity = robot_model->jointState().velocity;
            ctrl_out = controller->update(setpoint.position, 
                                        setpoint.velocity, 
                                        setpoint.acceleration,
                                        feedback.position,
                                        feedback.velocity);
            task->setReference(ctrl_out);
        }
        const TaskStatusMsg& computeTaskStatus(wbc::RobotModelPtr robot_model, const Eigen::VectorXd& qdd_solver_output,  const Eigen::VectorXd& qdd){
            task_status_msg.y_ref = std::vector<double>(task->y_ref.data(), task->y_ref.data() + task->y_ref.size());
            task_status_msg.y_solution = std::vector<double>(qdd_solver_output.tail(robot_model->na()).data(), qdd_solver_output.tail(robot_model->na()).data() + robot_model->na());
            task_status_msg.y = std::vector<double>(qdd.tail(robot_model->na()).data(), qdd.tail(robot_model->na()).data() + robot_model->na());
            return task_status_msg;
        }
};


#endif  // WBC_ROS_TASK_INTERFACES_HPP