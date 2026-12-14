#ifndef WBC_ROS_BIPED_CONTROLLER_HPP
#define WBC_ROS_BIPED_CONTROLLER_HPP

#include <wbc/core/Scene.hpp>
#include <wbc/core/QPSolver.hpp>
#include <wbc/core/QuadraticProgram.hpp>
#include <wbc/tools/JointIntegrator.hpp>
#include <wbc/scenes/acceleration_reduced_tsid/AccelerationSceneReducedTSID.hpp>
#include <wbc/tasks/ContactWrenchTask.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <wbc_msgs/msg/biped_control_target.hpp>
#include <wbc_msgs/msg/biped_task_status.hpp>
#include <wbc_ros/qos_settings.hpp>
#include <wbc_ros/task_interfaces.hpp>
#include "wbc_ros/biped_controller_parameters.hpp"


/** @brief ROS 2 Interface for the Whole-Body Controller specific to bipedal walking. 
 * 
 * @b Published @b Topics:
 *  - @c ~/solver_output (@c robot_control_msgs/msg/JointCommand) - The QP solution (position, velocity, torque) in independent joint space
 *  - @c ~/timing_stats (@c wbc_msgs/msg/TimingStats) - Debug message showing the computation time
 *
 * @b Subscribed @b Topics:
 *  - @c ~/setpoint (@c wbc_msgs::msg::BipedControlTarget) - Setpoint for the whole-body controller (COM & feet setpoints, contact forces, contact states)
 *  - @c ~/robot_state (@c robot_control_msgs/msg/RobotState) - Joint and floating base state of the robot
 * 
 * @b Parameters: 
 * - See @c src/whole_body_control_param_definitions.yaml
 * 
 * This Controller implements a reduced Task Space Invese Dynamics (TSID) controller (https://github.com/stack-of-tasks/tsid).
 * It gets the feet trajectories, the CoM trajectory, as well as the feet contact forces as input, and produces
 * a joint position, velocity, acceleration and torque as output.
 * The reduced TSID sets up and solves the following QP:
 * 
 *  \f[
 *        \begin{array}{ccc}
 *        \underset{\mathbf{\ddot{q}},\mathbf{f}}{\text{minimize}} &  \| \underbrace{\left(\mathbf{J}_{com}\ddot{\mathbf{q}} - \dot{\mathbf{v}}_{d,com} + \dot{\mathbf{J}}_{com}\dot{\mathbf{q}}\right)}_{\text{Center of mass}} + 
 *        \underbrace{\sum_i \left(\mathbf{J}_i\ddot{\mathbf{q}} - \dot{\mathbf{v}}_{d,i} + \dot{\mathbf{J}}_i\dot{\mathbf{q}}\right)}_{\text{Feet positions}} + 
 *        \underbrace{\sum_i\left(\mathbf{f}_{d,i} - \mathbf{f}\right)}_{\text{Feet contact forces}}\|_2 \\
 *         & & \\
 *           s.t.  & \mathbf{H}\mathbf{\ddot{q}} + \mathbf{h} = \mathbf{S}\mathbf{\tau} + \mathbf{J}_{c,i}^T\mathbf{f} \quad \forall i & \text{(Equations of motion)}\\
 *                 & \mathbf{J}_{c,i}\mathbf{\ddot{q}} = -\dot{\mathbf{J}}_{c,i}\dot{q} \quad \forall i & \text{(Rigid Contacts)}\\
 *                 & \mathbf{e}^T_x \mathbf{f}_i ≤ \mu\mathbf{e}_z \mathbf{f}_i, \quad \forall i & \text{(Friction cone)} \\
 *                 & \mathbf{\tau}_m \leq \mathbf{\tau} \leq \mathbf{\tau}_M & \text{(Torque limits)}\\
 *        \end{array}
 *  \f]
 * and computes
 *  \f[
 *        \tau = \mathbf{H}\ddot{\mathbf{q}} + \mathbf{h} - \sum_i \mathbf{J}_{c,i}^T\mathbf{f}
 *  \f]
 * where
 *  \f[
 *        \dot{\mathbf{v}}_{d,i} = \dot{\mathbf{v}}_{r,i} + \mathbf{K}_d(\mathbf{v}_{r,i}-\mathbf{v}_i) + \mathbf{K}_p(\mathbf{x}_{r,i}-\mathbf{x}_i)
 *  \f]
 * with 
 *  \f[
 *        \begin{array}{ccc}
 *            i & - & \text{Foot index} \\
 *            n & - & \text{No. of robot joints} \\
 *            \mathbf{J}_i \in \mathbb{R}^{3 \times (n+6)} & - & \text{i-th Foot Jacobian} \\
 *            \mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}} \in \mathbb{R}^{n+6}& - & \text{Joint position, velocity, acceleration} \\ 
 *            \mathbf{\tau} \in \mathbb{R}^{n} & - & \text{Joint torques} \\ 
 *            \mathbf{f}_i \in \mathbb{R}^{3} & - & \text{Contact force of the i-th foot} \\ 
 *            \mathbf{f}_{d,i} \in \mathbb{R}^{3} & - & \text{Desired contact force of the i-th foot} \\ 
 *            \mathbf{H} \in \mathbb{R}^{(n+6) \times (n+6)} & - & \text{Joint space mass-inertia matrix} \\ 
 *            \mathbf{J}_c \in \mathbb{R}^{3 \times (n+6)} & - & \text{Contact Jacobian} \\ 
 *            \mathbf{S} \in \mathbb{R}^{(n+6) \times (n)}& - & \text{Actuator selection matrix} \\ 
 *            \mathbf{h} \in \mathbb{R}^{n+6}& - & \text{Bias forces/torques} \\ 
 *            \mathbf{e} \in \mathbb{R}^3 &- &\text{Unit vector}\\
 *            \mu \in \mathbb{R} &- &\text{Contact friction coefficient}\\
 *            \mathbf{\tau}_m,\mathbf{\tau}_M \in \mathbb{R}^{n}& - & \text{Min./Max. joint torques} \\ 
 *            \mathbf{x}_i,\mathbf{v}_i & - & \text{Position, velocity of the feet} \\ 
 *            \mathbf{x}_{r,i},\mathbf{v}_{r,i},\dot{\mathbf{v}}_{r,i} & - & \text{Desired position, velocity, acceleration of the feet} \\ 

 *        \end{array}
 *  \f]
 * 
 * Note: 
 *   - The QP considers the floating base of the robot, so most of the quantities include the virtual joints of the floating base (dimension n+6)
 *   - The constraints above are simplified. Additionally, there are terms considering the joint position/velocity/acceleration limits  
 */
class BipedController : public rclcpp_lifecycle::LifecycleNode{

    using JointCommandMsg = robot_control_msgs::msg::JointCommand;
    using JointCommandPublisher = rclcpp::Publisher<JointCommandMsg>;

    using RobotStateMsg = robot_control_msgs::msg::RobotState;
    using RobotStateMsgPtr = std::shared_ptr<RobotStateMsg>;
    using RobotStateSubscription = rclcpp::Subscription<RobotStateMsg>::SharedPtr;

    using ContactsMsg = robot_control_msgs::msg::Contacts;

    using TimingStatsMsg = wbc_msgs::msg::WbcTimingStats;
    using TimingStatsPublisher = rclcpp::Publisher<TimingStatsMsg>;

    using RigidBodyStateMsg = robot_control_msgs::msg::RigidBodyState;

    using WbcControlTargetMsg = wbc_msgs::msg::BipedControlTarget;
    using WbcControlTargetMsgPtr = std::shared_ptr<WbcControlTargetMsg>;
    using WbcControlTargetSubscription = rclcpp::Subscription<WbcControlTargetMsg>::SharedPtr;

    using TaskStatusMsg = wbc_msgs::msg::TaskStatus; 

    using WbcTaskStatusMsg = wbc_msgs::msg::BipedTaskStatus;
    using WbcTaskStatusMsgPtr = std::shared_ptr<WbcTaskStatusMsg>;
    using WbcTaskStatusPublisher = rclcpp::Publisher<WbcTaskStatusMsg>;

    public:
        BipedController(const std::string& name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
        ~BipedController(){};

        virtual CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
        virtual CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
        virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
        virtual CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
        virtual CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;
        virtual CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

        void updateController();
        void handleContacts(const ContactsMsg& msg);
        void robot_state_callback(const RobotStateMsgPtr msg);
        void set_dynamic_params(whole_body_control::Params params);
        void setpoint_callback(const WbcControlTargetMsgPtr msg);
        void printAll();

    protected:
        RbsTaskInterface body_task_iface;
        RbsTaskInterface foot_l_iface;
        RbsTaskInterface foot_r_iface;
        JointPositionTaskInterface joint_pos_iface;

        wbc::ContactWrenchTaskPtr force_l_task;
        wbc::ContactWrenchTaskPtr force_r_task;

        std::shared_ptr<wbc::AccelerationSceneReducedTSID> scene;
        wbc::RobotModelPtr robot_model;
        wbc::QPSolverPtr solver;
        wbc::types::JointState joint_state;
        wbc::types::RigidBodyState floating_base_state;
        wbc::types::Wrench contact_force_l, contact_force_r;
        std::vector<wbc::types::Contact> contacts;
        bool has_robot_state, has_setpoint;
        int update_rate;
        wbc::types::JointCommand solver_output;
        wbc::HierarchicalQP qp;
        wbc::JointIntegrator joint_integrator;
        
		WbcControlTargetSubscription control_target_subscriber;
        WbcControlTargetMsg control_target_msg;

        JointCommandMsg solver_output_msg, solver_output_act_msg;
        JointCommandPublisher::SharedPtr solver_output_publisher;

        TimingStatsMsg timing_stats;
        TimingStatsPublisher::SharedPtr timing_stats_publisher;

        RobotStateSubscription robot_state_subscriber;
        RobotStateMsgPtr robot_state_msg;

        rclcpp::Time stamp;
        rclcpp::TimerBase::SharedPtr timer;

        std::shared_ptr<whole_body_control::ParamListener> param_listener;
        whole_body_control::Params params;

        WbcTaskStatusPublisher::SharedPtr task_status_publisher;
        WbcTaskStatusMsg task_status_msg;

        std::vector<int> joint_idx_map;

};

#endif
