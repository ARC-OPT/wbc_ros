#include <wbc_ros/quadruped_controller.hpp>
#include <wbc/core/PluginLoader.hpp>
#include <sstream>

using namespace std;
using namespace wbc;
using namespace wbc::types;

QuadrupedController::QuadrupedController(const string& name, const rclcpp::NodeOptions & options) : 
    rclcpp_lifecycle::LifecycleNode("whole_body_control", options){
    param_listener = std::make_shared<whole_body_control::ParamListener>(this->get_node_parameters_interface());
}

void QuadrupedController::robot_state_callback(const RobotStateMsgPtr msg){
    has_robot_state = true;
    solver_output_msg.stamp = msg->stamp;
    fromROS(*msg, joint_idx_map, joint_state, floating_base_state);
}

void QuadrupedController::setpoint_callback(const WbcControlTargetMsgPtr msg){
    has_setpoint = true;
    control_target_msg = *msg;
}

void QuadrupedController::set_dynamic_params(whole_body_control::Params params){

    RCLCPP_INFO_STREAM(this->get_logger(), "Setting dynamic parameters for WBC");

    auto contacts_param = params.robot_model.contacts;
    contacts[0].mu = contacts_param.fr_leg.mu;
    contacts[1].mu = contacts_param.fl_leg.mu;
    contacts[2].mu = contacts_param.br_leg.mu;
    contacts[3].mu = contacts_param.bl_leg.mu;
    robot_model->setContacts(contacts);
    robot_model->setJointWeights(sortEigen(params.joint_weights, joint_idx_map));

    solver_output_msg.kp = std::vector<double>(params.p_gain.data(), params.p_gain.data() + params.p_gain.size());
    solver_output_msg.kd = std::vector<double>(params.d_gain.data(), params.d_gain.data() + params.d_gain.size());

    auto body_param = params.tasks.body_pose;   
    body_task_iface.task->setWeights(Eigen::Map<Eigen::VectorXd>(body_param.weights.data(), body_param.weights.size()));
    body_task_iface.controller.setPGain(Eigen::Map<Eigen::VectorXd>(body_param.p_gain.data(), body_param.p_gain.size()));
    body_task_iface.controller.setDGain(Eigen::Map<Eigen::VectorXd>(body_param.d_gain.data(), body_param.d_gain.size()));

    auto foot_fr_param = params.tasks.foot_fr_pose;
    foot_fr_iface.task->setWeights(Eigen::Map<Eigen::VectorXd>(foot_fr_param.weights.data(), foot_fr_param.weights.size()));
    foot_fr_iface.controller.setPGain(Eigen::Map<Eigen::VectorXd>(foot_fr_param.p_gain.data(), foot_fr_param.p_gain.size()));
    foot_fr_iface.controller.setDGain(Eigen::Map<Eigen::VectorXd>(foot_fr_param.d_gain.data(), foot_fr_param.d_gain.size()));

    auto foot_fl_param = params.tasks.foot_fl_pose;
    foot_fl_iface.task->setWeights(Eigen::Map<Eigen::VectorXd>(foot_fl_param.weights.data(), foot_fl_param.weights.size()));
    foot_fl_iface.controller.setPGain(Eigen::Map<Eigen::VectorXd>(foot_fl_param.p_gain.data(), foot_fl_param.p_gain.size()));
    foot_fl_iface.controller.setDGain(Eigen::Map<Eigen::VectorXd>(foot_fl_param.d_gain.data(), foot_fl_param.d_gain.size()));

    auto foot_br_param = params.tasks.foot_br_pose;
    foot_br_iface.task->setWeights(Eigen::Map<Eigen::VectorXd>(foot_br_param.weights.data(), foot_br_param.weights.size()));
    foot_br_iface.controller.setPGain(Eigen::Map<Eigen::VectorXd>(foot_br_param.p_gain.data(), foot_br_param.p_gain.size()));
    foot_br_iface.controller.setDGain(Eigen::Map<Eigen::VectorXd>(foot_br_param.d_gain.data(), foot_br_param.d_gain.size()));

    auto foot_bl_param = params.tasks.foot_bl_pose;
    foot_bl_iface.task->setWeights(Eigen::Map<Eigen::VectorXd>(foot_bl_param.weights.data(), foot_bl_param.weights.size()));
    foot_bl_iface.controller.setPGain(Eigen::Map<Eigen::VectorXd>(foot_bl_param.p_gain.data(), foot_bl_param.p_gain.size()));
    foot_bl_iface.controller.setDGain(Eigen::Map<Eigen::VectorXd>(foot_bl_param.d_gain.data(), foot_bl_param.d_gain.size()));

    auto force_fr_param = params.tasks.contact_force_fr;
    force_fr_task->setWeights(Eigen::Map<Eigen::VectorXd>(force_fr_param.weights.data(), force_fr_param.weights.size()));

    auto force_fl_param = params.tasks.contact_force_fl;
    force_fl_task->setWeights(Eigen::Map<Eigen::VectorXd>(force_fl_param.weights.data(), force_fl_param.weights.size()));

    auto force_br_param = params.tasks.contact_force_br;
    force_br_task->setWeights(Eigen::Map<Eigen::VectorXd>(force_br_param.weights.data(), force_br_param.weights.size()));

    auto force_bl_param = params.tasks.contact_force_bl;
    force_bl_task->setWeights(Eigen::Map<Eigen::VectorXd>(force_bl_param.weights.data(), force_bl_param.weights.size()));

    auto joint_pos_param = params.tasks.joint_position;    
    joint_pos_iface.task->setWeights(sortEigen(joint_pos_param.weights, joint_idx_map));
    joint_pos_iface.controller->setPGain(sortEigen(joint_pos_param.p_gain, joint_idx_map));
    joint_pos_iface.controller->setDGain(sortEigen(joint_pos_param.d_gain, joint_idx_map));
}

rclcpp_lifecycle::LifecycleNode::CallbackReturn QuadrupedController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/){

    params = param_listener->get_params();
    param_listener->setUserCallback([this](const auto& params) { set_dynamic_params(params); });

    string urdf_string;
    while (!this->get_parameter("robot_description", urdf_string))
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for parameter %s.", "/robot_description");
    while (!this->get_parameter("update_rate", update_rate))
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Waiting for parameter %s.", "/update_rate");
    if(update_rate <= 0){
        RCLCPP_FATAL(this->get_logger(), "Update Rate parameter is %i. Did you forget to set it?", update_rate);
        throw runtime_error("Invalid update_rate parameter");
    }

    RCLCPP_INFO(this->get_logger(), "Configuring robot model: %s", params.robot_model.type.c_str());

    RobotModelConfig robot_model_cfg;
    robot_model_cfg.file_or_string              = urdf_string;
    robot_model_cfg.floating_base               = true;
    robot_model_cfg.submechanism_file           = params.robot_model.submechanism_file;
    auto contacts_param = params.robot_model.contacts;
    contacts.push_back(Contact(contacts_param.fr_leg.name, 1.0, contacts_param.fr_leg.mu));
    contacts.push_back(Contact(contacts_param.fl_leg.name, 1.0, contacts_param.fl_leg.mu));
    contacts.push_back(Contact(contacts_param.br_leg.name, 1.0, contacts_param.br_leg.mu));
    contacts.push_back(Contact(contacts_param.bl_leg.name, 1.0, contacts_param.bl_leg.mu));
    robot_model_cfg.contact_points = contacts;

    PluginLoader::loadPlugin("libwbc-robot_models-" + params.robot_model.type + ".so");
    robot_model = shared_ptr<RobotModel>(RobotModelFactory::createInstance(params.robot_model.type));
    if(!robot_model->configure(robot_model_cfg)){
        RCLCPP_ERROR(this->get_logger(), "Failed to configure robot model");
        return CallbackReturn::ERROR;
    }

    for(uint i = 0; i < robot_model->na(); i++)
        joint_idx_map.push_back(robot_model->jointIndex(params.joint_names[i]));    

    {
        std::ostringstream oss;
        oss << "WBC Joint Names internal (pinocchio): ";
        for(auto n : robot_model->jointNames()) oss << n << ", ";
        RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
    }
    {
        std::ostringstream oss;
        oss << "WBC Joint Names external: ";
        for(auto n : params.joint_names) oss << n << ", ";
        RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
    }
    {
        std::ostringstream oss;
        oss << "WBC joint index map: ";
        for(auto j : joint_idx_map) oss << j << ", ";
        RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
    }

    RCLCPP_INFO(this->get_logger(), "Configuring solver: %s", params.solver.type.c_str());
    PluginLoader::loadPlugin("libwbc-solvers-" + params.solver.type + ".so");
    solver = shared_ptr<QPSolver>(QPSolverFactory::createInstance(params.solver.type));

    RCLCPP_INFO(this->get_logger(), "Configuring Tasks");
    vector<wbc::TaskPtr> tasks;

    // Body Pose Task
    string task_name = "body_pose";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto body_param = params.tasks.body_pose;       
    Eigen::VectorXd body_weights = Eigen::Map<Eigen::VectorXd>(body_param.weights.data(), body_param.weights.size());                      
    body_task_iface.task = std::make_shared<SpatialAccelerationTask>(TaskConfig(task_name, 0, body_weights, 1.0),
                                                                     robot_model,
                                                                     body_param.tip_frame); 
    tasks.push_back(body_task_iface.task);

    // Foot tasks
    task_name = "foot_fr_pose";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto foot_fr_param = params.tasks.foot_fr_pose;
    Eigen::VectorXd foot_fr_weights = Eigen::Map<Eigen::VectorXd>(foot_fr_param.weights.data(), foot_fr_param.weights.size());   
    foot_fr_iface.task = std::make_shared<SpatialAccelerationTask>(TaskConfig(task_name, 0, foot_fr_weights, 1.0), 
                                                                   robot_model,
                                                                   foot_fr_param.tip_frame); 
    tasks.push_back(foot_fr_iface.task);

    task_name = "foot_fl_pose";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto foot_fl_param = params.tasks.foot_fl_pose;
    Eigen::VectorXd foot_fl_weights = Eigen::Map<Eigen::VectorXd>(foot_fl_param.weights.data(), foot_fl_param.weights.size());
    foot_fl_iface.task = std::make_shared<SpatialAccelerationTask>(TaskConfig(task_name, 0, foot_fl_weights, 1.0),
                                                                   robot_model,
                                                                   foot_fl_param.tip_frame);
    tasks.push_back(foot_fl_iface.task);

    task_name = "foot_bl_pose";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto foot_bl_param = params.tasks.foot_bl_pose;
    Eigen::VectorXd foot_bl_weights = Eigen::Map<Eigen::VectorXd>(foot_bl_param.weights.data(), foot_bl_param.weights.size());
    foot_bl_iface.task = std::make_shared<SpatialAccelerationTask>(TaskConfig(task_name, 0, foot_bl_weights, 1.0),
                                                                   robot_model,
                                                                   foot_bl_param.tip_frame);
    tasks.push_back(foot_bl_iface.task);

    task_name = "foot_br_pose";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto foot_br_param = params.tasks.foot_br_pose;
    Eigen::VectorXd foot_br_weights = Eigen::Map<Eigen::VectorXd>(foot_br_param.weights.data(), foot_br_param.weights.size());
    foot_br_iface.task = std::make_shared<SpatialAccelerationTask>(TaskConfig(task_name, 0, foot_br_weights, 1.0),
                                                                   robot_model,
                                                                   foot_br_param.tip_frame);
    tasks.push_back(foot_br_iface.task);

    // Contact force tasks
    task_name = "foot_fr_force";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto force_fr_param = params.tasks.contact_force_fr;
    Eigen::VectorXd force_fr_weights = Eigen::Map<Eigen::VectorXd>(force_fr_param.weights.data(), force_fr_param.weights.size());
    force_fr_task = std::make_shared<ContactForceTask>(TaskConfig(task_name, 0, force_fr_weights, 1.0),
                                                       robot_model);
    tasks.push_back(force_fr_task);

    task_name = "foot_fl_force";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto force_fl_param = params.tasks.contact_force_fl;
    Eigen::VectorXd force_fl_weights = Eigen::Map<Eigen::VectorXd>(force_fl_param.weights.data(), force_fl_param.weights.size());
    force_fl_task = std::make_shared<ContactForceTask>(TaskConfig(task_name, 0, force_fl_weights, 1.0),
                                                       robot_model);
    tasks.push_back(force_fl_task);

    task_name = "foot_br_force";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto force_br_param = params.tasks.contact_force_br;
    Eigen::VectorXd force_br_weights = Eigen::Map<Eigen::VectorXd>(force_br_param.weights.data(), force_br_param.weights.size());
    force_br_task = std::make_shared<ContactForceTask>(TaskConfig(task_name, 0, force_br_weights, 1.0),
                                                       robot_model);
    tasks.push_back(force_br_task);

    task_name = "foot_bl_force";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto force_bl_param = params.tasks.contact_force_bl;
    Eigen::VectorXd force_bl_weights = Eigen::Map<Eigen::VectorXd>(force_bl_param.weights.data(), force_bl_param.weights.size());
    force_bl_task = std::make_shared<ContactForceTask>(TaskConfig(task_name, 0, force_bl_weights, 1.0),
                                                       robot_model);
    tasks.push_back(force_bl_task);

    // Joint position task
    task_name = "joint_position";
    RCLCPP_INFO(this->get_logger(), "Task %s", task_name.c_str());
    auto joint_pos_param = params.tasks.joint_position;    
    Eigen::VectorXd joint_position_weights = sortEigen(joint_pos_param.weights, joint_idx_map);
    joint_pos_iface.task = std::make_shared<JointAccelerationTask>(TaskConfig(task_name, 0, joint_position_weights, 1.0), 
                                                                   robot_model,
                                                                   params.joint_names); 
    joint_pos_iface.controller = std::make_shared<JointPosPDController>(params.joint_names.size());
    tasks.push_back(joint_pos_iface.task);

    RCLCPP_INFO(this->get_logger(), "Configuring scene: AccelerationSceneReducedTSID");
    scene = std::make_shared<AccelerationSceneReducedTSID>(robot_model, solver, 1.0/params.update_rate, (uint)3);
    if(!scene->configure(tasks)){
        RCLCPP_ERROR(this->get_logger(), "Failed to configure scene");
        return CallbackReturn::ERROR;
    } 

    set_dynamic_params(params);

    joint_state.position.resize(robot_model->na());
    joint_state.velocity.resize(robot_model->na());
    joint_state.velocity.setZero();
    joint_state.acceleration.resize(robot_model->na());
    joint_state.acceleration.setZero();

    solver_output.position.resize(robot_model->na());
    solver_output.position.setZero();
    solver_output.velocity.resize(robot_model->na());
    solver_output.velocity.setZero();
    solver_output.acceleration.resize(robot_model->na());
    solver_output.acceleration.setZero();
    solver_output.effort.resize(robot_model->na());
    solver_output.effort.setZero();

    solver_output_act_msg.position.resize(robot_model->na());
    solver_output_act_msg.velocity.resize(robot_model->na());
    solver_output_act_msg.acceleration.resize(robot_model->na());
    solver_output_act_msg.effort.resize(robot_model->na());

    
    // Subscribers/Publishers

    robot_state_subscriber = this->create_subscription<RobotStateMsg>("~/robot_state",
        QOS_BEST_EFFORT_NO_DEPTH, bind(&QuadrupedController::robot_state_callback, this, placeholders::_1));

    control_target_subscriber = this->create_subscription<WbcControlTargetMsg>("~/setpoint", 
        QOS_BEST_EFFORT_NO_DEPTH, bind(&QuadrupedController::setpoint_callback, this, placeholders::_1));

    solver_output_publisher = this->create_publisher<JointCommandMsg>("~/solver_output", QOS_RELIABLE_NO_DEPTH);
    timing_stats_publisher = this->create_publisher<TimingStatsMsg>("~/timing_ms", QOS_BEST_EFFORT_NO_DEPTH);

    task_status_publisher = this->create_publisher<WbcTaskStatusMsg>("~/task_status", QOS_BEST_EFFORT_NO_DEPTH);

    //  Timer to run control loop

    timer = rclcpp::create_timer(this, this->get_clock(), chrono::milliseconds((int)1000.0/params.update_rate), bind(&QuadrupedController::updateController, this));
    timer->cancel(); // Cancel here to start the timer on activate

    RCLCPP_INFO(this->get_logger(), "QuadrupedController configured successfully");

    return rclcpp_lifecycle::LifecycleNode::CallbackReturn::SUCCESS;
}

void QuadrupedController::handleContacts(const ContactsMsg& msg){
    fromROS(msg, contacts);
    assert(contacts.size() == 4);
    robot_model->setContacts(contacts);

    // Activate force tasks / deactivate position tasks for legs which are in contact.

    // Front right Leg
    if(contacts[0].active){
        foot_fr_iface.task->setActivation(0);
        force_fr_task->setActivation(1);
        fromROS(msg.wrenches[0], contact_force_fr);
        force_fr_task->setReference(contact_force_fr);
    }
    else{
        foot_fr_iface.task->setActivation(1);
        force_fr_task->setActivation(0);
    }

    // Front left Leg
    if(contacts[1].active){
        foot_fl_iface.task->setActivation(0);
        force_fl_task->setActivation(1);
        fromROS(msg.wrenches[1], contact_force_fl);
        force_fl_task->setReference(contact_force_fl);
    }
    else{
        foot_fl_iface.task->setActivation(1);
        force_fl_task->setActivation(0);
    }

    // Back right Leg
    if(contacts[2].active){
        foot_br_iface.task->setActivation(0);
        force_br_task->setActivation(1);
        fromROS(msg.wrenches[2], contact_force_br);
        force_br_task->setReference(contact_force_br);
    }
    else{
        foot_br_iface.task->setActivation(1);
        force_br_task->setActivation(0);
    }

    // Back left Leg
    if(contacts[3].active){
        foot_bl_iface.task->setActivation(0);
        force_bl_task->setActivation(1);
        fromROS(msg.wrenches[3], contact_force_bl);
        force_bl_task->setReference(contact_force_bl);
    }
    else{
        foot_bl_iface.task->setActivation(1);
        force_bl_task->setActivation(0);
    }
}

void QuadrupedController::updateController(){
    // Do not do anything if there is no robot state
    if(!has_robot_state){
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "No robot state received");
        return;
    }

    rclcpp::Time start_time = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    timing_stats.desired_period = 1000.0/update_rate;
    if(stamp.nanoseconds() != 0)
        timing_stats.actual_period = (rclcpp::Clock(RCL_SYSTEM_TIME).now() - stamp).seconds()*1000.0;
    stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();

    // 1. Update the internal robot model with the current robot state, floating base state, and contact information
    rclcpp::Time start = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    robot_model->update(joint_state.position, joint_state.velocity, joint_state.acceleration,
                        floating_base_state.pose, floating_base_state.twist, floating_base_state.acceleration);        
    timing_stats.time_robot_model_update = (rclcpp::Clock(RCL_SYSTEM_TIME).now() - start).seconds()*1000.0;
    
    task_status_msg.body_pose_task_status.activation = body_task_iface.task->activation;
    task_status_msg.body_pose_task_status.weights = std::vector<double>(body_task_iface.task->weights.data(), body_task_iface.task->weights.data() + body_task_iface.task->weights.size());         
    toROS(robot_model->pose(body_task_iface.task->tipFrame()), robot_model->twist(body_task_iface.task->tipFrame()), types::SpatialAcceleration(), task_status_msg.body_pose_feedback);

    task_status_msg.fr_foot_task_status.activation = foot_fr_iface.task->activation;
    task_status_msg.fr_foot_task_status.weights = std::vector<double>(foot_fr_iface.task->weights.data(), foot_fr_iface.task->weights.data() + foot_fr_iface.task->weights.size());
    toROS(robot_model->pose(foot_fr_iface.task->tipFrame()), robot_model->twist(foot_fr_iface.task->tipFrame()), types::SpatialAcceleration(), task_status_msg.fr_foot_feedback);

    task_status_msg.fl_foot_task_status.activation = foot_fl_iface.task->activation;
    task_status_msg.fl_foot_task_status.weights = std::vector<double>(foot_fl_iface.task->weights.data(), foot_fl_iface.task->weights.data() + foot_fl_iface.task->weights.size());                 
    toROS(robot_model->pose(foot_fl_iface.task->tipFrame()), robot_model->twist(foot_fl_iface.task->tipFrame()), types::SpatialAcceleration(), task_status_msg.fl_foot_feedback);

    task_status_msg.br_foot_task_status.activation = foot_br_iface.task->activation;
    task_status_msg.br_foot_task_status.weights = std::vector<double>(foot_br_iface.task->weights.data(), foot_br_iface.task->weights.data() + foot_br_iface.task->weights.size());                 
    toROS(robot_model->pose(foot_br_iface.task->tipFrame()), robot_model->twist(foot_br_iface.task->tipFrame()), types::SpatialAcceleration(), task_status_msg.br_foot_feedback);

    task_status_msg.bl_foot_task_status.activation = foot_bl_iface.task->activation;
    task_status_msg.bl_foot_task_status.weights = std::vector<double>(foot_bl_iface.task->weights.data(), foot_bl_iface.task->weights.data() + foot_bl_iface.task->weights.size());                 
    toROS(robot_model->pose(foot_bl_iface.task->tipFrame()), robot_model->twist(foot_bl_iface.task->tipFrame()), types::SpatialAcceleration(), task_status_msg.bl_foot_feedback);

    task_status_msg.joint_position_task_status.activation = joint_pos_iface.task->activation;
    task_status_msg.joint_position_task_status.weights = std::vector<double>(joint_pos_iface.task->weights.data(), joint_pos_iface.task->weights.data() + joint_pos_iface.task->weights.size());                 
    toROS(joint_state, joint_idx_map, task_status_msg.joint_position_feedback);
    task_status_publisher->publish(task_status_msg);
    

    // Only compute control output if there is a setpoint
    if(!has_setpoint){
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "No WBC control target received");
        return;
    }

    // 2. Update Tasks and contacts
    start = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    handleContacts(control_target_msg.contacts);
    body_task_iface.update(robot_model, control_target_msg.body_pose_setpoint);
    foot_fr_iface.update(robot_model, control_target_msg.fr_foot_setpoint);    
    foot_fl_iface.update(robot_model, control_target_msg.fl_foot_setpoint);    
    foot_br_iface.update(robot_model, control_target_msg.br_foot_setpoint);    
    foot_bl_iface.update(robot_model, control_target_msg.bl_foot_setpoint);    
    joint_pos_iface.update(robot_model, control_target_msg.joint_position_setpoint, joint_idx_map);

    // 3. Set up QP
    qp = scene->update();
    timing_stats.time_scene_update = (rclcpp::Clock(RCL_SYSTEM_TIME).now() - start).seconds()*1000.0;

    // 4. Solve the QP
    start = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    solver_output = scene->solve(qp);    

    timing_stats.time_solve = (rclcpp::Clock(RCL_SYSTEM_TIME).now() - start).seconds()*1000.0;

    // 5. Integrate and publish solution (independt joints)
    joint_integrator.integrate(robot_model->jointState(), solver_output, 1.0/update_rate, types::CommandMode::ACCELERATION, IntegrationMethod::RECTANGULAR, true);

    toROS(solver_output, joint_idx_map, solver_output_msg);
    solver_output_publisher->publish(solver_output_msg);

    timing_stats.time_per_cycle = (rclcpp::Clock(RCL_SYSTEM_TIME).now() - stamp).seconds()*1000.0;
    timing_stats_publisher->publish(timing_stats);
}


void QuadrupedController::printAll(){
    cout<<"Robot state"<<endl;
    cout<<"Joint pos:  "<<joint_state.position.transpose()<<endl;
    cout<<"Joint vel:  "<<joint_state.velocity.transpose()<<endl;
    cout<<"FB pos:     "<<floating_base_state.pose.position.transpose()<<endl;
    cout<<"FB ori:     "<<floating_base_state.pose.orientation.coeffs().transpose()<<endl;
    cout<<"FB lin vel: "<<floating_base_state.twist.linear.transpose()<<endl;
    cout<<"FB ang vel: "<<floating_base_state.twist.angular.transpose()<<endl;
    cout<<"FB lin acc: "<<floating_base_state.acceleration.linear.transpose()<<endl;
    cout<<"FB ang acc: "<<floating_base_state.acceleration.angular.transpose()<<endl<<endl;
    cout<<"Contact states"; for(auto& contact : robot_model->getContacts()) cout<<" "<<contact.active; cout<<endl<<endl;

    cout<<"Body Task active: "<<body_task_iface.task->activation<<endl;
    cout<<"Body Task Setpoint "<<endl;
    cout<<"Pos:     "<<body_task_iface.setpoint.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<body_task_iface.setpoint.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<body_task_iface.setpoint.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<body_task_iface.setpoint.twist.angular.transpose()<<endl;
    cout<<"Lin acc: "<<body_task_iface.setpoint.acceleration.linear.transpose()<<endl;
    cout<<"Ang acc: "<<body_task_iface.setpoint.acceleration.angular.transpose()<<endl;
    cout<<"Body Task Feedback"<<endl;
    cout<<"Pos:     "<<body_task_iface.feedback.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<body_task_iface.feedback.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<body_task_iface.feedback.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<body_task_iface.feedback.twist.angular.transpose()<<endl;
    cout<<"Control out: "<<body_task_iface.ctrl_out.vector6d().transpose()<<endl;

    cout<<"Foot_fr Task active: "<<foot_fr_iface.task->activation<<endl;
    cout<<"Foot_fr Task Setpoint"<<endl;
    cout<<"Pos:     "<<foot_fr_iface.setpoint.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_fr_iface.setpoint.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_fr_iface.setpoint.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_fr_iface.setpoint.twist.angular.transpose()<<endl;
    cout<<"Lin acc: "<<foot_fr_iface.setpoint.acceleration.linear.transpose()<<endl;
    cout<<"Ang acc: "<<foot_fr_iface.setpoint.acceleration.angular.transpose()<<endl;
    cout<<"Foot_fr Task Feedback"<<endl;
    cout<<"Pos:     "<<foot_fr_iface.feedback.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_fr_iface.feedback.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_fr_iface.feedback.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_fr_iface.feedback.twist.angular.transpose()<<endl;
    cout<<"Control out: "<<foot_fr_iface.ctrl_out.vector6d().transpose()<<endl;

    cout<<"Foot_fl Task active: "<<foot_fl_iface.task->activation<<endl;
    cout<<"Foot_fl Task Setpoint"<<endl;
    cout<<"Pos:     "<<foot_fl_iface.setpoint.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_fl_iface.setpoint.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_fl_iface.setpoint.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_fl_iface.setpoint.twist.angular.transpose()<<endl;
    cout<<"Lin acc: "<<foot_fl_iface.setpoint.acceleration.linear.transpose()<<endl;
    cout<<"Ang acc: "<<foot_fl_iface.setpoint.acceleration.angular.transpose()<<endl;
    cout<<"Foot_fl Task Feedback"<<endl;
    cout<<"Pos:     "<<foot_fl_iface.feedback.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_fl_iface.feedback.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_fl_iface.feedback.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_fl_iface.feedback.twist.angular.transpose()<<endl;
    cout<<"Control out: "<<foot_fl_iface.ctrl_out.vector6d().transpose()<<endl;

    cout<<"Foot_br Task active: "<<foot_br_iface.task->activation<<endl;
    cout<<"Foot_br Task Setpoint"<<endl;
    cout<<"Pos:     "<<foot_br_iface.setpoint.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_br_iface.setpoint.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_br_iface.setpoint.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_br_iface.setpoint.twist.angular.transpose()<<endl;
    cout<<"Lin acc: "<<foot_br_iface.setpoint.acceleration.linear.transpose()<<endl;
    cout<<"Ang acc: "<<foot_br_iface.setpoint.acceleration.angular.transpose()<<endl;
    cout<<"Foot_br Task Feedback"<<endl;
    cout<<"Pos:     "<<foot_br_iface.feedback.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_br_iface.feedback.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_br_iface.feedback.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_br_iface.feedback.twist.angular.transpose()<<endl;
    cout<<"Control out: "<<foot_br_iface.ctrl_out.vector6d().transpose()<<endl;

    cout<<"Foot_bl Task active: "<<foot_bl_iface.task->activation<<endl;
    cout<<"Foot_bl Task Setpoint"<<endl;
    cout<<"Pos:     "<<foot_bl_iface.setpoint.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_bl_iface.setpoint.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_bl_iface.setpoint.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_bl_iface.setpoint.twist.angular.transpose()<<endl;
    cout<<"Lin acc: "<<foot_bl_iface.setpoint.acceleration.linear.transpose()<<endl;
    cout<<"Ang acc: "<<foot_bl_iface.setpoint.acceleration.angular.transpose()<<endl;
    cout<<"Foot_bl Task Feedback"<<endl;
    cout<<"Pos:     "<<foot_bl_iface.feedback.pose.position.transpose()<<endl;
    cout<<"Ori:     "<<foot_bl_iface.feedback.pose.orientation.coeffs().transpose()<<endl;
    cout<<"Lin vel: "<<foot_bl_iface.feedback.twist.linear.transpose()<<endl;
    cout<<"Ang vel: "<<foot_bl_iface.feedback.twist.angular.transpose()<<endl;
    cout<<"Control out: "<<foot_bl_iface.ctrl_out.vector6d().transpose()<<endl;

    cout<<"Contact force task (fr) active: "<<force_fr_task->activation<<endl;
    cout<<"Contact force task (fl) active: "<<force_fl_task->activation<<endl;
    cout<<"Contact force task (br) active: "<<force_br_task->activation<<endl;
    cout<<"Contact force task (bl) active: "<<force_bl_task->activation<<endl;

    cout<<"Joint position task active: "<<joint_pos_iface.task->activation<<endl;
    cout<<"Joint position task setpoint: "<<endl;
    cout<<"Pos: "<<joint_pos_iface.setpoint.position.transpose()<<endl;
    cout<<"Vel: "<<joint_pos_iface.setpoint.velocity.transpose()<<endl;
    cout<<"Acc: "<<joint_pos_iface.setpoint.acceleration.transpose()<<endl;
    cout<<"Joint position task feedback: "<<endl;
    cout<<"Pos: "<<joint_pos_iface.feedback.position.transpose()<<endl;
    cout<<"Vel: "<<joint_pos_iface.feedback.velocity.transpose()<<endl;
    cout<<"Acc: "<<joint_pos_iface.feedback.acceleration.transpose()<<endl;
    cout<<"Control out: "<<joint_pos_iface.ctrl_out.transpose()<<endl;

    cout<<"Target contacts"<<endl;
    cout<<control_target_msg.contacts.active[0]<<" "<<control_target_msg.contacts.active[1]<<endl;

    cout<<"Last solver output: "<<endl;
    cout<<"Position: "; for(auto i : solver_output_msg.position) cout<<i<<" "; cout<<endl;
    cout<<"velocity: "; for(auto i : solver_output_msg.velocity) cout<<i<<" "; cout<<endl;
    cout<<"acceleration: "; for(auto i : solver_output.acceleration) cout<<i<<" "; cout<<endl;
    cout<<"torque: "; for(auto i : solver_output.effort) cout<<i<<" "; cout<<endl;
    cout<<"Contact force (fr): "<<scene->getSolverOutputRaw().tail(12).segment(0,3).transpose()<<endl;
    cout<<"Contact force (fl): "<<scene->getSolverOutputRaw().tail(12).segment(3,3).transpose()<<endl;
    cout<<"Contact force (br): "<<scene->getSolverOutputRaw().tail(12).segment(6,3).transpose()<<endl;
    cout<<"Contact force (bl): "<<scene->getSolverOutputRaw().tail(12).segment(9,3).transpose()<<endl<<endl;
}


rclcpp_lifecycle::LifecycleNode::CallbackReturn QuadrupedController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/){
    has_robot_state = has_setpoint = false;
    body_task_iface.task->reset();
    foot_fr_iface.task->reset();
    foot_fl_iface.task->reset();
    foot_br_iface.task->reset();
    foot_bl_iface.task->reset();
    joint_pos_iface.task->reset();
    
    joint_integrator.reinit();
    timer->reset();

    RCLCPP_INFO(this->get_logger(), "Whole-Body Controller is running at %li Hz", params.update_rate);

    return rclcpp_lifecycle::LifecycleNode::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::LifecycleNode::CallbackReturn QuadrupedController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/){
    timer->cancel();
    return rclcpp_lifecycle::LifecycleNode::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::LifecycleNode::CallbackReturn QuadrupedController::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/){
    joint_idx_map.clear();
    contacts.clear();

    robot_state_subscriber.reset();
    timing_stats_publisher.reset();
    solver_output_publisher.reset();
    robot_model.reset();
    scene.reset();
    solver.reset();
    
    return rclcpp_lifecycle::LifecycleNode::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::LifecycleNode::CallbackReturn QuadrupedController::on_error(const rclcpp_lifecycle::State & /*previous_state*/){
    return rclcpp_lifecycle::LifecycleNode::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::LifecycleNode::CallbackReturn QuadrupedController::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/){
    return rclcpp_lifecycle::LifecycleNode::CallbackReturn::SUCCESS;
}

int main(int argc, char* argv[]) {
	rclcpp::init(argc, argv);
	auto node = std::make_shared<QuadrupedController>("whole_body_control");
	rclcpp::spin(node->get_node_base_interface());
	rclcpp::shutdown();
	return 0;
}
