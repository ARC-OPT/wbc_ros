import sys
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch.actions import RegisterEventHandler, EmitEvent, TimerAction
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import os
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import yaml
from launch.events import matches_action


def autostart(node):
    """Configure the lifecycle node right after launch and activate it once it reaches 'inactive'."""
    return [
        node,
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_ACTIVATE))])),
        EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_CONFIGURE)),
    ]


def generate_launch_description():
        
    config_file_path = os.path.join('src', 'wbc_ros', 'config', 'hyper_2_example', 'hyper_2_controllers.yaml')
    with open(config_file_path, 'r') as f:
        config = yaml.safe_load(f)
    urdf_path = config['/**']['ros__parameters']['robot_urdf_path']
    
    controller = LifecycleNode(
        package='wbc_ros',
        executable='biped_controller',
        name='whole_body_control',
        namespace='',
        parameters=[config_file_path,
                    {'robot_description': ParameterValue(Command(['cat ', urdf_path]), value_type=str)}],
        remappings=[('/whole_body_control/robot_state',   '/mujoco/robot_state'),
                    ('/whole_body_control/solver_output', '/mujoco/joint_command')],
        output='screen'
    )

    # Optional walking pattern generator, generates the WBC setpoint from a velocity command (~/control_target).
    pattern_generator = LifecycleNode(
        package='wbc_ros',
        executable='biped_pattern_generator',
        name='biped_pattern_generator',
        namespace='',
        parameters=[config_file_path,
                    {'robot_description': ParameterValue(Command(['cat ', urdf_path]), value_type=str)}],
        remappings=[('/biped_pattern_generator/robot_state',     '/mujoco/robot_state'),
                    ('/biped_pattern_generator/setpoint',        '/whole_body_control/setpoint'),
                    ('/biped_pattern_generator/wbc_task_status', '/whole_body_control/task_status'),
                    ('/biped_pattern_generator/control_target',  '/pattern_generator/control_target')],
        output='screen'
    )
    # Optional squat generator, generates the WBC setpoint for a squatting motion along the z-axis.
    # Activate either the pattern generator or the squat generator, not both (they publish to the same topic).
    squat_generator = LifecycleNode(
        package='wbc_ros',
        executable='biped_squat_generator',
        name='biped_squat_generator',
        namespace='',
        parameters=[config_file_path,
                    {'robot_description': ParameterValue(Command(['cat ', urdf_path]), value_type=str)}],
        remappings=[('/biped_squat_generator/robot_state',     '/mujoco/robot_state'),
                    ('/biped_squat_generator/setpoint',        '/whole_body_control/setpoint'),
                    ('/biped_squat_generator/wbc_task_status', '/whole_body_control/task_status')],
        output='screen'
    )
    return LaunchDescription(autostart(controller) + autostart(pattern_generator))
