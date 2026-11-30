"""Cartesian controller launch entry."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

from robot_common_launch import (
    detect_controllers,
    create_controller_spawners,
    get_ros2_control_robot_description,
    hardware_uses_sim_time,
)


def launch_setup(context, *args, **kwargs):
    """Launch setup function using OpaqueFunction"""
    robot_name = context.launch_configurations.get('robot', 'cr5')
    robot_type = context.launch_configurations.get('type', '')
    hardware = context.launch_configurations.get('hardware', 'mock_components')
    world = context.launch_configurations.get('world', 'dart')
    use_rviz = context.launch_configurations.get('use_rviz', 'true').lower() == 'true'
    use_handle = context.launch_configurations.get('use_handle', 'true').lower() == 'true'
    enable_gripper = context.launch_configurations.get('enable_gripper', 'true').lower() == 'true'
    controller_type = context.launch_configurations.get('controller_type', 'motion').lower()

    valid_controller_types = ['motion', 'force', 'compliance']
    if controller_type not in valid_controller_types:
        raise ValueError(f"Invalid controller_type: {controller_type}. Must be one of {valid_controller_types}")

    use_sim_time = hardware_uses_sim_time(hardware)

    remappings_list = []
    if use_handle:
        remappings_list.append('motion_control_handle/target_frame:target_frame')
    
    if controller_type == 'motion':
        remappings_list.append('cartesian_motion_controller/target_frame:target_frame')
    elif controller_type == 'force':
        remappings_list.append('cartesian_force_controller/target_wrench:target_wrench')
    elif controller_type == 'compliance':
        remappings_list.append('cartesian_compliance_controller/target_frame:target_frame')
        remappings_list.append('cartesian_compliance_controller/target_wrench:target_wrench')
        remappings_list.append('cartesian_compliance_controller/current_pose:left_current_pose')
    
    remappings_str = ';'.join(remappings_list)

    controller_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('robot_common_launch'), 'launch'),
            '/controller_manager.launch.py',
        ]),
        launch_arguments=[
            ('robot', robot_name),
            ('type', robot_type),
            ('use_sim_time', str(use_sim_time)),
            ('world', world),
            ('hardware', hardware),
            ('remappings', remappings_str),
        ],
    )

    cartesian_controller_spawner = None
    if controller_type == 'motion':
        cartesian_controller_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['cartesian_motion_controller'],
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
            ],
            remappings=[
                ('/cartesian_motion_controller/target_frame', '/target_frame')
            ]
        )
    elif controller_type == 'force':
        cartesian_controller_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['cartesian_force_controller'],
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
            ],
            remappings=[
                ('/cartesian_force_controller/target_wrench', '/target_wrench'),
                ('/cartesian_force_controller/ft_sensor_wrench', '/ft_sensor_wrench')
            ]
        )
    elif controller_type == 'compliance':
        cartesian_controller_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['cartesian_compliance_controller'],
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
            ],
            remappings=[
                ('/cartesian_compliance_controller/target_frame', '/target_frame'),
                ('/cartesian_compliance_controller/target_wrench', '/target_wrench'),
                ('/cartesian_compliance_controller/ft_sensor_wrench', '/ft_sensor_wrench')
            ]
        )

    force_torque_sensor_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['force_torque_sensor_broadcaster'],
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
        ],
    )

    motion_control_handle_spawner = None
    if use_handle:
        motion_control_handle_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['motion_control_handle'],
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
            ],
            remappings=[
                ('/motion_control_handle/target_frame', '/target_frame')
            ]
        )

    hand_controllers = []
    hand_controller_spawners = []
    
    if enable_gripper:
        robot_description = get_ros2_control_robot_description(robot_name, robot_type, hardware)
        
        detected_controllers = detect_controllers(robot_name, robot_type, ['hand', 'gripper'], robot_description=robot_description)
        
        hand_controllers = [
            c for c in detected_controllers 
            if c['name'] != 'motion_control_handle'
        ]
        
        hand_controller_spawners = create_controller_spawners(hand_controllers, use_sim_time)

    rviz_node = None
    if use_rviz:
        robot_common_launch_pkg = get_package_share_directory('robot_common_launch')
        rviz_config = os.path.join(
            robot_common_launch_pkg,
            'config',
            'rviz',
            'cartesian_controller.rviz'
        )
        if not os.path.exists(rviz_config):
            rviz_config = ""
        
        hand_controller_names = []
        if enable_gripper and hand_controllers:
            hand_controller_names = [c['name'] for c in hand_controllers]
        
        rviz_parameters = [{'use_sim_time': use_sim_time}]
        
        if hand_controller_names:
            rviz_parameters.append({'hand_controllers': hand_controller_names})

        print(f"rviz_parameters: {rviz_parameters}")
        
        rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            output="log",
            arguments=["-d", rviz_config] if rviz_config else [],
            parameters=rviz_parameters,
        )

    nodes = [
        controller_manager_launch,
        cartesian_controller_spawner,
        force_torque_sensor_broadcaster_spawner,
    ]
    
    if motion_control_handle_spawner:
        nodes.append(motion_control_handle_spawner)
    
    nodes.extend(hand_controller_spawners)
    
    if rviz_node:
        nodes.append(rviz_node)

    return nodes


def generate_launch_description():
    robot_arg = DeclareLaunchArgument(
        'robot',
        default_value='cr5',
        description='Robot name (default: cr5)'
    )

    hardware_arg = DeclareLaunchArgument(
        'hardware',
        default_value='mock_components',
        description='Hardware type: real, gz (Gazebo), mock_components, or isaac'
    )

    type_arg = DeclareLaunchArgument(
        'type',
        default_value='',
        description='Robot type/variant (e.g., AG2F90-C-Soft)'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='dart',
        description='Gazebo world file name (only used when hardware=gz)'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch RViz visualization'
    )

    use_handle_arg = DeclareLaunchArgument(
        'use_handle',
        default_value='true',
        description='Whether to launch motion control handle (interactive marker)'
    )

    controller_type_arg = DeclareLaunchArgument(
        'controller_type',
        default_value='motion',
        description='Controller type: motion, force, or compliance (default: motion)'
    )

    enable_gripper_arg = DeclareLaunchArgument(
        'enable_gripper',
        default_value='true',
        description='Enable gripper controllers (automatically detects hand/gripper controllers)'
    )

    return LaunchDescription([
        robot_arg,
        hardware_arg,
        type_arg,
        world_arg,
        use_rviz_arg,
        use_handle_arg,
        controller_type_arg,
        enable_gripper_arg,
        OpaqueFunction(function=launch_setup),
    ])

