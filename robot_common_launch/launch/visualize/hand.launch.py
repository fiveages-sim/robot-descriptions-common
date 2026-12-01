from launch.actions import DeclareLaunchArgument
from robot_common_launch import create_visualization_launch_description


def generate_launch_description():
    additional_args = [
        DeclareLaunchArgument(
            'direction',
            default_value='',
            description='Direction of the hand (empty means no direction parameter passed to xacro)'
        )
    ]
    
    return create_visualization_launch_description(
        robot_param_name='hand',
        robot_default_value='brainco',
        xacro_filename='hand.xacro',
        rviz_config_name='hand.rviz',
        additional_args=additional_args
    )