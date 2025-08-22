from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    robot_description_content = Command([
        'cat ',
        PathJoinSubstitution([
            FindPackageShare('jetcobot_description'),
            'urdf',
            'jetcobot.urdf'
        ])
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    return LaunchDescription([
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                robot_description,
                PathJoinSubstitution([
                    FindPackageShare('jetcobot_driver'),
                    'config',
                    'ros2_controllers.yaml'
                ])
            ],
            output='screen'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description],
            output='screen'
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster'],
            output='screen'
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['arm_controller'],
            output='screen'
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['gripper_controller'],
            output='screen'
        )
<<<<<<< HEAD
    ])
=======
    ])
>>>>>>> 444b3e5 (jetcobot)
