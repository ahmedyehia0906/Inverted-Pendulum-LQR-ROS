import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('pendulum_lqr')
    urdf_file = os.path.join(pkg, 'urdf', 'cartpole.urdf')
    params_file = os.path.join(pkg, 'config', 'params.yaml')
    rviz_file = os.path.join(pkg, 'rviz', 'pendulum.rviz')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz2'),

        # URDF + /joint_states -> TF transforms of every link
        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),

        Node(package='pendulum_lqr', executable='plant_node',
             name='plant', parameters=[params_file], output='screen'),

        Node(package='pendulum_lqr', executable='lqr_controller_node',
             name='lqr_controller', parameters=[params_file], output='screen'),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_file],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
