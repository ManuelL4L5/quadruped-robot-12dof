"""Ver el modelo en RViz y mover las 12 articulaciones con deslizadores (sin Gazebo).

    ros2 launch ra_cuadrupedo_description ver.launch.py
    ros2 launch ra_cuadrupedo_description ver.launch.py gui:=false     # sin los deslizadores
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    paquete = get_package_share_directory('ra_cuadrupedo_description')
    xacro_robot = os.path.join(paquete, 'urdf', 'ra_cuadrupedo.urdf.xacro')
    rviz_cfg = os.path.join(paquete, 'rviz', 'ra_cuadrupedo.rviz')
    descripcion = ParameterValue(Command(['xacro ', xacro_robot, ' gazebo:=false']), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Deslizadores para mover las articulaciones'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': descripcion}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg]),
    ])
