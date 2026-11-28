"""Copia de ra_cuadrupedo_description/launch/gazebo.launch.py que ademas acepta alabeo y cabeceo
iniciales (roll:=, pitch:=), para poner el robot ya apoyado sobre una rampa (18-11: soltado derecho
sobre la rampa de costado, se volcaba al caer). El paquete no se toca.

    ros2 launch /mnt/d/Repos/ra-cuadrupedo/wsl/gazebo_inclinado.launch.py mundo:=... z:=... roll:=0.1745 yaw:=1.5708

Simular el cuadrupedo en Gazebo Classic con ros2_control.

    ros2 launch ra_cuadrupedo_description gazebo.launch.py
    ros2 launch ra_cuadrupedo_description gazebo.launch.py gui:=false rviz:=true

Que hace:
  1. gzserver con un mundo plano (worlds/plano.world), EN PAUSA, y gzclient si gui:=true.
  2. robot_state_publisher con el xacro (publica /robot_description y los TF).
  3. spawn_entity inserta el robot ya en la postura de pie (initial_value de cada articulacion).
  4. Al insertarlo se cargan y configuran joint_state_broadcaster y joint_trajectory_controller y,
     espera_pausa segundos despues, se quita la pausa; en el primer paso de la fisica se activan y
     sostienen el robot. Asi el robot no cae mientras se cargan los controladores.

Para mandarle posiciones articulares (control cinematico):
  topico  /joint_trajectory_controller/joint_trajectory   (trajectory_msgs/JointTrajectory)
  accion  /joint_trajectory_controller/follow_joint_trajectory
  ejemplo ros2 run ra_cuadrupedo_description pose.py agachado
Si la PC es lenta y el robot se cae al aparecer, subir espera_pausa:=10.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler,
                            TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    paquete = get_package_share_directory('ra_cuadrupedo_description')
    xacro_robot = os.path.join(paquete, 'urdf', 'ra_cuadrupedo.urdf.xacro')
    mundo = os.path.join(paquete, 'worlds', 'plano.world')
    rviz_cfg = os.path.join(paquete, 'rviz', 'ra_cuadrupedo.rviz')
    descripcion = ParameterValue(Command(['xacro ', xacro_robot, ' gazebo:=true']), value_type=str)

    argumentos = [
        DeclareLaunchArgument('gui', default_value='true', description='Abrir la ventana de Gazebo'),
        DeclareLaunchArgument('rviz', default_value='false', description='Abrir RViz'),
        DeclareLaunchArgument('mundo', default_value=mundo, description='Mundo de Gazebo'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.20',
                              description='Altura inicial del cuerpo [m] (de pie mide unos 0.18 m)'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('roll', default_value='0.0'),
        DeclareLaunchArgument('pitch', default_value='0.0'),
        DeclareLaunchArgument('espera_pausa', default_value='5.0',
                              description='Segundos entre insertar el robot y quitar la pausa'),
    ]

    gzserver = ExecuteProcess(
        cmd=['gzserver', '-u',
             '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
             LaunchConfiguration('mundo'),
             '--ros-args', '--params-file', os.path.join(paquete, 'config', 'gazebo.yaml')],
        output='screen')
    gzclient = ExecuteProcess(cmd=['gzclient'], output='screen',
                              condition=IfCondition(LaunchConfiguration('gui')))

    estado_robot = Node(package='robot_state_publisher', executable='robot_state_publisher',
                        output='screen',
                        parameters=[{'robot_description': descripcion, 'use_sim_time': True}])

    insertar = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                    arguments=['-entity', 'ra_cuadrupedo', '-topic', 'robot_description', '-timeout', '120',
                               '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                               '-z', LaunchConfiguration('z'), '-R', LaunchConfiguration('roll'),
                               '-P', LaunchConfiguration('pitch'), '-Y', LaunchConfiguration('yaw')])

    controladores = Node(package='controller_manager', executable='spawner', output='screen',
                         arguments=['joint_state_broadcaster', 'joint_trajectory_controller',
                                    '--activate-as-group', '-c', '/controller_manager',
                                    '--controller-manager-timeout', '120',
                                    '--switch-timeout', '120', '--service-call-timeout', '120'])
    contactos = Node(package='ra_cuadrupedo_description', executable='contacto_pies.py', output='screen',
                     parameters=[{'use_sim_time': True}])
    quitar_pausa = TimerAction(
        period=LaunchConfiguration('espera_pausa'),
        actions=[ExecuteProcess(cmd=['ros2', 'service', 'call', '/unpause_physics', 'std_srvs/srv/Empty'],
                                output='screen')])
    al_insertar = RegisterEventHandler(OnProcessExit(
        target_action=insertar, on_exit=[controladores, contactos, quitar_pausa]))

    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(argumentos + [gzserver, gzclient, estado_robot, insertar, al_insertar, rviz])
