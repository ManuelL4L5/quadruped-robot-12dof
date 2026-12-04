"""Gemelo digital en RViz: robot_state_publisher + gemelo.py + RViz (WSL Ubuntu-22.04, Humble).

Lo usa gemelo.sh. Directo:
    ros2 launch digital_twin/gemelo.launch.py fuente:=panel rviz:=true
Argumentos: fuente (ssh, panel, csv:<ruta>, ...), urdf (ruta), rviz (true/false), velocidad (registros),
reenviar (puerto UDP local al que copia lo que recibe, para gemelo_gazebo.sh udp; 0 = no).
Las mallas de los URDF del gemelo van como file://MESHES_DIR/...: aquí se cambia por la carpeta meshes/.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

AQUI = os.path.dirname(os.path.abspath(__file__))
URDF_DEFECTO = os.path.join(AQUI, "urdf", "ra_cuadrupedo_gemelo_barras.urdf")
MALLAS = os.path.join(AQUI, "meshes")


def _nodos(context):
    urdf = LaunchConfiguration("urdf").perform(context)
    with open(urdf, encoding="utf-8") as f:
        descripcion = f.read().replace("file://MESHES_DIR/", "file://" + MALLAS + "/")
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
             parameters=[{"robot_description": ParameterValue(descripcion, value_type=str)}]),
        ExecuteProcess(cmd=["python3", "-u", os.path.join(AQUI, "gemelo.py"), "--salida", "rviz",
                            "--fuente", LaunchConfiguration("fuente").perform(context), "--urdf", urdf,
                            "--velocidad", LaunchConfiguration("velocidad").perform(context),
                            "--reenviar", LaunchConfiguration("reenviar").perform(context)],
                       output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fuente", default_value="ssh"),
        DeclareLaunchArgument("urdf", default_value=URDF_DEFECTO),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("velocidad", default_value="1.0"),
        DeclareLaunchArgument("reenviar", default_value="47475"),
        OpaqueFunction(function=_nodos),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(AQUI, "gemelo.rviz")],
             output="log", condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
