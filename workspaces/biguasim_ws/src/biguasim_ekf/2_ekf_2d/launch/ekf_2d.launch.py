"""EKF 2D subacuático.

  ros2 launch biguasim_ekf_2d ekf_2d.launch.py version:=adaptado    # corregido
  ros2 launch biguasim_ekf_2d ekf_2d.launch.py version:=original    # sin cambios
  ros2 launch biguasim_ekf_2d ekf_2d.launch.py version:=ambos       # los dos a la vez

original  -> /biguasim/auv0_id0/ekf_odom      (tópico fijo en el código original)
adaptado  -> /biguasim/<agente>/ekf_2d/odom
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodos(context):
    version = LaunchConfiguration('version').perform(context)
    agente = LaunchConfiguration('agent_ros_id').perform(context)
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    nodos = []
    if version in ('original', 'ambos'):
        nodos.append(Node(package='biguasim_ekf_2d', executable='ekf_2d_original',
                          output='screen', parameters=[{'use_sim_time': sim}]))
    if version in ('adaptado', 'ambos'):
        nodos.append(Node(package='biguasim_ekf_2d', executable='ekf_2d_adaptado',
                          output='screen',
                          parameters=[{'agent_ros_id': agente, 'use_sim_time': sim}]))
    return nodos


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('version', default_value='adaptado'),
        DeclareLaunchArgument('agent_ros_id', default_value='auv0_id0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodos),
    ])
