"""EKF 3D.

  ros2 launch biguasim_ekf_3d ekf_3d.launch.py version:=adaptado dominio:=subacuatico agent_ros_id:=auv0_id0
  ros2 launch biguasim_ekf_3d ekf_3d.launch.py version:=adaptado dominio:=aereo       agent_ros_id:=uav0_id0
  ros2 launch biguasim_ekf_3d ekf_3d.launch.py version:=original agent_ros_id:=uav0_id0   # sin cambios
  version:=ambos lanza los dos.

original -> /biguasim/<agente>/ekf/odom      adaptado -> /biguasim/<agente>/ekf_3d/odom
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodos(context):
    version = LaunchConfiguration('version').perform(context)
    agente = LaunchConfiguration('agent_ros_id').perform(context)
    dominio = LaunchConfiguration('dominio').perform(context)
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    nodos = []
    if version in ('original', 'ambos'):
        nodos.append(Node(package='biguasim_ekf_3d', executable='ekf_3d_original', output='screen',
                          parameters=[{'agent_ros_id': agente, 'use_sim_time': sim}]))
    if version in ('adaptado', 'ambos'):
        nodos.append(Node(package='biguasim_ekf_3d', executable='ekf_3d_adaptado', output='screen',
                          parameters=[{'agent_ros_id': agente, 'dominio': dominio,
                                       'use_sim_time': sim}]))
    return nodos


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('version', default_value='adaptado'),
        DeclareLaunchArgument('agent_ros_id', default_value='auv0_id0'),
        DeclareLaunchArgument('dominio', default_value='subacuatico'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodos),
    ])
