"""robot_localization (EKF estándar de ROS 2) con la configuración ORIGINAL, sin cambios.

  ros2 launch biguasim_ekf_robot_localization robot_localization.launch.py            # auv0
  ros2 launch biguasim_ekf_robot_localization robot_localization.launch.py agente:=uav0

Requiere:  sudo apt install ros-jazzy-robot-localization
Salida:    /odometry/filtered
Se publica un TF estático base_link -> COM porque el bridge de BiguaSim pone el
nombre del socket ('COM') como frame_id de IMU/DVL y robot_localization descarta
las medidas cuyo frame no puede transformar.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodos(context):
    agente = LaunchConfiguration('agente').perform(context)
    share = get_package_share_directory('biguasim_ekf_robot_localization')
    cfg = 'ekf_original.yaml' if agente == 'auv0' else 'ekf_original_uav0.yaml'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    return [
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen',
             parameters=[os.path.join(share, 'config', cfg), {'use_sim_time': use_sim_time}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'base_link', '--child-frame-id', 'COM'],
             parameters=[{'use_sim_time': use_sim_time}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('agente', default_value='auv0', description='auv0 | uav0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_nodos),
    ])
