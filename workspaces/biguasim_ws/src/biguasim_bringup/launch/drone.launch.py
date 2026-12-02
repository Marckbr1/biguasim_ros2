"""Un solo drone DJI Matrice (IMU, Odom, GT) + sensor_check.

  ros2 launch biguasim_bringup drone.launch.py
  ros2 launch biguasim_bringup drone.launch.py run_check:=false

Escenario: biguasim_main/config/drone.yaml.
Mover el drone (cmd_vel_yaw = [vx, vy, vz, dyaw_deg]; [0,0,0,0] = hover):

  ros2 topic pub -r 10 /biguasim/uav0_id0/command_control std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 1.0, 0.0]}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

AGENT = "/biguasim/uav0_id0"
SENSORS = [
    f"{AGENT}/IMUSensor|sensor_msgs/msg/Imu|30",
    f"{AGENT}/DynamicsSensor/Odom|nav_msgs/msg/Odometry|30",
    f"{AGENT}/DynamicsSensor/IMU|sensor_msgs/msg/Imu|30",
    f"{AGENT}/PoseSensor|geometry_msgs/msg/PoseWithCovarianceStamped|30",
]


def generate_launch_description():
    main_share = get_package_share_directory("biguasim_main")

    args = [
        DeclareLaunchArgument(
            "params_file", default_value=os.path.join(main_share, "config", "drone.yaml"),
            description="Escenario BiguaSim (YAML con clave biguasim_scenario)"),
        DeclareLaunchArgument("run_check", default_value="true",
                              description="Lanzar biguasim_sensor_check"),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(main_share, "launch", "biguasim_main.launch.py")),
        launch_arguments={"params_file": LaunchConfiguration("params_file")}.items(),
    )

    check = Node(
        package="biguasim_sensor_check",
        executable="sensor_check_node",
        name="biguasim_sensor_check",
        output="screen",
        parameters=[{"sensors": SENSORS}],
        condition=IfCondition(LaunchConfiguration("run_check")),
    )

    return LaunchDescription(args + [sim, check])
