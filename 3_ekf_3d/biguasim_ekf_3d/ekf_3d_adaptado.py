#!/usr/bin/env python3
"""
Nodo ROS 2 del EKF 3D ADAPTADO (ESKF de 15 estados) para BiguaSim.

Ecuaciones en nucleo_3d.ESKF3D (las mismas que usa la evaluación offline).
Cambios respecto a ekf_3d_original.py: ver la cabecera de nucleo_3d.py.

Parámetros:
  agent_ros_id   : 'auv0_id0' (subacuático) o 'uav0_id0' (aéreo)
  dominio        : 'subacuatico' -> IMU + DVL + profundidad + magnetómetro
                   'aereo'       -> IMU + GPS + altímetro + magnetómetro
  init_desde_gt  : True -> posición inicial del primer DynamicsSensor/Odom
                   (la ACTITUD siempre se inicializa con acelerómetro + magnetómetro)
Publica: /biguasim/<agent>/ekf_3d/odom y /biguasim/<agent>/ekf_3d/path
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from geometry_msgs.msg import (TwistWithCovarianceStamped, PoseWithCovarianceStamped,
                               PoseStamped)
from nav_msgs.msg import Odometry, Path

from biguasim_ekf_3d.nucleo_3d import ESKF3D


def t_msg(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class EKF3DAdaptadoNode(Node):
    def __init__(self):
        super().__init__('ekf_3d_adaptado')
        self.declare_parameter('agent_ros_id', 'auv0_id0')
        self.declare_parameter('dominio', 'subacuatico')
        self.declare_parameter('init_desde_gt', True)
        self.declare_parameter('p0', [0.0, 0.0, 0.0])
        self.agente = self.get_parameter('agent_ros_id').value
        self.dominio = self.get_parameter('dominio').value
        self.ekf = ESKF3D(p0=self.get_parameter('p0').value)
        self.listo = not self.get_parameter('init_desde_gt').value
        self.path = Path()

        p = f'/biguasim/{self.agente}'
        self.create_subscription(Imu, f'{p}/IMUSensor', self.cb_imu, 200)
        self.create_subscription(MagneticField, f'{p}/MagnetometerSensor', self.cb_mag, 50)
        if self.dominio == 'subacuatico':
            self.create_subscription(TwistWithCovarianceStamped, f'{p}/DVLSensor/Velocity',
                                     self.cb_dvl, 50)
            self.create_subscription(PoseWithCovarianceStamped, f'{p}/DepthSensor',
                                     self.cb_depth, 50)
        else:
            # GPSSensor (el bridge lo publica como nav_msgs/Odometry) y DepthSensor como altímetro
            self.create_subscription(Odometry, f'{p}/GPSSensor', self.cb_gps, 20)
            self.create_subscription(PoseWithCovarianceStamped, f'{p}/DepthSensor',
                                     self.cb_alt, 50)
        if not self.listo:
            self.create_subscription(Odometry, f'{p}/DynamicsSensor/Odom', self.cb_gt, 10)
        self.pub_odom = self.create_publisher(Odometry, f'{p}/ekf_3d/odom', 10)
        self.pub_path = self.create_publisher(Path, f'{p}/ekf_3d/path', 10)
        self.get_logger().info(f'ESKF 3D adaptado ({self.dominio}) -> {p}/ekf_3d/odom')

    def cb_gt(self, msg):
        if self.listo:
            return
        pp = msg.pose.pose.position
        qq = msg.pose.pose.orientation
        self.ekf.p[:] = [pp.x, pp.y, pp.z]
        if self.dominio == 'aereo' and not self.ekf.att_inicializada:
            self.ekf.q[:] = [qq.w, qq.x, qq.y, qq.z]
            self.ekf.att_inicializada = True
        self.listo = True

    def cb_imu(self, msg):
        if not self.listo:
            return
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.ekf.imu(t_msg(msg), (a.x, a.y, a.z), (w.x, w.y, w.z))
        if self.ekf.att_inicializada:
            self.publicar(msg.header)

    def cb_mag(self, msg):
        if self.listo:
            m = msg.magnetic_field
            self.ekf.magnetometro(t_msg(msg), (m.x, m.y, m.z))

    def cb_dvl(self, msg):
        if self.listo:
            v = msg.twist.twist.linear
            self.ekf.dvl(t_msg(msg), (v.x, v.y, v.z))

    def cb_depth(self, msg):
        if self.listo:
            self.ekf.profundidad(t_msg(msg), msg.pose.pose.position.z)

    def cb_alt(self, msg):
        if self.listo:
            self.ekf.altimetro(t_msg(msg), msg.pose.pose.position.z)

    def cb_gps(self, msg):
        if self.listo:
            pp = msg.pose.pose.position
            self.ekf.gps(t_msg(msg), (pp.x, pp.y, pp.z))

    def publicar(self, header):
        e = self.ekf
        o = Odometry()
        o.header.stamp = header.stamp
        o.header.frame_id = 'world'
        o.child_frame_id = f'{self.agente}/base_link'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, e.p)
        w, x, y, z = e.q
        o.pose.pose.orientation.w, o.pose.pose.orientation.x = float(w), float(x)
        o.pose.pose.orientation.y, o.pose.pose.orientation.z = float(y), float(z)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = map(float, e.v)
        self.pub_odom.publish(o)
        ps = PoseStamped()
        ps.header = o.header
        ps.pose = o.pose.pose
        self.path.header = o.header
        self.path.poses.append(ps)
        if len(self.path.poses) > 2000:
            self.path.poses.pop(0)
        self.pub_path.publish(self.path)


def main(args=None):
    rclpy.init(args=args)
    nodo = EKF3DAdaptadoNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
