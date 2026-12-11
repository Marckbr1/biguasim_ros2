#!/usr/bin/env python3
"""
Nodo ROS 2 del EKF 2D ADAPTADO (subacuático) para BiguaSim.

Estado [x, y, yaw, b_gz]. Fusiona:
  * IMU (giróscopo + acelerómetro)  -> predicción de yaw, roll/pitch complementario
  * DVL (velocidad en el cuerpo)    -> propagación de la posición
  * Magnetómetro                    -> CORRECCIÓN de yaw (compensado por inclinación)
  * Sensor de profundidad           -> z publicada
Las ecuaciones viven en nucleo_2d.EKF2DAdaptado (las mismas que usa la
evaluación offline). Cambios respecto a ekf_2d_original.py: ver nucleo_2d.py.

Parámetros:
  agent_ros_id (auv0_id0), x0, y0 (posición inicial; si init_desde_gt=True se
  toma del primer mensaje de DynamicsSensor/Odom), init_desde_gt (True).
Publica: /biguasim/<agent>/ekf_2d/odom
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from geometry_msgs.msg import TwistWithCovarianceStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from biguasim_ekf_2d.nucleo_2d import EKF2DAdaptado


def t_msg(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class EKF2DAdaptadoNode(Node):
    def __init__(self):
        super().__init__('ekf_2d_adaptado')
        self.declare_parameter('agent_ros_id', 'auv0_id0')
        self.declare_parameter('x0', 10.0)
        self.declare_parameter('y0', -301.0)
        self.declare_parameter('init_desde_gt', True)
        agente = self.get_parameter('agent_ros_id').value
        self.init_desde_gt = self.get_parameter('init_desde_gt').value
        self.ekf = EKF2DAdaptado(x0=self.get_parameter('x0').value,
                                 y0=self.get_parameter('y0').value)
        self.listo = not self.init_desde_gt

        p = f'/biguasim/{agente}'
        self.create_subscription(Imu, f'{p}/IMUSensor', self.cb_imu, 100)
        self.create_subscription(TwistWithCovarianceStamped, f'{p}/DVLSensor/Velocity', self.cb_dvl, 50)
        self.create_subscription(MagneticField, f'{p}/MagnetometerSensor', self.cb_mag, 50)
        self.create_subscription(PoseWithCovarianceStamped, f'{p}/DepthSensor', self.cb_depth, 50)
        if self.init_desde_gt:
            self.create_subscription(Odometry, f'{p}/DynamicsSensor/Odom', self.cb_gt, 10)
        self.pub = self.create_publisher(Odometry, f'{p}/ekf_2d/odom', 10)
        self.get_logger().info(f'EKF 2D adaptado iniciado -> {p}/ekf_2d/odom')

    def cb_gt(self, msg):
        if self.listo:
            return
        self.ekf.x[0] = msg.pose.pose.position.x
        self.ekf.x[1] = msg.pose.pose.position.y
        self.ekf.z = msg.pose.pose.position.z
        self.listo = True
        self.get_logger().info(f'Origen: ({self.ekf.x[0]:.2f}, {self.ekf.x[1]:.2f})')

    def cb_imu(self, msg):
        if not self.listo:
            return
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.ekf.imu(t_msg(msg), (a.x, a.y, a.z), (w.x, w.y, w.z))
        self.publicar(msg.header.stamp)

    def cb_dvl(self, msg):
        v = msg.twist.twist.linear
        self.ekf.dvl(t_msg(msg), (v.x, v.y, v.z))

    def cb_mag(self, msg):
        m = msg.magnetic_field
        self.ekf.magnetometro(t_msg(msg), (m.x, m.y, m.z))

    def cb_depth(self, msg):
        self.ekf.profundidad(t_msg(msg), msg.pose.pose.position.z)

    def publicar(self, stamp):
        pos, yaw = self.ekf.pose()
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'world'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x = float(pos[0])
        o.pose.pose.position.y = float(pos[1])
        o.pose.pose.position.z = float(pos[2])
        o.pose.pose.orientation.z = math.sin(yaw / 2.0)
        o.pose.pose.orientation.w = math.cos(yaw / 2.0)
        P = self.ekf.P
        cov = [0.0] * 36
        cov[0], cov[1], cov[6], cov[7] = P[0, 0], P[0, 1], P[1, 0], P[1, 1]
        cov[35] = P[2, 2]
        o.pose.covariance = [float(c) for c in cov]
        self.pub.publish(o)


def main(args=None):
    rclpy.init(args=args)
    nodo = EKF2DAdaptadoNode()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
