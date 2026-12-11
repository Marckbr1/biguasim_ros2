#!/usr/bin/env python3
"""
Corre el EKF estándar de ROS 2 (robot_localization, configuración ORIGINAL sin
cambios) sobre los mismos datos grabados (semilla de ruido 0) y guarda su salida
para que evaluar_<dominio>.py la incluya en las tablas.

Requisito (una vez):
  sudo apt install ros-jazzy-robot-localization

Uso:
  source /opt/ros/jazzy/setup.bash
  python3 correr_robot_localization.py --dominio subacuatico
  python3 correr_robot_localization.py --dominio aereo
  python3 subacuatico/evaluar_subacuatico.py      # ahora con robot_localization

Cómo funciona:
  * Lanza `robot_localization ekf_node` con config/ekf_original.yaml (auv0) o
    ekf_original_uav0.yaml (uav0) + use_sim_time, y un TF estático base_link->COM.
  * Publica /clock y los mensajes IMU/DVL con el mismo formato que el bridge de
    BiguaSim (IMU sin orientación: orientation_covariance[0] = -1).
  * Graba /odometry/filtered.  robot_localization arranca en (0,0,0) del marco
    odom; se suma la posición inicial del ground truth para comparar en el
    marco del mundo (el yaw inicial ya coincide: 0).
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
from comun import cargar, ensuciar, PerfilRuido, RESULTADOS  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dominio', choices=['subacuatico', 'aereo'], required=True)
    ap.add_argument('--velocidad', type=float, default=2.0, help='factor sobre tiempo real')
    a = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from builtin_interfaces.msg import Time

    agente = 'auv0' if a.dominio == 'subacuatico' else 'uav0'
    cfg = os.path.join(RAIZ, '1_ekf_ros2_robot_localization', 'config',
                       'ekf_original.yaml' if agente == 'auv0' else 'ekf_original_uav0.yaml')
    d = cargar(a.dominio)
    s = ensuciar(d, 0, PerfilRuido())
    p0 = d['gt'][0, 6:9]

    procs = [
        subprocess.Popen(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args',
                          '-r', '__node:=ekf_filter_node', '--params-file', cfg,
                          '-p', 'use_sim_time:=true']),
        subprocess.Popen(['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                          '--frame-id', 'base_link', '--child-frame-id', 'COM']),
    ]
    rclpy.init()
    nodo = Node('reproductor_biguasim')
    pub_clk = nodo.create_publisher(Clock, '/clock', 10)
    pub_imu = nodo.create_publisher(Imu, f'/biguasim/{agente}_id0/IMUSensor', 100)
    pub_dvl = nodo.create_publisher(TwistWithCovarianceStamped,
                                    f'/biguasim/{agente}_id0/DVLSensor/Velocity', 100)
    filas = []

    def cb(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pp, q = msg.pose.pose.position, msg.pose.pose.orientation
        filas.append([t, pp.x + p0[0], pp.y + p0[1], pp.z + p0[2], q.x, q.y, q.z, q.w])
    nodo.create_subscription(Odometry, '/odometry/filtered', cb, 100)

    def stamp(t):
        return Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    print('Esperando a robot_localization...')
    t_fin = time.time() + 5
    while time.time() < t_fin:
        rclpy.spin_once(nodo, timeout_sec=0.1)

    imu, dvl = s['IMUSensor'], s['DVLSensor']
    t0_pared = time.time()
    t_base = 1.0          # evita t=0 (rclpy lo trata como "sin tiempo")
    for i, t in enumerate(d['t']):
        ts = stamp(t + t_base)
        pub_clk.publish(Clock(clock=ts))
        if not np.isnan(imu[i, 0]):
            m = Imu()
            m.header.stamp, m.header.frame_id = ts, 'COM'
            m.orientation_covariance[0] = -1.0
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, imu[i, 0:3])
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, imu[i, 3:6])
            pub_imu.publish(m)
        if not np.isnan(dvl[i, 0]):
            m = TwistWithCovarianceStamped()
            m.header.stamp, m.header.frame_id = ts, 'COM'
            v = m.twist.twist.linear
            v.x, v.y, v.z = map(float, dvl[i, 0:3])
            pub_dvl.publish(m)
        espera = t0_pared + t / a.velocidad - time.time()
        rclpy.spin_once(nodo, timeout_sec=max(espera, 0.0))
        if i % 900 == 0:
            print(f'  t={t:.0f}s  salidas={len(filas)}', flush=True)
    t_fin = time.time() + 2
    while time.time() < t_fin:
        rclpy.spin_once(nodo, timeout_sec=0.1)

    for p in procs:
        p.terminate()
    nodo.destroy_node()
    rclpy.shutdown()

    if not filas:
        raise SystemExit('robot_localization no publicó nada (¿está instalado?)')
    filas = np.array(filas)
    filas[:, 0] -= t_base
    os.makedirs(os.path.join(RESULTADOS, a.dominio), exist_ok=True)
    ruta = os.path.join(RESULTADOS, a.dominio, 'robot_localization_semilla0.csv')
    np.savetxt(ruta, filas, delimiter=',', header='t,x,y,z,qx,qy,qz,qw', comments='', fmt='%.6f')
    print(f'Guardado {ruta} ({len(filas)} estimaciones)')


if __name__ == '__main__':
    main()
