import os
import numpy as np
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag_path = os.path.expanduser('~/workspaces/biguasim_ws/res_ekf_bluerov')

reader = rosbag2_py.SequentialReader()
storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='mcap')
converter_options = rosbag2_py.ConverterOptions(
    input_serialization_format='cdr', output_serialization_format='cdr'
)
reader.open(storage_options, converter_options)

topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
gt_t, gt_pos, gt_vel = [], [], []
ekf_t, ekf_xyz = [], []

while reader.has_next():
    topic, data, _ = reader.read_next()
    msg = deserialize_message(data, get_message(topic_types[topic]))
    t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    if topic == '/biguasim/auv0_id0/DynamicsSensor/Odom':
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        gt_t.append(t_sec)
        gt_pos.append([p.x, p.y, p.z])
        gt_vel.append([v.x, v.y, v.z])
    elif topic == '/biguasim/auv0_id0/ekf_3d/odom':
        p = msg.pose.pose.position
        ekf_t.append(t_sec)
        ekf_xyz.append([p.x, p.y, p.z])

gt_t = np.array(gt_t)
gt_pos = np.array(gt_pos)
gt_vel = np.array(gt_vel)
ekf_t = np.array(ekf_t)
ekf_xyz = np.array(ekf_xyz)

dt = np.diff(gt_t)
dx = np.zeros_like(gt_pos)
dx[1:] = np.cumsum(0.5 * (gt_vel[:-1] + gt_vel[1:]) * dt[:, None], axis=0)

gt_ref = np.column_stack([
    gt_pos[0, 0] + dx[:, 0],
    gt_pos[0, 1] + dx[:, 1],
    gt_pos[:, 2]
])

t0 = min(gt_t[0], ekf_t[0])
gt_t -= t0
ekf_t -= t0

gt_interp = np.column_stack([np.interp(ekf_t, gt_t, gt_ref[:, i]) for i in range(3)])
err = ekf_xyz - gt_interp
rmse_xyz = np.sqrt(np.mean(err**2, axis=0))
rmse_3d = np.sqrt(np.mean(np.sum(err**2, axis=1)))
rmse_2d = np.sqrt(np.mean(np.sum(err[:, :2]**2, axis=1)))

fig = plt.figure(figsize=(14, 8.2))
fig.suptitle(
    f"Avaliação EKF 3D Subaquático (BlueROV2) | RMSE 3D = {rmse_3d:.3f} m | RMSE 2D = {rmse_2d:.3f} m\n"
    f"Sensores: IMU + DVL + Mag + Depth",
    fontsize=13
)

ax1 = fig.add_subplot(2, 2, (1, 3))
ax1.plot(gt_ref[:, 0], gt_ref[:, 1], 'k-', linewidth=2.0, label='Referência Cinemática (∫v_GT dt)')
ax1.plot(ekf_xyz[:, 0], ekf_xyz[:, 1], 'r--', linewidth=1.6, label='EKF 3D Adaptado (IMU + DVL + Mag + Depth)')
ax1.scatter(gt_ref[0, 0], gt_ref[0, 1], c='green', s=60, zorder=5, label='Início')
ax1.set_title('Trajetória Horizontal (X vs Y)')
ax1.set_xlabel('X [m]')
ax1.set_ylabel('Y [m]')
ax1.grid(True, linestyle=':', alpha=0.7)
ax1.axis('equal')
ax1.legend()

ax2 = fig.add_subplot(2, 2, 2)
ax2.plot(gt_t, gt_ref[:, 2], 'k-', linewidth=1.8, label='Ground Truth Z')
ax2.plot(ekf_t, ekf_xyz[:, 2], 'r--', linewidth=1.5, label='EKF 3D Z')
ax2.set_title(f'Profundidade Z (RMSE = {rmse_xyz[2]:.3f} m)')
ax2.set_xlabel('Tempo [s]')
ax2.set_ylabel('Z [m]')
ax2.grid(True, linestyle=':', alpha=0.7)
ax2.legend()

ax3 = fig.add_subplot(2, 2, 4)
ax3.plot(ekf_t, err[:, 0], label=f'Erro X (RMSE={rmse_xyz[0]:.3f}m)')
ax3.plot(ekf_t, err[:, 1], label=f'Erro Y (RMSE={rmse_xyz[1]:.3f}m)')
ax3.plot(ekf_t, err[:, 2], label=f'Erro Z (RMSE={rmse_xyz[2]:.3f}m)')
ax3.set_title('Erro de Estimação por Eixo ao Longo do Tempo')
ax3.set_xlabel('Tempo [s]')
ax3.set_ylabel('Erro [m]')
ax3.grid(True, linestyle=':', alpha=0.7)
ax3.legend()

plt.tight_layout(rect=[0, 0, 1, 0.93])
out_img = os.path.expanduser('~/workspaces/biguasim_ws/grafico_ekf_bluerov_validado.png')
plt.savefig(out_img, dpi=200)
print(f"Gráfico salvo em: {out_img}")
