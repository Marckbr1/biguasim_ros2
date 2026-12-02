# Comparación EKF — aéreo (DJI Matrice)

Agente **DjiMatrice**, mundo Pier-Harbor, 148 s, 260 m recorridos.  
Ruido de sensores: perfil MEMS de gama media (ver README), 20 corridas Monte Carlo. Valores: **media ± desviación estándar**.

## Tabla 1 — Con ruido de sensores (Monte Carlo)

| Filtro | Sensores | ATE RMSE 3D [m] | RMSE XY [m] | RMSE Z [m] | Error final 3D [m] | Error max 3D [m] | Deriva XY [% dist] | RMSE yaw [grados] | Costo [us/tick] |
|---|---|---|---|---|---|---|---|---|---|
| EKF 3D original | IMU + DVL | 131 ± 0.094 | 127 ± 0.093 | 29.868 ± 0.058 | 244 ± 0.153 | 244 ± 0.153 | 91.923 ± 0.058 | 108 ± 0.000 | 31.706 ± 0.304 |
| ESKF 3D adaptado (IMU+DVL+mag) | IMU + DVL + mag | 0.099 ± 0.028 | 0.079 ± 0.027 | 0.054 ± 0.024 | 0.142 ± 0.051 | 0.174 ± 0.045 | 0.042 ± 0.016 | 0.182 ± 0.011 | 62.528 ± 0.391 |
| ESKF 3D adaptado aéreo (GPS) | IMU + GPS + baro + mag | 0.530 ± 0.025 | 0.524 ± 0.025 | 0.081 ± 0.004 | 0.488 ± 0.310 | 1.491 ± 0.275 | 0.183 ± 0.123 | 0.190 ± 0.013 | 65.308 ± 0.863 |

## Tabla 2 — Sensores ideales (sin ruido)

Muestra el error que es propio del modelo/algoritmo y no del ruido.

| Filtro | ATE RMSE 3D [m] | RMSE XY [m] | RMSE Z [m] | Error final 3D [m] | Error max 3D [m] | Deriva XY [% dist] | RMSE yaw [grados] |
|---|---|---|---|---|---|---|---|
| EKF 3D original | 131 | 127 | 29.890 | 244 | 244 | 91.913 | 108 |
| ESKF 3D adaptado (IMU+DVL+mag) | 0.011 | 0.008 | 0.008 | 0.015 | 0.023 | 0.003 | 0.133 |
| ESKF 3D adaptado aéreo (GPS) | 0.030 | 0.030 | 0.001 | 0.011 | 0.078 | 0.004 | 0.133 |

> **robot_localization** no aparece: no está instalado. Instálalo con `sudo apt install ros-jazzy-robot-localization`, ejecuta `python3 5_evaluacion/correr_robot_localization.py --dominio aereo` y vuelve a correr esta evaluación.

## Gráficas

![Trayectorias](trayectorias.png)

![Error en el tiempo](error_tiempo.png)

![Resumen](resumen_barras.png)

