# Comparación EKF — subacuático (BlueROV2)

Agente **BlueROV2**, mundo Pier-Harbor, 275 s, 66 m recorridos.  
Ruido de sensores: perfil MEMS de gama media (ver README), 20 corridas Monte Carlo. Valores: **media ± desviación estándar**.

## Tabla 1 — Con ruido de sensores (Monte Carlo)

| Filtro | Sensores | ATE RMSE 3D [m] | RMSE XY [m] | RMSE Z [m] | Error final 3D [m] | Error max 3D [m] | Deriva XY [% dist] | RMSE yaw [grados] | Costo [us/tick] |
|---|---|---|---|---|---|---|---|---|---|
| EKF 2D original | IMU(gyro z) + DVL | 7.320 ± 3.276 | 6.377 ± 3.802 | 3.030 ± 0.000 | 8.289 ± 4.125 | 11.910 ± 5.468 | 10.381 ± 7.159 | 66.914 ± 39.756 | 5.548 ± 0.048 |
| EKF 2D adaptado | IMU + DVL + mag + prof. | 0.161 ± 0.029 | 0.119 ± 0.038 | 0.105 ± 0.001 | 0.196 ± 0.070 | 0.314 ± 0.035 | 0.247 ± 0.121 | 0.474 ± 0.264 | 20.904 ± 0.225 |
| EKF 3D original | IMU + DVL | 32.546 ± 0.111 | 31.560 ± 0.105 | 7.950 ± 0.100 | 55.468 ± 0.174 | 56.132 ± 0.169 | 81.235 ± 0.254 | 108 ± 0.000 | 30.904 ± 0.237 |
| ESKF 3D adaptado | IMU + DVL + mag + prof. | 0.148 ± 0.035 | 0.113 ± 0.043 | 0.092 ± 0.001 | 0.177 ± 0.084 | 0.230 ± 0.061 | 0.226 ± 0.146 | 0.151 ± 0.014 | 70.291 ± 0.460 |

## Tabla 2 — Sensores ideales (sin ruido)

Muestra el error que es propio del modelo/algoritmo y no del ruido.

| Filtro | ATE RMSE 3D [m] | RMSE XY [m] | RMSE Z [m] | Error final 3D [m] | Error max 3D [m] | Deriva XY [% dist] | RMSE yaw [grados] |
|---|---|---|---|---|---|---|---|
| EKF 2D original | 4.203 | 2.913 | 3.030 | 6.119 | 6.843 | 6.994 | 27.322 |
| EKF 2D adaptado | 0.099 | 0.037 | 0.092 | 0.090 | 0.107 | 0.056 | 0.116 |
| EKF 3D original | 32.532 | 31.547 | 7.945 | 55.423 | 56.090 | 81.171 | 108 |
| ESKF 3D adaptado | 0.100 | 0.039 | 0.092 | 0.099 | 0.101 | 0.083 | 0.085 |

> **robot_localization** no aparece: no está instalado. Instálalo con `sudo apt install ros-jazzy-robot-localization`, ejecuta `python3 5_evaluacion/correr_robot_localization.py --dominio subacuatico` y vuelve a correr esta evaluación.

## Gráficas

![Trayectorias](trayectorias.png)

![Error en el tiempo](error_tiempo.png)

![Resumen](resumen_barras.png)

