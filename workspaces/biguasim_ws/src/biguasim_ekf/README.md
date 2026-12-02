# BiguaSim EKF — Kalman Filters

A collection of Kalman filters for underwater and aerial vehicle localization in BiguaSim, including original and adapted implementations, data collection, and evaluation tools.

> A more detailed description (in Spanish) of every fix, the sensor-noise model and the simulator conventions is in [`README_detallado.md`](README_detallado.md).

## Project Structure

```text
biguasim_ekf/
├── 1_ekf_ros2_robot_localization/
│   ├── config/
│   └── launch/
├── 2_ekf_2d/
│   ├── biguasim_ekf_2d/
│   └── launch/
├── 3_ekf_3d/
│   ├── biguasim_ekf_3d/
│   └── launch/
├── 4_coleccion_datos/
│   ├── coletar.py
│   └── datos/
└── 5_evaluacion/
    ├── comun.py
    ├── subacuatico/
    ├── aereo/
    ├── correr_robot_localization.py
    └── resultados/
```

## Filters

- **robot_localization:** Standard ROS 2 EKF with the original configuration.
- **EKF 2D:** Original and adapted implementations.
- **EKF 3D:** Original and adapted implementations, including a 15-state Error-State Kalman Filter (ESKF).

The original implementations are preserved for comparison.

## Main Improvements

The adapted filters include gyroscope bias estimation, improved attitude estimation using IMU and magnetometer measurements, DVL velocity correction, depth/GPS/barometer updates, measurement gating, and improved covariance propagation.

The 3D ESKF uses a 15-state vector:

`[position, velocity, orientation, accelerometer bias, gyroscope bias]`

Underwater measurements: DVL, depth, and magnetometer.

Aerial measurements: GPS, barometer, and magnetometer.

## Experimental Setup

| Domain | Vehicle | Trajectory |
|---|---|---|
| Underwater | BlueROV2 | 15 m square, 2 laps |
| Aerial | DJI Matrice | 30 m square, 2 laps |

Sensor data is collected without noise. Sensor noise is injected during evaluation using fixed random seeds. Each evaluation includes 20 Monte Carlo runs, and all filters are compared against the actual ground-truth trajectory.

## Requirements

- ROS 2 Jazzy
- Python 3
- BiguaSim
- `robot_localization` (optional)

## Usage

### 1. Collect Data

Collect underwater and aerial trajectories:

```bash
python3 4_coleccion_datos/coletar.py --dominio subacuatico

python3 4_coleccion_datos/coletar.py --dominio aereo
```

The collected data is saved in:

```text
4_coleccion_datos/datos/
```

### 2. Run Evaluation

Underwater evaluation:

```bash
python3 5_evaluacion/subacuatico/evaluar_subacuatico.py
```

Aerial evaluation:

```bash
python3 5_evaluacion/aereo/evaluar_aereo.py
```

### 3. Run robot_localization (Optional)

Install the ROS 2 package:

```bash
sudo apt install ros-jazzy-robot-localization
source /opt/ros/jazzy/setup.bash
```

Run the evaluation:

```bash
python3 5_evaluacion/correr_robot_localization.py --dominio subacuatico

python3 5_evaluacion/correr_robot_localization.py --dominio aereo
```

After running `robot_localization`, repeat the evaluation scripts to update the comparison tables.

### 4. Build ROS 2 Packages

From the workspace root (`biguasim_ws/`):

```bash
colcon build --symlink-install --base-paths src/biguasim_ekf
```

The workspace contains duplicate package copies under `src/ekf/`. Use `--base-paths` to avoid duplicate package errors, or create:

```bash
touch src/ekf/COLCON_IGNORE
```

### 5. Launch EKF 2D

```bash
ros2 launch biguasim_ekf_2d ekf_2d.launch.py version:=ambos
```

Available versions:

- `original`
- `adaptado`
- `ambos`

### 6. Launch EKF 3D

Underwater:

```bash
ros2 launch biguasim_ekf_3d ekf_3d.launch.py version:=ambos dominio:=subacuatico agent_ros_id:=auv0_id0
```

Aerial:

```bash
ros2 launch biguasim_ekf_3d ekf_3d.launch.py version:=ambos dominio:=aereo agent_ros_id:=uav0_id0
```

Available versions: `original`, `adaptado`, `ambos`.

## Results

Evaluation results are saved in:

```text
5_evaluacion/resultados/
├── subacuatico/
└── aereo/
```

Each domain contains:

- `tabla_comparacion.md`
- `tabla_comparacion.csv`
- `trayectorias.png`
- `error_tiempo.png`
- `resumen_barras.png`

The results include trajectory comparisons, position errors, and performance metrics for the evaluated filters.
