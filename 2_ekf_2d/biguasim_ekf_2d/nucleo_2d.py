"""
Núcleo matemático (sin ROS) de los filtros 2D.

  EKF2DOriginal : réplica EXACTA de las ecuaciones de ekf_2d_original.py
                  (sin cambios) para poder reproducirlo offline.  La única
                  diferencia inevitable: el original mide dt con el reloj de
                  pared del nodo; aquí dt viene de la marca de tiempo.
  EKF2DAdaptado : versión corregida.  Estado [x, y, yaw, b_gz].

Problemas del original y cómo los resuelve el adaptado
------------------------------------------------------
 1. Solo PREDICCIÓN (R_dvl nunca se usa) -> no es un EKF, es dead-reckoning.
    => se añade CORRECCIÓN del yaw con el magnetómetro (compensado por
       inclinación) con gating chi^2 (NIS).
 2. El yaw se integra con el gyro_z crudo; cualquier sesgo del giróscopo hace
    que la trayectoria "gire" (cuadrado -> círculo).
    => el sesgo b_gz es un ESTADO y lo estima el filtro.
 3. Ignora roll/pitch: proyecta la velocidad del DVL y el giro como si el
    vehículo estuviera siempre nivelado (el BlueROV2 cabecea ~20 grados al avanzar).
    => roll/pitch por filtro complementario (giróscopo + gravedad del
       acelerómetro); la velocidad DVL se rota con la actitud completa y
       yaw_dot = (q sin(roll) + r cos(roll)) / cos(pitch).
 4. Posición inicial fija (10, -301) aunque el robot arranque en otro sitio.
    => posición inicial por parámetro / primera odometría conocida.
 5. dt con el reloj de pared (falla al reproducir bags) y predicción solo a la
    tasa del DVL.  => dt por timestamps; predicción a la tasa del IMU usando
    la última velocidad del DVL.
 6. z fija en -1.0.  => z del sensor de profundidad.
"""
import math

import numpy as np

CHI2_99_1GL = 6.635


def envolver(a):
    return math.atan2(math.sin(a), math.cos(a))


# --------------------------------------------------------------------------
class EKF2DOriginal:
    """Ecuaciones idénticas a ekf_2d_original.py (UnderwaterEKFNode)."""

    def __init__(self):
        self.x = np.array([10.0, -301.0, 0.0])
        self.P = np.eye(3) * 0.1
        self.Q = np.diag([0.02, 0.02, 0.01])
        self.R_dvl = np.diag([0.05, 0.05])       # declarada pero nunca usada
        self.yaw_rate = 0.0
        self.t_ultimo = None
        self.z_publicada = -1.0                  # profundidad fija de la misión

    def imu(self, t, acc, gyro):
        self.yaw_rate = gyro[2]

    def dvl(self, t, v_body):
        if self.t_ultimo is None:                # en el original last_time = hora de arranque
            self.t_ultimo = t
            return
        dt = t - self.t_ultimo
        self.t_ultimo = t
        if dt <= 0.0 or dt > 0.5:
            return
        vx, vy = v_body[0], v_body[1]
        psi = self.x[2]
        c, s = np.cos(psi), np.sin(psi)
        self.x[0] += (vx * c - vy * s) * dt
        self.x[1] += (vx * s + vy * c) * dt
        self.x[2] += self.yaw_rate * dt
        F = np.eye(3)
        F[0, 2] = (-vx * s - vy * c) * dt
        F[1, 2] = (vx * c - vy * s) * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        self.x[2] = np.arctan2(np.sin(self.x[2]), np.cos(self.x[2]))

    def pose(self):
        return np.array([self.x[0], self.x[1], self.z_publicada]), self.x[2]


# --------------------------------------------------------------------------
class EKF2DAdaptado:
    """EKF [x, y, yaw, b_gz] con DVL + IMU + magnetómetro + profundidad."""

    def __init__(self, x0=0.0, y0=0.0, yaw0=None, z0=0.0,
                 sigma_gyro=0.003, sigma_bias_rw=2e-4, sigma_vel=0.03,
                 sigma_mag_yaw=math.radians(2.0), alfa_complementario=0.02,
                 gating=True):
        self.x = np.array([x0, y0, 0.0 if yaw0 is None else yaw0, 0.0])
        self.P = np.diag([0.05, 0.05, math.radians(5) ** 2, 0.02 ** 2])
        self.yaw_inicializado = yaw0 is not None
        self.sigma_gyro = sigma_gyro
        self.sigma_bias_rw = sigma_bias_rw
        self.sigma_vel = sigma_vel
        self.R_mag = sigma_mag_yaw ** 2
        self.alfa = alfa_complementario
        self.gating = gating
        self.roll = 0.0
        self.pitch = 0.0
        self.tilt_inicializado = False
        self.v_body = np.zeros(3)
        self.t_imu = None
        self.z = z0
        self.rechazos_mag = 0

    # -- actitud (roll, pitch) por filtro complementario -------------------
    def _tilt_por_acelerometro(self, acc):
        ax, ay, az = acc
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.hypot(ay, az))
        return roll, pitch

    def _R_cuerpo_a_nivel(self):
        """Rotación cuerpo -> marco nivelado (sin yaw): Ry(pitch) Rx(roll)."""
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        return Ry @ Rx

    def imu(self, t, acc, gyro):
        acc = np.asarray(acc, float)
        gyro = np.asarray(gyro, float)
        r_acc, p_acc = self._tilt_por_acelerometro(acc)
        if not self.tilt_inicializado:
            self.roll, self.pitch = r_acc, p_acc
            self.tilt_inicializado = True
        if self.t_imu is None:
            self.t_imu = t
            return
        dt = t - self.t_imu
        self.t_imu = t
        if dt <= 0.0 or dt > 0.5:
            return

        # complementario: integra giróscopo y corrige suavemente con la gravedad
        p, q, r = gyro
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        cp = max(math.cos(self.pitch), 1e-3)
        tp = math.tan(self.pitch)
        roll_dot = p + (q * sr + r * cr) * tp
        pitch_dot = q * cr - r * sr
        a = self.alfa
        self.roll = (1 - a) * (self.roll + roll_dot * dt) + a * r_acc
        self.pitch = (1 - a) * (self.pitch + pitch_dot * dt) + a * p_acc

        # ---- PREDICCIÓN --------------------------------------------------
        psi, b = self.x[2], self.x[3]
        # tasa de yaw de Euler con el sesgo de r restado
        r_c = r - b
        yaw_dot = (q * sr + r_c * cr) / cp
        # velocidad del DVL al marco nivelado y luego al mundo
        v_niv = self._R_cuerpo_a_nivel() @ self.v_body
        c, s = math.cos(psi), math.sin(psi)
        vx_w = c * v_niv[0] - s * v_niv[1]
        vy_w = s * v_niv[0] + c * v_niv[1]

        self.x[0] += vx_w * dt
        self.x[1] += vy_w * dt
        self.x[2] = envolver(psi + yaw_dot * dt)

        F = np.eye(4)
        F[0, 2] = -vy_w * dt
        F[1, 2] = vx_w * dt
        F[2, 3] = -cr / cp * dt
        # ruido de proceso: velocidad DVL en x,y ; giróscopo en yaw ; rw del sesgo
        G = np.zeros((4, 3))
        G[0, 0] = c * dt; G[0, 1] = -s * dt
        G[1, 0] = s * dt; G[1, 1] = c * dt
        G[2, 2] = dt
        Qc = np.diag([self.sigma_vel ** 2, self.sigma_vel ** 2, self.sigma_gyro ** 2])
        Q = G @ Qc @ G.T
        Q[3, 3] += (self.sigma_bias_rw ** 2) * dt
        self.P = F @ self.P @ F.T + Q

    def dvl(self, t, v_body):
        self.v_body = np.asarray(v_body, float)

    def profundidad(self, t, z):
        self.z = float(z)

    def magnetometro(self, t, m_body):
        """m_body = eje x global expresado en el cuerpo -> yaw compensado por inclinación."""
        m_niv = self._R_cuerpo_a_nivel() @ np.asarray(m_body, float)
        yaw_med = math.atan2(-m_niv[1], m_niv[0])
        if not self.yaw_inicializado:
            self.x[2] = yaw_med
            self.yaw_inicializado = True
            return
        H = np.array([[0.0, 0.0, 1.0, 0.0]])
        y = envolver(yaw_med - self.x[2])
        S = float(H @ self.P @ H.T) + self.R_mag
        if self.gating and y * y / S > CHI2_99_1GL:
            self.rechazos_mag += 1
            return
        K = (self.P @ H.T) / S
        self.x = self.x + (K * y).ravel()
        self.x[2] = envolver(self.x[2])
        I_KH = np.eye(4) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ K.T * self.R_mag   # forma de Joseph

    def pose(self):
        return np.array([self.x[0], self.x[1], self.z]), self.x[2]
