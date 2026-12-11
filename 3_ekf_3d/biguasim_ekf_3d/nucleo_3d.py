"""
Núcleo matemático (sin ROS) de los filtros 3D.

  EKF3DOriginal : réplica EXACTA de las ecuaciones de ekf_3d_original.py.
  ESKF3D        : versión adaptada (Error-State EKF de 15 estados).

Problemas del original
----------------------
 1. La "corrección de actitud" usa msg.orientation del IMU. El IMUSensor de
    BiguaSim NO entrega orientación (el bridge publica orientation_covariance[0]
    = -1 y la orientación queda en (0,0,0,1)), así que el filtro tira roll,
    pitch y YAW HACIA CERO todo el tiempo: con el robot girado 90 grados,
    rota mal la aceleración y la velocidad del DVL.  Si en cambio se le diera la
    orientación de DynamicsSensor, sería el ground truth (trampa).
 2. El giróscopo no se usa nunca: la actitud no se propaga.
 3. Jacobiana F incompleta (sin acoplamiento velocidad-actitud) y sin sesgos
    del IMU: cualquier sesgo del acelerómetro se integra dos veces.
 4. Arranca desde el ground truth (posición Y actitud).
 5. Gravedad 9.80665 frente a 9.8 del simulador (error de 0.007 m/s^2).
 6. Sin gating de outliers, P sin simetrizar.

Cambios del adaptado (ESKF3D)
-----------------------------
 * Estado nominal [p, v, q, b_a, b_g]; error de 15 estados [dp, dv, dtheta, dba, dbg].
 * Actitud propagada con el GIRÓSCOPO (cuaternión), Jacobiana completa.
 * Sesgos de acelerómetro y giróscopo estimados.
 * Correcciones según dominio:
     subacuático: DVL (velocidad en el cuerpo), profundidad, magnetómetro
     aéreo      : GPS (posición), altímetro/barómetro, magnetómetro
 * Gating chi^2 (NIS) en cada corrección, forma de Joseph.
 * Actitud inicial a partir del acelerómetro + magnetómetro (no del GT).
"""
import math

import numpy as np

I3 = np.eye(3)
CHI2_99 = {1: 6.635, 2: 9.210, 3: 11.345}


# ----------------------------------------------------------------- utilidades
def quaternion_to_euler(x, y, z, w):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return roll, pitch, math.atan2(siny_cosp, cosy_cosp)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def q_mult(a, b):   # [w, x, y, z]
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def q_exp(rv):
    ang = np.linalg.norm(rv)
    if ang < 1e-12:
        return np.array([1.0, *(0.5 * rv)])
    eje = rv / ang
    return np.array([math.cos(ang / 2), *(math.sin(ang / 2) * eje)])


def q_to_R(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def euler_to_q(roll, pitch, yaw):   # [w, x, y, z], convención ZYX
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def q_to_euler(q):
    w, x, y, z = q
    return quaternion_to_euler(x, y, z, w)


# ------------------------------------------------------- réplica del original
class EKF3DOriginal:
    """Ecuaciones idénticas a ekf_3d_original.py (EKF3DNode)."""

    def __init__(self, gravedad=9.80665, use_dvl=True):
        self.use_dvl = use_dvl
        self.g = np.array([0.0, 0.0, gravedad])
        self.x = np.zeros(9)
        self.P = np.eye(9) * 0.1
        self.Q = np.diag([0.01, 0.01, 0.01, 0.1, 0.1, 0.1, 0.001, 0.001, 0.001])
        self.R_dvl = np.diag([0.05, 0.05, 0.05])
        self.R_att = np.diag([0.005, 0.005, 0.005])
        self.last_imu_time = None
        self.origin_initialized = False

    @staticmethod
    def rotation_matrix(phi, theta, psi):
        c_p, s_p = math.cos(phi), math.sin(phi)
        c_t, s_t = math.cos(theta), math.sin(theta)
        c_y, s_y = math.cos(psi), math.sin(psi)
        return np.array([
            [c_y * c_t, c_y * s_t * s_p - s_y * c_p, c_y * s_t * c_p + s_y * s_p],
            [s_y * c_t, s_y * s_t * s_p + c_y * c_p, s_y * s_t * c_p - c_y * s_p],
            [-s_t, c_t * s_p, c_t * c_p]])

    def gt(self, t, pos, quat_xyzw):
        if not self.origin_initialized:
            self.x[0:3] = pos
            self.x[6:9] = quaternion_to_euler(*quat_xyzw)
            self.origin_initialized = True

    def imu(self, t, acc, gyro, orient_xyzw=(0.0, 0.0, 0.0, 1.0)):
        """orient_xyzw: lo que llega en msg.orientation (IMUSensor -> identidad)."""
        if not self.origin_initialized:
            return
        if self.last_imu_time is None:
            self.last_imu_time = t
            return
        dt = t - self.last_imu_time
        self.last_imu_time = t
        if dt <= 0.0 or dt > 0.5:
            return
        R = self.rotation_matrix(self.x[6], self.x[7], self.x[8])
        a_global = R @ np.asarray(acc, float) - self.g
        self.x[0:3] += self.x[3:6] * dt + 0.5 * a_global * dt ** 2
        self.x[3:6] += a_global * dt
        F = np.eye(9)
        F[0:3, 3:6] = np.eye(3) * dt
        self.P = F @ self.P @ F.T + self.Q * dt

        z_att = np.array(quaternion_to_euler(*orient_xyzw))
        H = np.zeros((3, 9)); H[0:3, 6:9] = np.eye(3)
        y = z_att - self.x[6:9]
        for i in range(3):
            y[i] = math.atan2(math.sin(y[i]), math.cos(y[i]))
        S = H @ self.P @ H.T + self.R_att
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.P = (np.eye(9) - K @ H) @ self.P

    def dvl(self, t, v_body):
        if not self.origin_initialized or not self.use_dvl:
            return
        R = self.rotation_matrix(self.x[6], self.x[7], self.x[8])
        v_meas = R @ np.asarray(v_body, float)
        H = np.zeros((3, 9)); H[0:3, 3:6] = np.eye(3)
        y = v_meas - self.x[3:6]
        S = H @ self.P @ H.T + self.R_dvl
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.P = (np.eye(9) - K @ H) @ self.P

    def pose(self):
        return self.x[0:3].copy(), self.x[8]


# ------------------------------------------------------------ ESKF adaptado
class ESKF3D:
    """Error-State EKF 15 estados. Cuerpo x-adelante, y-izq, z-arriba; mundo z-arriba."""

    def __init__(self, p0, v0=(0, 0, 0), q0=None, gravedad=9.8,
                 sigma_acc=0.03, sigma_gyro=0.004, sigma_ba_rw=1e-3, sigma_bg_rw=1e-4,
                 P0_pos=0.05, P0_vel=0.05, P0_att_deg=3.0, P0_ba=0.1, P0_bg=0.02,
                 gating=True):
        self.p = np.array(p0, float)
        self.v = np.array(v0, float)
        self.q = np.array([1.0, 0, 0, 0]) if q0 is None else np.array(q0, float)
        self.ba = np.zeros(3)
        self.bg = np.zeros(3)
        self.g = np.array([0.0, 0.0, -gravedad])
        self.sa, self.sg = sigma_acc, sigma_gyro
        self.sba, self.sbg = sigma_ba_rw, sigma_bg_rw
        self.P = np.diag([P0_pos] * 3 + [P0_vel] * 3 + [math.radians(P0_att_deg) ** 2] * 3
                         + [P0_ba ** 2] * 3 + [P0_bg ** 2] * 3)
        self.gating = gating
        self.t_imu = None
        self.att_inicializada = q0 is not None
        self.ultimo_acc = None
        self.rechazos = {}
        self.aceptadas = {}

    # -- inicialización de la actitud con acelerómetro + magnetómetro ------
    def inicializar_actitud(self, acc, mag):
        ax, ay, az = acc
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.hypot(ay, az))
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        m = Ry @ Rx @ np.asarray(mag, float)
        yaw = math.atan2(-m[1], m[0])
        self.q = euler_to_q(roll, pitch, yaw)
        self.att_inicializada = True

    # -- propagación ---------------------------------------------------------
    def imu(self, t, acc, gyro):
        acc = np.asarray(acc, float)
        gyro = np.asarray(gyro, float)
        self.ultimo_acc = acc
        if self.t_imu is None or not self.att_inicializada:
            self.t_imu = t
            return
        dt = t - self.t_imu
        self.t_imu = t
        if dt <= 0.0 or dt > 0.5:
            return
        R = q_to_R(self.q)
        a = acc - self.ba
        w = gyro - self.bg
        acc_w = R @ a + self.g
        self.p = self.p + self.v * dt + 0.5 * acc_w * dt * dt
        self.v = self.v + acc_w * dt
        self.q = q_mult(self.q, q_exp(w * dt))
        self.q /= np.linalg.norm(self.q)

        F = np.eye(15)
        F[0:3, 3:6] = I3 * dt
        F[3:6, 6:9] = -R @ skew(a) * dt
        F[3:6, 9:12] = -R * dt
        F[6:9, 6:9] = I3 - skew(w) * dt
        F[6:9, 12:15] = -I3 * dt
        Q = np.zeros((15, 15))
        Q[3:6, 3:6] = I3 * (self.sa ** 2) * dt
        Q[6:9, 6:9] = I3 * (self.sg ** 2) * dt
        Q[9:12, 9:12] = I3 * (self.sba ** 2) * dt
        Q[12:15, 12:15] = I3 * (self.sbg ** 2) * dt
        self.P = F @ self.P @ F.T + Q

    # -- corrección genérica --------------------------------------------------
    def _corregir(self, nombre, r, H, Rm):
        S = H @ self.P @ H.T + Rm
        Sinv = np.linalg.inv(S)
        nis = float(r @ Sinv @ r)
        if self.gating and nis > CHI2_99.get(len(r), 11.345):
            self.rechazos[nombre] = self.rechazos.get(nombre, 0) + 1
            return False
        self.aceptadas[nombre] = self.aceptadas.get(nombre, 0) + 1
        K = self.P @ H.T @ Sinv
        dx = K @ r
        I_KH = np.eye(15) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ Rm @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.q = q_mult(self.q, q_exp(dx[6:9]))
        self.q /= np.linalg.norm(self.q)
        self.ba += dx[9:12]
        self.bg += dx[12:15]
        return True

    def dvl(self, t, v_body, sigma=0.03):
        if not self.att_inicializada:
            return
        R = q_to_R(self.q)
        h = R.T @ self.v
        H = np.zeros((3, 15))
        H[:, 3:6] = R.T
        H[:, 6:9] = skew(h)
        self._corregir('dvl', np.asarray(v_body, float) - h, H, I3 * sigma ** 2)

    def profundidad(self, t, z, sigma=0.05):
        H = np.zeros((1, 15)); H[0, 2] = 1.0
        self._corregir('profundidad', np.array([z - self.p[2]]), H, np.array([[sigma ** 2]]))

    def altimetro(self, t, z, sigma=0.3):
        H = np.zeros((1, 15)); H[0, 2] = 1.0
        self._corregir('altimetro', np.array([z - self.p[2]]), H, np.array([[sigma ** 2]]))

    def gps(self, t, pos, sigma_h=1.0, sigma_v=2.0):
        H = np.zeros((3, 15)); H[:, 0:3] = I3
        Rm = np.diag([sigma_h ** 2, sigma_h ** 2, sigma_v ** 2])
        self._corregir('gps', np.asarray(pos, float) - self.p, H, Rm)

    def magnetometro(self, t, m_body, sigma=0.03, m_ref=(1.0, 0.0, 0.0)):
        if not self.att_inicializada:
            if self.ultimo_acc is not None:
                self.inicializar_actitud(self.ultimo_acc, m_body)
            return
        R = q_to_R(self.q)
        h = R.T @ np.asarray(m_ref, float)
        H = np.zeros((3, 15)); H[:, 6:9] = skew(h)
        self._corregir('magnetometro', np.asarray(m_body, float) - h, H, I3 * sigma ** 2)

    def pose(self):
        return self.p.copy(), q_to_euler(self.q)[2]

    def euler(self):
        return q_to_euler(self.q)
