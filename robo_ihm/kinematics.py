"""kinematics.py — Cinemática do Braço Robótico 6DOF

Todas as dimensões vêm de robot_config.ROBOT_CONFIG — nada hardcoded.
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .robot_config import ROBOT_CONFIG


@dataclass
class DHParameters:
    theta: float   # radianos (variável da junta)
    d: float       # mm
    a: float       # mm
    alpha: float   # radianos


class RobotKinematics:
    def __init__(self, config: dict = None):
        self.config = config if config is not None else ROBOT_CONFIG
        self.num_joints = self.config["num_joints"]
        self.dh_table = self._build_dh_table()
        self.home_position = self.config["home_position"]
        self.cartesian_limits = self.config.get("cartesian_limits", {})

    def _build_dh_table(self) -> List[DHParameters]:
        """Constroi tabela DH a partir do dicionário de config."""
        table = []
        for j in self.config["dh_params"]:
            table.append(
                DHParameters(
                    theta=math.radians(j["home"]),
                    d=j["d"],
                    a=j["a"],
                    alpha=math.radians(j["alpha"]),
                )
            )
        return table

    @staticmethod
    def dh_matrix(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
        """Retorna matriz de transformação homogênea 4x4 para uma junta."""
        ct = math.cos(theta)
        st = math.sin(theta)
        ca = math.cos(alpha)
        sa = math.sin(alpha)
        return np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0,   sa,       ca,       d     ],
            [0,   0,        0,        1     ],
        ], dtype=float)

    def forward_kinematics(self, joints_deg: List[float]) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Cinemática direta.

        Entrada: lista de N ângulos em GRAUS.
        Saída: (posição [x,y,z] mm, rotação 3x3, T_total 4x4).
        """
        if len(joints_deg) != self.num_joints:
            raise ValueError(f"Esperado {self.num_joints} juntas, recebido {len(joints_deg)}")

        T = np.eye(4, dtype=float)
        for i, q_deg in enumerate(joints_deg):
            q_rad = math.radians(q_deg)
            dh = self.dh_table[i]
            T_i = self.dh_matrix(q_rad, dh.d, dh.a, dh.alpha)
            T = T @ T_i

        pos = T[:3, 3]
        rot = T[:3, :3]
        return pos, rot, T

    def get_joint_positions(self, joints_deg: List[float]) -> List[np.ndarray]:
        """Retorna lista de 7 posições XYZ: [base, q1, q2, q3, q4, q5, efetuador]."""
        if len(joints_deg) != self.num_joints:
            raise ValueError(f"Esperado {self.num_joints} juntas, recebido {len(joints_deg)}")

        positions = [np.array([0.0, 0.0, 0.0])]  # base
        T = np.eye(4, dtype=float)
        for i, q_deg in enumerate(joints_deg):
            q_rad = math.radians(q_deg)
            dh = self.dh_table[i]
            T_i = self.dh_matrix(q_rad, dh.d, dh.a, dh.alpha)
            T = T @ T_i
            positions.append(T[:3, 3].copy())
        return positions

    def check_joint_limits(self, joints_deg: List[float]) -> List[bool]:
        """Retorna lista de bool indicando se cada ângulo está dentro dos limites."""
        ok = []
        for i, q in enumerate(joints_deg):
            limits = self.config["dh_params"][i]
            ok.append(limits["min"] <= q <= limits["max"])
        return ok

    @staticmethod
    def rotation_to_euler_zyx(R: np.ndarray) -> Tuple[float, float, float]:
        """Extrai Euler ZYX (Yaw-Pitch-Roll) em GRAUS.

        yaw = atan2(R[1,0], R[0,0])
        pitch = atan2(-R[2,0], sqrt(R[2,1]^2 + R[2,2]^2))
        roll = atan2(R[2,1], R[2,2])
        """
        r11, r21 = R[0, 0], R[1, 0]
        r31 = R[2, 0]
        r32, r33 = R[2, 1], R[2, 2]

        # evitar domain errors por precisão numérica
        pitch = math.asin(max(-1.0, min(1.0, -r31)))
        yaw = math.atan2(r21, r11)
        roll = math.atan2(r32, r33)

        return (
            math.degrees(yaw),
            math.degrees(pitch),
            math.degrees(roll),
        )

    @staticmethod
    def euler_zyx_to_rotation(yaw_deg: float, pitch_deg: float, roll_deg: float) -> np.ndarray:
        """Converte Euler ZYX (Yaw-Pitch-Roll) em GRAUS para matriz de rotação 3x3."""
        yaw = math.radians(yaw_deg)
        pitch = math.radians(pitch_deg)
        roll = math.radians(roll_deg)

        cz, sz = math.cos(yaw), math.sin(yaw)
        cy, sy = math.cos(pitch), math.sin(pitch)
        cx, sx = math.cos(roll), math.sin(roll)

        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])

        return Rz @ Ry @ Rx

    def inverse_kinematics(
        self,
        x: float, y: float, z: float,
        yaw: float = 0.0, pitch: float = 0.0, roll: float = 0.0,
        wrist_config: str = "up",
    ) -> Optional[List[float]]:
        """Cinemática inversa analítica (Pieper) para pulso esférico.

        Entrada: x,y,z em mm; yaw,pitch,roll em GRAUS.
        Saída: lista de 6 ângulos em GRAUS ou None se inválido.
        """
        dh = self.config["dh_params"]

        # Parâmetros DH usados na IK (não hardcoded)
        a1 = dh[0]["a"]          # offset x da base
        d1 = dh[0]["d"]          # altura da base
        a2 = dh[1]["a"]          # comprimento elo 2
        a3 = dh[2]["a"]          # comprimento elo 3
        d4 = dh[3]["d"]          # offset punho
        d6 = dh[5]["d"]          # offset efetuador ao longo do eixo z do punho

        # Matriz de rotação desejada do efetuador
        R_target = self.euler_zyx_to_rotation(yaw, pitch, roll)

        # 1. Centro do pulso (origem das juntas 4/5)
        p_target = np.array([x, y, z], dtype=float)
        n = R_target[:, 2]         # eixo Z do efetuador
        p_wrist = p_target - d6 * n
        px, py, pz = p_wrist

        # 2. q1 — rotação da base
        r_xy = math.hypot(px, py)
        if r_xy < 1e-6:
            q1 = 0.0
        else:
            q1 = math.degrees(math.atan2(py, px))

        # Coordenadas no plano do braço (após q1)
        r = r_xy - a1
        s = pz - d1

        # 3. q2 e q3 via lei dos cossenos
        # Comprimento efetivo do braço distal (a3 + offset d4)
        L3 = math.hypot(a3, d4)
        beta = math.atan2(d4, a3)   # ângulo de torção do pulso em relação a a3

        D_val = (r * r + s * s - a2 * a2 - L3 * L3) / (2.0 * a2) if a2 != 0 else 0.0
        disc = L3 * L3 - D_val * D_val

        if disc < -1e-6:
            return None   # fora de alcance
        disc = max(0.0, disc)

        sqrt_disc = math.sqrt(disc)
        # escolha do sinal conforme configuração do cotovelo
        if wrist_config == "up":
            q3_raw = math.atan2(sqrt_disc, D_val)
        else:
            q3_raw = math.atan2(-sqrt_disc, D_val)

        q3 = math.degrees(q3_raw - beta)

        k1 = a2 + L3 * math.cos(q3_raw)
        k2 = L3 * math.sin(q3_raw)
        q2 = math.degrees(math.atan2(s, r) - math.atan2(k2, k1))

        # 4. q4, q5, q6 via decomposição R_03^T * R_target = R_36 (ZYZ)
        q_rad = [math.radians(q1), math.radians(q2), math.radians(q3)]
        T_03 = np.eye(4, dtype=float)
        for i in range(3):
            dh_i = self.dh_table[i]
            T_i = self.dh_matrix(q_rad[i], dh_i.d, dh_i.a, dh_i.alpha)
            T_03 = T_03 @ T_i
        R_03 = T_03[:3, :3]
        R_36 = R_03.T @ R_target

        r = R_36
        # ZYZ extraction
        # q4 = psi, q5 = theta, q6 = phi
        r33 = r[2, 2]
        r13 = r[0, 2]
        r23 = r[1, 2]
        r31 = r[2, 0]
        r32 = r[2, 1]

        sin_theta = math.hypot(r13, r23)

        if sin_theta < 1e-6:   # gimbal lock
            q5 = 0.0 if r33 >= 0 else 180.0
            q4 = 0.0
            q6 = math.degrees(math.atan2(-r[0, 1], r[0, 0])) - q4
        else:
            q5 = math.degrees(math.atan2(sin_theta, r33))
            q4 = math.degrees(math.atan2(r23, r13))
            q6 = math.degrees(math.atan2(r32, -r31))

        joints = [q1, q2, q3, q4, q5, q6]

        # Normalizar para [-180, 180]
        for i in range(len(joints)):
            while joints[i] > 180.0:
                joints[i] -= 360.0
            while joints[i] < -180.0:
                joints[i] += 360.0

        # Validação de limites
        limits_ok = self.check_joint_limits(joints)
        if not all(limits_ok):
            return None

        return joints


def _run_tests():
    """Testes rápidos conforme plano de implementação."""
    print("=" * 60)
    print("TESTES — kinematics.py")
    print("=" * 60)

    robot = RobotKinematics()

    # Teste 2.1: DH matrix identidade
    I = RobotKinematics.dh_matrix(0, 0, 0, 0)
    assert np.allclose(I, np.eye(4)), "dh_matrix(0,0,0,0) deve ser identidade"
    print("[PASS] dh_matrix identidade")

    # Teste 2.3: FK home
    home = robot.home_position
    pos, rot, T = robot.forward_kinematics(home)
    print(f"[INFO] FK home: pos={np.round(pos, 2)}")
    assert pos[2] > 0, "Z deve ser positivo na home"
    print("[PASS] FK home — posição coerente")

    # Teste 2.4: Euler roundtrip
    for y, p, r in [(0, 0, 0), (45, 30, -60), (90, 0, 0)]:
        R = RobotKinematics.euler_zyx_to_rotation(y, p, r)
        y2, p2, r2 = RobotKinematics.rotation_to_euler_zyx(R)
        assert np.allclose([y, p, r], [y2, p2, r2], atol=1e-5), f"Euler roundtrip falhou para ({y},{p},{r})"
    print("[PASS] Euler roundtrip (3 casos)")

    # Teste 2.5: FK → IK → FK roundtrip (home)
    pos_h, rot_h, _ = robot.forward_kinematics(home)
    y_h, p_h, r_h = RobotKinematics.rotation_to_euler_zyx(rot_h)
    ik_joints = robot.inverse_kinematics(
        pos_h[0], pos_h[1], pos_h[2],
        yaw=y_h, pitch=p_h, roll=r_h,
        wrist_config="up",
    )
    assert ik_joints is not None, "IK da home não deve falhar"
    pos2, _, _ = robot.forward_kinematics(ik_joints)
    assert np.allclose(pos_h, pos2, atol=1e-3), f"FK→IK→FK roundtrip falhou: {pos_h} vs {pos2}"
    print(f"[PASS] FK→IK→FK roundtrip (home) — diferença pos = {np.linalg.norm(pos_h - pos2):.4f} mm")

    # Teste 2.5: IK fora de alcance
    far = robot.inverse_kinematics(5000, 0, 0)
    assert far is None, "Posição muito distante deve retornar None"
    print("[PASS] IK fora de alcance → None")

    # Teste 2.6: check_joint_limits
    ok = robot.check_joint_limits([0, 0, 90, 0, 0, 0])
    assert all(ok), "Home deve estar dentro dos limites"
    bad = robot.check_joint_limits([0, 0, 500, 0, 0, 0])
    assert not all(bad), "Junta 3=500° deve estar fora"
    print("[PASS] check_joint_limits")

    print("=" * 60)
    print("TODOS OS TESTES PASSARAM")
    print("=" * 60)


if __name__ == "__main__":
    _run_tests()
