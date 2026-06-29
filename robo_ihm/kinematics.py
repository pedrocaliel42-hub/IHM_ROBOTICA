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
        self.uses_space_axes = self.config.get("kinematic_model") == "space_axes_home"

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

        if self.uses_space_axes:
            T = self._space_chain_transform(joints_deg)
            tcp = self.config["tcp"]
            M = np.eye(4, dtype=float)
            M[:3, :3] = np.asarray(tcp["rotation_home"], dtype=float)
            M[:3, 3] = np.asarray(tcp["position_home"], dtype=float)
            T = T @ M
            return T[:3, 3], T[:3, :3], T

        T = np.eye(4, dtype=float)
        for i, q_deg in enumerate(joints_deg):
            q_rad = math.radians(q_deg)
            dh = self.dh_table[i]
            T_i = self.dh_matrix(q_rad, dh.d, dh.a, dh.alpha)
            T = T @ T_i

        pos = T[:3, 3]
        rot = T[:3, :3]
        return pos, rot, T

    @staticmethod
    def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
        axis = axis / np.linalg.norm(axis)
        x, y, z = axis
        K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)
        return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * (K @ K)

    @classmethod
    def _rotation_about_line(cls, axis, point, angle) -> np.ndarray:
        axis = np.asarray(axis, dtype=float)
        point = np.asarray(point, dtype=float)
        R = cls._axis_rotation(axis, angle)
        T = np.eye(4, dtype=float)
        T[:3, :3] = R
        T[:3, 3] = point - R @ point
        return T

    def _space_chain_transform(self, joints_deg: List[float]) -> np.ndarray:
        T = np.eye(4, dtype=float)
        for q_deg, joint in zip(joints_deg, self.config["joints"]):
            effective_deg = joint["joint_sign"] * (q_deg - joint["q_home"])
            T = T @ self._rotation_about_line(
                joint["axis_home"], joint["origin_home"], math.radians(effective_deg))
        return T

    def get_joint_positions(self, joints_deg: List[float]) -> List[np.ndarray]:
        """Retorna lista de 7 posições XYZ: [base, q1, q2, q3, q4, q5, efetuador]."""
        if len(joints_deg) != self.num_joints:
            raise ValueError(f"Esperado {self.num_joints} juntas, recebido {len(joints_deg)}")

        if self.uses_space_axes:
            positions = []
            T = np.eye(4, dtype=float)
            for q_deg, joint in zip(joints_deg, self.config["joints"]):
                p = np.ones(4)
                p[:3] = np.asarray(joint["origin_home"], dtype=float)
                positions.append((T @ p)[:3])
                effective_deg = joint["joint_sign"] * (q_deg - joint["q_home"])
                T = T @ self._rotation_about_line(
                    joint["axis_home"], joint["origin_home"], math.radians(effective_deg))
            tcp = np.ones(4)
            tcp[:3] = np.asarray(self.config["tcp"]["position_home"], dtype=float)
            positions.append((T @ tcp)[:3])
            return positions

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
        seed: Optional[List[float]] = None,
        locked_joints: Optional[List[int]] = None,
    ) -> Optional[List[float]]:
        """Cinemática inversa analítica (Pieper) para pulso esférico.

        Entrada: x,y,z em mm; yaw,pitch,roll em GRAUS.
        Saída: lista de 6 ângulos em GRAUS ou None se inválido.
        """
        if self.uses_space_axes:
            return self._inverse_kinematics_numeric(
                np.array([x, y, z], dtype=float),
                seed=seed,
                locked_joints=locked_joints,
            )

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

    def _inverse_kinematics_numeric(
        self,
        target_position: np.ndarray,
        seed: Optional[List[float]] = None,
        locked_joints: Optional[List[int]] = None,
        position_tolerance_mm: float = 0.5,
        max_iterations: int = 300,
        multi_start: bool = True,
    ) -> Optional[List[float]]:
        """IK posicional por mínimos quadrados amortecidos.

        Usa a mesma FK ``space_axes_home`` e mantém fixas as juntas listadas.
        Os limites atuais são provisórios e funcionam como limites de software.
        """
        if seed is None:
            seed = self.home_position
        if len(seed) != self.num_joints:
            raise ValueError("Semente da IK deve conter todas as juntas")

        locked = set(locked_joints or [])
        free = [i for i in range(self.num_joints) if i not in locked]
        if not free:
            return None

        limits = np.array(
            [[joint["min"], joint["max"]] for joint in self.config["joints"]],
            dtype=float,
        )
        base_seed = np.clip(np.asarray(seed, dtype=float), limits[:, 0], limits[:, 1])

        # Múltiplas sementes reduzem a chance de parar numa configuração ruim.
        seeds = [base_seed.copy()]
        if multi_start:
            for offset in (30.0, -30.0, 60.0, -60.0):
                candidate = base_seed.copy()
                for axis in free:
                    candidate[axis] = np.clip(
                        candidate[axis] + offset, limits[axis, 0], limits[axis, 1])
                seeds.append(candidate)

        best = None
        best_error = float("inf")
        for initial in seeds:
            q = initial.copy()
            for axis in locked:
                q[axis] = base_seed[axis]

            for _ in range(max_iterations):
                position, _, _ = self.forward_kinematics(q.tolist())
                error = target_position - position
                error_norm = float(np.linalg.norm(error))
                if error_norm <= position_tolerance_mm:
                    displacement = np.linalg.norm(q - base_seed)
                    score = error_norm + 1e-3 * displacement
                    if score < best_error:
                        best, best_error = q.copy(), score
                    break

                jacobian = np.zeros((3, len(free)), dtype=float)
                epsilon_deg = 0.05
                for column, axis in enumerate(free):
                    shifted = q.copy()
                    shifted[axis] += epsilon_deg
                    shifted_pos, _, _ = self.forward_kinematics(shifted.tolist())
                    jacobian[:, column] = (shifted_pos - position) / epsilon_deg

                # Amortecimento adaptativo para singularidades e home estendido.
                damping = 0.5 + min(error_norm / 200.0, 4.0)
                system = jacobian @ jacobian.T + (damping ** 2) * np.eye(3)
                try:
                    pseudo_inverse = jacobian.T @ np.linalg.inv(system)
                    delta = pseudo_inverse @ error
                    # Com 4+ juntas livres há redundância. Use o espaço nulo
                    # para preferir a solução próxima da posição atual.
                    nullspace = np.eye(len(free)) - pseudo_inverse @ jacobian
                    free_values = q[free]
                    seed_values = base_seed[free]
                    delta += nullspace @ (-0.10 * (free_values - seed_values))
                except np.linalg.LinAlgError:
                    break

                delta = np.clip(delta, -5.0, 5.0)
                if float(np.linalg.norm(delta)) < 1e-6:
                    break
                for column, axis in enumerate(free):
                    q[axis] = np.clip(
                        q[axis] + delta[column], limits[axis, 0], limits[axis, 1])
                for axis in locked:
                    q[axis] = base_seed[axis]

            position, _, _ = self.forward_kinematics(q.tolist())
            residual = float(np.linalg.norm(target_position - position))
            if residual < best_error and residual <= position_tolerance_mm:
                best, best_error = q.copy(), residual

        if best is None:
            return None
        return [float(value) for value in best]

    def inverse_kinematics_guided(
        self,
        x: float,
        y: float,
        z: float,
        seed: Optional[List[float]] = None,
        locked_joints: Optional[List[int]] = None,
        waypoint_step_mm: float = 25.0,
    ) -> Tuple[Optional[List[float]], np.ndarray, bool]:
        """IK assistida por continuação cartesiana.

        Primeiro tenta resolver diretamente. Se falhar, percorre uma linha do
        TCP atual até o alvo em pequenos trechos. Retorna:

        ``(ângulos, posição_alcançada, alvo_exato)``.

        Para um alvo inalcançável, os ângulos representam somente uma sugestão
        de ponto próximo e não devem ser enviados sem confirmação do operador.
        """
        target = np.asarray([x, y, z], dtype=float)
        if seed is None:
            seed = list(self.home_position)

        direct = self.inverse_kinematics(
            x,
            y,
            z,
            seed=seed,
            locked_joints=locked_joints,
        )
        if direct is not None:
            reached, _, _ = self.forward_kinematics(direct)
            return direct, reached.copy(), True

        start, _, _ = self.forward_kinematics(seed)
        delta = target - start
        distance = float(np.linalg.norm(delta))
        if distance < 1e-9:
            return list(seed), start.copy(), True

        waypoint_count = max(2, min(40, int(math.ceil(distance / waypoint_step_mm))))
        last_q = list(seed)
        last_position = start.copy()
        last_fraction = 0.0

        for waypoint_index in range(1, waypoint_count + 1):
            fraction = waypoint_index / waypoint_count
            waypoint = start + fraction * delta
            solved = self._inverse_kinematics_numeric(
                waypoint,
                seed=last_q,
                locked_joints=locked_joints,
                position_tolerance_mm=0.8,
                max_iterations=120,
                multi_start=False,
            )
            if solved is None:
                # Refina a fronteira entre o último ponto válido e o primeiro
                # inválido, melhorando a sugestão mostrada ao operador.
                low = last_fraction
                high = fraction
                for _ in range(7):
                    middle = (low + high) / 2.0
                    candidate_target = start + middle * delta
                    candidate = self._inverse_kinematics_numeric(
                        candidate_target,
                        seed=last_q,
                        locked_joints=locked_joints,
                        position_tolerance_mm=1.0,
                        max_iterations=100,
                        multi_start=False,
                    )
                    if candidate is None:
                        high = middle
                    else:
                        low = middle
                        last_q = candidate
                        last_position, _, _ = self.forward_kinematics(last_q)
                return last_q, last_position.copy(), False

            last_q = solved
            last_position, _, _ = self.forward_kinematics(last_q)
            last_fraction = fraction

        residual = float(np.linalg.norm(target - last_position))
        return last_q, last_position.copy(), residual <= 1.0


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
    assert np.allclose(pos, [0, 100, 632]), f"TCP home incorreto: {pos}"
    expected_points = np.array([
        [0, 0, 0], [0, 0, 164], [0, 0, 368], [0, -100, 542],
        [0, -10, 542], [0, -10, 632], [0, 100, 632],
    ])
    assert np.allclose(robot.get_joint_positions(home), expected_points)
    print("[PASS] FK home — posição coerente")

    # Teste 2.4: Euler roundtrip
    for y, p, r in [(0, 0, 0), (45, 30, -60), (90, 0, 0)]:
        R = RobotKinematics.euler_zyx_to_rotation(y, p, r)
        y2, p2, r2 = RobotKinematics.rotation_to_euler_zyx(R)
        assert np.allclose([y, p, r], [y2, p2, r2], atol=1e-5), f"Euler roundtrip falhou para ({y},{p},{r})"
    print("[PASS] Euler roundtrip (3 casos)")

    solved_home = robot.inverse_kinematics(
        *pos, seed=home, locked_joints=[1, 5])
    assert solved_home is not None and np.allclose(solved_home, home)
    print("[PASS] IK numérica da home")

    known_pose = [20, 0, 25, -15, 30, 0]
    target, _, _ = robot.forward_kinematics(known_pose)
    solved = robot.inverse_kinematics(
        *target, seed=home, locked_joints=[1, 5])
    assert solved is not None, "IK deveria alcançar pose gerada pela FK"
    reached, _, _ = robot.forward_kinematics(solved)
    assert np.linalg.norm(reached - target) <= 0.5
    assert abs(solved[1]) < 1e-9 and abs(solved[5]) < 1e-9
    print("[PASS] FK→IK→FK com q2/q6 bloqueadas")

    assert robot.inverse_kinematics(
        5000, 5000, 5000, seed=home, locked_joints=[1, 5]) is None
    print("[PASS] IK rejeita alvo inalcançável")

    nearby = target + np.array([1.0, 0.0, 0.0])
    solved_nearby = robot.inverse_kinematics(
        *nearby, seed=solved, locked_joints=[1, 5])
    assert solved_nearby is not None
    assert np.linalg.norm(np.asarray(solved_nearby) - np.asarray(solved)) < 10.0
    print("[PASS] continuidade para alvo cartesiano próximo")

    guided, guided_position, guided_exact = robot.inverse_kinematics_guided(
        *nearby, seed=home, locked_joints=[1, 5])
    assert guided is not None and guided_exact
    assert np.linalg.norm(np.asarray(guided_position) - nearby) <= 1.0
    print("[PASS] IK assistida alcança alvo próximo")

    suggestion, suggested_position, suggested_exact = robot.inverse_kinematics_guided(
        5000, 5000, 5000, seed=home, locked_joints=[1, 5])
    assert suggestion is not None and not suggested_exact
    assert np.all(np.isfinite(suggested_position))
    print("[PASS] IK assistida sugere ponto para alvo inalcançável")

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
