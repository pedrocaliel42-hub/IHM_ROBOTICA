"""robot_3d_widget.py — Widget 3D do Braço Robótico (PyVista/VTK)

Substitui a visualização PIL 2D por um render 3D interativo.
Fallback: se pyvista não estiver instalado, ui.py usa a imagem PIL.

Passo 7.1: Cena base (fundo, grid, eixos, câmera)
Passo 7.2: Geometria do robô (base, elos, juntas, efetuador)
Passo 7.3: Atualização em tempo real com interpolação suave
Passo 7.4: Features extras (trail, labels, envelope, câmera presets)
"""

import math
import os
import sys
import numpy as np

# Configurar VTK para não crashar no X11/Linux
if sys.platform.startswith("linux"):
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")

import pyvista as pv
pv.global_theme.allow_empty_mesh = True
pv.global_theme.multi_samples = 1
pv.global_theme.anti_aliasing = None
from pyvistaqt import QtInteractor
from PyQt6.QtCore import QTimer

from .kinematics import RobotKinematics
from .robot_config import ROBOT_CONFIG

# =============================================================================
# CORES (hex → RGB normalizado 0-1 para VTK)
# =============================================================================
def _hex(h: str):
    """Converte hex string (#RRGGBB) para tupla (r, g, b) normalizada 0-1."""
    h = h.lstrip("#")
    return tuple(int(h[i:i+2], 16) / 255.0 for i in (0, 2, 4))

C_BG        = _hex("#1e1e1e")
C_GRID      = _hex("#3f3f46")
C_BASE      = _hex("#555555")
C_LINK_A    = _hex("#007acc")   # azul — elos ímpares
C_LINK_B    = _hex("#28a745")   # verde — elos pares
C_JOINT     = _hex("#ffaa00")   # laranja — juntas
C_JOINT_ERR = _hex("#dc3545")   # vermelho — junta fora dos limites
C_EE        = _hex("#dc3545")   # vermelho — efetuador
C_FLOOR     = _hex("#2d2d30")   # chão
C_AXIS_X    = _hex("#ff4444")
C_AXIS_Y    = _hex("#44ff44")
C_AXIS_Z    = _hex("#4488ff")
C_TRAIL     = _hex("#ffaa00")
C_ENVELOPE  = _hex("#007acc")

# Raios para geometria (mm) — variáveis por elo para visual antropomórfico
BASE_RADIUS  = 70.0
BASE_HEIGHT  = 35.0
LINK_RADII   = [18.0, 16.0, 14.0, 10.0, 8.0, 6.0]  # grosso→fino (ombro→punho)
JOINT_RADII  = [20.0, 18.0, 16.0, 12.0, 10.0, 8.0]  # esferas proporcionais
EE_RADIUS    = 8.0
EE_HEIGHT    = 35.0

# Cores por elo (gradiente azul→ciano para look antropomórfico)
LINK_COLORS_HEX = ["#1565C0", "#1976D2", "#1E88E5", "#42A5F5", "#64B5F6", "#90CAF9"]
JOINT_COLOR_HEX = "#FF6F00"

# Interpolação
INTERP_STEPS   = 8     # frames de transição entre poses
INTERP_MS      = 25    # ms entre frames (~40 FPS)


class Robot3DWidget(QtInteractor):
    """Widget PyVista embutível no PyQt6 para visualização 3D do braço robótico."""

    def __init__(self, parent=None, config: dict = None):
        super().__init__(parent)

        self.config = config if config is not None else ROBOT_CONFIG
        self.kinematics = RobotKinematics(self.config)
        self.num_joints = self.config["num_joints"]

        # Estado atual dos ângulos (para interpolação)
        self._current_joints = list(self.config["home_position"])
        self._target_joints = list(self._current_joints)
        self._interp_step = 0
        self._interp_total = INTERP_STEPS

        # Timer para interpolação suave
        self._anim_timer = QTimer()
        self._anim_timer.setInterval(INTERP_MS)
        self._anim_timer.timeout.connect(self._interp_tick)

        # Trail
        self._trail_points = []
        self._show_trail = True
        self._max_trail = 200
        self._trail_counter = 0

        # Labels 3D
        self._show_labels = False

        # Envelope
        self._show_envelope = False

        # Animação on/off (desligado = direto, sem interpolar)
        self._animate = False

        # Pré-computar cores (evitar _hex() a cada frame)
        self._link_colors = [_hex(c) for c in LINK_COLORS_HEX]
        self._joint_color = _hex(JOINT_COLOR_HEX)
        self._ee_base_color = _hex("#B71C1C")

        # Cache de meshes unitárias (reusar entre frames)
        self._sphere_cache = {}
        self._cyl_z = {}  # cilindros unitários (eixo Z, altura=1)

        # Configurar cena
        self._setup_scene()

        # Construir geometria do robô na posição home
        self._render_robot(self._current_joints)

    # =========================================================================
    # CENA (Passo 7.1)
    # =========================================================================
    def _setup_scene(self):
        """Configura fundo, câmera, iluminação e grid de chão."""
        self.set_background(C_BG)

        # Grid de chão (plano X-Y)
        floor_size = 800.0
        floor = pv.Plane(
            center=(0, 0, -1),
            direction=(0, 0, 1),
            i_size=floor_size,
            j_size=floor_size,
            i_resolution=10,
            j_resolution=10,
        )
        self.add_mesh(floor, color=C_FLOOR, opacity=0.3,
                      style="wireframe", line_width=1, name="floor_grid")

        # Eixos de referência (setas XYZ)
        self._add_axes()

        # Base estática (nunca muda)
        base = pv.Cylinder(
            center=(0, 0, BASE_HEIGHT / 2),
            direction=(0, 0, 1),
            radius=BASE_RADIUS,
            height=BASE_HEIGHT,
            resolution=24,
        )
        self.add_mesh(base, color=C_BASE, name="robot_base")

        # Câmera isométrica
        self.camera_position = [
            (800, -600, 500),
            (0, 0, 200),
            (0, 0, 1),
        ]

    def _add_axes(self):
        """Adiciona setas de referência XYZ."""
        arrow_len = 120.0
        shaft = 0.02
        tip = 0.1
        for axis, color, direction in [
            ("X", C_AXIS_X, (1, 0, 0)),
            ("Y", C_AXIS_Y, (0, 1, 0)),
            ("Z", C_AXIS_Z, (0, 0, 1)),
        ]:
            arrow = pv.Arrow(
                start=(0, 0, 0),
                direction=direction,
                scale=arrow_len,
                shaft_radius=shaft,
                tip_radius=tip * 2,
                tip_length=tip * 3,
            )
            self.add_mesh(arrow, color=color, name=f"axis_{axis}")

    # =========================================================================
    # RENDERIZAÇÃO DO ROBÔ (Passo 7.2 + 7.3)
    # =========================================================================
    def _render_robot(self, joints_deg: list):
        """Renderiza o robô — otimizado: combina meshes para mínimo de add_mesh calls."""
        positions = self.kinematics.get_joint_positions(joints_deg)
        limits_ok = self.kinematics.check_joint_limits(joints_deg)
        n_links = len(positions) - 1

        # -- ELOS: combinar todos os cilindros numa única mesh por cor --
        # Agrupar por cor (par: 0,2,4 / ímpar: 1,3,5)
        meshes_even = []
        meshes_odd = []
        for i in range(n_links):
            p0, p1 = positions[i], positions[i + 1]
            diff = p1 - p0
            length = float(np.linalg.norm(diff))
            if length < 1e-6:
                continue
            direction = (diff / length).tolist()
            center = ((p0 + p1) / 2).tolist()
            radius = LINK_RADII[i] if i < len(LINK_RADII) else LINK_RADII[-1]
            cyl = pv.Cylinder(center=center, direction=direction,
                              radius=radius, height=length, resolution=10)
            if i % 2 == 0:
                meshes_even.append(cyl)
            else:
                meshes_odd.append(cyl)

        if meshes_even:
            combined = meshes_even[0]
            for m in meshes_even[1:]:
                combined = combined.merge(m)
            self.add_mesh(combined, color=self._link_colors[0], name="links_even",
                          smooth_shading=True)
        if meshes_odd:
            combined = meshes_odd[0]
            for m in meshes_odd[1:]:
                combined = combined.merge(m)
            self.add_mesh(combined, color=self._link_colors[1], name="links_odd",
                          smooth_shading=True)

        # -- JUNTAS: combinar todas as esferas numa única mesh --
        j_meshes = []
        j_err_meshes = []
        for i in range(1, len(positions) - 1):
            ok = (i - 1 < len(limits_ok) and limits_ok[i - 1])
            jradius = JOINT_RADII[i - 1] if i - 1 < len(JOINT_RADII) else JOINT_RADII[-1]
            sphere = pv.Sphere(radius=jradius, center=positions[i].tolist(),
                               theta_resolution=8, phi_resolution=8)
            if ok:
                j_meshes.append(sphere)
            else:
                j_err_meshes.append(sphere)

        if j_meshes:
            combined = j_meshes[0]
            for m in j_meshes[1:]:
                combined = combined.merge(m)
            self.add_mesh(combined, color=self._joint_color, name="joints_ok",
                          smooth_shading=True)
        if j_err_meshes:
            combined = j_err_meshes[0]
            for m in j_err_meshes[1:]:
                combined = combined.merge(m)
            self.add_mesh(combined, color=C_JOINT_ERR, name="joints_err",
                          smooth_shading=True)
        else:
            self.remove_actor("joints_err")

        # -- EFETUADOR: cone simples (mais leve que garra) --
        ee_pos = positions[-1]
        if len(positions) >= 2:
            ee_dir = positions[-1] - positions[-2]
            norm_val = np.linalg.norm(ee_dir)
            ee_dir = ee_dir / norm_val if norm_val > 1e-6 else np.array([0, 0, 1])
        else:
            ee_dir = np.array([0, 0, 1])
        cone = pv.Cone(center=(ee_pos + ee_dir * 15).tolist(),
                       direction=ee_dir.tolist(),
                       height=EE_HEIGHT, radius=EE_RADIUS, resolution=8)
        self.add_mesh(cone, color=C_EE, name="end_effector", smooth_shading=True)

        # -- Labels 3D (Passo 7.4) --
        if self._show_labels:
            self._render_labels(positions)

        self.render()

    def _render_labels(self, positions: list):
        """Adiciona labels de texto próximo a cada junta."""
        joint_names = [j["name"] for j in self.config["dh_params"]]
        for i in range(1, len(positions) - 1):
            pos = positions[i]
            label_name = f"label_{i}"
            jradius = JOINT_RADII[i - 1] if i - 1 < len(JOINT_RADII) else JOINT_RADII[-1]
            offset = pos + np.array([jradius + 8, 0, jradius + 8])
            name = joint_names[i - 1] if i - 1 < len(joint_names) else f"q{i}"
            self.add_point_labels(
                pv.PolyData(offset.reshape(1, 3)),
                [name],
                font_size=10,
                text_color="white",
                shape=None,
                name=label_name,
            )

    def set_ik_target(self, target, reachable: bool, reached=None):
        """Mostra o alvo da IK e, quando necessário, a sugestão alcançável."""
        for actor_name in ("ik_target", "ik_reached", "ik_target_path"):
            self.remove_actor(actor_name)

        target = np.asarray(target, dtype=float)
        target_mesh = pv.Sphere(
            radius=9.0,
            center=target.tolist(),
            theta_resolution=14,
            phi_resolution=14,
        )
        self.add_mesh(
            target_mesh,
            color=C_LINK_B if reachable else C_JOINT_ERR,
            name="ik_target",
            smooth_shading=True,
        )

        if reached is not None and not reachable:
            reached = np.asarray(reached, dtype=float)
            reached_mesh = pv.Sphere(
                radius=8.0,
                center=reached.tolist(),
                theta_resolution=14,
                phi_resolution=14,
            )
            self.add_mesh(
                reached_mesh,
                color=C_TRAIL,
                name="ik_reached",
                smooth_shading=True,
            )
            if float(np.linalg.norm(target - reached)) > 1e-6:
                self.add_mesh(
                    pv.Line(reached, target),
                    color=C_JOINT_ERR,
                    line_width=2,
                    name="ik_target_path",
                )
        self.render()

    def _remove_labels(self):
        """Remove todos os labels 3D."""
        for i in range(1, self.num_joints + 1):
            self.remove_actor(f"label_{i}")

    # =========================================================================
    # INTERPOLAÇÃO SUAVE (Passo 7.3)
    # =========================================================================
    def update_pose(self, joints_deg: list, gripper: float = 0.0):
        """Inicia transição suave da pose atual para a nova pose.

        Usa interpolação linear nos ângulos das juntas com QTimer.
        Se já estiver animando, atualiza o target (a animação redireciona).
        """
        self._target_joints = list(joints_deg)

        # Modo direto (sem animação) — mais rápido
        if not self._animate:
            self._anim_timer.stop()
            self._current_joints = list(self._target_joints)
            self._render_robot(self._current_joints)
            self._add_trail_point()
            return

        # Se diferença é insignificante, aplica direto sem animar
        diff = max(abs(a - b) for a, b in zip(self._current_joints, self._target_joints))
        if diff < 0.5:
            self._current_joints = list(self._target_joints)
            self._render_robot(self._current_joints)
            self._add_trail_point()
            return

        # Inicia interpolação
        self._interp_start = list(self._current_joints)
        self._interp_step = 0
        self._interp_total = max(2, min(INTERP_STEPS, int(diff / 5)))
        if not self._anim_timer.isActive():
            self._anim_timer.start()

    def _interp_tick(self):
        """Um passo da interpolação (chamado pelo QTimer)."""
        self._interp_step += 1
        t = self._interp_step / self._interp_total

        # Ease-in-out suave (smoothstep)
        t = t * t * (3.0 - 2.0 * t)

        # Interpolar ângulos
        self._current_joints = [
            a + (b - a) * t
            for a, b in zip(self._interp_start, self._target_joints)
        ]

        self._render_robot(self._current_joints)

        if self._interp_step >= self._interp_total:
            self._anim_timer.stop()
            self._current_joints = list(self._target_joints)
            self._render_robot(self._current_joints)
            self._add_trail_point()

    def _add_trail_point(self):
        """Adiciona ponto do efetuador ao trail."""
        if not self._show_trail:
            return
        positions = self.kinematics.get_joint_positions(self._current_joints)
        ee_pos = positions[-1].copy()
        self._trail_points.append(ee_pos)
        if len(self._trail_points) > self._max_trail:
            self._trail_points = self._trail_points[-self._max_trail:]
        self._trail_counter += 1
        if self._trail_counter % 2 == 0:
            self._update_trail()

    # =========================================================================
    # TRAIL (Passo 7.4 — rastro do efetuador)
    # =========================================================================
    def _update_trail(self):
        """Desenha linha do rastro do efetuador (PolyLine, não Spline)."""
        if len(self._trail_points) < 2:
            return
        pts = np.array(self._trail_points)
        line = pv.PolyData(pts)
        line.lines = np.hstack([
            [2, i, i + 1] for i in range(len(pts) - 1)
        ])
        self.add_mesh(line, color=C_TRAIL, line_width=2,
                      opacity=0.6, name="trail_line")

    def clear_trail(self):
        """Limpa o rastro do efetuador."""
        self._trail_points.clear()
        self.remove_actor("trail_line")
        self.render()

    def toggle_trail(self, enabled: bool):
        """Ativa/desativa o trail."""
        self._show_trail = enabled
        if not enabled:
            self.clear_trail()

    # =========================================================================
    # LABELS 3D (Passo 7.4)
    # =========================================================================
    def toggle_animation(self, enabled: bool):
        """Ativa/desativa interpolação suave entre poses."""
        self._animate = enabled
        if not enabled:
            self._anim_timer.stop()

    def toggle_labels(self, enabled: bool):
        """Ativa/desativa labels de texto nas juntas."""
        self._show_labels = enabled
        if not enabled:
            self._remove_labels()
        self._render_robot(self._current_joints)

    # =========================================================================
    # WORKSPACE ENVELOPE (Passo 7.4)
    # =========================================================================
    def toggle_envelope(self, visible: bool):
        """Mostra/esconde esfera semitransparente do alcance máximo."""
        self._show_envelope = visible
        self.remove_actor("workspace_envelope")
        if visible:
            dh = self.config["dh_params"]
            reach = dh[1]["a"] + dh[2]["a"] + dh[5]["d"]
            sphere = pv.Sphere(radius=reach, center=(0, 0, dh[0]["d"]),
                               theta_resolution=20, phi_resolution=20)
            self.add_mesh(sphere, color=C_ENVELOPE, opacity=0.06,
                          name="workspace_envelope", smooth_shading=True)
        self.render()

    # =========================================================================
    # CÂMERA PRESETS (Passo 7.4)
    # =========================================================================
    def reset_camera_iso(self):
        """Volta para vista isométrica padrão."""
        self.camera_position = [(800, -600, 500), (0, 0, 200), (0, 0, 1)]
        self.render()

    def set_view_front(self):
        """Vista frontal (X-Z)."""
        self.camera_position = [(0, -1000, 250), (0, 0, 250), (0, 0, 1)]
        self.render()

    def set_view_side(self):
        """Vista lateral (Y-Z)."""
        self.camera_position = [(1000, 0, 250), (0, 0, 250), (0, 0, 1)]
        self.render()

    def set_view_top(self):
        """Vista superior (X-Y)."""
        self.camera_position = [(0, 0, 1200), (0, 0, 0), (0, 1, 0)]
        self.render()
