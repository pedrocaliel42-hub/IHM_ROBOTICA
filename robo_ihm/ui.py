"""ui.py — Interface PyQt6 para IHM do Braço Robótico 6DOF."""

import io
import math
import time
from pathlib import Path

from PIL import Image, ImageDraw

from PyQt6.QtWidgets import (
    QMainWindow, QWidget, QHBoxLayout, QVBoxLayout,
    QPushButton, QComboBox, QLabel, QFrame, QStatusBar,
    QGroupBox, QGridLayout, QTabWidget, QLineEdit,
    QTableWidget, QTableWidgetItem, QProgressBar, QHeaderView,
    QFileDialog, QMessageBox, QTextEdit, QCheckBox,
    QApplication, QScrollArea,
)
from PyQt6.QtCore import Qt, QSize, QTimer, QThread, pyqtSignal
from PyQt6.QtGui import QFont, QColor, QPixmap, QDoubleValidator

from .serial_comm import SerialManager
from .serial_worker import SerialWorker
from .robot_config import ROBOT_CONFIG
from .kinematics import RobotKinematics

try:
    from .robot_3d_widget import Robot3DWidget
    HAS_3D = True
except Exception:
    HAS_3D = False

# =============================================================================
# CORES
# =============================================================================
C_BG = "#1e1e1e"
C_PANEL = "#2d2d30"
C_BORDER = "#3f3f46"
C_TEXT = "#e4e4e7"
C_LABEL = "#4ec9b0"
C_TITLE = "#9cdcfe"
C_BLUE = "#007acc"
C_GREEN = "#28a745"
C_YELLOW = "#ffc107"
C_RED = "#dc3545"
C_GRAY = "#555555"
C_LED_OFF = "#555555"
C_LED_ON = "#00ff00"

DARK_STYLESHEET = f"""
    QMainWindow, QWidget {{
        background-color: {C_BG};
        color: {C_TEXT};
        font-family: Segoe UI, sans-serif;
        font-size: 13px;
    }}
    QFrame#top_bar {{
        background-color: {C_PANEL};
        border-bottom: 1px solid {C_BORDER};
    }}
    QLabel {{
        color: {C_TEXT};
    }}
    QComboBox {{
        background-color: {C_PANEL};
        color: {C_TEXT};
        border: 1px solid {C_BORDER};
        border-radius: 4px;
        padding: 4px 8px;
        min-width: 80px;
    }}
    QComboBox::drop-down {{
        border: none;
    }}
    QComboBox QAbstractItemView {{
        background-color: {C_PANEL};
        color: {C_TEXT};
        selection-background-color: {C_BLUE};
    }}
    QPushButton {{
        border: 1px solid #ffffff30;
        border-radius: 6px;
        padding: 6px 16px;
        font-weight: bold;
        font-size: 12px;
    }}
    QPushButton:hover {{
        border: 1px solid #ffffff60;
    }}
    QPushButton:pressed {{
        border: 2px solid white;
    }}
    QStatusBar {{
        background-color: {C_PANEL};
        color: {C_TEXT};
        font-size: 11px;
    }}
"""


# =============================================================================
# HELPERS
# =============================================================================
def _make_btn(text: str, bg: str, fg: str = "white") -> QPushButton:
    btn = QPushButton(text)
    btn.setStyleSheet(f"background-color: {bg}; color: {fg};")
    btn.setCursor(Qt.CursorShape.PointingHandCursor)
    return btn


# =============================================================================
# JANELA PRINCIPAL
# =============================================================================
class RobotIHMWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("IHM - Braço Robótico 6 DoF")
        screen = QApplication.primaryScreen()
        available = screen.availableGeometry() if screen is not None else None
        screen_width = available.width() if available is not None else 1280
        screen_height = available.height() if available is not None else 800
        self._compact_layout = screen_width <= 1400 or screen_height <= 800
        self.setMinimumSize(QSize(900, 560))
        self.resize(
            min(1280, max(900, screen_width - 30)),
            min(800, max(560, screen_height - 30)),
        )
        self.setStyleSheet(DARK_STYLESHEET)

        self.serial_worker = SerialWorker()
        self.serial_worker.state_updated.connect(self._on_state_update)
        self.serial_worker.log_message.connect(self.add_log)
        self.serial_worker.error_occurred.connect(self._on_error)
        self._esp_responded = False
        self._last_3d_update = 0.0  # throttle para 3D
        self._seq_worker = None  # referência para SequenceWorker
        self._jogseq_worker = None  # referência para o sequenciamento relativo (jog)
        self.invert_checks = []  # preenchido em _build_tab_joints

        self.config = ROBOT_CONFIG
        self.dh_params = self.config["dh_params"]
        self.num_joints = self.config["num_joints"]
        self.kinematics = RobotKinematics()
        self.home_position = self.config["home_position"]
        # Posição atual estimada (espaço do usuário) — base para o jog relativo.
        self._current_angles = list(self.home_position)
        self._current_gripper = 0.0
        self._q23_enabled = False
        self._q2_locked = True
        self._ik_last_solution = None
        self._ik_suggested_target = None
        self._ik_solution_sendable = False
        self._loaded_sequence_requires_q2_unlocked = False

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # --- Top Bar ---
        main_layout.addWidget(self._build_top_bar())

        # --- Main area: left panel + placeholder for right panel ---
        self.main_split = QHBoxLayout()
        self.main_split.setSpacing(0)
        self.main_split.setContentsMargins(0, 0, 0, 0)
        left_panel = self._build_left_panel()
        if self._compact_layout:
            left_scroll = QScrollArea()
            left_scroll.setWidget(left_panel)
            left_scroll.setWidgetResizable(True)
            left_scroll.setFrameShape(QFrame.Shape.NoFrame)
            left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
            left_scroll.setFixedWidth(350)
            self.main_split.addWidget(left_scroll, stretch=0)
        else:
            self.main_split.addWidget(left_panel, stretch=0)

        self.tabs = self._build_tabs()
        self.main_split.addWidget(self.tabs, stretch=1)

        main_layout.addLayout(self.main_split, stretch=1)

        # --- Log Panel ---
        main_layout.addWidget(self._build_log_panel())

        # --- Status Bar ---
        self.statusBar().showMessage("Pronto")

    # =========================================================================
    # TOP BAR
    # =========================================================================
    def _build_top_bar(self) -> QFrame:
        bar = QFrame()
        bar.setObjectName("top_bar")
        bar.setFixedHeight(86 if self._compact_layout else 50)

        self.led = QLabel()
        self.led.setFixedSize(15, 15)
        self.led.setStyleSheet(f"background-color: {C_LED_OFF}; border-radius: 7px;")
        self.status_label = QLabel("Status: DESCONECTADO")
        self.reference_label = QLabel("Referência: NÃO REFERENCIADO")
        self.reference_label.setStyleSheet(f"color: {C_YELLOW}; font-weight: bold;")

        self.dd_port = QComboBox()
        self.dd_port.setEditable(True)
        ports = SerialManager.list_ports()
        self.dd_port.addItems(ports if ports else ["MODO TESTE"])
        self.dd_baud = QComboBox()
        self.dd_baud.addItems(["9600", "19200", "38400", "57600", "115200"])
        self.dd_baud.setCurrentText("115200")
        self.chk_test = QCheckBox("MODO TESTE")
        self.chk_test.setStyleSheet(f"color: {C_YELLOW}; font-size: 11px; font-weight: bold;")

        self.btn_connect = _make_btn("CONECTAR", C_BLUE)
        self.btn_connect.setToolTip("Conectar/desconectar porta serial")
        self.btn_connect.clicked.connect(self._on_connect)
        btn_start = _make_btn("START", C_GREEN)
        btn_start.setToolTip("Inicia operação do robô")
        btn_start.clicked.connect(self._on_start)
        self.btn_q23_power = _make_btn("LIGAR Q2/Q3", C_GRAY)
        self.btn_q23_power.setToolTip("Liga/desliga o torque dos motores q2 e q3")
        self.btn_q23_power.clicked.connect(self._on_toggle_q23_power)
        self.btn_q2_lock = _make_btn("Q2 BLOQUEADA", C_RED)
        self.btn_q2_lock.setToolTip("Bloqueia/desbloqueia movimentos físicos de q2")
        self.btn_q2_lock.clicked.connect(self._on_toggle_q2_lock)
        btn_stop = _make_btn("STOP", C_YELLOW, fg="black")
        btn_stop.setToolTip("Para operação com segurança")
        btn_stop.clicked.connect(self._on_stop)
        btn_estop = _make_btn("E-STOP", C_RED)
        btn_estop.setToolTip("PARADA DE EMERGÊNCIA — para tudo imediatamente")
        btn_estop.clicked.connect(self._on_estop)

        if self._compact_layout:
            outer = QVBoxLayout(bar)
            outer.setContentsMargins(8, 3, 8, 3)
            outer.setSpacing(2)
            status_row = QHBoxLayout()
            status_row.setSpacing(6)
            status_row.addWidget(self.led)
            status_row.addWidget(self.status_label)
            status_row.addWidget(self.reference_label)
            status_row.addStretch()
            status_row.addWidget(self.dd_port)
            status_row.addWidget(self.dd_baud)
            status_row.addWidget(self.chk_test)
            status_row.addWidget(self.btn_connect)
            action_row = QHBoxLayout()
            action_row.setSpacing(6)
            action_row.addStretch()
            for widget in (
                btn_start, self.btn_q23_power, self.btn_q2_lock, btn_stop, btn_estop
            ):
                action_row.addWidget(widget)
            action_row.addStretch()
            outer.addLayout(status_row)
            outer.addLayout(action_row)
        else:
            layout = QHBoxLayout(bar)
            layout.setContentsMargins(10, 5, 10, 5)
            for widget in (
                self.led, self.status_label, self.reference_label
            ):
                layout.addWidget(widget)
            layout.addStretch()
            for widget in (
                self.dd_port, self.dd_baud, self.chk_test, self.btn_connect,
                btn_start, self.btn_q23_power, self.btn_q2_lock, btn_stop, btn_estop
            ):
                layout.addWidget(widget)

        return bar

    # =========================================================================
    # PAINEL ESQUERDO (Fase 4.3 + 4.4)
    # =========================================================================
    def _build_left_panel(self) -> QFrame:
        panel = QFrame()
        panel.setFixedWidth(340 if self._compact_layout else 400)
        panel.setStyleSheet(
            f"""
            QFrame#left_panel {{
                background-color: {C_PANEL};
                border-right: 1px solid {C_BORDER};
            }}
            QGroupBox {{
                color: {C_TITLE};
                font-weight: bold;
                font-size: 13px;
                border: 1px solid {C_BORDER};
                border-radius: 4px;
                margin-top: 8px;
                padding-top: 6px;
                padding-bottom: 6px;
                padding-left: 8px;
                padding-right: 8px;
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                left: 6px;
                top: -2px;
            }}
            QLabel {{
                color: {C_TEXT};
                font-size: 12px;
            }}
            QLabel.label_title {{
                color: {C_LABEL};
                font-size: 12px;
                font-weight: bold;
                min-width: 60px;
            }}
            QLabel.value_label {{
                color: {C_TEXT};
                font-size: 12px;
                min-width: 90px;
            }}
            QLabel.gripper_open {{
                color: {C_GREEN};
                font-weight: bold;
            }}
            QLabel.gripper_closed {{
                color: {C_GRAY};
            }}
            """
        )
        panel.setObjectName("left_panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(6)

        # --- Visualização 3D / 2D ---
        viz_container = QFrame()
        viz_layout = QVBoxLayout(viz_container)
        viz_layout.setContentsMargins(0, 0, 0, 0)
        viz_layout.setSpacing(4)

        self._use_3d = HAS_3D
        if self._use_3d:
            try:
                _w3d = Robot3DWidget(parent=self)
                _w3d.setMinimumSize(
                    320 if self._compact_layout else 380,
                    220 if self._compact_layout else 320,
                )
            except Exception as _e3d:
                print(f"[AVISO] Falha ao iniciar 3D ({_e3d}), usando 2D.")
                self._use_3d = False
                _w3d = None

        if self._use_3d:
            viz_title = QLabel("Visualização 3D")
            viz_title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 13px;")
            viz_layout.addWidget(viz_title)

            self.widget_3d = _w3d
            viz_layout.addWidget(self.widget_3d)

            # Botões de controle da câmera
            cam_row = QHBoxLayout()
            cam_row.setSpacing(4)
            btn_iso = QPushButton("ISO")
            btn_iso.setFixedHeight(22)
            btn_iso.setStyleSheet(f"background-color: {C_PANEL}; color: {C_TEXT}; border: 1px solid {C_BORDER}; font-size: 10px; padding: 2px 6px;")
            btn_iso.clicked.connect(self.widget_3d.reset_camera_iso)
            btn_front = QPushButton("FRENTE")
            btn_front.setFixedHeight(22)
            btn_front.setStyleSheet(btn_iso.styleSheet())
            btn_front.clicked.connect(self.widget_3d.set_view_front)
            btn_side = QPushButton("LADO")
            btn_side.setFixedHeight(22)
            btn_side.setStyleSheet(btn_iso.styleSheet())
            btn_side.clicked.connect(self.widget_3d.set_view_side)
            btn_top = QPushButton("TOPO")
            btn_top.setFixedHeight(22)
            btn_top.setStyleSheet(btn_iso.styleSheet())
            btn_top.clicked.connect(self.widget_3d.set_view_top)
            cam_row.addWidget(btn_iso)
            cam_row.addWidget(btn_front)
            cam_row.addWidget(btn_side)
            cam_row.addWidget(btn_top)
            cam_row.addStretch()
            viz_layout.addLayout(cam_row)

            # Toggles (trail, labels, envelope)
            toggle_row = QHBoxLayout()
            toggle_row.setSpacing(8)
            chk_style = f"color: {C_TEXT}; font-size: 10px;"
            chk_anim = QCheckBox("Animar")
            chk_anim.setChecked(False)
            chk_anim.setStyleSheet(chk_style)
            chk_anim.setToolTip("Transição suave entre poses (mais bonito, mais pesado)")
            chk_anim.toggled.connect(self.widget_3d.toggle_animation)
            chk_trail = QCheckBox("Trail")
            chk_trail.setChecked(True)
            chk_trail.setStyleSheet(chk_style)
            chk_trail.toggled.connect(self.widget_3d.toggle_trail)
            chk_labels = QCheckBox("Labels")
            chk_labels.setChecked(False)
            chk_labels.setStyleSheet(chk_style)
            chk_labels.toggled.connect(self.widget_3d.toggle_labels)
            chk_env = QCheckBox("Envelope")
            chk_env.setChecked(False)
            chk_env.setStyleSheet(chk_style)
            chk_env.toggled.connect(self.widget_3d.toggle_envelope)
            btn_clear_trail = QPushButton("Limpar Trail")
            btn_clear_trail.setFixedHeight(20)
            btn_clear_trail.setStyleSheet(btn_iso.styleSheet())
            btn_clear_trail.clicked.connect(self.widget_3d.clear_trail)
            toggle_row.addWidget(chk_anim)
            toggle_row.addWidget(chk_trail)
            toggle_row.addWidget(chk_labels)
            toggle_row.addWidget(chk_env)
            toggle_row.addWidget(btn_clear_trail)
            toggle_row.addStretch()
            viz_layout.addLayout(toggle_row)

            self.img_label = None  # não usado no modo 3D
        else:
            viz_title = QLabel("Visualização 2D (X-Z)")
            viz_title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 13px;")
            viz_layout.addWidget(viz_title)

            self.img_label = QLabel()
            self.img_label.setFixedSize(
                320 if self._compact_layout else 380,
                200 if self._compact_layout else 230,
            )
            self.img_label.setStyleSheet(f"background-color: {C_BG}; border: 1px solid {C_BORDER};")
            self.img_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self._update_robot_image(self.home_position)
            viz_layout.addWidget(self.img_label)
            self.widget_3d = None

        layout.addWidget(viz_container)

        # --- Pose Atual ---
        pose_group = QGroupBox("Pose Atual (mm / °)")
        pose_layout = QGridLayout(pose_group)
        pose_layout.setSpacing(4)
        self.pose_labels = {}
        pose_keys = [("X", "mm"), ("Y", "mm"), ("Z", "mm"),
                     ("Pitch", "°"), ("Roll", "°"), ("Yaw", "°")]
        for i, (k, u) in enumerate(pose_keys):
            lbl = QLabel(f"{k}:")
            lbl.setProperty("class", "label_title")
            lbl.setStyleSheet(f"color: {C_LABEL}; font-weight: bold; min-width: 50px;")
            val = QLabel("0.0")
            val.setStyleSheet(f"color: {C_TEXT}; min-width: 80px;")
            uni = QLabel(u)
            uni.setStyleSheet(f"color: #888888; font-size: 11px;")
            self.pose_labels[k] = val
            pose_layout.addWidget(lbl, i // 2, (i % 2) * 3)
            pose_layout.addWidget(val, i // 2, (i % 2) * 3 + 1)
            pose_layout.addWidget(uni, i // 2, (i % 2) * 3 + 2)
        layout.addWidget(pose_group)

        # --- Ângulos Atuais ---
        angles_group = QGroupBox("Ângulos Atuais")
        angles_layout = QGridLayout(angles_group)
        angles_layout.setSpacing(4)
        self.angle_labels = []
        for i, j in enumerate(self.dh_params):
            lbl = QLabel(f"q{i+1} - {j['name']}:")
            lbl.setStyleSheet(f"color: {C_LABEL}; font-weight: bold; min-width: 100px;")
            val = QLabel("0.0°")
            val.setStyleSheet(f"color: {C_TEXT}; min-width: 70px;")
            self.angle_labels.append(val)
            angles_layout.addWidget(lbl, i // 2, (i % 2) * 2)
            angles_layout.addWidget(val, i // 2, (i % 2) * 2 + 1)
        layout.addWidget(angles_group)

        # --- Garra ---
        gripper_container = QHBoxLayout()
        gripper_lbl = QLabel("Garra:")
        gripper_lbl.setStyleSheet(f"color: {C_LABEL}; font-weight: bold; min-width: 50px;")
        self.gripper_status = QLabel("FECHADA")
        self.gripper_status.setStyleSheet(f"color: {C_GRAY};")
        gripper_container.addWidget(gripper_lbl)
        gripper_container.addWidget(self.gripper_status)
        gripper_container.addStretch()
        layout.addLayout(gripper_container)

        layout.addStretch()
        return panel

    # =========================================================================
    # GERAÇÃO IMAGEM 2D (Fase 4.4)
    # =========================================================================
    def _generate_robot_image(self, joints_deg: list = None) -> QPixmap:
        if joints_deg is None:
            joints_deg = self.home_position

        W, H = 380, 230
        img = Image.new("RGB", (W, H), C_BG)
        draw = ImageDraw.Draw(img)

        positions = self.kinematics.get_joint_positions(joints_deg)
        xs = [p[0] for p in positions]
        zs = [p[2] for p in positions]
        x_min, x_max = min(xs), max(xs)
        z_min, z_max = min(zs), max(zs)
        x_range = max(x_max - x_min, 1.0)
        z_range = max(z_max - z_min, 1.0)
        margin = 30
        scale = min((W - 2 * margin) / x_range, (H - 2 * margin) / z_range)
        ox, oz = margin + (W - 2 * margin - x_range * scale) / 2, H - margin - (H - 2 * margin - z_range * scale) / 2

        def proj(p):
            return (ox + (p[0] - x_min) * scale, oz - (p[2] - z_min) * scale)

        pts = [proj(p) for p in positions]

        # Base
        bx0, bz0 = pts[0]
        draw.rectangle(
            [(bx0 - 12, bz0 - 5), (bx0 + 12, bz0 + 15)],
            fill="#444444", outline="#666666", width=2
        )

        # Elos
        for i in range(1, len(pts)):
            c = C_BLUE if i % 2 == 1 else C_GREEN
            draw.line([pts[i-1], pts[i]], fill=c, width=3)

        # Juntas
        for i, pt in enumerate(pts):
            r = 6 if i == 0 or i == len(pts) - 1 else 4
            fc = C_RED if i == len(pts) - 1 else C_TEXT
            draw.ellipse([(pt[0] - r, pt[1] - r), (pt[0] + r, pt[1] + r)], fill=fc, outline=C_BG, width=2)

        draw.text((8, 8), "Vista Lateral (X-Z)", fill=C_TITLE)

        buf = io.BytesIO()
        img.save(buf, format="PNG")
        buf.seek(0)
        pix = QPixmap()
        pix.loadFromData(buf.getvalue())
        return pix

    def _update_robot_image(self, joints_deg: list = None, gripper: float = 0.0):
        if self._use_3d and self.widget_3d is not None:
            if joints_deg is None:
                joints_deg = self.home_position
            self.widget_3d.update_pose(joints_deg, gripper)
        elif self.img_label is not None:
            pix = self._generate_robot_image(joints_deg)
            self.img_label.setPixmap(pix)

    # =========================================================================
    # TABS (Fase 4d)
    # =========================================================================
    def _scrollable_tab(self, page: QWidget) -> QWidget:
        if not self._compact_layout:
            return page
        scroll = QScrollArea()
        scroll.setWidget(page)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        return scroll

    def _build_tabs(self) -> QTabWidget:
        tabs = QTabWidget()
        tabs.setStyleSheet(f"""
            QTabWidget::pane {{
                border: 1px solid {C_BORDER};
                background-color: {C_PANEL};
            }}
            QTabBar::tab {{
                background-color: {C_PANEL};
                color: #888888;
                border: 1px solid {C_BORDER};
                padding: 8px 16px;
                font-size: 12px;
                font-weight: bold;
            }}
            QTabBar::tab:selected {{
                background-color: {C_BG};
                color: {C_TEXT};
                border-bottom: 2px solid {C_BLUE};
            }}
            QTabBar::tab:hover {{
                color: {C_TEXT};
            }}
            QLineEdit {{
                background-color: {C_BG};
                color: {C_TEXT};
                border: 1px solid {C_BORDER};
                border-radius: 4px;
                padding: 4px 8px;
                min-width: 60px;
            }}
        """)
        tabs.addTab(self._scrollable_tab(self._build_tab_joints()), "JUNTAS")
        tabs.addTab(self._scrollable_tab(self._build_tab_jog()), "JOG RELATIVO")
        tabs.addTab(self._scrollable_tab(self._build_tab_jogseq()), "SEQ. JOG")
        tabs.addTab(self._scrollable_tab(self._build_tab_fk()), "DIRETA (FK)")
        tabs.addTab(self._scrollable_tab(self._build_tab_ik()), "INVERSA (IK)")
        tabs.addTab(self._scrollable_tab(self._build_tab_sequence()), "SEQUENCIAMENTO")
        return tabs

    def _build_tab_joints(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("Controle Individual das Juntas")
        title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 14px;")
        layout.addWidget(title)

        self.joint_inputs = []
        self.invert_checks = []
        invert_defaults = self.config.get("invert_dir", [False] * self.num_joints)
        for i, j in enumerate(self.dh_params):
            row = QHBoxLayout()
            name = QLabel(f"Eixo {i+1} - {j['name']}:")
            name.setStyleSheet(f"color: {C_TEXT}; font-size: 13px; min-width: 140px;")
            range_lbl = QLabel(f"[{j['min']}° a {j['max']}°]")
            range_lbl.setStyleSheet(f"color: #888888; font-size: 11px; min-width: 100px;")
            inp = QLineEdit(str(j['home']))
            inp.setAlignment(Qt.AlignmentFlag.AlignRight)
            inp.setStyleSheet(f"background-color: {C_BG}; color: {C_TEXT}; border: 1px solid {C_BORDER}; border-radius: 4px; padding: 4px;")
            inp.setFixedWidth(90)
            inp.setValidator(QDoubleValidator(-9999.0, 9999.0, 2))
            self.joint_inputs.append(inp)
            chk_inv = QCheckBox("Inv.")
            chk_inv.setChecked(invert_defaults[i] if i < len(invert_defaults) else False)
            chk_inv.setStyleSheet(f"color: {C_YELLOW}; font-size: 11px;")
            chk_inv.setToolTip(f"Inverte o sentido de q{i+1} — marque se o motor gira ao contrário")
            self.invert_checks.append(chk_inv)
            row.addWidget(name)
            row.addWidget(range_lbl)
            row.addWidget(inp)
            row.addWidget(QLabel("°"))
            row.addWidget(chk_inv)
            row.addStretch()
            layout.addLayout(row)

        # Divider
        div = QFrame()
        div.setStyleSheet(f"background-color: {C_BORDER}; max-height: 1px;")
        layout.addWidget(div)

        # Garra
        gripper_title = QLabel("Controle da Garra")
        gripper_title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 13px;")
        layout.addWidget(gripper_title)

        gripper_row = QHBoxLayout()
        gripper_row.addWidget(QLabel("Posição:"))
        self.gripper_input = QLineEdit("0")
        self.gripper_input.setAlignment(Qt.AlignmentFlag.AlignRight)
        self.gripper_input.setFixedWidth(90)
        self.gripper_input.setValidator(QDoubleValidator(0.0, 100.0, 1))
        gripper_row.addWidget(self.gripper_input)
        gripper_row.addWidget(QLabel("%"))
        gripper_row.addStretch()
        layout.addLayout(gripper_row)

        gripper_btns = QHBoxLayout()
        btn_open = _make_btn("ABRIR GARRA", C_GREEN)
        btn_open.clicked.connect(lambda: self.gripper_input.setText("100"))
        btn_close = _make_btn("FECHAR GARRA", C_GRAY)
        btn_close.clicked.connect(lambda: self.gripper_input.setText("0"))
        gripper_btns.addWidget(btn_open)
        gripper_btns.addWidget(btn_close)
        gripper_btns.addStretch()
        layout.addLayout(gripper_btns)

        # Divider
        div2 = QFrame()
        div2.setStyleSheet(f"background-color: {C_BORDER}; max-height: 1px;")
        layout.addWidget(div2)

        # Action buttons
        action_row = QHBoxLayout()
        btn_send = _make_btn("ENVIAR ÂNGULOS", C_BLUE)
        btn_send.clicked.connect(self._on_joints_send)
        btn_home = _make_btn("POSIÇÃO HOME", C_GRAY)
        btn_home.clicked.connect(self._on_home_click)
        btn_ref_home = _make_btn("CONFIRMAR HOME MANUAL", C_YELLOW, fg="black")
        btn_ref_home.clicked.connect(self._on_confirm_manual_home)
        btn_go_home = _make_btn("IR PARA HOME", C_GREEN)
        btn_go_home.clicked.connect(self._on_go_home)
        action_row.addWidget(btn_send)
        action_row.addWidget(btn_home)
        action_row.addWidget(btn_ref_home)
        action_row.addWidget(btn_go_home)
        action_row.addStretch()
        layout.addLayout(action_row)

        layout.addStretch()
        return tab

    def _build_tab_jog(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("Jog Relativo (incremental)")
        title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 14px;")
        layout.addWidget(title)

        hint = QLabel(
            "Digite o incremento em graus e clique GIRAR. O movimento é relativo "
            "à posição atual: positivo gira em um sentido, negativo no sentido oposto. "
            "As demais juntas permanecem paradas.")
        hint.setStyleSheet("color: #888888; font-size: 11px;")
        hint.setWordWrap(True)
        layout.addWidget(hint)

        self.jog_inputs = []
        self.jog_current_labels = []
        for i, j in enumerate(self.dh_params):
            row = QHBoxLayout()
            name = QLabel(f"Eixo {i+1} - {j['name']}:")
            name.setStyleSheet(f"color: {C_TEXT}; font-size: 13px; min-width: 140px;")

            cur_cap = QLabel("atual:")
            cur_cap.setStyleSheet("color: #888888; font-size: 11px;")
            cur = QLabel(f"{self._current_angles[i]:.1f}°")
            cur.setStyleSheet(f"color: {C_LABEL}; font-size: 12px; min-width: 60px;")
            cur.setAlignment(Qt.AlignmentFlag.AlignRight)
            self.jog_current_labels.append(cur)

            inp = QLineEdit("10")
            inp.setAlignment(Qt.AlignmentFlag.AlignRight)
            inp.setStyleSheet(f"background-color: {C_BG}; color: {C_TEXT}; border: 1px solid {C_BORDER}; border-radius: 4px; padding: 4px;")
            inp.setFixedWidth(80)
            inp.setValidator(QDoubleValidator(-9999.0, 9999.0, 2))
            self.jog_inputs.append(inp)

            btn = _make_btn("GIRAR", C_BLUE)
            btn.clicked.connect(lambda _checked=False, idx=i: self._on_jog(idx))

            row.addWidget(name)
            row.addWidget(cur_cap)
            row.addWidget(cur)
            row.addWidget(QLabel("Δ"))
            row.addWidget(inp)
            row.addWidget(QLabel("°"))
            row.addWidget(btn)
            row.addStretch()
            layout.addLayout(row)

        # Divider
        div = QFrame()
        div.setStyleSheet(f"background-color: {C_BORDER}; max-height: 1px;")
        layout.addWidget(div)

        grip_title = QLabel("Garra")
        grip_title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 13px;")
        layout.addWidget(grip_title)

        grip_row = QHBoxLayout()
        btn_open = _make_btn("ABRIR GARRA", C_GREEN)
        btn_open.clicked.connect(lambda: self._on_jog_gripper(100))
        btn_close = _make_btn("FECHAR GARRA", C_GRAY)
        btn_close.clicked.connect(lambda: self._on_jog_gripper(0))
        grip_row.addWidget(btn_open)
        grip_row.addWidget(btn_close)
        grip_row.addStretch()
        layout.addLayout(grip_row)

        layout.addStretch()
        return tab

    def _build_tab_jogseq(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("Sequenciamento Relativo (Jog)")
        title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 14px;")
        layout.addWidget(title)

        subtitle = QLabel(
            "Cada passo gira UMA junta por um incremento (Δ°) e espera o tempo (Delay). "
            "Para a garra, use Junta = G e Δ = percentual (0 = fechar, 100 = abrir). "
            "Os incrementos das juntas acumulam a partir da posição atual no início da execução.")
        subtitle.setStyleSheet("color: #888888; font-size: 11px;")
        subtitle.setWordWrap(True)
        layout.addWidget(subtitle)

        self.jogseq_table = QTableWidget(0, 4)
        self.jogseq_table.setHorizontalHeaderLabels(["#", "Junta (1-6 / G)", "Δ (° ou %)", "Delay (ms)"])
        self.jogseq_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.jogseq_table.setStyleSheet(f"""
            QTableWidget {{
                background-color: {C_BG};
                color: {C_TEXT};
                border: 1px solid {C_BORDER};
                gridline-color: {C_BORDER};
            }}
            QHeaderView::section {{
                background-color: {C_PANEL};
                color: {C_TITLE};
                padding: 4px;
                border: 1px solid {C_BORDER};
            }}
        """)
        self.jogseq_table.setMaximumHeight(250)
        layout.addWidget(self.jogseq_table)

        prog_row = QHBoxLayout()
        self.jogseq_progress = QProgressBar()
        self.jogseq_progress.setStyleSheet(f"""
            QProgressBar {{
                border: 1px solid {C_BORDER};
                background-color: {C_BG};
                color: {C_TEXT};
                text-align: center;
            }}
            QProgressBar::chunk {{ background-color: {C_BLUE}; }}
        """)
        self.jogseq_progress.setMaximum(100)
        self.jogseq_status = QLabel("Pronto")
        self.jogseq_status.setStyleSheet(f"color: {C_TEXT}; font-size: 11px;")
        prog_row.addWidget(self.jogseq_progress, stretch=1)
        prog_row.addWidget(self.jogseq_status)
        layout.addLayout(prog_row)

        btn_row1 = QHBoxLayout()
        btn_add = _make_btn("ADD JUNTA", C_BLUE)
        btn_add.clicked.connect(self._on_jogseq_add)
        btn_add_grip = _make_btn("ADD GARRA", C_GREEN)
        btn_add_grip.clicked.connect(self._on_jogseq_add_gripper)
        btn_remove = _make_btn("REMOVER PASSO", C_RED)
        btn_remove.clicked.connect(self._on_jogseq_remove)
        btn_up = _make_btn("↑ CIMA", C_GRAY)
        btn_up.clicked.connect(self._on_jogseq_move_up)
        btn_down = _make_btn("↓ BAIXO", C_GRAY)
        btn_down.clicked.connect(self._on_jogseq_move_down)
        btn_row1.addWidget(btn_add)
        btn_row1.addWidget(btn_add_grip)
        btn_row1.addWidget(btn_remove)
        btn_row1.addWidget(btn_up)
        btn_row1.addWidget(btn_down)
        btn_row1.addStretch()
        layout.addLayout(btn_row1)

        btn_row2 = QHBoxLayout()
        btn_exec = _make_btn("▶ EXECUTAR", C_GREEN)
        btn_exec.clicked.connect(self._on_jogseq_execute)
        btn_stop = _make_btn("■ PARAR", C_RED)
        btn_stop.clicked.connect(self._on_jogseq_stop)
        btn_save = _make_btn("💾 SALVAR", C_GRAY)
        btn_save.clicked.connect(self._on_jogseq_save)
        btn_load = _make_btn("📂 CARREGAR", C_GRAY)
        btn_load.clicked.connect(self._on_jogseq_load)
        btn_clear = _make_btn("🗑 LIMPAR", C_GRAY)
        btn_clear.clicked.connect(self._on_jogseq_clear)
        btn_row2.addWidget(btn_exec)
        btn_row2.addWidget(btn_stop)
        btn_row2.addWidget(btn_save)
        btn_row2.addWidget(btn_load)
        btn_row2.addWidget(btn_clear)
        btn_row2.addStretch()
        layout.addLayout(btn_row2)

        return tab

    def _build_tab_fk(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("Cinemática Direta (FK)")
        title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 14px;")
        layout.addWidget(title)

        subtitle = QLabel("Insira os 6 ângulos das juntas para calcular a pose do efetuador.")
        subtitle.setStyleSheet("color: #888888; font-size: 11px;")
        layout.addWidget(subtitle)

        self.fk_inputs = []
        for i, j in enumerate(self.dh_params):
            row = QHBoxLayout()
            name = QLabel(f"q{i+1} - {j['name']}:")
            name.setStyleSheet(f"color: {C_TEXT}; font-size: 13px; min-width: 140px;")
            range_lbl = QLabel(f"[{j['min']}° a {j['max']}°]")
            range_lbl.setStyleSheet(f"color: #888888; font-size: 11px; min-width: 100px;")
            inp = QLineEdit(str(j['home']))
            inp.setAlignment(Qt.AlignmentFlag.AlignRight)
            inp.setFixedWidth(90)
            inp.setValidator(QDoubleValidator(-9999.0, 9999.0, 2))
            self.fk_inputs.append(inp)
            row.addWidget(name)
            row.addWidget(range_lbl)
            row.addWidget(inp)
            row.addWidget(QLabel("°"))
            row.addStretch()
            layout.addLayout(row)

        btns = QHBoxLayout()
        btn_calc = _make_btn("CALCULAR POSE", C_BLUE)
        btn_calc.clicked.connect(self._on_fk_calc)
        btn_send = _make_btn("ENVIAR PARA ROBÔ", C_GREEN)
        btn_send.clicked.connect(self._on_fk_send)
        btns.addWidget(btn_calc)
        btns.addWidget(btn_send)
        btns.addStretch()
        layout.addLayout(btns)

        div = QFrame()
        div.setStyleSheet(f"background-color: {C_BORDER}; max-height: 1px;")
        layout.addWidget(div)

        res_title = QLabel("Resultado — Pose do Efetuador")
        res_title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 13px;")
        layout.addWidget(res_title)

        self.fk_results = {}
        res_grid = QGridLayout()
        res_grid.setSpacing(4)
        for i, (k, u) in enumerate([("X", "mm"), ("Y", "mm"), ("Z", "mm"),
                                    ("Pitch", "°"), ("Roll", "°"), ("Yaw", "°")]):
            lbl = QLabel(f"{k}:")
            lbl.setStyleSheet(f"color: {C_LABEL}; font-weight: bold; min-width: 50px;")
            val = QLabel("---")
            val.setStyleSheet(f"color: {C_TEXT}; min-width: 80px;")
            uni = QLabel(u)
            uni.setStyleSheet("color: #888888; font-size: 11px;")
            self.fk_results[k] = val
            res_grid.addWidget(lbl, i // 2, (i % 2) * 3)
            res_grid.addWidget(val, i // 2, (i % 2) * 3 + 1)
            res_grid.addWidget(uni, i // 2, (i % 2) * 3 + 2)
        layout.addLayout(res_grid)
        layout.addStretch()
        return tab

    def _build_tab_ik(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("Cinemática Inversa (IK)")
        title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 14px;")
        layout.addWidget(title)

        subtitle = QLabel(
            "IK numérica posicional (XYZ). Escolha abaixo se Q2 participa do "
            "cálculo; Q6 permanece fixa enquanto estiver fora de uso.")
        subtitle.setStyleSheet("color: #888888; font-size: 11px;")
        layout.addWidget(subtitle)

        self.ik_use_q2_checkbox = QCheckBox("Permitir Q2 no cálculo da IK")
        self.ik_use_q2_checkbox.setChecked(False)
        self.ik_use_q2_checkbox.setToolTip(
            "Desmarcada: Q2 permanece no ângulo atual. "
            "Marcada: a IK pode alterar Q2 na simulação.")
        self.ik_use_q2_checkbox.toggled.connect(self._on_ik_q2_mode_changed)
        layout.addWidget(self.ik_use_q2_checkbox)

        self.ik_q2_status = QLabel("")
        self.ik_q2_status.setWordWrap(True)
        layout.addWidget(self.ik_q2_status)
        self._update_ik_q2_status()

        self.ik_inputs = {}
        ik_defaults = self.config.get("ik_defaults", {})
        ik_limits = self.config.get("cartesian_limits", {})
        ik_fields = [
            ("X", "mm", ik_defaults.get("x", 120.0), ik_limits.get("x", (-500, 800))),
            ("Y", "mm", ik_defaults.get("y", 50.0), ik_limits.get("y", (-500, 500))),
            ("Z", "mm", ik_defaults.get("z", 300.0), ik_limits.get("z", (0, 800))),
        ]
        for i, (k, u, default, (lo, hi)) in enumerate(ik_fields):
            row = QHBoxLayout()
            name = QLabel(f"{k}:")
            name.setStyleSheet(f"color: {C_TEXT}; font-size: 13px; min-width: 80px;")
            range_lbl = QLabel(f"[{lo} a {hi}]")
            range_lbl.setStyleSheet(f"color: #888888; font-size: 11px; min-width: 120px;")
            inp = QLineEdit(str(default))
            inp.setAlignment(Qt.AlignmentFlag.AlignRight)
            inp.setFixedWidth(90)
            inp.setValidator(QDoubleValidator(-9999.0, 9999.0, 2))
            self.ik_inputs[k] = inp
            row.addWidget(name)
            row.addWidget(range_lbl)
            row.addWidget(inp)
            row.addWidget(QLabel(u))
            row.addStretch()
            layout.addLayout(row)

        quick_row = QHBoxLayout()
        btn_current = _make_btn("USAR TCP ATUAL", C_GRAY)
        btn_current.clicked.connect(self._on_ik_use_current)
        btn_home = _make_btn("ALVO HOME", C_GRAY)
        btn_home.clicked.connect(self._on_ik_use_home)
        quick_row.addWidget(btn_current)
        quick_row.addWidget(btn_home)
        quick_row.addStretch()
        layout.addLayout(quick_row)

        jog_group = QGroupBox("Ajuste cartesiano do alvo")
        jog_layout = QGridLayout(jog_group)
        jog_layout.setSpacing(5)
        jog_layout.addWidget(QLabel("Passo:"), 0, 0)
        self.ik_step_combo = QComboBox()
        self.ik_step_combo.addItems(["1", "5", "10", "25", "50"])
        self.ik_step_combo.setCurrentText("10")
        self.ik_step_combo.setFixedWidth(70)
        jog_layout.addWidget(self.ik_step_combo, 0, 1)
        jog_layout.addWidget(QLabel("mm"), 0, 2)

        for row_index, axis in enumerate(("X", "Y", "Z"), start=1):
            axis_label = QLabel(axis)
            axis_label.setStyleSheet(f"color: {C_LABEL}; font-weight: bold;")
            minus = _make_btn(f"{axis} −", C_GRAY)
            plus = _make_btn(f"{axis} +", C_BLUE)
            minus.clicked.connect(
                lambda _checked=False, selected_axis=axis:
                    self._on_ik_cartesian_step(selected_axis, -1.0))
            plus.clicked.connect(
                lambda _checked=False, selected_axis=axis:
                    self._on_ik_cartesian_step(selected_axis, 1.0))
            jog_layout.addWidget(axis_label, row_index, 0)
            jog_layout.addWidget(minus, row_index, 1)
            jog_layout.addWidget(plus, row_index, 2)
        layout.addWidget(jog_group)

        btns = QHBoxLayout()
        btn_calc = _make_btn("CALCULAR ÂNGULOS", C_BLUE)
        btn_calc.clicked.connect(self._on_ik_calc)
        self.btn_ik_send = _make_btn("ENVIAR PARA ROBÔ", C_GREEN)
        self.btn_ik_send.setEnabled(False)
        self.btn_ik_send.clicked.connect(self._on_ik_send)
        btns.addWidget(btn_calc)
        btns.addWidget(self.btn_ik_send)
        btns.addStretch()
        layout.addLayout(btns)

        self.ik_status_label = QLabel(
            "Escolha um alvo ou mova o TCP com os botões X/Y/Z.")
        self.ik_status_label.setWordWrap(True)
        self.ik_status_label.setStyleSheet("color: #aaaaaa; font-size: 11px;")
        layout.addWidget(self.ik_status_label)

        self.btn_ik_use_suggestion = _make_btn("USAR ALVO ALCANÇÁVEL SUGERIDO", C_YELLOW)
        self.btn_ik_use_suggestion.setEnabled(False)
        self.btn_ik_use_suggestion.clicked.connect(self._on_ik_use_suggestion)
        layout.addWidget(self.btn_ik_use_suggestion)

        div = QFrame()
        div.setStyleSheet(f"background-color: {C_BORDER}; max-height: 1px;")
        layout.addWidget(div)

        res_title = QLabel("Resultado — Ângulos das Juntas")
        res_title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 13px;")
        layout.addWidget(res_title)

        self.ik_results = []
        res_grid = QGridLayout()
        res_grid.setSpacing(4)
        for i, j in enumerate(self.dh_params):
            lbl = QLabel(f"q{i+1} - {j['name']}:")
            lbl.setStyleSheet(f"color: {C_LABEL}; font-weight: bold; min-width: 110px;")
            val = QLabel("---")
            val.setStyleSheet(f"color: {C_TEXT}; min-width: 70px;")
            self.ik_results.append(val)
            res_grid.addWidget(lbl, i // 2, (i % 2) * 2)
            res_grid.addWidget(val, i // 2, (i % 2) * 2 + 1)
        layout.addLayout(res_grid)
        layout.addStretch()
        return tab

    def _build_tab_sequence(self) -> QWidget:
        tab = QWidget()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(8)

        title = QLabel("Sequenciamento / Trajetórias")
        title.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 14px;")
        layout.addWidget(title)

        subtitle = QLabel("Adicione pontos e execute sequências de movimento.")
        subtitle.setStyleSheet("color: #888888; font-size: 11px;")
        layout.addWidget(subtitle)

        # Tabela
        self.seq_table = QTableWidget(0, 9)
        self.seq_table.setHorizontalHeaderLabels(
            ["#", "q1", "q2", "q3", "q4", "q5", "q6", "Garra", "Delay(ms)"]
        )
        self.seq_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.seq_table.setStyleSheet(f"""
            QTableWidget {{
                background-color: {C_BG};
                color: {C_TEXT};
                border: 1px solid {C_BORDER};
                gridline-color: {C_BORDER};
            }}
            QHeaderView::section {{
                background-color: {C_PANEL};
                color: {C_TITLE};
                padding: 4px;
                border: 1px solid {C_BORDER};
            }}
        """)
        self.seq_table.setMaximumHeight(250)
        layout.addWidget(self.seq_table)

        # Progress bar e status
        prog_row = QHBoxLayout()
        self.seq_progress = QProgressBar()
        self.seq_progress.setStyleSheet(f"""
            QProgressBar {{
                border: 1px solid {C_BORDER};
                background-color: {C_BG};
                color: {C_TEXT};
                text-align: center;
            }}
            QProgressBar::chunk {{
                background-color: {C_BLUE};
            }}
        """)
        self.seq_progress.setMaximum(100)
        self.seq_status = QLabel("Pronto")
        self.seq_status.setStyleSheet(f"color: {C_TEXT}; font-size: 11px;")
        prog_row.addWidget(self.seq_progress, stretch=1)
        prog_row.addWidget(self.seq_status)
        layout.addLayout(prog_row)

        # Botões
        btn_row1 = QHBoxLayout()
        btn_add = _make_btn("ADICIONAR PONTO", C_BLUE)
        btn_add.clicked.connect(self._on_seq_add)
        btn_remove = _make_btn("REMOVER PONTO", C_RED)
        btn_remove.clicked.connect(self._on_seq_remove)
        btn_up = _make_btn("↑ MOVER CIMA", C_GRAY)
        btn_up.clicked.connect(self._on_seq_move_up)
        btn_down = _make_btn("↓ MOVER BAIXO", C_GRAY)
        btn_down.clicked.connect(self._on_seq_move_down)
        btn_row1.addWidget(btn_add)
        btn_row1.addWidget(btn_remove)
        btn_row1.addWidget(btn_up)
        btn_row1.addWidget(btn_down)
        btn_row1.addStretch()
        layout.addLayout(btn_row1)

        btn_row2 = QHBoxLayout()
        btn_exec = _make_btn("▶ EXECUTAR", C_GREEN)
        btn_exec.clicked.connect(self._on_seq_execute)
        btn_stop_seq = _make_btn("■ PARAR", C_RED)
        btn_stop_seq.clicked.connect(self._on_seq_stop)
        btn_save = _make_btn("💾 SALVAR", C_GRAY)
        btn_save.clicked.connect(self._on_seq_save)
        btn_load = _make_btn("📂 CARREGAR", C_GRAY)
        btn_load.clicked.connect(self._on_seq_load)
        btn_clear = _make_btn("🗑 LIMPAR", C_GRAY)
        btn_clear.clicked.connect(self._on_seq_clear)
        btn_row2.addWidget(btn_exec)
        btn_row2.addWidget(btn_stop_seq)
        btn_row2.addWidget(btn_save)
        btn_row2.addWidget(btn_load)
        btn_row2.addWidget(btn_clear)
        btn_row2.addStretch()
        layout.addLayout(btn_row2)

        layout.addStretch()
        return tab

    # =========================================================================
    # LOG PANEL (Fase 4h)
    # =========================================================================
    def _build_log_panel(self) -> QFrame:
        panel = QFrame()
        panel.setFixedHeight(120 if self._compact_layout else 180)
        panel.setStyleSheet(f"""
            QFrame {{
                background-color: {C_BG};
                border-top: 1px solid {C_BORDER};
            }}
        """)
        layout = QHBoxLayout(panel)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(4)

        # Header
        header = QVBoxLayout()
        header_lbl = QLabel("Terminal Serial / Logs")
        header_lbl.setStyleSheet(f"color: {C_TITLE}; font-weight: bold; font-size: 12px;")
        header.addWidget(header_lbl)
        header.addStretch()

        btn_clear = _make_btn("🗑", C_GRAY)
        btn_clear.setFixedSize(30, 28)
        btn_clear.clicked.connect(self._on_log_clear)
        header.addWidget(btn_clear)
        layout.addLayout(header)

        # Log text
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setStyleSheet(f"""
            QTextEdit {{
                background-color: #000000;
                color: {C_TEXT};
                border: 1px solid {C_BORDER};
                font-family: Consolas, monospace;
                font-size: 11px;
            }}
        """)
        self.log_text.document().setMaximumBlockCount(200)
        layout.addWidget(self.log_text, stretch=1)
        return panel

    def add_log(self, tipo: str, msg: str):
        """Adiciona entrada colorida ao log. Tipos: SYS, TX, RX, ERR."""
        cores = {"SYS": "#00ff00", "TX": "#00ffff", "RX": "#ffaa00", "ERR": "#ff4444"}
        cor = cores.get(tipo, C_TEXT)
        self.log_text.append(f'<span style="color:{cor}">[{tipo}] {msg}</span>')
        # Detecta resposta do ESP32 (qualquer RX/OK/ERR não-SYS não-TX)
        if tipo == "RX" or (tipo == "ERR" and not msg.startswith("[TESTE]")):
            self._esp_responded = True
        # trunca para 150 blocos se exceder 200
        if self.log_text.document().blockCount() > 150:
            cursor = self.log_text.textCursor()
            cursor.movePosition(cursor.MoveOperation.Start)
            cursor.select(cursor.SelectionType.BlockUnderCursor)
            cursor.removeSelectedText()

    def _on_log_clear(self):
        self.log_text.clear()

    # =========================================================================
    # CALLBACKS
    # =========================================================================
    def _apply_invert(self, angles: list) -> list:
        """Aplica (ou reverte) flags de inversão de direção em uma lista de ângulos."""
        if not self.invert_checks:
            return list(angles)
        return [-a if self.invert_checks[i].isChecked() else a
                for i, a in enumerate(angles)]

    def _on_home_click(self):
        """Seta todos os campos de junta para home."""
        for i, j in enumerate(self.dh_params):
            self.joint_inputs[i].setText(str(j['home']))
        self.gripper_input.setText("0")
        self._update_robot_image(self.home_position, 0.0)

    def _on_confirm_manual_home(self):
        answer = QMessageBox.question(
            self,
            "Confirmar home manual",
            "O robô está fisicamente alinhado às marcas de HOME?\n\n"
            "Esta ação não movimenta os motores.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.serial_worker.send_ref_home()
            self.statusBar().showMessage("Confirmação de home enviada", 3000)

    def _on_go_home(self):
        self.serial_worker.send_home()
        self.statusBar().showMessage("GO_HOME enviado", 3000)

    def _on_fk_calc(self):
        """Calcula FK a partir dos campos da aba FK."""
        try:
            angles = [float(inp.text()) for inp in self.fk_inputs]
            pos, rot, T = self.kinematics.forward_kinematics(angles)
            yaw, pitch, roll = self.kinematics.rotation_to_euler_zyx(rot)
            vals = {"X": pos[0], "Y": pos[1], "Z": pos[2],
                    "Pitch": pitch, "Roll": roll, "Yaw": yaw}
            for k, v in vals.items():
                self.fk_results[k].setText(f"{v:.2f}")
                self.fk_results[k].setStyleSheet(f"color: {C_TEXT};")
            self.statusBar().showMessage(f"FK calculado: X={pos[0]:.1f} Y={pos[1]:.1f} Z={pos[2]:.1f}", 3000)
            self._update_robot_image(angles)
        except Exception as e:
            for k in self.fk_results:
                self.fk_results[k].setText("---")
                self.fk_results[k].setStyleSheet(f"color: {C_RED};")
            self.statusBar().showMessage(f"Erro FK: {e}", 3000)

    def _on_fk_send(self):
        """Envia ângulos da aba FK para o robô."""
        try:
            angles = [float(inp.text()) for inp in self.fk_inputs]
            self.serial_worker.send_angles(self._apply_invert(angles))
            self._update_robot_image(angles)
            self.statusBar().showMessage("Ângulos FK enviados", 2000)
        except Exception as e:
            self.statusBar().showMessage(f"Erro ao enviar FK: {e}", 3000)

    def _ik_target_from_inputs(self):
        return [
            float(self.ik_inputs["X"].text()),
            float(self.ik_inputs["Y"].text()),
            float(self.ik_inputs["Z"].text()),
        ]

    def _set_ik_target_inputs(self, position):
        for axis, value in zip(("X", "Y", "Z"), position):
            self.ik_inputs[axis].setText(f"{float(value):.2f}")

    def _ik_locked_joints(self):
        locked = [5]
        if not self.ik_use_q2_checkbox.isChecked():
            locked.append(1)
        return locked

    def _update_ik_q2_status(self):
        if not hasattr(self, "ik_use_q2_checkbox"):
            return
        if not self.ik_use_q2_checkbox.isChecked():
            self.ik_q2_status.setText(
                f"Q2 fixa no cálculo: {self._current_angles[1]:.2f}°")
            self.ik_q2_status.setStyleSheet("color: #aaaaaa; font-size: 11px;")
        elif self._q2_locked:
            self.ik_q2_status.setText(
                "Q2 participa somente da simulação: o movimento físico está bloqueado.")
            self.ik_q2_status.setStyleSheet(
                f"color: {C_YELLOW}; font-weight: bold; font-size: 11px;")
        else:
            self.ik_q2_status.setText("Q2 liberada no cálculo e no movimento físico.")
            self.ik_q2_status.setStyleSheet(
                f"color: {C_GREEN}; font-weight: bold; font-size: 11px;")

    def _on_ik_q2_mode_changed(self, _enabled: bool):
        self._ik_solution_sendable = False
        self.btn_ik_send.setEnabled(False)
        self._update_ik_q2_status()
        self._on_ik_calc()

    def _on_ik_use_current(self):
        position, _, _ = self.kinematics.forward_kinematics(self._current_angles)
        self._set_ik_target_inputs(position)
        self._on_ik_calc()

    def _on_ik_use_home(self):
        position, _, _ = self.kinematics.forward_kinematics(self.home_position)
        self._set_ik_target_inputs(position)
        self._on_ik_calc()

    def _on_ik_cartesian_step(self, axis: str, direction: float):
        try:
            target = self._ik_target_from_inputs()
            target[("X", "Y", "Z").index(axis)] += (
                direction * float(self.ik_step_combo.currentText()))
            self._set_ik_target_inputs(target)
            self._on_ik_calc()
        except Exception as error:
            self.statusBar().showMessage(f"Erro no ajuste cartesiano: {error}", 3000)

    def _on_ik_use_suggestion(self):
        if self._ik_suggested_target is None:
            return
        self._set_ik_target_inputs(self._ik_suggested_target)
        self._on_ik_calc()

    def _show_ik_target_marker(self, target, exact: bool, reached=None):
        if self._use_3d and self.widget_3d is not None:
            self.widget_3d.set_ik_target(target, exact, reached)

    def _set_ik_result_values(self, joints, color):
        for index, value in enumerate(joints):
            self.ik_results[index].setText(f"{value:.2f}°")
            self.ik_results[index].setStyleSheet(f"color: {color};")

    def _clear_ik_result_values(self):
        for result in self.ik_results:
            result.setText("---")
            result.setStyleSheet(f"color: {C_RED};")

    def _on_ik_calc(self):
        """Calcula IK a partir dos campos da aba IK."""
        try:
            target = self._ik_target_from_inputs()
            joints, reached, exact = self.kinematics.inverse_kinematics_guided(
                *target,
                seed=self._current_angles,
                locked_joints=self._ik_locked_joints(),
            )
            if joints is not None and exact:
                q2_requires_motion = abs(joints[1] - self._current_angles[1]) > 0.01
                q2_simulation_only = (
                    self.ik_use_q2_checkbox.isChecked() and
                    self._q2_locked and
                    q2_requires_motion
                )
                self._set_ik_result_values(
                    joints, C_YELLOW if q2_simulation_only else C_TEXT)
                residual = math.sqrt(
                    (reached[0] - target[0]) ** 2 +
                    (reached[1] - target[1]) ** 2 +
                    (reached[2] - target[2]) ** 2)
                self._ik_last_solution = list(joints)
                self._ik_suggested_target = None
                self._ik_solution_sendable = not q2_simulation_only
                self.btn_ik_send.setEnabled(self._ik_solution_sendable)
                self.btn_ik_use_suggestion.setEnabled(False)
                if q2_simulation_only:
                    self.ik_status_label.setText(
                        "SOLUÇÃO VÁLIDA PARA SIMULAÇÃO — desbloqueie fisicamente "
                        "a Q2 ou desmarque sua participação antes de enviar.")
                    self.ik_status_label.setStyleSheet(
                        f"color: {C_YELLOW}; font-weight: bold; font-size: 11px;")
                else:
                    self.ik_status_label.setText(
                        f"ALVO ALCANÇÁVEL — erro estimado {residual:.2f} mm")
                    self.ik_status_label.setStyleSheet(
                        f"color: {C_GREEN}; font-weight: bold; font-size: 11px;")
                self.statusBar().showMessage(
                    f"IK XYZ OK — erro {residual:.2f} mm; orientação não controlada",
                    5000)
                self._update_robot_image(joints)
                self._show_ik_target_marker(target, True, reached)
                return True
            elif joints is not None:
                self._set_ik_result_values(joints, C_YELLOW)
                self._ik_last_solution = list(joints)
                self._ik_suggested_target = list(reached)
                self._ik_solution_sendable = False
                self.btn_ik_send.setEnabled(False)
                self.btn_ik_use_suggestion.setEnabled(True)
                self.ik_status_label.setText(
                    "FORA DO ALCANCE — sugestão: "
                    f"X={reached[0]:.1f}, Y={reached[1]:.1f}, Z={reached[2]:.1f} mm")
                self.ik_status_label.setStyleSheet(
                    f"color: {C_YELLOW}; font-weight: bold; font-size: 11px;")
                self.statusBar().showMessage(
                    "Alvo fora do alcance; use a sugestão antes de enviar", 5000)
                self._update_robot_image(joints)
                self._show_ik_target_marker(target, False, reached)
                return False
            else:
                self._clear_ik_result_values()
                self._ik_last_solution = None
                self._ik_suggested_target = None
                self._ik_solution_sendable = False
                self.btn_ik_send.setEnabled(False)
                self.btn_ik_use_suggestion.setEnabled(False)
                self.ik_status_label.setText("Não foi possível encontrar uma solução.")
                self.ik_status_label.setStyleSheet(
                    f"color: {C_RED}; font-weight: bold; font-size: 11px;")
                self._show_ik_target_marker(target, False)
                self.statusBar().showMessage("IK: Posição fora de alcance", 3000)
                return False
        except Exception as e:
            self._clear_ik_result_values()
            self._ik_solution_sendable = False
            self.btn_ik_send.setEnabled(False)
            self.statusBar().showMessage(f"Erro IK: {e}", 3000)
            return False

    def _on_ik_send(self):
        """Recalcula IK e envia para o robô."""
        if self._on_ik_calc() and self._ik_solution_sendable:
            try:
                gripper = float(self.gripper_input.text())
                self.serial_worker.send_angles(
                    self._apply_invert(self._ik_last_solution), gripper)
                self.statusBar().showMessage("Ângulos IK enviados", 2000)
            except Exception as e:
                self.statusBar().showMessage(f"Erro ao enviar IK: {e}", 3000)

    # =========================================================================
    # SEQUENCIAMENTO CALLBACKS
    # =========================================================================
    def _on_seq_add(self):
        """Adiciona ponto atual (da aba JUNTAS) à tabela."""
        row = self.seq_table.rowCount()
        self.seq_table.insertRow(row)
        vals = [str(row+1)]
        for inp in self.joint_inputs:
            vals.append(inp.text())
        vals.append(self.gripper_input.text())
        vals.append("1000")  # delay default 1s
        for c, v in enumerate(vals):
            item = QTableWidgetItem(v)
            item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
            self.seq_table.setItem(row, c, item)
        self.seq_status.setText(f"Ponto {row+1} adicionado")

    def _on_seq_remove(self):
        row = self.seq_table.currentRow()
        if row >= 0:
            self.seq_table.removeRow(row)
            self._seq_renumber()
            self.seq_status.setText(f"Ponto {row+1} removido")

    def _seq_renumber(self):
        for r in range(self.seq_table.rowCount()):
            self.seq_table.item(r, 0).setText(str(r+1))

    def _on_seq_move_up(self):
        row = self.seq_table.currentRow()
        if row > 0:
            self._seq_swap_rows(row, row - 1)
            self.seq_table.selectRow(row - 1)

    def _on_seq_move_down(self):
        row = self.seq_table.currentRow()
        if row >= 0 and row < self.seq_table.rowCount() - 1:
            self._seq_swap_rows(row, row + 1)
            self.seq_table.selectRow(row + 1)

    def _seq_swap_rows(self, a, b):
        for c in range(1, self.seq_table.columnCount()):
            tmp = self.seq_table.item(a, c).text()
            self.seq_table.item(a, c).setText(self.seq_table.item(b, c).text())
            self.seq_table.item(b, c).setText(tmp)
        self._seq_renumber()

    def _on_seq_clear(self):
        self.seq_table.setRowCount(0)
        self.seq_status.setText("Tabela limpa")

    def _on_seq_save(self):
        data = []
        for r in range(self.seq_table.rowCount()):
            row = {}
            headers = ["q1", "q2", "q3", "q4", "q5", "q6", "garra", "delay_ms"]
            for c, h in enumerate(headers, start=1):
                row[h] = self.seq_table.item(r, c).text()
            data.append(row)
        import json
        path, _ = QFileDialog.getSaveFileName(self, "Salvar Sequência", "", "JSON (*.json)")
        if path:
            with open(path, "w") as f:
                json.dump(data, f, indent=2)
            self.seq_status.setText(f"Salvo: {path}")

    def _on_seq_load(self):
        import json
        default_dir = Path(__file__).resolve().parents[1] / "sequencias"
        path, _ = QFileDialog.getOpenFileName(
            self, "Carregar Sequência", str(default_dir), "JSON (*.json)")
        if path:
            with open(path, "r") as f:
                raw = json.load(f)
            # Suporta 2 formatos:
            #   1) lista direta: [{q1,q2,...,garra,delay_ms}, ...]
            #   2) com metadados: {name, points: [{angles:[...], gripper, delay_ms}, ...]}
            if isinstance(raw, dict) and "points" in raw:
                data = raw["points"]
                self._loaded_sequence_requires_q2_unlocked = bool(
                    raw.get("requires_q2_unlocked", False))
            else:
                data = raw
                self._loaded_sequence_requires_q2_unlocked = False
            self.seq_table.setRowCount(0)
            for pt in data:
                row = self.seq_table.rowCount()
                self.seq_table.insertRow(row)
                vals = [str(row + 1)]
                if "angles" in pt:
                    # Formato estruturado: {angles: [...], gripper, delay_ms}
                    for a in pt["angles"]:
                        vals.append(str(a))
                    vals.append(str(pt.get("gripper", 0)))
                    vals.append(str(pt.get("delay_ms", 1000)))
                else:
                    # Formato flat: {q1, q2, ..., garra, delay_ms}
                    for h in ["q1", "q2", "q3", "q4", "q5", "q6", "garra", "delay_ms"]:
                        vals.append(str(pt.get(h, "0")))
                for c, v in enumerate(vals):
                    item = QTableWidgetItem(v)
                    item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
                    self.seq_table.setItem(row, c, item)
            suffix = (
                " — requer Q2 liberada"
                if self._loaded_sequence_requires_q2_unlocked
                else "")
            self.seq_status.setText(f"Carregado: {len(data)} pontos{suffix}")

    def _on_seq_execute(self):
        if self.seq_table.rowCount() == 0:
            self.seq_status.setText("Nenhum ponto na sequência")
            return
        if self._loaded_sequence_requires_q2_unlocked and self._q2_locked:
            self.seq_status.setText("Execução bloqueada: esta pose requer Q2 liberada")
            QMessageBox.warning(
                self,
                "Q2 bloqueada",
                "Esta pose movimenta a Q2.\n\n"
                "Libere a Q2 explicitamente antes de executar.",
            )
            return
        # Lê uma célula com fallback robusto (célula None, vazia ou inválida -> default)
        def cell_value(row, col, default):
            item = self.seq_table.item(row, col)
            text = item.text().strip() if item is not None else ""
            if not text:
                return default
            try:
                return type(default)(text)
            except ValueError:
                return default

        # Copia dados da tabela NA MAIN THREAD (thread-safe)
        points = []
        for r in range(self.seq_table.rowCount()):
            pt = {"angles": [], "gripper": 0.0, "delay_ms": 1000}
            for c in range(1, 7):
                pt["angles"].append(cell_value(r, c, 0.0))
            pt["gripper"] = cell_value(r, 7, 0.0)
            pt["delay_ms"] = cell_value(r, 8, 1000)
            points.append(pt)

        # Aplica inversão de direção antes de enviar ao SequenceWorker
        for pt in points:
            pt["angles"] = self._apply_invert(pt["angles"])

        self.seq_progress.setValue(0)
        self.seq_status.setText("Executando...")
        self._seq_worker = SequenceWorker(self.serial_worker, points)
        self._seq_worker.progress.connect(self.seq_progress.setValue)
        self._seq_worker.status.connect(self.seq_status.setText)
        self._seq_worker.finished.connect(lambda: self.seq_status.setText("Concluído"))
        self._seq_worker.start()

    def _on_seq_stop(self):
        if self._seq_worker is not None and self._seq_worker.isRunning():
            self._seq_worker.stop()
            self.seq_status.setText("Parado")

    # =========================================================================
    # SERIAL ASYNC
    # =========================================================================
    def _serial_async(self, func, *args):
        """Executa operação serial fora da main thread via QTimer."""
        QTimer.singleShot(0, lambda: func(*args))

    def _on_joints_send(self):
        """Envia ângulos da aba JUNTAS para o robô."""
        try:
            angles = [float(inp.text()) for inp in self.joint_inputs]
            gripper = float(self.gripper_input.text())
            self.serial_worker.send_angles(self._apply_invert(angles), gripper)
            self._update_robot_image(angles, gripper)
            self.statusBar().showMessage("Ângulos enviados", 2000)
        except Exception as e:
            self.statusBar().showMessage(f"Erro: {e}", 3000)

    def _on_jog(self, i):
        """Jog relativo de uma única junta: gira o incremento informado, sem limite
        e sem memorizar posição (comando JOG no firmware)."""
        try:
            delta = float(self.jog_inputs[i].text())
        except ValueError:
            self.statusBar().showMessage("Incremento inválido", 3000)
            return

        deltas = [0.0] * self.num_joints
        deltas[i] = delta
        try:
            self.serial_worker.send_jog(self._apply_invert(deltas))
        except Exception as e:
            self.statusBar().showMessage(f"Erro ao enviar: {e}", 3000)
            return

        self.statusBar().showMessage(f"Jog q{i+1}: {delta:+.1f}°", 3000)

    def _on_jog_gripper(self, percent):
        """Abre (100%) ou fecha (0%) a garra a partir da aba JOG."""
        try:
            self.serial_worker.send_gripper(float(percent))
        except Exception as e:
            self.statusBar().showMessage(f"Erro ao enviar garra: {e}", 3000)
            return
        self._current_gripper = float(percent)
        self.statusBar().showMessage(
            f"Garra: {'ABRIR' if percent >= 50 else 'FECHAR'} ({percent}%)", 3000)

    # ----- Sequenciamento relativo (Jog) -----
    def _jogseq_insert_row(self, joint, delta, delay):
        row = self.jogseq_table.rowCount()
        self.jogseq_table.insertRow(row)
        vals = [str(row + 1), str(joint), str(delta), str(delay)]
        for c, v in enumerate(vals):
            item = QTableWidgetItem(v)
            item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
            self.jogseq_table.setItem(row, c, item)
        return row

    def _on_jogseq_add(self):
        """Adiciona um passo de junta (junta 1-6, incremento, delay)."""
        row = self._jogseq_insert_row("1", "10", "1000")
        self.jogseq_status.setText(f"Passo {row+1} (junta) adicionado")

    def _on_jogseq_add_gripper(self):
        """Adiciona um passo de garra (G, percentual, delay). 100=abrir, 0=fechar."""
        row = self._jogseq_insert_row("G", "100", "1500")
        self.jogseq_status.setText(f"Passo {row+1} (garra) adicionado")

    def _jogseq_parse_row(self, r):
        """Lê uma linha. Retorna ('grip', None, percent, delay) ou ('joint', idx, delta, delay).
        Levanta ValueError em caso de valor inválido."""
        jtext = self.jogseq_table.item(r, 1).text().strip().upper()
        value = float(self.jogseq_table.item(r, 2).text())
        delay = int(float(self.jogseq_table.item(r, 3).text()))
        if jtext in ("G", "GARRA"):
            return ("grip", None, value, delay)
        joint = int(jtext)
        if not (1 <= joint <= self.num_joints):
            raise ValueError(f"junta {joint} fora de 1-{self.num_joints}")
        return ("joint", joint - 1, value, delay)

    def _on_jogseq_remove(self):
        row = self.jogseq_table.currentRow()
        if row >= 0:
            self.jogseq_table.removeRow(row)
            self._jogseq_renumber()
            self.jogseq_status.setText("Passo removido")

    def _jogseq_renumber(self):
        for r in range(self.jogseq_table.rowCount()):
            self.jogseq_table.item(r, 0).setText(str(r + 1))

    def _on_jogseq_move_up(self):
        row = self.jogseq_table.currentRow()
        if row > 0:
            self._jogseq_swap_rows(row, row - 1)
            self.jogseq_table.selectRow(row - 1)

    def _on_jogseq_move_down(self):
        row = self.jogseq_table.currentRow()
        if 0 <= row < self.jogseq_table.rowCount() - 1:
            self._jogseq_swap_rows(row, row + 1)
            self.jogseq_table.selectRow(row + 1)

    def _jogseq_swap_rows(self, a, b):
        for c in range(1, self.jogseq_table.columnCount()):
            ta = self.jogseq_table.item(a, c).text()
            tb = self.jogseq_table.item(b, c).text()
            self.jogseq_table.item(a, c).setText(tb)
            self.jogseq_table.item(b, c).setText(ta)
        self._jogseq_renumber()

    def _on_jogseq_clear(self):
        self.jogseq_table.setRowCount(0)
        self.jogseq_status.setText("Tabela limpa")

    def _on_jogseq_save(self):
        import json
        steps = []
        for r in range(self.jogseq_table.rowCount()):
            try:
                kind, idx, value, delay = self._jogseq_parse_row(r)
            except (ValueError, AttributeError):
                self.jogseq_status.setText(f"Passo {r+1} inválido — corrija antes de salvar")
                return
            steps.append({
                "joint": "G" if kind == "grip" else idx + 1,
                "delta": value,
                "delay_ms": delay,
            })
        if not steps:
            self.jogseq_status.setText("Nada para salvar")
            return
        path, _ = QFileDialog.getSaveFileName(self, "Salvar Sequência Jog", "", "JSON (*.json)")
        if path:
            data = {"type": "jogseq", "steps": steps}
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2, ensure_ascii=False)
            self.jogseq_status.setText(f"Salvo: {path}")

    def _on_jogseq_load(self):
        import json
        path, _ = QFileDialog.getOpenFileName(self, "Carregar Sequência Jog", "", "JSON (*.json)")
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                raw = json.load(f)
        except Exception as e:
            self.jogseq_status.setText(f"Erro ao ler arquivo: {e}")
            return
        # Aceita {"steps": [...]} ou lista direta [{joint, delta, delay_ms}, ...]
        steps = raw.get("steps", raw) if isinstance(raw, dict) else raw
        self.jogseq_table.setRowCount(0)
        for st in steps:
            row = self.jogseq_table.rowCount()
            self.jogseq_table.insertRow(row)
            vals = [
                str(row + 1),
                str(st.get("joint", 1)),
                str(st.get("delta", 0)),
                str(st.get("delay_ms", 1000)),
            ]
            for c, v in enumerate(vals):
                item = QTableWidgetItem(v)
                item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
                self.jogseq_table.setItem(row, c, item)
        self.jogseq_status.setText(f"Carregado: {self.jogseq_table.rowCount()} passos")

    def _on_jogseq_execute(self):
        """Monta comandos relativos (JOG por junta / GRP para garra) e executa em sequência.
        Cada passo é puramente relativo — sem limite e sem memorizar posição."""
        n = self.jogseq_table.rowCount()
        if n == 0:
            self.jogseq_status.setText("Nenhum passo na sequência")
            return

        commands = []
        for r in range(n):
            try:
                kind, idx, value, delay = self._jogseq_parse_row(r)
            except (ValueError, AttributeError) as e:
                self.jogseq_status.setText(f"Passo {r+1}: valores inválidos ({e})")
                return

            if kind == "grip":
                pct = max(0.0, min(100.0, value))
                commands.append({
                    "cmd": f"GRP,{pct:.1f}",
                    "delay_ms": delay,
                    "label": f"Passo {r+1}: garra {pct:.0f}%",
                })
            else:
                deltas = [0.0] * self.num_joints
                deltas[idx] = value
                inv = self._apply_invert(deltas)
                cmd = "JOG," + ",".join(f"{d:.2f}" for d in inv)
                commands.append({
                    "cmd": cmd,
                    "delay_ms": delay,
                    "label": f"Passo {r+1}: q{idx+1} {value:+.1f}°",
                })

        self.jogseq_progress.setValue(0)
        self.jogseq_status.setText("Executando...")
        self._jogseq_worker = CommandSeqWorker(self.serial_worker, commands)
        self._jogseq_worker.progress.connect(self.jogseq_progress.setValue)
        self._jogseq_worker.status.connect(self.jogseq_status.setText)
        self._jogseq_worker.finished.connect(lambda: self.jogseq_status.setText("Concluído"))
        self._jogseq_worker.start()

    def _on_jogseq_stop(self):
        if self._jogseq_worker is not None and self._jogseq_worker.isRunning():
            self._jogseq_worker.stop()
            self.jogseq_status.setText("Parado")

    def _on_state_update(self, state):
        """Atualiza painel esquerdo com dados recebidos do ESP32."""
        # Converte ângulos do espaço do firmware para espaço do usuário (desfaz inversão)
        display_angles = self._apply_invert(state.angles)
        self._current_angles = list(display_angles)
        self._current_gripper = state.gripper
        self._q23_enabled = state.q23_enabled
        self._q2_locked = state.q2_locked
        self._update_ik_q2_status()
        if self._q2_locked:
            self.btn_q2_lock.setText("Q2 BLOQUEADA")
            self.btn_q2_lock.setStyleSheet(f"background-color: {C_RED}; color: white;")
        else:
            self.btn_q2_lock.setText("Q2 ATIVA")
            self.btn_q2_lock.setStyleSheet(f"background-color: {C_GREEN}; color: white;")
        if self._q23_enabled:
            self.btn_q23_power.setText("DESLIGAR Q2/Q3")
            self.btn_q23_power.setStyleSheet(f"background-color: {C_YELLOW}; color: black;")
        else:
            self.btn_q23_power.setText("LIGAR Q2/Q3")
            self.btn_q23_power.setStyleSheet(f"background-color: {C_GRAY}; color: white;")
        if state.reference == "REFERENCED":
            self.reference_label.setText("Referência: REFERENCIADO")
            self.reference_label.setStyleSheet(f"color: {C_GREEN}; font-weight: bold;")
        elif state.reference == "REFERENCE_LOST":
            self.reference_label.setText("Referência: PERDIDA")
            self.reference_label.setStyleSheet(f"color: {C_RED}; font-weight: bold;")
        else:
            self.reference_label.setText("Referência: NÃO REFERENCIADO")
            self.reference_label.setStyleSheet(f"color: {C_YELLOW}; font-weight: bold;")
        if hasattr(self, "jog_current_labels"):
            for i, v in enumerate(display_angles):
                if i < len(self.jog_current_labels):
                    self.jog_current_labels[i].setText(f"{v:.1f}°")
        for i, v in enumerate(display_angles):
            self.angle_labels[i].setText(f"{v:.1f}°")
        pos, rot, _ = self.kinematics.forward_kinematics(display_angles)
        yaw, pitch, roll = self.kinematics.rotation_to_euler_zyx(rot)
        vals = {"X": pos[0], "Y": pos[1], "Z": pos[2],
                "Pitch": pitch, "Roll": roll, "Yaw": yaw}
        for k, v in vals.items():
            self.pose_labels[k].setText(f"{v:.1f}")
        if state.gripper > 50:
            self.gripper_status.setText("ABERTA")
            self.gripper_status.setStyleSheet(f"color: {C_GREEN}; font-weight: bold;")
        else:
            self.gripper_status.setText("FECHADA")
            self.gripper_status.setStyleSheet(f"color: {C_GRAY};")
        # Throttle: atualiza 3D no máximo a cada 200ms (5 FPS)
        now = time.monotonic()
        if now - self._last_3d_update >= 0.2:
            self._update_robot_image(display_angles, state.gripper)
            self._last_3d_update = now
        self._esp_responded = True

    def _on_error(self, msg):
        self.statusBar().showMessage(f"Erro: {msg}", 5000)
        self.add_log("ERR", msg)

    def _check_esp_response(self):
        """Verifica se ESP32 respondeu após 2s; senão, desconecta e avisa."""
        if self.serial_worker.connected and not self.chk_test.isChecked() and not self._esp_responded:
            self.serial_worker.disconnect()
            self.led.setStyleSheet(f"background-color: {C_LED_OFF}; border-radius: 7px;")
            self.status_label.setText("Status: FALHA — SEM ESP32")
            self.btn_connect.setText("CONECTAR")
            self.btn_connect.setStyleSheet(f"background-color: {C_BLUE}; color: white;")
            self.add_log("ERR", "ESP32 não respondeu em 2s. Verifique porta/cabo ou use MODO TESTE.")
            self.statusBar().showMessage("Falha: ESP32 não respondeu. Use MODO TESTE para simular.", 5000)

    def _on_connect(self):
        if self.serial_worker.connected:
            self.serial_worker.disconnect()
            self.led.setStyleSheet(f"background-color: {C_LED_OFF}; border-radius: 7px;")
            self.status_label.setText("Status: DESCONECTADO")
            self.btn_connect.setText("CONECTAR")
            self.btn_connect.setStyleSheet(f"background-color: {C_BLUE}; color: white;")
            self.statusBar().showMessage("Desconectado")
        else:
            port = self.dd_port.currentText()
            baud = int(self.dd_baud.currentText())
            sim = self.chk_test.isChecked()
            if self.serial_worker.connect(port, baud, simulation_mode=sim):
                self.led.setStyleSheet(f"background-color: {C_LED_ON}; border-radius: 7px;")
                self.btn_connect.setText("DESCONECTAR")
                self.btn_connect.setStyleSheet(f"background-color: {C_RED}; color: white;")
                if sim:
                    self.status_label.setText(f"Status: MODO TESTE - {port}")
                    self.statusBar().showMessage(f"MODO TESTE ativo em {port}")
                else:
                    self.status_label.setText(f"Status: CONECTADO - {port}")
                    self.statusBar().showMessage(f"Conectado em {port} — aguardando ESP32...")
                    self._esp_responded = False
                    self.serial_worker.send_raw("PING")
                    self.serial_worker.send_ref_query()
                    QTimer.singleShot(2000, self._check_esp_response)
            else:
                self.led.setStyleSheet(f"background-color: {C_LED_OFF}; border-radius: 7px;")
                self.status_label.setText("Status: FALHA")
                self.statusBar().showMessage(f"Falha na conexão em {port} — marque MODO TESTE para simular")

    def _on_start(self):
        self.serial_worker.send_start()
        self.statusBar().showMessage("START enviado", 2000)

    def _on_toggle_q23_power(self):
        enable = not self._q23_enabled
        if not enable:
            answer = QMessageBox.warning(
                self,
                "Desligar q2 e q3",
                "Q2 e Q3 podem ceder com o peso do braço.\n"
                "O sistema manterá a posição estimada. Deseja continuar?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if answer != QMessageBox.StandardButton.Yes:
                return
        self.serial_worker.send_q23_power(enable)
        self.statusBar().showMessage(
            f"{'Ligando' if enable else 'Desligando'} q2 e q3...", 3000)

    def _on_toggle_q2_lock(self):
        locked = not self._q2_locked
        if not locked:
            answer = QMessageBox.warning(
                self,
                "Ativar movimentos de q2",
                "Q2 não está sustentando o peso adequadamente.\n"
                "Deseja realmente liberar seus movimentos?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if answer != QMessageBox.StandardButton.Yes:
                return
        self.serial_worker.send_q2_locked(locked)
        self.statusBar().showMessage(
            f"Q2 {'bloqueada' if locked else 'liberada'}", 3000)

    def _on_stop(self):
        self.serial_worker.send_stop()
        self.statusBar().showMessage("STOP enviado", 2000)

    def _on_estop(self):
        self.serial_worker.send_estop()
        self.led.setStyleSheet(f"background-color: {C_RED}; border-radius: 7px;")
        self.status_label.setText("Status: PARADA DE EMERGÊNCIA")
        self.statusBar().showMessage("⚠ PARADA DE EMERGÊNCIA ⚠")

    # =========================================================================
    # CLEANUP AO FECHAR (cross-platform)
    # =========================================================================
    def closeEvent(self, event):
        """Para todas as threads antes de fechar a janela."""
        # Parar sequência se rodando
        if self._seq_worker is not None and self._seq_worker.isRunning():
            self._seq_worker.stop()
            self._seq_worker.wait(3000)

        # Desconectar serial (para threads de leitura/escrita)
        if self.serial_worker.connected:
            self.serial_worker.disconnect()

        # Fechar widget 3D (libera contexto OpenGL)
        if hasattr(self, "widget_3d") and self.widget_3d is not None:
            try:
                self.widget_3d.close()
            except Exception:
                pass

        event.accept()


# =============================================================================
# SEQUENCE WORKER (QThread)
# =============================================================================
class CommandSeqWorker(QThread):
    """Executa uma lista de comandos crus (str) com delay entre eles.
    Usado pelo sequenciamento relativo (JOG/GRP)."""
    progress = pyqtSignal(int)
    status = pyqtSignal(str)

    def __init__(self, serial_worker, commands: list):
        super().__init__()
        self.serial_worker = serial_worker
        self.commands = commands  # [{"cmd": str, "delay_ms": int, "label": str}]
        self._running = True

    def run(self):
        import time
        total = len(self.commands)
        for r, c in enumerate(self.commands):
            if not self._running:
                break
            self.status.emit(c.get("label", f"Passo {r+1} de {total}"))
            self.serial_worker.send_raw(c["cmd"])
            self.progress.emit(int((r + 1) / total * 100))
            remaining = c["delay_ms"] / 1000.0
            while remaining > 0 and self._running:
                step = min(0.05, remaining)
                time.sleep(step)
                remaining -= step

    def stop(self):
        self._running = False
        self.wait(3000)


class SequenceWorker(QThread):
    progress = pyqtSignal(int)
    status = pyqtSignal(str)

    def __init__(self, serial_worker, points: list):
        super().__init__()
        self.serial_worker = serial_worker
        self.points = points
        self._running = True

    def run(self):
        import time
        total = len(self.points)
        for r, pt in enumerate(self.points):
            if not self._running:
                break
            self.status.emit(f"Passo {r+1} de {total}")
            self.serial_worker.send_angles(pt["angles"], pt["gripper"])
            pct = int((r + 1) / total * 100)
            self.progress.emit(pct)
            # Sleep interruptível (verifica _running a cada 50ms)
            remaining = pt["delay_ms"] / 1000.0
            while remaining > 0 and self._running:
                step = min(0.05, remaining)
                time.sleep(step)
                remaining -= step

    def stop(self):
        self._running = False
        self.wait(3000)
