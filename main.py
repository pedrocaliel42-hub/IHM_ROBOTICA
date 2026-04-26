import os
import sys

# ---- Configuração cross-platform (ANTES de importar Qt/VTK) ----
if sys.platform.startswith("linux"):
    # Forçar backend X11 se Wayland causar problemas com VTK/OpenGL
    if "WAYLAND_DISPLAY" in os.environ:
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
    # Software rendering para evitar X_ConfigureWindow BadWindow em GPUs integradas
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    # VTK offscreen para evitar criar janela GL durante import
    os.environ.setdefault("PYVISTA_OFF_SCREEN", "false")

from PyQt6.QtWidgets import QApplication
from robo_ihm.ui import RobotIHMWindow


def main():
    app = QApplication(sys.argv)
    window = RobotIHMWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
