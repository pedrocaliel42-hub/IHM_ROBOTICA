import sys
from PyQt6.QtWidgets import QApplication
from robo_ihm.ui import RobotIHMWindow


def main():
    app = QApplication(sys.argv)
    window = RobotIHMWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
