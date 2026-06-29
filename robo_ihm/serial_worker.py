"""serial_worker.py — Wrapper QObject que delega ao SerialManager e converte
callbacks Python em sinais Qt (pyqtSignal)."""

from PyQt6.QtCore import QObject, pyqtSignal

from .serial_comm import SerialManager, RobotState


class SerialWorker(QObject):
    state_updated = pyqtSignal(RobotState)
    log_message = pyqtSignal(str, str)
    error_occurred = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.mgr = SerialManager()
        self.mgr.on_state_update = self._on_state
        self.mgr.on_log = self._on_log
        self.mgr.on_error = self._on_error
        self.connected = False

    def _on_state(self, state: RobotState):
        self.state_updated.emit(state)

    def _on_log(self, tipo: str, msg: str):
        self.log_message.emit(tipo, msg)

    def _on_error(self, msg: str):
        self.error_occurred.emit(msg)

    def connect(self, port: str, baud: int = 115200, simulation_mode: bool = False) -> bool:
        ok = self.mgr.connect(port, baud, simulation_mode=simulation_mode)
        self.connected = ok
        return ok

    def disconnect(self):
        self.mgr.disconnect()
        self.connected = False

    def send_angles(self, angles: list, gripper: float = 0.0):
        self.mgr.send_angles(angles, gripper)

    def send_gripper(self, pos: float):
        self.mgr.send_gripper(pos)

    def send_jog(self, deltas: list):
        self.mgr.send_jog(deltas)

    def send_home(self):
        self.mgr.send_home()

    def send_ref_home(self):
        self.mgr.send_ref_home()

    def send_ref_query(self):
        self.mgr.send_ref_query()

    def send_q23_power(self, enabled: bool):
        self.mgr.send_q23_power(enabled)

    def send_q2_locked(self, locked: bool):
        self.mgr.send_q2_locked(locked)

    def send_start(self):
        self.mgr.send_start()

    def send_stop(self):
        self.mgr.send_stop()

    def send_estop(self):
        self.mgr.send_estop()

    def send_direct_move(self, x, y, z, yaw=0.0, pitch=0.0, roll=0.0):
        self.mgr.send_direct_move(x, y, z, yaw, pitch, roll)

    def send_raw(self, cmd: str):
        self.mgr.send_raw(cmd)
