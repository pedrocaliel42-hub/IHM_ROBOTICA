"""serial_comm.py — Comunicação Serial thread-safe com modo simulação.

Funciona com ou sem hardware ESP32 conectado.
Modo simulação: gera respostas POS periódicas e ACKs para todos os comandos.
"""

from dataclasses import dataclass, field
from typing import Callable, List, Optional
import threading
import queue
import time


@dataclass
class RobotState:
    angles: List[float] = field(default_factory=lambda: [0.0] * 6)
    gripper: float = 0.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    connected: bool = False
    emergency_stop: bool = False
    reference: str = "UNREFERENCED"
    q23_enabled: bool = False
    q2_locked: bool = True


class SerialManager:
    """Gerenciador de comunicação serial com modo simulação."""

    def __init__(self, simulation_mode: bool = False):
        self.serial = None
        self.port: Optional[str] = None
        self.baudrate: int = 115200
        self._running = False
        self._lock = threading.Lock()
        self._command_queue: queue.Queue = queue.Queue()
        self._read_thread: Optional[threading.Thread] = None
        self._send_thread: Optional[threading.Thread] = None
        self.state = RobotState()
        self._simulation = simulation_mode
        self._sim_angles = [0.0] * 6
        self._sim_gripper = 0.0

        # Callbacks (injetados pela UI)
        self.on_state_update: Optional[Callable[[RobotState], None]] = None
        self.on_log: Optional[Callable[[str, str], None]] = None
        self.on_error: Optional[Callable[[str], None]] = None

    @staticmethod
    def list_ports() -> List[str]:
        """Lista portas seriais disponíveis (Windows, Linux, macOS)."""
        try:
            import serial.tools.list_ports
            ports = serial.tools.list_ports.comports()
            if ports:
                return [p.device for p in ports]
        except Exception:
            pass
        # Fallback por SO
        import sys
        if sys.platform.startswith("linux"):
            import glob
            return glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*") or ["/dev/ttyUSB0"]
        elif sys.platform == "darwin":
            import glob
            return glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.usbmodem*") or ["/dev/cu.usbserial-0"]
        else:
            return ["COM1", "COM2", "COM3"]

    def connect(self, port: str, baudrate: int = 115200, simulation_mode: bool = False) -> bool:
        """Conecta à porta serial ou ativa modo simulação explícito."""
        self._simulation = simulation_mode

        if not simulation_mode:
            try:
                import serial
                self.serial = serial.Serial(port, baudrate, timeout=1.0)
                self.port = port
                self.baudrate = baudrate
            except Exception as e:
                if self.on_log:
                    self.on_log("ERR", f"Falha na conexão real em {port}: {e}")
                return False
        else:
            if self.on_log:
                self.on_log("SYS", "[TESTE] Conectado em MODO TESTE — sem hardware real.")

        self._running = True
        self.state.connected = True
        self._read_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._send_thread = threading.Thread(target=self._send_loop, daemon=True)
        self._read_thread.start()
        self._send_thread.start()

        if not self._simulation and self.on_log:
            self.on_log("SYS", f"Conectado em {port} @ {baudrate}")
        return True

    def disconnect(self) -> None:
        """Desconecta da porta serial e para threads."""
        was_sim = self._simulation
        self._running = False
        if self._read_thread:
            self._read_thread.join(timeout=2.0)
        if self._send_thread:
            self._send_thread.join(timeout=2.0)
        if self.serial and self.serial.is_open:
            try:
                self.serial.close()
            except Exception:
                pass
        self.serial = None
        self.state.connected = False
        if self.on_log:
            if was_sim:
                self.on_log("SYS", "[TESTE] Desconectado do modo teste")
            else:
                self.on_log("SYS", "Desconectado")

    def _read_loop(self) -> None:
        """Loop de leitura: l dados da serial ou gera simulação."""
        tick = 0
        while self._running:
            if self._simulation:
                # Simula POS a cada 500ms
                time.sleep(0.5)
                line = self._sim_pos_line()
                self._process_line(line)
            else:
                try:
                    if self.serial and self.serial.in_waiting:
                        line = self.serial.readline().decode("utf-8", errors="replace").strip()
                        if line:
                            self._process_line(line)
                    else:
                        time.sleep(0.01)
                except Exception as e:
                    # Porta desconectada/sem permissao: encerra o loop sem derrubar a app.
                    if self.on_error:
                        self.on_error(f"Conexão serial perdida: {e}")
                    self._running = False
                    break

    def _send_loop(self) -> None:
        """Loop de envio: consome fila de comandos."""
        while self._running:
            try:
                cmd = self._command_queue.get(timeout=0.05)
                if self._simulation:
                    self._sim_handle_cmd(cmd)
                elif self.serial and self.serial.is_open:
                    with self._lock:
                        self.serial.write((cmd + "\n").encode("utf-8"))
                    if self.on_log:
                        self.on_log("TX", cmd)
                else:
                    if self.on_log:
                        self.on_log("TX", f"[SIMULADO] {cmd}")
            except Exception:
                pass

    def _process_line(self, line: str) -> None:
        """Processa mensagens recebidas do ESP32."""
        if line.startswith("POS,"):
            parts = line.split(",")
            if len(parts) >= 10:
                self.state.angles = [float(p) for p in parts[1:7]]
                self.state.gripper = float(parts[7])
                self.state.x = float(parts[8])
                self.state.y = float(parts[9])
                self.state.z = float(parts[10]) if len(parts) > 10 else 0.0
                if self.on_state_update:
                    self.on_state_update(self.state)
            if self.on_log:
                self.on_log("RX", line[:80])
        elif line.startswith("OK_"):
            if line == "OK_REF_HOME":
                self.state.reference = "REFERENCED"
                if self.on_state_update:
                    self.on_state_update(self.state)
            elif line == "OK_Q23_ON":
                self.state.q23_enabled = True
                if self.on_state_update:
                    self.on_state_update(self.state)
            elif line in ("OK_Q23_OFF", "OK_STOP"):
                self.state.q23_enabled = False
                if self.on_state_update:
                    self.on_state_update(self.state)
            elif line == "OK_MOVE_DONE":
                # O Mega habilita os drivers antes de qualquer movimento q1-q5.
                self.state.q23_enabled = True
                if self.on_state_update:
                    self.on_state_update(self.state)
            elif line == "OK_Q2_LOCKED":
                self.state.q2_locked = True
                if self.on_state_update:
                    self.on_state_update(self.state)
            elif line == "OK_Q2_UNLOCKED":
                self.state.q2_locked = False
                if self.on_state_update:
                    self.on_state_update(self.state)
            if self.on_log:
                self.on_log("RX", line)
        elif line.startswith("ERR_"):
            if self.on_log:
                self.on_log("ERR", line)
        elif line.startswith("REF,"):
            self.state.reference = line.split(",", 1)[1]
            if self.on_state_update:
                self.on_state_update(self.state)
            if self.on_log:
                self.on_log("RX", line)
        elif line == "ESTOP":
            self.state.emergency_stop = True
            if self.on_log:
                self.on_log("ERR", "ESTOP recebido do ESP32")
        else:
            if self.on_log:
                self.on_log("RX", line)

    def _sim_pos_line(self) -> str:
        """Gera linha POS simulada."""
        a = ",".join(f"{v:.1f}" for v in self._sim_angles)
        return f"POS,{a},{self._sim_gripper:.1f},120.0,50.0,300.0"

    def _sim_handle_cmd(self, cmd: str) -> None:
        """Processa comandos no modo simulação."""
        if self.on_log:
            self.on_log("TX", f"[TESTE] {cmd}")

        if cmd.startswith("ANG,"):
            parts = cmd.split(",")
            if len(parts) >= 8:
                self._sim_angles = [float(p) for p in parts[1:7]]
                self._sim_gripper = float(parts[7])
            self._process_line("OK_MOVE_DONE")
        elif cmd.startswith("JOG,"):
            parts = cmd.split(",")
            if len(parts) == 7:
                self._sim_angles = [
                    current + float(delta)
                    for current, delta in zip(self._sim_angles, parts[1:7])
                ]
            self._process_line("OK_MOVE_DONE")
            self._process_line(self._sim_pos_line())
        elif cmd.startswith("MOV,"):
            self._process_line("OK_MOVE_DONE")
        elif cmd in ("HOME", "GO_HOME"):
            self._sim_angles = [0.0] * 6
            self._sim_gripper = 0.0
            self._process_line("OK_MOVE_DONE")
        elif cmd == "REF_HOME":
            self._sim_angles = [0.0] * 6
            self.state.reference = "REFERENCED"
            self._process_line("OK_REF_HOME")
            self._process_line("REF,REFERENCED")
        elif cmd == "REF?":
            self._process_line(f"REF,{self.state.reference}")
        elif cmd == "Q23_POWER,ON":
            self._process_line("OK_Q23_ON")
        elif cmd == "Q23_POWER,OFF":
            self._process_line("OK_Q23_OFF")
        elif cmd == "Q2_LOCK,ON":
            self._process_line("OK_Q2_LOCKED")
        elif cmd == "Q2_LOCK,OFF":
            self._process_line("OK_Q2_UNLOCKED")
        elif cmd.startswith("GRP,"):
            self._sim_gripper = float(cmd.split(",")[1])
            self._process_line("OK_GRIPPER_DONE")
        elif cmd == "START":
            self._process_line("OK_START")
        elif cmd == "STOP":
            self._process_line("OK_STOP")
        elif cmd == "ESTOP":
            self.state.emergency_stop = True
            self._process_line("OK_ESTOP")
        else:
            self._process_line("OK_UNKNOWN")

    def _send(self, cmd: str) -> None:
        self._command_queue.put(cmd)

    def send_angles(self, angles: List[float], gripper: float = 0.0) -> None:
        """Envia comando ANG,q1,...,q6,G."""
        angles = list(angles)
        if self.state.q2_locked:
            angles[1] = self.state.angles[1]
        parts = ",".join(f"{a:.2f}" for a in angles) + f",{gripper:.1f}"
        self._send(f"ANG,{parts}")

    def send_direct_move(self, x: float, y: float, z: float, yaw: float = 0.0,
                         pitch: float = 0.0, roll: float = 0.0) -> None:
        """Envia comando MOV,X,Y,Z,Yaw,Pitch,Roll."""
        self._send(f"MOV,{x:.2f},{y:.2f},{z:.2f},{yaw:.2f},{pitch:.2f},{roll:.2f}")

    def send_gripper(self, position: float) -> None:
        """Envia comando GRP,Pos."""
        self._send(f"GRP,{position:.1f}")

    def send_jog(self, deltas: List[float]) -> None:
        """Envia comando JOG,d1,...,d6 — incrementos relativos em graus."""
        parts = ",".join(f"{d:.2f}" for d in deltas)
        self._send(f"JOG,{parts}")

    def send_home(self) -> None:
        """Envia comando GO_HOME."""
        self._send("GO_HOME")

    def send_ref_home(self) -> None:
        self._send("REF_HOME")

    def send_ref_query(self) -> None:
        self._send("REF?")

    def send_q23_power(self, enabled: bool) -> None:
        self._send(f"Q23_POWER,{'ON' if enabled else 'OFF'}")

    def send_q2_locked(self, locked: bool) -> None:
        self._send(f"Q2_LOCK,{'ON' if locked else 'OFF'}")

    def send_start(self) -> None:
        """Envia comando START."""
        self._send("START")

    def send_stop(self) -> None:
        """Envia comando STOP."""
        self._send("STOP")

    def send_estop(self) -> None:
        """Envia comando ESTOP (prioridade máxima)."""
        self._send("ESTOP")
        self.state.emergency_stop = True

    def send_raw(self, cmd: str) -> None:
        """Envia string customizada."""
        self._send(cmd)
