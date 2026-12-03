import os
import sys
from collections import deque
from dataclasses import dataclass
from typing import Optional, Dict, List

import numpy as np
import serial
import serial.tools.list_ports

from PySide6.QtCore import Qt, QThread, Signal, QTimer
from PySide6.QtGui import QMatrix4x4
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QComboBox,
    QProgressBar, QGroupBox, QFrame, QSplitter, QMessageBox
)

import pyqtgraph as pg
import pyqtgraph.opengl as gl

try:
    from stl import mesh as stl_mesh
    HAS_STL = True
except ImportError:
    HAS_STL = False


# ==============================================================================
# 1. ESTRUTURAS DE DADOS E CONSTANTES DO PROTOCOLO REAL (ESP32-S3)
# ==============================================================================

IDLE_J1_DEG = 0.0
IDLE_J2_DEG = 127.0
IDLE_J3_DEG = 40.0
IDLE_J4_DEG = 63.0
IDLE_J5_DEG = 81.0
IDLE_GRIPPER_PCT = 50.0


@dataclass
class RobotTelemetry:
    """Estado recebido do ESP32-S3 na pose calibrada real."""
    j1: float = IDLE_J1_DEG
    j2: float = IDLE_J2_DEG
    j3: float = IDLE_J3_DEG
    j4: float = IDLE_J4_DEG
    j5: float = IDLE_J5_DEG
    gripper_pct: float = IDLE_GRIPPER_PCT
    dist_mm: float = 0.0
    status_code: int = 0


STATUS_MAP = {
    0:  ("ESTADO 1: IDLE / REPOUSO",       "#00e676", "#00331a"),
    1:  ("ESTADO 2: VARREDURA ANGULAR",    "#2979ff", "#001d4d"),
    2:  ("ESTADO 3: MAPEAMENTO CONCLUÍDO", "#ffea00", "#332e00"),
    3:  ("ESTADO 4: CAPTURA E DEPÓSITO",   "#d500f9", "#2a0033"),
    99: ("ESTADO EMERGÊNCIA (BLOQUEADO)",  "#ff1744", "#3d000c"),
}


# ==============================================================================
# 2. GERADOR DE GEOMETRIA HÍBRIDA (PROCEDURAL + CARREGADOR STL)
# ==============================================================================

class GeometryFactory:
    MODELS_DIR = "models"

    @staticmethod
    def _create_box_mesh(dx: float, dy: float, dz: float,
                         ox: float = 0.0, oy: float = 0.0, oz: float = 0.0) -> gl.MeshData:
        hx, hy, hz = dx / 2.0, dy / 2.0, dz / 2.0
        verts = np.array([
            [ox - hx, oy - hy, oz - hz],
            [ox + hx, oy - hy, oz - hz],
            [ox + hx, oy + hy, oz - hz],
            [ox - hx, oy + hy, oz - hz],
            [ox - hx, oy - hy, oz + hz],
            [ox + hx, oy - hy, oz + hz],
            [ox + hx, oy + hy, oz + hz],
            [ox - hx, oy + hy, oz + hz],
        ], dtype=np.float32)

        faces = np.array([
            [0, 3, 2], [0, 2, 1],
            [4, 5, 6], [4, 6, 7],
            [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6],
            [1, 2, 6], [1, 6, 5],
            [3, 0, 4], [3, 4, 7],
        ], dtype=np.uint32)

        return gl.MeshData(vertexes=verts, faces=faces)

    @classmethod
    def load_part_mesh(cls, part_name: str, fallback_dims: tuple, fallback_offset: tuple,
                       color: tuple) -> gl.GLMeshItem:
        stl_path = os.path.join(cls.MODELS_DIR, f"{part_name}.stl")
        mesh_data: Optional[gl.MeshData] = None

        if HAS_STL and os.path.isfile(stl_path):
            try:
                loaded_stl = stl_mesh.Mesh.from_file(stl_path)
                verts = loaded_stl.vectors.reshape(-1, 3)
                faces = np.arange(len(verts), dtype=np.uint32).reshape(-1, 3)
                mesh_data = gl.MeshData(vertexes=verts, faces=faces)
            except Exception as exc:
                print(f"[AVISO] Falha ao carregar '{stl_path}': {exc}. Usando fallback procedural.")

        if mesh_data is None:
            dx, dy, dz = fallback_dims
            ox, oy, oz = fallback_offset
            mesh_data = cls._create_box_mesh(dx, dy, dz, ox, oy, oz)

        return gl.GLMeshItem(
            meshdata=mesh_data,
            smooth=False,
            drawFaces=True,
            drawEdges=True,
            edgeColor=(0.1, 0.1, 0.12, 0.8),
            color=color,
            shader="shaded"
        )


# ==============================================================================
# 3. MOTOR 3D & CINEMÁTICA DIRETA (5 JUNTAS REAIS + GARRA)
# ==============================================================================

class MagniBot3DWidget(gl.GLViewWidget):
    calibration_updated = Signal(str)

    L_BASE = 1.2
    L1 = 1.4
    L2 = 3.2
    L3 = 2.6
    L4 = 1.0
    L5 = 0.8

    # ==========================================================================
    # CALIBRAÇÃO VISUAL DAS 5 JUNTAS (0° = vertical para cima | 90° = horizontal)
    # - IDLE: J2=-25° (ombro recuado), J3=+100° (antebraço a 75°), J5=+20° (garra a 95° horizontal)
    # ==========================================================================
    KINEMATICS_CFG = {
        "j1": {"name": "J1 Base",     "idle_vis":   0.0, "dir":  1.0},
        "j2": {"name": "J2 Ombro",    "idle_vis": -25.0, "dir": -1.0},
        "j3": {"name": "J3 Cotovelo", "idle_vis": 100.0, "dir": -1.0},
        "j4": {"name": "J4 PunhoRot", "idle_vis":   0.0, "dir":  1.0},
        "j5": {"name": "J5 PunhoFlx", "idle_vis":  20.0, "dir": -1.0},
    }

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setCameraPosition(distance=16, elevation=25, azimuth=45)
        self.setBackgroundColor("#12151a")

        self._selected_joint = "j3"
        self._last_state = RobotTelemetry()

        self._setup_environment()
        self.parts: Dict[str, gl.GLMeshItem] = {}
        self._build_robot_hierarchy()

        self.update_kinematics(self._last_state)

    def _setup_environment(self):
        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20, z=1)
        grid.setSpacing(x=1, y=1, z=1)
        grid.setColor((0.25, 0.30, 0.38, 0.5))
        self.addItem(grid)

        axis = gl.GLAxisItem()
        axis.setSize(x=2.5, y=2.5, z=2.5)
        self.addItem(axis)

    def _build_robot_hierarchy(self):
        c_dark = (0.20, 0.23, 0.28, 1.0)
        c_accent = (0.00, 0.68, 0.85, 1.0)
        c_steel = (0.55, 0.60, 0.66, 1.0)
        c_orange = (0.95, 0.45, 0.10, 1.0)

        specs = {
            "base":       ("base",       (2.2, 2.2, self.L_BASE), (0.0, 0.0, self.L_BASE / 2.0), c_dark),
            "elo1":       ("elo1",       (1.4, 1.4, self.L1),     (0.0, 0.0, self.L1 / 2.0),     c_accent),
            "elo2":       ("elo2",       (0.9, 0.9, self.L2),     (0.0, 0.0, self.L2 / 2.0),     c_steel),
            "elo3":       ("elo3",       (0.75, 0.75, self.L3),   (0.0, 0.0, self.L3 / 2.0),     c_accent),
            "elo4":       ("elo4",       (0.6, 0.6, self.L4),     (0.0, 0.0, self.L4 / 2.0),     c_steel),
            "elo5":       ("elo5",       (0.55, 0.55, self.L5),   (0.0, 0.0, self.L5 / 2.0),     c_orange),
            "garra_base": ("garra",      (0.4, 1.4, 0.35),        (0.0, 0.0, 0.175),             c_dark),
            "dedo_esq":   ("dedo_esq",   (0.25, 0.15, 0.95),      (0.0, 0.0, 0.475),             c_orange),
            "dedo_dir":   ("dedo_dir",   (0.25, 0.15, 0.95),      (0.0, 0.0, 0.475),             c_orange),
        }

        for name, (stl_name, dims, offset, color) in specs.items():
            mesh_item = GeometryFactory.load_part_mesh(stl_name, dims, offset, color)
            self.parts[name] = mesh_item
            self.addItem(mesh_item)

    def _joint_angle(self, key: str, current_deg: float, idle_deg: float) -> float:
        cfg = self.KINEMATICS_CFG[key]
        return cfg["idle_vis"] + cfg["dir"] * (current_deg - idle_deg)

    def get_calibration_summary(self) -> str:
        sel = self.KINEMATICS_CFG[self._selected_joint]
        return (
            f"Ajuste 3D [Teclas 1-5: junta | ↑/↓: ±5° | R: inverter] -> "
            f"Selecionada: {sel['name']} (idle_vis={sel['idle_vis']:+.0f}°, dir={sel['dir']:+.0f})"
        )

    def keyPressEvent(self, event):
        key = event.key()
        key_map = {
            Qt.Key_1: "j1",
            Qt.Key_2: "j2",
            Qt.Key_3: "j3",
            Qt.Key_4: "j4",
            Qt.Key_5: "j5",
        }
        if key in key_map:
            self._selected_joint = key_map[key]
            self.calibration_updated.emit(self.get_calibration_summary())
            return
        if key == Qt.Key_Up:
            self.KINEMATICS_CFG[self._selected_joint]["idle_vis"] += 5.0
            self.update_kinematics(self._last_state)
            self.calibration_updated.emit(self.get_calibration_summary())
            return
        if key == Qt.Key_Down:
            self.KINEMATICS_CFG[self._selected_joint]["idle_vis"] -= 5.0
            self.update_kinematics(self._last_state)
            self.calibration_updated.emit(self.get_calibration_summary())
            return
        if key == Qt.Key_R:
            self.KINEMATICS_CFG[self._selected_joint]["dir"] *= -1.0
            self.update_kinematics(self._last_state)
            self.calibration_updated.emit(self.get_calibration_summary())
            return
        super().keyPressEvent(event)

    def update_kinematics(self, state: RobotTelemetry):
        self._last_state = state
        t_world = QMatrix4x4()
        self.parts["base"].setTransform(t_world)

        # J1: Base 360° (rotação no eixo Z)
        t_j1 = QMatrix4x4(t_world)
        t_j1.translate(0.0, 0.0, self.L_BASE)
        t_j1.rotate(self._joint_angle("j1", state.j1, IDLE_J1_DEG), 0.0, 0.0, 1.0)
        self.parts["elo1"].setTransform(t_j1)

        # J2: Ombro (flexão no eixo Y)
        t_j2 = QMatrix4x4(t_j1)
        t_j2.translate(0.0, 0.0, self.L1)
        t_j2.rotate(self._joint_angle("j2", state.j2, IDLE_J2_DEG), 0.0, 1.0, 0.0)
        self.parts["elo2"].setTransform(t_j2)

        # J3: Cotovelo (flexão no eixo Y)
        t_j3 = QMatrix4x4(t_j2)
        t_j3.translate(0.0, 0.0, self.L2)
        t_j3.rotate(self._joint_angle("j3", state.j3, IDLE_J3_DEG), 0.0, 1.0, 0.0)
        self.parts["elo3"].setTransform(t_j3)

        # J4: Rotação do punho (giro no eixo Z local do antebraço)
        t_j4 = QMatrix4x4(t_j3)
        t_j4.translate(0.0, 0.0, self.L3)
        t_j4.rotate(self._joint_angle("j4", state.j4, IDLE_J4_DEG), 0.0, 0.0, 1.0)
        self.parts["elo4"].setTransform(t_j4)

        # J5: Flexão do punho (inclinação da garra no eixo Y)
        t_j5 = QMatrix4x4(t_j4)
        t_j5.translate(0.0, 0.0, self.L4)
        t_j5.rotate(self._joint_angle("j5", state.j5, IDLE_J5_DEG), 0.0, 1.0, 0.0)
        self.parts["elo5"].setTransform(t_j5)

        # Garra e dedos
        t_gripper = QMatrix4x4(t_j5)
        t_gripper.translate(0.0, 0.0, self.L5)
        self.parts["garra_base"].setTransform(t_gripper)

        pct = max(0.0, min(100.0, state.gripper_pct)) / 100.0
        finger_offset = 0.09 + (pct * 0.45)

        t_left = QMatrix4x4(t_gripper)
        t_left.translate(0.0, finger_offset, 0.35)
        self.parts["dedo_esq"].setTransform(t_left)

        t_right = QMatrix4x4(t_gripper)
        t_right.translate(0.0, -finger_offset, 0.35)
        self.parts["dedo_dir"].setTransform(t_right)

# ==============================================================================
# 4. WORKER SERIAL ASSÍNCRONO (USB NATIVO DO ESP32-S3)
# ==============================================================================

class SerialWorker(QThread):
    telemetry_received = Signal(RobotTelemetry)
    connection_status = Signal(bool, str)

    def __init__(self, port: str, baudrate: int = 115200):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self._running = False
        self._serial: Optional[serial.Serial] = None
        self._tx_queue: List[str] = []
        self._rx_packets = 0

    def send_command(self, cmd: str):
        if not cmd.endswith("\n"):
            cmd += "\n"
        self._tx_queue.append(cmd)

    def stop(self):
        self._running = False
        self.wait(1000)

    def run(self):
        try:
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baudrate
            ser.timeout = 0.05
            ser.write_timeout = 0.2
            ser.dsrdtr = False
            ser.rtscts = False
            ser.exclusive = True
            ser.open()

            try:
                import termios
                attrs = termios.tcgetattr(ser.fd)
                attrs[2] |= (termios.CLOCAL | termios.CREAD)
                attrs[2] &= ~termios.HUPCL
                termios.tcsetattr(ser.fd, termios.TCSANOW, attrs)
            except Exception:
                pass

            ser.reset_input_buffer()
        except Exception as exc:
            self.connection_status.emit(False, f"Erro ao abrir {self.port}: {exc}")
            return

        self._serial = ser
        self._running = True
        self._rx_packets = 0
        self.connection_status.emit(True, f"Conectado em {self.port} | Aguardando $TEL...")

        while self._running and self._serial and self._serial.is_open:
            try:
                while self._tx_queue:
                    cmd = self._tx_queue.pop(0)
                    self._serial.write(cmd.encode("utf-8"))
                    self._serial.flush()

                if self._serial.in_waiting > 0:
                    raw_bytes = self._serial.readline()
                    line = raw_bytes.decode("utf-8", errors="ignore").strip()
                    if line:
                        parsed = self._parse_tel_packet(line)
                        if parsed is not None:
                            self._rx_packets += 1
                            if self._rx_packets == 1 or self._rx_packets % 20 == 0:
                                self.connection_status.emit(
                                    True, f"Sincronizado ({self.port}) | RX: {self._rx_packets} pct"
                                )
                            self.telemetry_received.emit(parsed)
                else:
                    self.msleep(5)

            except (serial.SerialException, OSError) as exc:
                if self._running:
                    self.connection_status.emit(False, f"Queda USB em {self.port}: {exc}")
                break
            except Exception:
                continue

        if self._serial and self._serial.is_open:
            self._serial.close()

    @staticmethod
    def _parse_tel_packet(line: str) -> Optional[RobotTelemetry]:
        if not line.startswith("$TEL,"):
            return None

        parts = line[5:].split(",")
        if len(parts) != 8:
            return None
        try:
            return RobotTelemetry(
                j1=float(parts[0]),
                j2=float(parts[1]),
                j3=float(parts[2]),
                j4=float(parts[3]),
                j5=float(parts[4]),
                gripper_pct=float(parts[5]),
                dist_mm=float(parts[6]),
                status_code=int(float(parts[7]))
            )
        except ValueError:
            return None


# ==============================================================================
# 5. JANELA PRINCIPAL (DASHBOARD DE ENGENHARIA)
# ==============================================================================

class MagniBotDashboard(QMainWindow):
    MAX_HISTORY = 250

    def __init__(self):
        super().__init__()
        self.setWindowTitle("MagniBot 5-DOF | Digital Twin & Telemetry Workstation")
        self.resize(1440, 880)

        self.serial_worker: Optional[SerialWorker] = None
        self.latest_telemetry = RobotTelemetry()
        self._dirty_3d = True

        self.dist_history = deque([0.0] * self.MAX_HISTORY, maxlen=self.MAX_HISTORY)

        self._apply_dark_theme()
        self._init_ui()
        self._refresh_com_ports()

        self.render_timer = QTimer(self)
        self.render_timer.setInterval(16)
        self.render_timer.timeout.connect(self._render_tick)
        self.render_timer.start()

    def _apply_dark_theme(self):
        self.setStyleSheet("""
            QMainWindow, QWidget {
                background-color: #16191f;
                color: #e2e8f0;
                font-family: 'Segoe UI', 'Roboto', 'Consolas', sans-serif;
                font-size: 13px;
            }
            QGroupBox {
                border: 1px solid #2d3440;
                border-radius: 6px;
                margin-top: 12px;
                padding-top: 12px;
                font-weight: bold;
                color: #94a3b8;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 6px;
            }
            QComboBox, QPushButton {
                background-color: #222730;
                border: 1px solid #363f4d;
                border-radius: 4px;
                padding: 6px 10px;
                color: #f8fafc;
            }
            QComboBox:hover, QPushButton:hover {
                border-color: #00b4d8;
                background-color: #29303b;
            }
            QProgressBar {
                border: 1px solid #363f4d;
                border-radius: 4px;
                background-color: #101318;
                text-align: center;
                font-weight: bold;
                color: #ffffff;
                height: 22px;
            }
            QProgressBar::chunk {
                background-color: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                                                  stop:0 #0077b6, stop:1 #00b4d8);
                border-radius: 3px;
            }
        """)

    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root_layout = QVBoxLayout(central)
        root_layout.setContentsMargins(10, 10, 10, 10)
        root_layout.setSpacing(8)

        root_layout.addWidget(self._build_top_control_bar())

        splitter = QSplitter(Qt.Horizontal)

        left_container = QGroupBox("GÊMEO DIGITAL 3D — CINEMÁTICA REAL (5 JUNTAS + GARRA)")
        left_layout = QVBoxLayout(left_container)
        self.viewport_3d = MagniBot3DWidget()
        left_layout.addWidget(self.viewport_3d)

        cam_hint = QLabel(self.viewport_3d.get_calibration_summary())
        cam_hint.setStyleSheet("color: #94a3b8; font-size: 11px;")
        self.viewport_3d.calibration_updated.connect(cam_hint.setText)
        left_layout.addWidget(cam_hint)

        cam_hint = QLabel(
            "Controles 3D: Botão Esquerdo (Orbitar) | Scroll (Zoom) | Shift+Arrastar (Pan) | "
            f"Pose IDLE Calibrada: J1=0°, J2=127°, J3=40°, J4=63°, J5=81°, Garra=45° (50%) | "
            f"STL: {'ATIVO' if HAS_STL else 'Procedural'}"
        )
        cam_hint.setStyleSheet("color: #64748b; font-size: 11px;")
        left_layout.addWidget(cam_hint)

        right_panel = self._build_telemetry_panel()

        splitter.addWidget(left_container)
        splitter.addWidget(right_panel)
        splitter.setStretchFactor(0, 6)
        splitter.setStretchFactor(1, 5)
        root_layout.addWidget(splitter, stretch=1)

    def _build_top_control_bar(self) -> QFrame:
        bar = QFrame()
        bar.setStyleSheet("background-color: #1c2028; border: 1px solid #2d3440; border-radius: 6px;")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(6)

        title = QLabel("MAGNIBOT // DIGITAL TWIN")
        title.setStyleSheet("font-size: 15px; font-weight: bold; color: #00b4d8; letter-spacing: 1px;")
        layout.addWidget(title)

        layout.addSpacing(8)
        layout.addWidget(QLabel("Porta USB (JTAG):"))
        self.combo_ports = QComboBox()
        self.combo_ports.setMinimumWidth(220)
        layout.addWidget(self.combo_ports)

        btn_refresh = QPushButton("↻")
        btn_refresh.setToolTip("Atualizar portas USB")
        btn_refresh.setFixedWidth(32)
        btn_refresh.clicked.connect(self._refresh_com_ports)
        layout.addWidget(btn_refresh)

        self.btn_connect = QPushButton("Conectar")
        self.btn_connect.setStyleSheet("background-color: #023e8a; font-weight: bold;")
        self.btn_connect.clicked.connect(self._toggle_serial_connection)
        layout.addWidget(self.btn_connect)

        layout.addStretch()

        self.btn1_single = QPushButton("BTN1: Simples (Varrer)")
        self.btn1_single.setMinimumHeight(36)
        self.btn1_single.setToolTip("Toque simples no BTN1: inicia varredura quando em IDLE")
        self.btn1_single.setStyleSheet("background-color: #15803d; border: 1px solid #22c55e; font-weight: bold;")
        self.btn1_single.clicked.connect(lambda: self._dispatch_btn("CMD:BTN1_SINGLE"))
        layout.addWidget(self.btn1_single)

        self.btn1_double = QPushButton("BTN1: Duplo (Capturar)")
        self.btn1_double.setMinimumHeight(36)
        self.btn1_double.setToolTip("Toque duplo no BTN1: confirma captura no Estado 3")
        self.btn1_double.setStyleSheet("background-color: #1d4ed8; border: 1px solid #3b82f6; font-weight: bold;")
        self.btn1_double.clicked.connect(lambda: self._dispatch_btn("CMD:BTN1_DOUBLE"))
        layout.addWidget(self.btn1_double)

        self.btn1_long = QPushButton("BTN1: Longo (Descartar)")
        self.btn1_long.setMinimumHeight(36)
        self.btn1_long.setToolTip("Toque longo no BTN1: descarta alvo e re-escaneia no Estado 3")
        self.btn1_long.setStyleSheet("background-color: #a16207; border: 1px solid #eab308; font-weight: bold;")
        self.btn1_long.clicked.connect(lambda: self._dispatch_btn("CMD:BTN1_LONG"))
        layout.addWidget(self.btn1_long)

        self.btn2_estop = QPushButton("BTN2: E-STOP")
        self.btn2_estop.setMinimumHeight(36)
        self.btn2_estop.setToolTip("BTN2: parada imediata de emergência")
        self.btn2_estop.setStyleSheet("background-color: #b91c1c; border: 2px solid #ff4d6d; font-weight: bold;")
        self.btn2_estop.clicked.connect(lambda: self._dispatch_btn("CMD:BTN2_EMERG"))
        layout.addWidget(self.btn2_estop)

        self.btn_clear_emerg = QPushButton("Reset Emerg.")
        self.btn_clear_emerg.setMinimumHeight(36)
        self.btn_clear_emerg.setToolTip("Libera o estado de emergência e retorna para IDLE")
        self.btn_clear_emerg.clicked.connect(lambda: self._dispatch_btn("CMD:CLEAR_EMERG"))
        layout.addWidget(self.btn_clear_emerg)

        return bar

    def _build_telemetry_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        status_group = QGroupBox("ESTADO DO CONTROLADOR (ESP32-S3 / LED WS2812)")
        status_layout = QHBoxLayout(status_group)

        self.led_indicator = QLabel()
        self.led_indicator.setFixedSize(26, 26)
        self.lbl_status_text = QLabel("ESTADO 1: IDLE / REPOUSO")
        self.lbl_status_text.setStyleSheet("font-size: 15px; font-weight: bold;")

        self.lbl_conn_info = QLabel("Desconectado")
        self.lbl_conn_info.setStyleSheet("color: #94a3b8; font-size: 12px;")

        status_layout.addWidget(self.led_indicator)
        status_layout.addWidget(self.lbl_status_text)
        status_layout.addStretch()
        status_layout.addWidget(self.lbl_conn_info)
        self._update_status_led(0)
        layout.addWidget(status_group)

        joints_group = QGroupBox("ÂNGULOS FÍSICOS DAS JUNTAS (CALIBRAÇÃO REAL)")
        joints_grid = QGridLayout(joints_group)
        joints_grid.setSpacing(8)

        self.joint_labels: List[QLabel] = []
        joint_specs = [
            ("J1 (Base 360°)",       f"{IDLE_J1_DEG:+06.2f}°"),
            ("J2 (Ombro MG995)",     f"{IDLE_J2_DEG:+06.2f}°"),
            ("J3 (Cotovelo MG995)",  f"{IDLE_J3_DEG:+06.2f}°"),
            ("J4 (Punho Rotação)",   f"{IDLE_J4_DEG:+06.2f}°"),
            ("J5 (Punho Flexão)",    f"{IDLE_J5_DEG:+06.2f}°"),
        ]

        for idx, (name, init_val) in enumerate(joint_specs):
            card = QFrame()
            card.setStyleSheet("background-color: #1e232d; border: 1px solid #2e3644; border-radius: 5px;")
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(10, 6, 10, 6)

            lbl_name = QLabel(name)
            lbl_name.setStyleSheet("color: #94a3b8; font-size: 11px;")

            lbl_val = QLabel(init_val)
            lbl_val.setStyleSheet("color: #38bdf8; font-size: 18px; font-weight: bold; font-family: 'Consolas', monospace;")

            card_layout.addWidget(lbl_name)
            card_layout.addWidget(lbl_val)
            self.joint_labels.append(lbl_val)

            row, col = divmod(idx, 3)
            joints_grid.addWidget(card, row, col)

        layout.addWidget(joints_group)

        gripper_group = QGroupBox("ATUADOR EFETUADOR — ABERTURA DA GARRA (45° = 50%)")
        gripper_layout = QHBoxLayout(gripper_group)
        self.prog_gripper = QProgressBar()
        self.prog_gripper.setRange(0, 100)
        self.prog_gripper.setValue(int(IDLE_GRIPPER_PCT))
        self.prog_gripper.setFormat("%p% Aberta")
        gripper_layout.addWidget(self.prog_gripper)
        layout.addWidget(gripper_group)

        pg.setConfigOptions(antialias=True)

        tof_group = QGroupBox("SENSOR ÓPTICO ToF (VL53L0X) — DISTÂNCIA EM TEMPO REAL")
        tof_layout = QVBoxLayout(tof_group)
        self.lbl_dist_val = QLabel("0.0 mm")
        self.lbl_dist_val.setStyleSheet("color: #00e676; font-size: 20px; font-weight: bold; font-family: 'Consolas';")
        tof_layout.addWidget(self.lbl_dist_val, alignment=Qt.AlignRight)

        self.plot_dist = pg.PlotWidget()
        self.plot_dist.setBackground("#12151a")
        self.plot_dist.showGrid(x=True, y=True, alpha=0.2)
        self.plot_dist.setLabel("left", "Distância", units="mm")
        self.curve_dist = self.plot_dist.plot(pen=pg.mkPen(color="#00e676", width=2))
        tof_layout.addWidget(self.plot_dist)
        layout.addWidget(tof_group, stretch=1)

        return panel

    def _refresh_com_ports(self):
        self.combo_ports.clear()
        ports = [
            p for p in serial.tools.list_ports.comports()
            if not p.device.startswith("/dev/ttyS")
        ]
        preferred_idx = 0

        for idx, p in enumerate(ports):
            desc = p.description or ""
            if p.vid == 0x303A or "JTAG" in desc.upper():
                label = f"{p.device} [PORTA CORRETA - USB JTAG] - {desc}"
                preferred_idx = idx
            elif p.vid == 0x1A86 or "SINGLE SERIAL" in desc.upper() or "CP210" in desc.upper():
                label = f"{p.device} [UART MONITOR - NAO USAR AQUI] - {desc}"
            else:
                label = f"{p.device} - {desc}"
            self.combo_ports.addItem(label, p.device)

        if self.combo_ports.count() == 0:
            self.combo_ports.addItem("Nenhuma porta USB encontrada", "")
        else:
            self.combo_ports.setCurrentIndex(preferred_idx)

    def _toggle_serial_connection(self):
        if self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.stop()
            self.serial_worker = None
            self.btn_connect.setText("Conectar")
            self.btn_connect.setStyleSheet("background-color: #023e8a; font-weight: bold;")
            self.lbl_conn_info.setText("Desconectado")
            return

        port = self.combo_ports.currentData()
        if not port:
            QMessageBox.warning(self, "Porta Inválida", "Selecione a porta USB JTAG do ESP32-S3.")
            return

        self.serial_worker = SerialWorker(port=port, baudrate=115200)
        self.serial_worker.telemetry_received.connect(self.on_telemetry_update)
        self.serial_worker.connection_status.connect(self._on_serial_status)
        self.serial_worker.start()

    def _on_serial_status(self, connected: bool, message: str):
        self.lbl_conn_info.setText(message)
        if connected:
            self.btn_connect.setText("Desconectar")
            self.btn_connect.setStyleSheet("background-color: #7f1d1d; font-weight: bold;")
        else:
            self.btn_connect.setText("Conectar")
            self.btn_connect.setStyleSheet("background-color: #023e8a; font-weight: bold;")

    def _dispatch_btn(self, cmd: str):
        if self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.send_command(cmd)

    def on_telemetry_update(self, data: RobotTelemetry):
        self.latest_telemetry = data
        self.dist_history.append(data.dist_mm)
        self._dirty_3d = True

    def _render_tick(self):
        if not self._dirty_3d:
            return
        self._dirty_3d = False

        t = self.latest_telemetry

        self.viewport_3d.update_kinematics(t)

        angles = (t.j1, t.j2, t.j3, t.j4, t.j5)
        for lbl, ang in zip(self.joint_labels, angles):
            lbl.setText(f"{ang:+06.2f}°")

        self.prog_gripper.setValue(int(round(max(0.0, min(100.0, t.gripper_pct)))))
        self.lbl_dist_val.setText(f"{t.dist_mm:06.1f} mm")
        self.curve_dist.setData(self.dist_history)

        self._update_status_led(t.status_code)

    def _update_status_led(self, code: int):
        label_text, led_color, bg_color = STATUS_MAP.get(
            code, (f"CÓDIGO DESCONHECIDO ({code})", "#a855f7", "#2e1065")
        )
        self.lbl_status_text.setText(label_text)
        self.lbl_status_text.setStyleSheet(f"font-size: 14px; font-weight: bold; color: {led_color};")
        self.led_indicator.setStyleSheet(f"""
            background-color: {led_color};
            border: 3px solid {bg_color};
            border-radius: 13px;
        """)

    def closeEvent(self, event):
        self.render_timer.stop()
        if self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.stop()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MagniBotDashboard()
    window.show()
    sys.exit(app.exec())
