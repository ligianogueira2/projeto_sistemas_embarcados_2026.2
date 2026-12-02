import os
import sys
import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Optional, Dict, List

import numpy as np
import serial
import serial.tools.list_ports

from PySide6.QtCore import (
    Qt, QThread, Signal, QTimer, QObject
)
from PySide6.QtGui import (
    QMatrix4x4, QVector3D, QFont, QColor, QPalette
)
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QComboBox, QCheckBox,
    QProgressBar, QGroupBox, QFrame, QSplitter, QMessageBox
)

import pyqtgraph as pg
import pyqtgraph.opengl as gl

# Importação opcional do numpy-stl para malhas CAD externas
try:
    from stl import mesh as stl_mesh
    HAS_STL = True
except ImportError:
    HAS_STL = False


# ==============================================================================
# 1. ESTRUTURAS DE DADOS E CONSTANTES DO PROTOCOLO
# ==============================================================================

@dataclass
class RobotTelemetry:
    """Estrutura imutável de estado recebida do ESP32-S3."""
    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    j5: float = 0.0
    j6: float = 0.0
    gripper_pct: float = 0.0
    dist_mm: float = 0.0
    current_ma: float = 0.0
    status_code: int = 0


STATUS_MAP = {
    0:  ("IDLE / AGUARDANDO", "#6c757d", "#2b3035"),      # Cinza
    1:  ("OPERACIONAL (RUN)", "#00e676", "#00331a"),      # Verde
    2:  ("ALERTA DE SENSOR / TORQUE", "#ffea00", "#332e00"), # Amarelo
    99: ("PARADA DE EMERGÊNCIA (E-STOP)", "#ff1744", "#3d000c"), # Vermelho
}


# ==============================================================================
# 2. GERADOR DE GEOMETRIA HÍBRIDA (PROCEDURAL + CARREGADOR STL)
# ==============================================================================

class GeometryFactory:
    """
    Gera malhas OpenGL (gl.MeshData) a partir de arquivos .STL locais
    ou cria geometria procedural paramétrica perfeitamente alinhada aos pivôs.
    """
    MODELS_DIR = "models"

    @staticmethod
    def _create_box_mesh(dx: float, dy: float, dz: float,
                         ox: float = 0.0, oy: float = 0.0, oz: float = 0.0) -> gl.MeshData:
        """
        Gera uma caixa 3D centrada em (ox, oy, oz) com dimensões (dx, dy, dz).
        """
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
            [0, 3, 2], [0, 2, 1],  # Inferior
            [4, 5, 6], [4, 6, 7],  # Superior
            [0, 1, 5], [0, 5, 4],  # Frontal
            [2, 3, 7], [2, 7, 6],  # Traseira
            [1, 2, 6], [1, 6, 5],  # Direita
            [3, 0, 4], [3, 4, 7],  # Esquerda
        ], dtype=np.uint32)

        return gl.MeshData(vertexes=verts, faces=faces)

    @classmethod
    def load_part_mesh(cls, part_name: str, fallback_dims: tuple, fallback_offset: tuple,
                       color: tuple) -> gl.GLMeshItem:
        """
        Tenta carregar `models/<part_name>.stl`. Caso não exista ou `numpy-stl`
        não esteja instalado, constrói um elo procedural equivalente.
        """
        stl_path = os.path.join(cls.MODELS_DIR, f"{part_name}.stl")
        mesh_data: Optional[gl.MeshData] = None

        if HAS_STL and os.path.isfile(stl_path):
            try:
                loaded_stl = stl_mesh.Mesh.from_file(stl_path)
                # Converte triângulos STL (N, 3, 3) para vértices e faces indexadas
                verts = loaded_stl.vectors.reshape(-1, 3)
                faces = np.arange(len(verts), dtype=np.uint32).reshape(-1, 3)
                mesh_data = gl.MeshData(vertexes=verts, faces=faces)
            except Exception as exc:
                print(f"[AVISO] Falha ao carregar '{stl_path}': {exc}. Usando fallback procedural.")

        if mesh_data is None:
            dx, dy, dz = fallback_dims
            ox, oy, oz = fallback_offset
            mesh_data = cls._create_box_mesh(dx, dy, dz, ox, oy, oz)

        item = gl.GLMeshItem(
            meshdata=mesh_data,
            smooth=False,
            drawFaces=True,
            drawEdges=True,
            edgeColor=(0.1, 0.1, 0.12, 0.8),
            color=color,
            shader="shaded"
        )
        return item


# ==============================================================================
# 3. MOTOR 3D & CINEMÁTICA DIRETA EM CADEIA (QMatrix4x4)
# ==============================================================================

class MagniBot3DWidget(gl.GLViewWidget):
    """
    Visualizador OpenGL 3D com cinemática direta encadeada de 6 graus de liberdade + garra.
    """
    # Dimensões físicas aproximadas dos elos (em unidades de cena / decímetros)
    L_BASE = 1.2
    L1 = 1.5   # Ombro (Base -> J2)
    L2 = 3.2   # Braço (J2 -> J3)
    L3 = 2.6   # Antebraço (J3 -> J4)
    L4 = 1.0   # Punho Roll (J4 -> J5)
    L5 = 0.9   # Punho Pitch (J5 -> J6)
    L6 = 0.5   # Flange da Garra (J6 -> Efetuador)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setCameraPosition(distance=16, elevation=25, azimuth=45)
        self.setBackgroundColor("#12151a")

        self._setup_environment()
        self.parts: Dict[str, gl.GLMeshItem] = {}
        self.joint_axes: Dict[str, gl.GLLinePlotItem] = {}
        self._build_robot_hierarchy()

        # Inicializa na posição zero
        self.update_kinematics(RobotTelemetry())

    def _setup_environment(self):
        """Adiciona grade de referência e eixos globais XYZ."""
        grid = gl.GLGridItem()
        grid.setSize(x=20, y=20, z=1)
        grid.setSpacing(x=1, y=1, z=1)
        grid.setColor((0.25, 0.30, 0.38, 0.5))
        self.addItem(grid)

        axis = gl.GLAxisItem()
        axis.setSize(x=2.5, y=2.5, z=2.5)
        self.addItem(axis)

    def _build_robot_hierarchy(self):
        """
        Instancia cada elo com pivô na origem local (0,0,0) do respectivo frame
        e o centro de massa deslocado ao longo do eixo de extensão do elo.
        """
        c_dark = (0.20, 0.23, 0.28, 1.0)
        c_accent = (0.00, 0.68, 0.85, 1.0)   # Azul Ciano Industrial
        c_steel = (0.55, 0.60, 0.66, 1.0)
        c_orange = (0.95, 0.45, 0.10, 1.0)  # Destaque de juntas / garra

        # Definição: (nome_stl, dimensões_box, offset_do_pivô, cor)
        specs = {
            "base":       ("base",       (2.2, 2.2, self.L_BASE), (0.0, 0.0, self.L_BASE / 2.0), c_dark),
            "elo1":       ("elo1",       (1.4, 1.4, self.L1),     (0.0, 0.0, self.L1 / 2.0),     c_accent),
            "elo2":       ("elo2",       (0.9, 0.9, self.L2),     (0.0, 0.0, self.L2 / 2.0),     c_steel),
            "elo3":       ("elo3",       (0.75, 0.75, self.L3),   (0.0, 0.0, self.L3 / 2.0),     c_accent),
            "elo4":       ("elo4",       (0.6, 0.6, self.L4),     (0.0, 0.0, self.L4 / 2.0),     c_steel),
            "elo5":       ("elo5",       (0.55, 0.55, self.L5),   (0.0, 0.0, self.L5 / 2.0),     c_orange),
            "elo6":       ("elo6",       (0.65, 0.65, self.L6),   (0.0, 0.0, self.L6 / 2.0),     c_dark),
            "garra_base": ("garra",      (0.4, 1.4, 0.35),        (0.0, 0.0, 0.175),             c_dark),
            "dedo_esq":   ("dedo_esq",   (0.25, 0.15, 0.95),      (0.0, 0.0, 0.475),             c_orange),
            "dedo_dir":   ("dedo_dir",   (0.25, 0.15, 0.95),      (0.0, 0.0, 0.475),             c_orange),
        }

        for name, (stl_name, dims, offset, color) in specs.items():
            mesh_item = GeometryFactory.load_part_mesh(stl_name, dims, offset, color)
            self.parts[name] = mesh_item
            self.addItem(mesh_item)

    def update_kinematics(self, state: RobotTelemetry):
        """
        Calcula as matrizes homogêneas acumuladas (T_0^i) usando QMatrix4x4
        e atualiza a transformação espacial de cada elo no grafo OpenGL.
        """
        # Frame 0: Base fixa no solo
        t_world = QMatrix4x4()
        self.parts["base"].setTransform(t_world)

        # Junta 1 (J1): Rotação em Z (Yaw da torre) no topo da base
        t_j1 = QMatrix4x4(t_world)
        t_j1.translate(0.0, 0.0, self.L_BASE)
        t_j1.rotate(state.j1, 0.0, 0.0, 1.0)
        self.parts["elo1"].setTransform(t_j1)

        # Junta 2 (J2): Rotação em Y (Pitch do ombro)
        t_j2 = QMatrix4x4(t_j1)
        t_j2.translate(0.0, 0.0, self.L1)
        t_j2.rotate(state.j2, 0.0, 1.0, 0.0)
        self.parts["elo2"].setTransform(t_j2)

        # Junta 3 (J3): Rotação em Y (Pitch do cotovelo)
        t_j3 = QMatrix4x4(t_j2)
        t_j3.translate(0.0, 0.0, self.L2)
        t_j3.rotate(state.j3, 0.0, 1.0, 0.0)
        self.parts["elo3"].setTransform(t_j3)

        # Junta 4 (J4): Rotação em Z (Roll do antebraço)
        t_j4 = QMatrix4x4(t_j3)
        t_j4.translate(0.0, 0.0, self.L3)
        t_j4.rotate(state.j4, 0.0, 0.0, 1.0)
        self.parts["elo4"].setTransform(t_j4)

        # Junta 5 (J5): Rotação em Y (Pitch do punho)
        t_j5 = QMatrix4x4(t_j4)
        t_j5.translate(0.0, 0.0, self.L4)
        t_j5.rotate(state.j5, 0.0, 1.0, 0.0)
        self.parts["elo5"].setTransform(t_j5)

        # Junta 6 (J6): Rotação em Z (Roll do flange efetuador)
        t_j6 = QMatrix4x4(t_j5)
        t_j6.translate(0.0, 0.0, self.L5)
        t_j6.rotate(state.j6, 0.0, 0.0, 1.0)
        self.parts["elo6"].setTransform(t_j6)

        # Base da Garra acoplada ao flange J6
        t_gripper = QMatrix4x4(t_j6)
        t_gripper.translate(0.0, 0.0, self.L6)
        self.parts["garra_base"].setTransform(t_gripper)

        # Cinemática linear simétrica dos dedos da garra (0% = fechado, 100% = aberto)
        pct = max(0.0, min(100.0, state.gripper_pct)) / 100.0
        finger_offset = 0.09 + (pct * 0.45)  # Deslocamento lateral no eixo Y local

        t_left = QMatrix4x4(t_gripper)
        t_left.translate(0.0, finger_offset, 0.35)
        self.parts["dedo_esq"].setTransform(t_left)

        t_right = QMatrix4x4(t_gripper)
        t_right.translate(0.0, -finger_offset, 0.35)
        self.parts["dedo_dir"].setTransform(t_right)


# ==============================================================================
# 4. WORKER SERIAL ASSÍNCRONO (ESP32-S3 USB-CDC @ 115200 BPS)
# ==============================================================================

class SerialWorker(QThread):
    """
    Thread dedicada para leitura/escrita não-bloqueante na porta serial
    do ESP32-S3, emitindo pacotes parseados via Signals do Qt.
    """
    telemetry_received = Signal(RobotTelemetry)
    connection_status = Signal(bool, str)
    raw_log = Signal(str)

    def __init__(self, port: str, baudrate: int = 115200):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self._running = False
        self._serial: Optional[serial.Serial] = None
        self._tx_queue: List[str] = []

    def send_command(self, cmd: str):
        """Enfileira um comando ASCII terminado em \\n para envio seguro na thread."""
        if not cmd.endswith("\n"):
            cmd += "\n"
        self._tx_queue.append(cmd)

    def stop(self):
        self._running = False
        self.wait(1000)

    def run(self):
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.05,
                write_timeout=0.2
            )
            self._running = True
            self.connection_status.emit(True, f"Conectado a {self.port} @ {self.baudrate} bps")
        except Exception as exc:
            self.connection_status.emit(False, f"Erro ao abrir {self.port}: {exc}")
            return

        while self._running and self._serial and self._serial.is_open:
            try:
                # 1. Envio prioritário de comandos pendentes (ex: CMD:ESTOP, CMD:START)
                while self._tx_queue:
                    cmd = self._tx_queue.pop(0)
                    self._serial.write(cmd.encode("utf-8"))
                    self._serial.flush()

                # 2. Leitura de linha CSV do ESP32-S3
                if self._serial.in_waiting > 0:
                    raw_bytes = self._serial.readline()
                    line = raw_bytes.decode("utf-8", errors="ignore").strip()
                    if line:
                        parsed = self._parse_csv_packet(line)
                        if parsed is not None:
                            self.telemetry_received.emit(parsed)
                else:
                    self.msleep(2)  # Evita 100% de uso de CPU quando buffer está vazio

            except serial.SerialException as exc:
                self.connection_status.emit(False, f"Perda de conexão serial: {exc}")
                break
            except Exception:
                continue

        if self._serial and self._serial.is_open:
            self._serial.close()
        self.connection_status.emit(False, "Desconectado")

    @staticmethod
    def _parse_csv_packet(line: str) -> Optional[RobotTelemetry]:
        """
        Formato esperado:
        J1,J2,J3,J4,J5,J6,GARRA_PCT,DIST_VL53L0X,CORRENTE_INA219,CODIGO_ESTADO
        """
        parts = line.split(",")
        if len(parts) != 10:
            return None
        try:
            return RobotTelemetry(
                j1=float(parts[0]),
                j2=float(parts[1]),
                j3=float(parts[2]),
                j4=float(parts[3]),
                j5=float(parts[4]),
                j6=float(parts[5]),
                gripper_pct=float(parts[6]),
                dist_mm=float(parts[7]),
                current_ma=float(parts[8]),
                status_code=int(float(parts[9]))
            )
        except ValueError:
            return None


# ==============================================================================
# 5. SIMULADOR OFFLINE (DEMO MODE)
# ==============================================================================

class DemoSimulator(QObject):
    """
    Gera trajetórias senoidais suaves para os 6 eixos e telemetria sintética
    quando o hardware físico ESP32-S3 não está conectado.
    """
    telemetry_generated = Signal(RobotTelemetry)

    def __init__(self):
        super().__init__()
        self.timer = QTimer(self)
        self.timer.setInterval(16)  # ~60 Hz
        self.timer.timeout.connect(self._step)
        self._t0 = time.perf_counter()
        self._estop_active = False
        self._running_state = False

    def start(self):
        self._t0 = time.perf_counter()
        self._estop_active = False
        self._running_state = True
        self.timer.start()

    def stop(self):
        self.timer.stop()

    def trigger_start(self):
        self._estop_active = False
        self._running_state = True

    def trigger_estop(self):
        self._estop_active = True
        self._running_state = False

    def _step(self):
        t = time.perf_counter() - self._t0

        if self._estop_active:
            status = 99
            speed = 0.0
        elif not self._running_state:
            status = 0
            speed = 0.0
        else:
            speed = 1.0
            # Alterna periodicamente entre Operacional (1) e Alerta (2) para demonstração
            status = 2 if (int(t) % 12 in (9, 10)) else 1

        phase = t * speed
        j1 = 55.0 * math.sin(0.6 * phase)
        j2 = 30.0 * math.sin(0.8 * phase) - 10.0
        j3 = 45.0 * math.cos(0.7 * phase) + 25.0
        j4 = 80.0 * math.sin(1.1 * phase)
        j5 = 35.0 * math.cos(0.9 * phase)
        j6 = 120.0 * math.sin(0.5 * phase)
        gripper = 50.0 + 50.0 * math.sin(1.4 * phase)

        # Sensores simulados com ruído realista
        noise_d = np.random.normal(0, 1.8)
        noise_i = np.random.normal(0, 12.0)
        dist_mm = max(20.0, 180.0 + 95.0 * math.cos(0.8 * phase) + noise_d)
        current_ma = max(80.0, 420.0 + 260.0 * abs(math.sin(0.8 * phase)) + (350.0 if status == 2 else 0.0) + noise_i)

        pkt = RobotTelemetry(
            j1=j1, j2=j2, j3=j3, j4=j4, j5=j5, j6=j6,
            gripper_pct=gripper,
            dist_mm=dist_mm,
            current_ma=current_ma,
            status_code=status
        )
        self.telemetry_generated.emit(pkt)


# ==============================================================================
# 6. JANELA PRINCIPAL (DASHBOARD DE ENGENHARIA)
# ==============================================================================

class MagniBotDashboard(QMainWindow):
    MAX_HISTORY = 250  # Número de pontos nos gráficos de telemetria

    def __init__(self):
        super().__init__()
        self.setWindowTitle("MagniBot 6-DOF | Digital Twin & Telemetry Workstation")
        self.resize(1440, 880)

        self.serial_worker: Optional[SerialWorker] = None
        self.demo_sim = DemoSimulator()
        self.demo_sim.telemetry_generated.connect(self.on_telemetry_update)

        self.latest_telemetry = RobotTelemetry()
        self._dirty_3d = False

        # Buffers circulares para gráficos em tempo real
        self.dist_history = deque([0.0] * self.MAX_HISTORY, maxlen=self.MAX_HISTORY)
        self.curr_history = deque([0.0] * self.MAX_HISTORY, maxlen=self.MAX_HISTORY)

        self._apply_dark_theme()
        self._init_ui()
        self._refresh_com_ports()

        # Timer dedicado de renderização a 60 FPS (16 ms) desacoplado da Serial
        self.render_timer = QTimer(self)
        self.render_timer.setInterval(16)
        self.render_timer.timeout.connect(self._render_tick)
        self.render_timer.start()

    def _apply_dark_theme(self):
        """Aplica tema escuro industrial de alto contraste."""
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
                padding: 6px 12px;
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

        # --- BARRA SUPERIOR DE CONEXÃO E CONTROLE ---
        top_bar = self._build_top_control_bar()
        root_layout.addWidget(top_bar)

        # --- ÁREA PRINCIPAL DIVIDIDA (ESQUERDA: 3D | DIREITA: TELEMETRIA) ---
        splitter = QSplitter(Qt.Horizontal)

        # Painel Esquerdo: Gêmeo Digital 3D OpenGL
        left_container = QGroupBox("GÊMEO DIGITAL 3D — CINEMÁTICA DIRETA EM TEMPO REAL (6 DOF + GARRA)")
        left_layout = QVBoxLayout(left_container)
        self.viewport_3d = MagniBot3DWidget()
        left_layout.addWidget(self.viewport_3d)

        # Barra de dicas da câmera 3D
        cam_hint = QLabel(
            "Controles 3D: Botão Esquerdo (Orbitar) | Scroll (Zoom) | Botão Central/Shift+Arrastar (Pan) | "
            f"Suporte STL: {'ATIVO (pasta ./models)' if HAS_STL else 'INDISPONÍVEL (Modo Procedural)'}"
        )
        cam_hint.setStyleSheet("color: #64748b; font-size: 11px;")
        left_layout.addWidget(cam_hint)

        # Painel Direito: Telemetria Numérica e Gráficos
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
        layout.setContentsMargins(12, 8, 12, 8)

        # Título / Branding
        title = QLabel("MAGNIBOT // DIGITAL TWIN")
        title.setStyleSheet("font-size: 16px; font-weight: bold; color: #00b4d8; letter-spacing: 1px;")
        layout.addWidget(title)

        layout.addSpacing(15)

        # Seletor de Porta COM
        layout.addWidget(QLabel("Porta ESP32-S3:"))
        self.combo_ports = QComboBox()
        self.combo_ports.setMinimumWidth(160)
        layout.addWidget(self.combo_ports)

        btn_refresh = QPushButton("↻")
        btn_refresh.setToolTip("Atualizar portas COM")
        btn_refresh.setFixedWidth(36)
        btn_refresh.clicked.connect(self._refresh_com_ports)
        layout.addWidget(btn_refresh)

        self.btn_connect = QPushButton("Conectar (115200)")
        self.btn_connect.setStyleSheet("background-color: #023e8a; font-weight: bold;")
        self.btn_connect.clicked.connect(self._toggle_serial_connection)
        layout.addWidget(self.btn_connect)

        # Checkbox Modo Simulação (Demo)
        self.chk_demo = QCheckBox("Modo Simulação (Demo)")
        self.chk_demo.setStyleSheet("font-weight: bold; color: #38bdf8; margin-left: 10px;")
        self.chk_demo.toggled.connect(self._toggle_demo_mode)
        layout.addWidget(self.chk_demo)

        layout.addStretch()

        # Botão START / RUN
        self.btn_start = QPushButton("▶ START / RUN")
        self.btn_start.setMinimumHeight(38)
        self.btn_start.setStyleSheet("""
            QPushButton {
                background-color: #15803d;
                border: 1px solid #22c55e;
                color: #ffffff;
                font-weight: bold;
                padding: 0 18px;
            }
            QPushButton:hover { background-color: #16a34a; }
        """)
        self.btn_start.clicked.connect(self._send_start_command)
        layout.addWidget(self.btn_start)

        # Botão PARADA DE EMERGÊNCIA (E-STOP)
        self.btn_estop = QPushButton("🛑 E-STOP (EMERGÊNCIA)")
        self.btn_estop.setMinimumHeight(38)
        self.btn_estop.setStyleSheet("""
            QPushButton {
                background-color: #b91c1c;
                border: 2px solid #ff4d6d;
                color: #ffffff;
                font-weight: bold;
                font-size: 13px;
                padding: 0 20px;
            }
            QPushButton:hover { background-color: #dc2626; }
        """)
        self.btn_estop.clicked.connect(self._send_estop_command)
        layout.addWidget(self.btn_estop)

        return bar

    def _build_telemetry_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        # 1. Indicador de Estado do Controlador (LED Virtual Dinâmico)
        status_group = QGroupBox("ESTADO DO CONTROLADOR (ESP32-S3)")
        status_layout = QHBoxLayout(status_group)

        self.led_indicator = QLabel()
        self.led_indicator.setFixedSize(26, 26)
        self.lbl_status_text = QLabel("IDLE / AGUARDANDO")
        self.lbl_status_text.setStyleSheet("font-size: 15px; font-weight: bold;")

        self.lbl_conn_info = QLabel("Desconectado")
        self.lbl_conn_info.setStyleSheet("color: #94a3b8; font-size: 12px;")

        status_layout.addWidget(self.led_indicator)
        status_layout.addWidget(self.lbl_status_text)
        status_layout.addStretch()
        status_layout.addWidget(self.lbl_conn_info)
        self._update_status_led(0)
        layout.addWidget(status_group)

        # 2. Coordenadas Angulares das Juntas (J1 a J6)
        joints_group = QGroupBox("REFERÊNCIA ANGULAR DAS JUNTAS (PWM / CINEMÁTICA)")
        joints_grid = QGridLayout(joints_group)
        joints_grid.setSpacing(8)

        self.joint_labels: List[QLabel] = []
        joint_names = [
            "J1 (Base Yaw)", "J2 (Ombro Pitch)", "J3 (Cotovelo Pitch)",
            "J4 (Punho Roll)", "J5 (Punho Pitch)", "J6 (Flange Roll)"
        ]

        for idx, name in enumerate(joint_names):
            card = QFrame()
            card.setStyleSheet("background-color: #1e232d; border: 1px solid #2e3644; border-radius: 5px;")
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(10, 6, 10, 6)

            lbl_name = QLabel(name)
            lbl_name.setStyleSheet("color: #94a3b8; font-size: 11px;")

            lbl_val = QLabel("0.00°")
            lbl_val.setStyleSheet("color: #38bdf8; font-size: 18px; font-weight: bold; font-family: 'Consolas', monospace;")

            card_layout.addWidget(lbl_name)
            card_layout.addWidget(lbl_val)
            self.joint_labels.append(lbl_val)

            row, col = divmod(idx, 3)
            joints_grid.addWidget(card, row, col)

        layout.addWidget(joints_group)

        # 3. Barra de Abertura da Garra (0% a 100%)
        gripper_group = QGroupBox("ATUADOR EFETUADOR — ABERTURA DA GARRA")
        gripper_layout = QHBoxLayout(gripper_group)
        self.prog_gripper = QProgressBar()
        self.prog_gripper.setRange(0, 100)
        self.prog_gripper.setValue(0)
        self.prog_gripper.setFormat("%p% Aberta")
        gripper_layout.addWidget(self.prog_gripper)
        layout.addWidget(gripper_group)

        # 4. Gráficos Contínuos de Telemetria (VL53L0X & INA219)
        pg.setConfigOptions(antialias=True)

        # Gráfico VL53L0X (Distância ToF em mm)
        tof_group = QGroupBox("SENSOR ÓPTICO ToF (VL53L0X) — DISTÂNCIA")
        tof_layout = QVBoxLayout(tof_group)
        self.lbl_dist_val = QLabel("0.0 mm")
        self.lbl_dist_val.setStyleSheet("color: #00e676; font-size: 18px; font-weight: bold; font-family: 'Consolas';")
        tof_layout.addWidget(self.lbl_dist_val, alignment=Qt.AlignRight)

        self.plot_dist = pg.PlotWidget()
        self.plot_dist.setBackground("#12151a")
        self.plot_dist.showGrid(x=True, y=True, alpha=0.2)
        self.plot_dist.setLabel("left", "Distância", units="mm")
        self.curve_dist = self.plot_dist.plot(pen=pg.mkPen(color="#00e676", width=2))
        tof_layout.addWidget(self.plot_dist)
        layout.addWidget(tof_group, stretch=1)

        # Gráfico INA219 (Corrente / Torque em mA)
        curr_group = QGroupBox("SENSOR DE POTÊNCIA (INA219) — CORRENTE / TORQUE")
        curr_layout = QVBoxLayout(curr_group)
        self.lbl_curr_val = QLabel("0.0 mA")
        self.lbl_curr_val.setStyleSheet("color: #ffab00; font-size: 18px; font-weight: bold; font-family: 'Consolas';")
        curr_layout.addWidget(self.lbl_curr_val, alignment=Qt.AlignRight)

        self.plot_curr = pg.PlotWidget()
        self.plot_curr.setBackground("#12151a")
        self.plot_curr.showGrid(x=True, y=True, alpha=0.2)
        self.plot_curr.setLabel("left", "Corrente", units="mA")
        self.curve_curr = self.plot_curr.plot(pen=pg.mkPen(color="#ffab00", width=2))
        curr_layout.addWidget(self.plot_curr)
        layout.addWidget(curr_group, stretch=1)

        return panel

    # --------------------------------------------------------------------------
    # GERENCIAMENTO DE CONEXÃO SERIAL E MODO DEMO
    # --------------------------------------------------------------------------

    def _refresh_com_ports(self):
        self.combo_ports.clear()
        ports = serial.tools.list_ports.comports()
        for p in ports:
            self.combo_ports.addItem(f"{p.device} - {p.description}", p.device)
        if self.combo_ports.count() == 0:
            self.combo_ports.addItem("Nenhuma porta encontrada", "")

    def _toggle_serial_connection(self):
        if self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.stop()
            self.serial_worker = None
            self.btn_connect.setText("Conectar (115200)")
            return

        port = self.combo_ports.currentData()
        if not port:
            QMessageBox.warning(self, "Porta Inválida", "Selecione uma porta COM válida do ESP32-S3.")
            return

        # Desativa modo demo se estiver ativo
        if self.chk_demo.isChecked():
            self.chk_demo.setChecked(False)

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
            self.btn_connect.setText("Conectar (115200)")
            self.btn_connect.setStyleSheet("background-color: #023e8a; font-weight: bold;")

    def _toggle_demo_mode(self, enabled: bool):
        if enabled:
            if self.serial_worker and self.serial_worker.isRunning():
                self.serial_worker.stop()
                self.serial_worker = None
            self.lbl_conn_info.setText("Modo Simulação Offline Ativo (60 Hz)")
            self.demo_sim.start()
        else:
            self.demo_sim.stop()
            self.lbl_conn_info.setText("Desconectado")
            self._update_status_led(0)

    # --------------------------------------------------------------------------
    # COMANDOS BIDIRECIONAIS PARA O ESP32-S3
    # --------------------------------------------------------------------------

    def _send_start_command(self):
        if self.chk_demo.isChecked():
            self.demo_sim.trigger_start()
        elif self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.send_command("CMD:START")

    def _send_estop_command(self):
        # Prioridade máxima: envia E-STOP e força estado visual imediato
        if self.chk_demo.isChecked():
            self.demo_sim.trigger_estop()
        elif self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.send_command("CMD:ESTOP")

        self.latest_telemetry.status_code = 99
        self._update_status_led(99)

    # --------------------------------------------------------------------------
    # ATUALIZAÇÃO DE TELEMETRIA E LOOP DE RENDERIZAÇÃO A 60 FPS
    # --------------------------------------------------------------------------

    def on_telemetry_update(self, data: RobotTelemetry):
        """Recebe novos pacotes da Thread Serial ou Simulador sem bloquear a UI."""
        self.latest_telemetry = data
        self.dist_history.append(data.dist_mm)
        self.curr_history.append(data.current_ma)
        self._dirty_3d = True

    def _render_tick(self):
        """Executado a cada 16 ms (~60 FPS) para atualizar OpenGL e Widgets."""
        if not self._dirty_3d:
            return
        self._dirty_3d = False

        t = self.latest_telemetry

        # 1. Atualiza Cinemática 3D
        self.viewport_3d.update_kinematics(t)

        # 2. Atualiza Displays Numéricos das Juntas
        angles = (t.j1, t.j2, t.j3, t.j4, t.j5, t.j6)
        for lbl, ang in zip(self.joint_labels, angles):
            lbl.setText(f"{ang:+06.2f}°")

        # 3. Atualiza Garra, Sensores e Gráficos
        self.prog_gripper.setValue(int(round(max(0.0, min(100.0, t.gripper_pct)))))
        self.lbl_dist_val.setText(f"{t.dist_mm:06.1f} mm")
        self.lbl_curr_val.setText(f"{t.current_ma:06.1f} mA")

        self.curve_dist.setData(self.dist_history)
        self.curve_curr.setData(self.curr_history)

        # 4. Atualiza LED Virtual Dinâmico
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
        self.demo_sim.stop()
        if self.serial_worker and self.serial_worker.isRunning():
            self.serial_worker.stop()
        event.accept()


# ==============================================================================
# PONTO DE ENTRADA DA APLICAÇÃO
# ==============================================================================

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MagniBotDashboard()
    window.show()
    sys.exit(app.exec())