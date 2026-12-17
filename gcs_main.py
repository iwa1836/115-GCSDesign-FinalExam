"""
GCSPA - Ground Control Station Python Backend (DroneKit TCP + PySide6)

Single-file backend binding `gcspa_ui.ui` to a real UAV over TCP using DroneKit.
Classes are separated into:
  1. TelemetryData               - Shared state container for UAV telemetry & status
  2. GCSUIElements               - Typed references to all widgets in gcspa_ui.ui
  3. DroneKitTelemetryProvider   - Background DroneKit TCP connection & MAVLink listeners
  4. PFDViewBoxWidget            - Proportional ViewBox PFD (animated horizon, pitch, roll, HSI)
  5. NDMapWidget                 - Slippy-tile Web Mercator map (heading-up, trail, mission)
  6. NDCompassViewBoxWidget      - Proportional ViewBox ND compass overlay
  7. GCSUIUpdater                - Updates PFD/ND widgets, HUD, FCS, and telemetry readouts
  8. DroneKitCommandController   - Handles button/input actions via DroneKit & TODO stubs
  9. GCSMainWindow               - Loads UI/assets, wires ViewBox overlays, timers, and lifecycle
"""

from __future__ import annotations

import math
import os
import re
import ssl
import sys
import threading
import urllib.request
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Deque, Dict, List, Optional, Tuple

from PySide6.QtCore import QEvent, QFile, QObject, QPointF, QRectF, Qt, QTimer, Signal
# Compiled Qt resource module (run: pyside6-rcc resources.qrc -o resources_rc.py)
try:
    import resources_rc  # noqa: F401
except ImportError:
    print("[Resources] 'resources_rc.py' not found. Run: pyside6-rcc resources.qrc -o resources_rc.py")

from PySide6.QtGui import (
    QColor,
    QFont,
    QIcon,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
    QTransform,
    QWheelEvent,
)
from PySide6.QtUiTools import QUiLoader
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QLabel,
    QLineEdit,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QWidget,
)

try:
    from dronekit import Command, LocationGlobalRelative, Vehicle, VehicleMode, connect
    from pymavlink import mavutil
except ImportError as exc:
    raise ImportError(
        "dronekit and pymavlink are required. Install with: pip install dronekit pymavlink"
    ) from exc


# ==============================================================================
# 1. TELEMETRY DATA MODEL
# ==============================================================================
@dataclass
class WaypointItem:
    index: int
    name: str
    lat: float
    lon: float
    alt: float
    speed: float = 0.0
    remarks: str = ""


@dataclass
class TelemetryData:
    # Connection & Timing
    connected: bool = False
    mission_time_str: str = "0000/00/00T00:00:00.000Z"

    # Attitude & Heading (degrees)
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    heading_deg: float = 0.0

    # Speeds & Altitudes
    airspeed_ms: float = 0.0
    groundspeed_ms: float = 0.0
    vertical_speed_ms: float = 0.0
    track_deg: float = 0.0
    baro_alt_m: float = 0.0
    gps_alt_m: float = 0.0
    gnd_alt_m: float = 0.0

    # Wind
    wind_speed_ms: float = 0.0
    wind_dir_deg: float = 0.0

    # Mode, State & Health
    uav_mode: str = "NO LINK"
    armed: bool = False
    is_armable: bool = False
    ekf_ok: bool = False
    vibe_ok: bool = True
    system_state: str = "UNKNOWN"
    system_message: str = ""
    vehicle_type: str = "UNKNOWN"
    vehicle_type_display: str = "UNKNOWN"
    frame_type_code: Optional[int] = None
    is_multirotor: bool = False

    # Navigation & GPS
    lat: float = 0.0
    lon: float = 0.0
    home_lat: float = 0.0
    home_lon: float = 0.0
    uav_dist_m: float = 0.0
    uav_bear_deg: float = 0.0
    gps_hdop_m: float = 0.0
    gps_sats: int = 0
    target_wp: int = 0
    wp_dist_m: float = 0.0
    wp_bear_deg: float = 0.0

    # Power, GPS Fix & Link
    batt_voltage_v: float = 0.0
    batt_current_a: float = 0.0
    batt_level_pct: int = 0
    power_draw_w: float = 0.0
    gps_fix_type: int = 0
    last_heartbeat_s: float = -1.0

    # Flight Control Surfaces (-1.0 to +1.0 normalized; throttle 0.0 to 1.0)
    aileron_left: float = 0.0
    aileron_right: float = 0.0
    throttle_left: float = 0.0
    throttle_right: float = 0.0
    elevator_left: float = 0.0
    elevator_right: float = 0.0
    rudder: float = 0.0

    # Mission Waypoints & Trail
    waypoints: List[WaypointItem] = field(default_factory=list)
    trail: List[Tuple[float, float]] = field(default_factory=list)


# ==============================================================================
# 2. UI ELEMENTS CONTAINER
# ==============================================================================
class GCSUIElements:
    """Exposes all interactive and animated widgets from gcspa_ui.ui."""

    def __init__(self, root: QWidget) -> None:
        self.root = root

        # Top Toolbar
        self.MissionTime_Lbl: QLabel = self._find(QLabel, "MissionTime_Lbl")
        self.ConnectionStatus_Border: QLabel = self._find(QLabel, "ConnectionStatus_Border")
        self.IPAddress_LineEdit: QLineEdit = self._find(QLineEdit, "IPAddress_LineEdit")
        self.Port_LineEdit: QLineEdit = self._find(QLineEdit, "Port_LineEdit")
        self.ConnectTCP_Btn: QPushButton = self._find(QPushButton, "ConnectTCP_Btn")

        # PFD Containers & Graphics
        self.pfdFrame: QFrame = self._find(QFrame, "pfdFrame")
        self.pfdGraphicsLayer: QWidget = self._find(QWidget, "pfdGraphicsLayer")
        self.pfdHsiCenterLayer: QWidget = self._find(QWidget, "pfdHsiCenterLayer")
        self.pfdHudOverlay: QWidget = self._find(QWidget, "pfdHudOverlay")
        self.PFDPitch_Img: QLabel = self._find(QLabel, "PFDPitch_Img")
        self.PFDRoll_Img: QLabel = self._find(QLabel, "PFDRoll_Img")
        self.PFDRollDial_Img: QLabel = self._find(QLabel, "PFDRollDial_Img")
        self.PFDCrosshair_Img: QLabel = self._find(QLabel, "PFDCrosshair_Img")
        self.PFDHSI_Img: QLabel = self._find(QLabel, "PFDHSI_Img")
        self.PFDHSITrackDial_Img: QLabel = self._find(QLabel, "PFDHSITrackDial_Img")
        self.PFDHSIDial_Img: QLabel = self._find(QLabel, "PFDHSIDial_Img")
        self.PFDHSINumber_Lbl: QLabel = self._find(QLabel, "PFDHSINumber_Lbl")
        self.PFDTrackNumber_Lbl: QLabel = self._find(QLabel, "PFDTrackNumber_Lbl")

        # PFD HUD Labels
        self.PFDAirspeed_Lbl: QLabel = self._find(QLabel, "PFDAirspeed_Lbl")
        self.PFDGroundspeed_Lbl: QLabel = self._find(QLabel, "PFDGroundspeed_Lbl")
        self.PFDVerticalSpeed_Lbl: QLabel = self._find(QLabel, "PFDVerticalSpeed_Lbl")
        self.PFDPressAltitude_Lbl: QLabel = self._find(QLabel, "PFDPressAltitude_Lbl")
        self.PFDGPSAltitude_Lbl: QLabel = self._find(QLabel, "PFDGPSAltitude_Lbl")
        self.PFDGNDAltitude_Lbl: QLabel = self._find(QLabel, "PFDGNDAltitude_Lbl")
        self.PFDWindSpeed_Lbl: QLabel = self._find(QLabel, "PFDWindSpeed_Lbl")
        self.PFDWindDirection_Lbl: QLabel = self._find(QLabel, "PFDWindDirection_Lbl")
        self.PFDUAVMode_Lbl: QLabel = self._find(QLabel, "PFDUAVMode_Lbl")
        self.PFDUAVState_Lbl: QLabel = self._find(QLabel, "PFDUAVState_Lbl")

        # PFD Health & System Status
        self.ReadyToArm_Lbl: QLabel = self._find(QLabel, "ReadyToArm_Lbl")
        self.EKFStatus_Lbl: QLabel = self._find(QLabel, "EKFStatus_Lbl")
        self.VibeStatus_Lbl: QLabel = self._find(QLabel, "VibeStatus_Lbl")
        self.SystemMessage_Lbl: QLabel = self._find(QLabel, "SystemMessage_Lbl")

        # PFD Flight Control Surfaces (FCS)
        self.lblFcsAilL: QLabel = self._find(QLabel, "lblFcsAilL")
        self.lblFcsAilR: QLabel = self._find(QLabel, "lblFcsAilR")
        self.lblFcsThr: QLabel = self._find(QLabel, "lblFcsThr")
        self.lblFcsEleL: QLabel = self._find(QLabel, "lblFcsEleL")
        self.lblFcsEleR: QLabel = self._find(QLabel, "lblFcsEleR")
        self.lblFcsRud: QLabel = self._find(QLabel, "lblFcsRud")
        self.PFDFCSBG_Img: QLabel = self._find(QLabel, "PFDFCSBG_Img")
        self.PFDFCSAileronLeft_Img: QLabel = self._find(QLabel, "PFDFCSAileronLeft_Img")
        self.PFDFCSAileronRight_Img: QLabel = self._find(QLabel, "PFDFCSAileronRight_Img")
        self.PFDFCSThrottleLeft_Img: QLabel = self._find(QLabel, "PFDFCSThrottleLeft_Img")
        self.PFDFCSThrottleRight_Img: QLabel = self._find(QLabel, "PFDFCSThrottleRight_Img")
        self.PFDFCSElevatorLeft_Img: QLabel = self._find(QLabel, "PFDFCSElevatorLeft_Img")
        self.PFDFCSElevatorRight_Img: QLabel = self._find(QLabel, "PFDFCSElevatorRight_Img")
        self.PFDFCSRudder_Img: QLabel = self._find(QLabel, "PFDFCSRudder_Img")

        # Navigation Display (ND)
        self.mapFrame: QFrame = self._find(QFrame, "mapFrame")
        self.NDMap: QWidget = self._find(QWidget, "NDMap")
        self.ndCompassLayer: QWidget = self._find(QWidget, "ndCompassLayer")
        self.mapHudOverlay: QWidget = self._find(QWidget, "mapHudOverlay")
        self.NDHSI_Img: QLabel = self._find(QLabel, "NDHSI_Img")
        self.NDHSITrackDial_Img: QLabel = self._find(QLabel, "NDHSITrackDial_Img")
        self.NDHSIWindDial_Img: QLabel = self._find(QLabel, "NDHSIWindDial_Img")
        self.NDHSICrosshair_Img: QLabel = self._find(QLabel, "NDHSICrosshair_Img")
        self.NDHSINumber_Lbl: QLabel = self._find(QLabel, "NDHSINumber_Lbl")
        self.NDUAVDist_Lbl: QLabel = self._find(QLabel, "NDUAVDist_Lbl")
        self.NDUAVBear_Lbl: QLabel = self._find(QLabel, "NDUAVBear_Lbl")
        self.NDGPSHDOP_Lbl: QLabel = self._find(QLabel, "NDGPSHDOP_Lbl")
        self.NDSatNum_Lbl: QLabel = self._find(QLabel, "NDSatNum_Lbl")
        self.NDTGTWP_Lbl: QLabel = self._find(QLabel, "NDTGTWP_Lbl")
        self.NDWPDist_Lbl: QLabel = self._find(QLabel, "NDWPDist_Lbl")
        self.NDWPBear_Lbl: QLabel = self._find(QLabel, "NDWPBear_Lbl")
        self.NDZoomOut_Btn: QPushButton = self._find(QPushButton, "NDZoomOut_Btn")
        self.NDZoomIn_Btn: QPushButton = self._find(QPushButton, "NDZoomIn_Btn")
        self.NDMapStyle_ComboBox: QComboBox = self._find(QComboBox, "NDMapStyle_ComboBox")

        # Bottom Left Telemetry Readouts (Battery -> Power -> GPS Fix -> System State -> Heartbeat -> Vehicle Type)
        self.BatteryStatus_ProgBar: QProgressBar = self._find(QProgressBar, "BatteryStatus_ProgBar")
        self.BatteryStatus_Lbl: QLabel = self._find(QLabel, "BatteryStatus_Lbl")
        self.PowerDraw_Lbl: QLabel = self._find(QLabel, "PowerDraw_Lbl")
        self.GPSFixType_Lbl: QLabel = self._find(QLabel, "GPSFixType_Lbl")
        self.SystemState_Lbl: QLabel = self._find(QLabel, "SystemState_Lbl")
        self.LinkHeartbeat_Lbl: QLabel = self._find(QLabel, "LinkHeartbeat_Lbl")
        self.VehicleType_Lbl: QLabel = self._find(QLabel, "VehicleType_Lbl")

        # Autopilot Guided Inputs
        self.AP_Airspeed_IntUpDn: QDoubleSpinBox = self._find(QDoubleSpinBox, "AP_Airspeed_IntUpDn")
        self.AP_Airspeed_CheckBox: QCheckBox = self._find(QCheckBox, "AP_Airspeed_CheckBox")
        self.AP_Heading_IntUpDn: QDoubleSpinBox = self._find(QDoubleSpinBox, "AP_Heading_IntUpDn")
        self.AP_Heading_CheckBox: QCheckBox = self._find(QCheckBox, "AP_Heading_CheckBox")
        self.AP_Altitude_IntUpDn: QDoubleSpinBox = self._find(QDoubleSpinBox, "AP_Altitude_IntUpDn")
        self.AP_Altitude_CheckBox: QCheckBox = self._find(QCheckBox, "AP_Altitude_CheckBox")
        self.AP_Latitude_DecUpDn: QDoubleSpinBox = self._find(QDoubleSpinBox, "AP_Latitude_DecUpDn")
        self.AP_Coordinate_CheckBox: QCheckBox = self._find(QCheckBox, "AP_Coordinate_CheckBox")
        self.AP_Longitude_DecUpDn: QDoubleSpinBox = self._find(QDoubleSpinBox, "AP_Longitude_DecUpDn")

        # Flight & Mission Controls
        self.FlightMode_ComboBox: QComboBox = self._find(QComboBox, "FlightMode_ComboBox")
        self.Set_FlightMode_Btn: QPushButton = self._find(QPushButton, "Set_FlightMode_Btn")
        self.Set_TargetWP_IntUpDn: QSpinBox = self._find(QSpinBox, "Set_TargetWP_IntUpDn")
        self.Set_TargetWP_Btn: QPushButton = self._find(QPushButton, "Set_TargetWP_Btn")
        self.ToggleArm_Btn: QPushButton = self._find(QPushButton, "ToggleArm_Btn")
        self.MissionRead_Btn: QPushButton = self._find(QPushButton, "MissionRead_Btn")
        self.TakeOff_Btn: QPushButton = self._find(QPushButton, "TakeOff_Btn")
        self.RTL_Btn: QPushButton = self._find(QPushButton, "RTL_Btn")
        self.RebootFC_Btn: QPushButton = self._find(QPushButton, "RebootFC_Btn")
        self.Land_Btn: QPushButton = self._find(QPushButton, "Land_Btn")

        # Mission Table & Status Bar
        self.FPMonitoring_DataGrid: QTableWidget = self._find(QTableWidget, "FPMonitoring_DataGrid")
        self.RCPAConnectionStatus_Lbl: QLabel = self._find(QLabel, "RCPAConnectionStatus_Lbl")

    def _find(self, cls, name: str):
        widget = self.root.findChild(cls, name)
        if widget is None:
            raise LookupError(f"Widget '{name}' ({cls.__name__}) not found in gcspa_ui.ui")
        return widget


# ==============================================================================
# 3. DRONEKIT TCP TELEMETRY PROVIDER
# ==============================================================================
class DroneKitTelemetryProvider(QObject):
    """Manages DroneKit TCP connection and streams vehicle telemetry into TelemetryData."""

    connection_changed = Signal(bool, str)
    status_message = Signal(str)
    mission_loaded = Signal(list)
    modes_available = Signal(list, str)

    def __init__(self) -> None:
        super().__init__()
        self.vehicle: Optional[Vehicle] = None
        self.data = TelemetryData()
        self._lock = threading.Lock()
        self._connecting = False
        self._trail: Deque[Tuple[float, float]] = deque(maxlen=600)

    def connect_tcp(self, ip: str, port: int) -> None:
        """Connects to a UAV via DroneKit TCP in a background thread."""
        if self._connecting or self.vehicle is not None:
            print("[DroneKit] Already connected or connection in progress.")
            return

        conn_str = f"tcp:{ip}:{port}"
        self._connecting = True
        self.connection_changed.emit(False, f"Connecting to {conn_str}...")
        print(f"[DroneKit] Connecting to {conn_str} ...")

        def _worker() -> None:
            try:
                vehicle = connect(conn_str, wait_ready=True, timeout=30)
                self.vehicle = vehicle
                self._register_listeners(vehicle)
                with self._lock:
                    self.data.connected = True
                    self._trail.clear()
                    self.data.trail.clear()
                self._detect_frame_type(vehicle)
                modes, current_mode = self._get_available_modes(vehicle)
                self.modes_available.emit(modes, current_mode)
                self.connection_changed.emit(True, f"Connected ({conn_str})")
                print(f"[DroneKit] Connected to {conn_str} | Modes: {len(modes)} | Frame: {self.data.vehicle_type_display}")
            except Exception as exc:
                self.vehicle = None
                with self._lock:
                    self.data.connected = False
                self.connection_changed.emit(False, f"Connection Failed: {exc}")
                print(f"[DroneKit] Connection error: {exc}")
            finally:
                self._connecting = False

        threading.Thread(target=_worker, daemon=True).start()

    def disconnect_tcp(self) -> None:
        """Closes the active DroneKit vehicle connection."""
        if self.vehicle is not None:
            try:
                self.vehicle.close()
            except Exception as exc:
                print(f"[DroneKit] Error closing vehicle: {exc}")
            self.vehicle = None

        with self._lock:
            self.data.connected = False
            self.data.uav_mode = "NO LINK"
            self.data.system_state = "UNKNOWN"
            self.data.vehicle_type_display = "UNKNOWN"
            self.data.frame_type_code = None
            self.data.last_heartbeat_s = -1.0
        self.connection_changed.emit(False, "Disconnected")
        print("[DroneKit] Disconnected.")

    def set_waypoints(self, waypoints: List[WaypointItem]) -> None:
        with self._lock:
            self.data.waypoints = list(waypoints)

    def clear_trail(self) -> None:
        with self._lock:
            self._trail.clear()
            self.data.trail.clear()

    def _detect_frame_type(self, vehicle: Vehicle) -> None:
        """Reads ArduCopter FRAME_TYPE parameter when available to refine motor mixing."""
        frame_labels = {
            0: "+",
            1: "X",
            2: "V",
            3: "H",
            4: "V-TAIL",
            5: "A-TAIL",
            10: "Y6B",
            11: "Y6F",
            12: "BF-X",
            13: "DJIX",
            14: "CW-X",
        }
        code: Optional[int] = None
        try:
            raw_ft = vehicle.parameters.get("FRAME_TYPE", None)
            if raw_ft is not None:
                code = int(raw_ft)
        except Exception:
            code = None

        with self._lock:
            self.data.frame_type_code = code
            if self.data.is_multirotor and code in frame_labels:
                self.data.vehicle_type_display = f"{self.data.vehicle_type} ({frame_labels[code]})"
            else:
                self.data.vehicle_type_display = self.data.vehicle_type

    def _get_available_modes(self, vehicle: Vehicle) -> Tuple[List[str], str]:
        """Extracts firmware flight modes from DroneKit _mode_mapping with safe fallbacks."""
        modes: List[str] = []
        try:
            mapping = vehicle._mode_mapping() if callable(getattr(vehicle, "_mode_mapping", None)) else getattr(vehicle, "_mode_mapping", None)
            if isinstance(mapping, dict) and mapping:
                modes = sorted(str(k) for k in mapping.keys())
        except Exception:
            modes = []

        if not modes:
            if self.data.is_multirotor:
                modes = ["STABILIZE", "ACRO", "ALT_HOLD", "AUTO", "GUIDED", "LOITER", "RTL", "LAND", "POSHOLD", "BRAKE"]
            else:
                modes = ["MANUAL", "FBWA", "FBWB", "CRUISE", "AUTO", "GUIDED", "RTL", "LOITER", "QHOVER", "QLOITER", "QLAND"]

        current = vehicle.mode.name if vehicle.mode and vehicle.mode.name else modes[0]
        return modes, current

    def _register_listeners(self, vehicle: Vehicle) -> None:
        """Attaches MAVLink message listeners for fields not exposed directly on Vehicle."""

        @vehicle.on_message("VFR_HUD")
        def _on_vfr_hud(self_v, name, msg) -> None:
            with self._lock:
                self.data.airspeed_ms = float(msg.airspeed)
                self.data.groundspeed_ms = float(msg.groundspeed)
                self.data.vertical_speed_ms = float(msg.climb)
                self.data.heading_deg = float(msg.heading)
                self.data.throttle_left = max(0.0, min(1.0, float(msg.throttle) / 100.0))
                self.data.throttle_right = self.data.throttle_left

        @vehicle.on_message("GLOBAL_POSITION_INT")
        def _on_global_pos(self_v, name, msg) -> None:
            vx = float(msg.vx) / 100.0
            vy = float(msg.vy) / 100.0
            if math.hypot(vx, vy) >= 0.5:
                with self._lock:
                    self.data.track_deg = (math.degrees(math.atan2(vy, vx)) + 360.0) % 360.0

        @vehicle.on_message("WIND")
        def _on_wind(self_v, name, msg) -> None:
            with self._lock:
                self.data.wind_dir_deg = float(msg.direction) % 360.0
                self.data.wind_speed_ms = float(msg.speed)

        @vehicle.on_message("HEARTBEAT")
        def _on_heartbeat(self_v, name, msg) -> None:
            # Ignore GCS/non-aircraft heartbeats
            mtype = int(msg.type)
            if mtype == mavutil.mavlink.MAV_TYPE_GCS:
                return
            type_names = {
                mavutil.mavlink.MAV_TYPE_FIXED_WING: ("FIXED WING", False),
                mavutil.mavlink.MAV_TYPE_QUADROTOR: ("QUADCOPTER", True),
                mavutil.mavlink.MAV_TYPE_HEXAROTOR: ("HEXACOPTER", True),
                mavutil.mavlink.MAV_TYPE_OCTOROTOR: ("OCTOCOPTER", True),
                mavutil.mavlink.MAV_TYPE_TRICOPTER: ("TRICOPTER", True),
                mavutil.mavlink.MAV_TYPE_HELICOPTER: ("HELICOPTER", True),
                mavutil.mavlink.MAV_TYPE_VTOL_QUADROTOR: ("VTOL QUAD", True),
                mavutil.mavlink.MAV_TYPE_GROUND_ROVER: ("ROVER", False),
            }
            label, is_multi = type_names.get(mtype, (f"TYPE {mtype}", False))
            with self._lock:
                self.data.vehicle_type = label
                self.data.is_multirotor = is_multi
                if is_multi and self.data.frame_type_code is not None:
                    ft_map = {0: "+", 1: "X", 2: "V", 3: "H", 4: "V-TAIL", 5: "A-TAIL", 12: "BF-X", 13: "DJIX", 14: "CW-X"}
                    suffix = f" ({ft_map[self.data.frame_type_code]})" if self.data.frame_type_code in ft_map else ""
                    self.data.vehicle_type_display = f"{label}{suffix}"
                else:
                    self.data.vehicle_type_display = label

        @vehicle.on_message("STATUSTEXT")
        def _on_statustext(self_v, name, msg) -> None:
            text = str(msg.text).strip()
            with self._lock:
                self.data.system_message = text
            self.status_message.emit(text)

        @vehicle.on_message("SERVO_OUTPUT_RAW")
        def _on_servo_raw(self_v, name, msg) -> None:
            def _norm_sym(pwm: int) -> float:
                return max(-1.0, min(1.0, (pwm - 1500) / 500.0)) if pwm > 0 else 0.0

            def _norm_thr(pwm: int) -> float:
                return max(0.0, min(1.0, (pwm - 1000) / 1000.0)) if pwm > 0 else 0.0

            with self._lock:
                if self.data.is_multirotor:
                    m1 = _norm_thr(msg.servo1_raw)
                    m2 = _norm_thr(msg.servo2_raw)
                    m3 = _norm_thr(msg.servo3_raw)
                    m4 = _norm_thr(msg.servo4_raw)
                    if self.data.frame_type_code == 0:
                        # Quad-+ (M1=Right/CCW, M2=Left/CCW, M3=Front/CW, M4=Rear/CW)
                        roll = max(-1.0, min(1.0, (m2 - m1) * 4.0))
                        pitch = max(-1.0, min(1.0, (m3 - m4) * 4.0))
                        yaw = max(-1.0, min(1.0, ((m1 + m2) - (m3 + m4)) * 2.0))
                    else:
                        # Quad-X default (M1=FR/CCW, M2=RL/CCW, M3=FL/CW, M4=RR/CW)
                        roll = max(-1.0, min(1.0, ((m2 + m3) - (m1 + m4)) * 2.0))
                        pitch = max(-1.0, min(1.0, ((m1 + m3) - (m2 + m4)) * 2.0))
                        yaw = max(-1.0, min(1.0, ((m1 + m2) - (m3 + m4)) * 2.0))
                    thr = (m1 + m2 + m3 + m4) / 4.0
                    self.data.aileron_left = roll
                    self.data.aileron_right = -roll
                    self.data.elevator_left = pitch
                    self.data.elevator_right = pitch
                    self.data.rudder = yaw
                    self.data.throttle_left = thr
                    self.data.throttle_right = thr
                else:
                    # Native fixed-wing control surface servos
                    self.data.aileron_left = _norm_sym(msg.servo1_raw)
                    self.data.aileron_right = -_norm_sym(msg.servo1_raw)
                    self.data.elevator_left = _norm_sym(msg.servo2_raw)
                    self.data.elevator_right = _norm_sym(msg.servo2_raw)
                    self.data.rudder = _norm_sym(msg.servo4_raw)

    def sample_telemetry(self) -> TelemetryData:
        """Reads current DroneKit vehicle attributes into a snapshot of TelemetryData."""
        v = self.vehicle
        with self._lock:
            self.data.mission_time_str = datetime.now(timezone.utc).strftime(
                "%Y/%m/%dT%H:%M:%S.%f"
            )[:-3] + "Z"

            if v is None:
                return TelemetryData(**self.data.__dict__)

            # Attitude (radians -> degrees)
            if v.attitude is not None:
                self.data.pitch_deg = math.degrees(v.attitude.pitch or 0.0)
                self.data.roll_deg = math.degrees(v.attitude.roll or 0.0)
                if self.data.heading_deg == 0.0 and v.heading is not None:
                    self.data.heading_deg = float(v.heading)

            # Location & Altitudes
            loc_rel = v.location.global_relative_frame
            loc_abs = v.location.global_frame
            if loc_rel is not None and loc_rel.lat is not None and loc_rel.lon is not None:
                self.data.lat = float(loc_rel.lat)
                self.data.lon = float(loc_rel.lon)
                self.data.gnd_alt_m = float(loc_rel.alt or 0.0)
                self.data.baro_alt_m = float(loc_rel.alt or 0.0)

                # Record trail point when valid GPS fix moves >= 1.5 m
                if abs(self.data.lat) > 1e-4 or abs(self.data.lon) > 1e-4:
                    if not self._trail:
                        self._trail.append((self.data.lat, self.data.lon))
                    else:
                        prev_lat, prev_lon = self._trail[-1]
                        d, _ = self._haversine(prev_lat, prev_lon, self.data.lat, self.data.lon)
                        if d >= 1.5:
                            self._trail.append((self.data.lat, self.data.lon))
                    self.data.trail = list(self._trail)

            if loc_abs is not None and loc_abs.alt is not None:
                self.data.gps_alt_m = float(loc_abs.alt)

            # Home distance & bearing
            if v.home_location is not None and loc_rel is not None and loc_rel.lat is not None:
                self.data.home_lat = float(v.home_location.lat)
                self.data.home_lon = float(v.home_location.lon)
                self.data.uav_dist_m, self.data.uav_bear_deg = self._haversine(
                    self.data.home_lat, self.data.home_lon, self.data.lat, self.data.lon
                )

            # GPS
            if v.gps_0 is not None:
                self.data.gps_hdop_m = float(v.gps_0.eph or 0) / 100.0
                self.data.gps_sats = int(v.gps_0.satellites_visible or 0)
                self.data.gps_fix_type = int(v.gps_0.fix_type or 0)

            # Mode, Arming, System State & Link Heartbeat
            self.data.uav_mode = v.mode.name if v.mode else "NO LINK"
            self.data.armed = bool(v.armed)
            self.data.is_armable = bool(v.is_armable)
            self.data.ekf_ok = bool(v.ekf_ok)
            self.data.system_state = (
                str(v.system_status.state) if v.system_status and v.system_status.state else "UNKNOWN"
            )
            self.data.last_heartbeat_s = (
                float(v.last_heartbeat) if v.last_heartbeat is not None else -1.0
            )

            # Target Waypoint distance & bearing
            if v.commands is not None:
                self.data.target_wp = int(v.commands.next or 0)
            if self.data.waypoints and (abs(self.data.lat) > 1e-4 or abs(self.data.lon) > 1e-4):
                tgt = next((w for w in self.data.waypoints if w.index == self.data.target_wp), None)
                if tgt is not None:
                    self.data.wp_dist_m, self.data.wp_bear_deg = self._haversine(
                        self.data.lat, self.data.lon, tgt.lat, tgt.lon
                    )

            # Battery & Power
            if v.battery is not None:
                self.data.batt_voltage_v = float(v.battery.voltage or 0.0)
                self.data.batt_current_a = float(v.battery.current or 0.0)
                self.data.batt_level_pct = int(v.battery.level or 0)
                self.data.power_draw_w = self.data.batt_voltage_v * self.data.batt_current_a

            return TelemetryData(**self.data.__dict__)

    @staticmethod
    def _haversine(lat1: float, lon1: float, lat2: float, lon2: float) -> Tuple[float, float]:
        """Returns (distance_meters, bearing_degrees) between two coordinates."""
        r = 6371000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlam = math.radians(lon2 - lon1)
        a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2) ** 2
        dist = 2 * r * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        y = math.sin(dlam) * math.cos(phi2)
        x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlam)
        bear = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
        return dist, bear


# ==============================================================================
# 4. PFD PROPORTIONAL VIEWBOX WIDGET (ANIMATED HORIZON + ATTITUDE + HSI)
# ==============================================================================
class PFDViewBoxWidget(QWidget):
    """Renders PFD sky/ground horizon, pitch ladder, roll dial, crosshair, and HSI.

    Scales proportionally like Avalonia's ViewBox (Uniform stretch) on resize.
    """

    DESIGN_W = 620.0
    DESIGN_H = 460.0
    CORNER_RADIUS = 16.0

    def __init__(self, parent: QWidget, pixmaps: Dict[str, QPixmap]) -> None:
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self.pixmaps = pixmaps

        # Live telemetry values
        self.pitch_deg = 0.0
        self.roll_deg = 0.0
        self.heading_deg = 0.0
        self.track_deg = 0.0
        self.groundspeed_ms = 0.0

    def set_state(self, data: TelemetryData) -> None:
        self.pitch_deg = data.pitch_deg
        self.roll_deg = data.roll_deg
        self.heading_deg = data.heading_deg
        self.track_deg = data.track_deg
        self.groundspeed_ms = data.groundspeed_ms
        self.update()

    def paintEvent(self, event) -> None:
        w = float(self.width())
        h = float(self.height())
        if w <= 1 or h <= 1:
            return

        s = min(w / self.DESIGN_W, h / self.DESIGN_H)
        cx, cy = w / 2.0, h / 2.0

        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)

        # Clip everything to rounded PFD frame
        clip_path = QPainterPath()
        clip_path.addRoundedRect(QRectF(0, 0, w, h), self.CORNER_RADIUS, self.CORNER_RADIUS)
        painter.setClipPath(clip_path)

        # 1. Animated Sky / Ground Horizon Background (follows pitch & roll)
        painter.save()
        painter.translate(cx, cy)
        painter.rotate(-self.roll_deg)
        painter.translate(0.0, 6.0 * self.pitch_deg * s)
        span = max(w, h) * 4.0
        painter.fillRect(QRectF(-span, -span, span * 2.0, span), QColor("#00b8ff"))  # Sky
        painter.fillRect(QRectF(-span, 0.0, span * 2.0, span), QColor("#7d5428"))   # Ground
        # Horizon line removed (clean sky/ground transition)
        painter.restore()

        # 2. Pitch Ladder (clipped to proportional 300x300 box centered at cx, cy)
        pm_pitch = self.pixmaps.get("PFDPitch_Img")
        if pm_pitch is not None and not pm_pitch.isNull():
            painter.save()
            pitch_clip = clip_path.intersected(
                self._rect_path(cx - 150.0 * s, cy - 150.0 * s, 300.0 * s, 300.0 * s)
            )
            painter.setClipPath(pitch_clip)
            painter.translate(cx, cy)
            painter.rotate(-self.roll_deg)
            painter.translate(0.0, 6.0 * self.pitch_deg * s)
            painter.drawPixmap(QRectF(-270.0 * s, -810.0 * s, 540.0 * s, 1620.0 * s), pm_pitch, QRectF(pm_pitch.rect()))
            painter.restore()

        # 3. Roll Arc (static), Roll Dial (rotates -roll), Crosshair (static)
        att_rect = QRectF(-240.0 * s, -240.0 * s, 480.0 * s, 480.0 * s)
        pm_roll = self.pixmaps.get("PFDRoll_Img")
        if pm_roll is not None and not pm_roll.isNull():
            painter.save()
            painter.translate(cx, cy)
            painter.drawPixmap(att_rect, pm_roll, QRectF(pm_roll.rect()))
            painter.restore()

        pm_roll_dial = self.pixmaps.get("PFDRollDial_Img")
        if pm_roll_dial is not None and not pm_roll_dial.isNull():
            painter.save()
            painter.translate(cx, cy)
            painter.rotate(-self.roll_deg)
            painter.drawPixmap(att_rect, pm_roll_dial, QRectF(pm_roll_dial.rect()))
            painter.restore()

        pm_crosshair = self.pixmaps.get("PFDCrosshair_Img")
        if pm_crosshair is not None and not pm_crosshair.isNull():
            painter.save()
            painter.translate(cx, cy)
            painter.drawPixmap(att_rect, pm_crosshair, QRectF(pm_crosshair.rect()))
            painter.restore()

        # 4. PFD Bottom Semi-Circle HSI (bottom-centered, scaled proportionally)
        hsi_cx = cx
        hsi_cy = h
        hsi_rect = QRectF(-91.0 * s, -91.0 * s, 182.0 * s, 182.0 * s)

        pm_hsi = self.pixmaps.get("PFDHSI_Img")
        if pm_hsi is not None and not pm_hsi.isNull():
            painter.save()
            painter.translate(hsi_cx, hsi_cy)
            painter.rotate(-self.heading_deg)
            painter.drawPixmap(hsi_rect, pm_hsi, QRectF(pm_hsi.rect()))
            painter.restore()

        if self.groundspeed_ms >= 1.0:
            pm_trk = self.pixmaps.get("PFDHSITrackDial_Img")
            if pm_trk is not None and not pm_trk.isNull():
                painter.save()
                painter.translate(hsi_cx, hsi_cy)
                painter.rotate(self.track_deg - self.heading_deg)
                painter.drawPixmap(hsi_rect, pm_trk, QRectF(pm_trk.rect()))
                painter.restore()

        pm_hsi_dial = self.pixmaps.get("PFDHSIDial_Img")
        if pm_hsi_dial is not None and not pm_hsi_dial.isNull():
            painter.drawPixmap(
                QRectF(hsi_cx - 21.0 * s, h - 118.0 * s, 42.0 * s, 27.0 * s),
                pm_hsi_dial,
                QRectF(pm_hsi_dial.rect()),
            )

        # Heading & Track numeric labels
        font = QFont("Sono", max(7, int(round(10 * s))))
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(QColor("#ffffff"))
        hdg_text = f"{int(round(self.heading_deg)) % 360:03d}"
        painter.drawText(
            QRectF(hsi_cx - 21.0 * s, h - 118.0 * s, 42.0 * s, 22.0 * s),
            Qt.AlignmentFlag.AlignCenter,
            hdg_text,
        )

        trk_text = "---" if self.groundspeed_ms < 1.0 else f"{int(round(self.track_deg)) % 360:03d}"
        trk_font = QFont("Sono", max(6, int(round(9 * s))))
        trk_font.setBold(True)
        painter.setFont(trk_font)
        painter.setPen(QColor("#00ff00") if self.groundspeed_ms >= 1.0 else QColor("#ffffff"))
        painter.drawText(
            QRectF(hsi_cx - 25.0 * s, h - 22.0 * s, 50.0 * s, 20.0 * s),
            Qt.AlignmentFlag.AlignCenter,
            trk_text,
        )

        painter.end()

    @staticmethod
    def _rect_path(x: float, y: float, w: float, h: float) -> QPainterPath:
        p = QPainterPath()
        p.addRect(QRectF(x, y, w, h))
        return p


# ==============================================================================
# 5. NAVIGATION DISPLAY SLIPPY-TILE MAP WIDGET (HEADING-UP + TRAIL + MISSION)
# ==============================================================================
class NDMapWidget(QWidget):
    """Zero-dependency Web Mercator slippy-tile map with heading-up rotation, trail & mission."""

    TILE_SIZE = 256
    CORNER_RADIUS = 16.0
    TILE_URLS = {
        "OSM": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
        "Satellite": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "Terrain": "https://tile.opentopomap.org/{z}/{x}/{y}.png",
    }

    _tile_ready = Signal(str, int, int, int, bytes)

    def __init__(self, parent: QWidget) -> None:
        super().__init__(parent)
        self.lat = 0.0
        self.lon = 0.0
        self.heading_deg = 0.0
        self.home_lat = 0.0
        self.home_lon = 0.0
        self.target_wp = 0
        self.zoom = 16
        self.style = "OSM"
        self.trail: List[Tuple[float, float]] = []
        self.waypoints: List[WaypointItem] = []

        self._mem_cache: Dict[Tuple[str, int, int, int], QPixmap] = {}
        self._pending: set[Tuple[str, int, int, int]] = set()
        self._cache_dir = os.path.join(os.path.expanduser("~"), ".cache", "gcspa_tiles")
        os.makedirs(self._cache_dir, exist_ok=True)

        self._ssl_ctx = ssl.create_default_context()
        self._logged_fix = False
        self._logged_errors: set[str] = set()
        self._tile_ready.connect(self._on_tile_ready)

    def set_state(self, data: TelemetryData) -> None:
        self.lat = data.lat
        self.lon = data.lon
        self.heading_deg = data.heading_deg
        self.home_lat = data.home_lat
        self.home_lon = data.home_lon
        self.target_wp = data.target_wp
        self.trail = data.trail
        self.waypoints = data.waypoints
        self.update()

    def zoom_in(self) -> None:
        self.zoom = min(19, self.zoom + 1)
        self.update()

    def zoom_out(self) -> None:
        self.zoom = max(3, self.zoom - 1)
        self.update()

    def set_style(self, style: str) -> None:
        if style in self.TILE_URLS:
            self.style = style
            self.update()

    def wheelEvent(self, event: QWheelEvent) -> None:
        if event.angleDelta().y() > 0:
            self.zoom_in()
        elif event.angleDelta().y() < 0:
            self.zoom_out()

    @classmethod
    def _latlon_to_world_px(cls, lat: float, lon: float, zoom: int) -> Tuple[float, float]:
        lat = max(-85.05112878, min(85.05112878, lat))
        n = 2.0 ** zoom
        wx = (lon + 180.0) / 360.0 * n * cls.TILE_SIZE
        lat_rad = math.radians(lat)
        wy = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n * cls.TILE_SIZE
        return wx, wy

    def _to_screen_rotated(
        self,
        lat: float,
        lon: float,
        center_wx: float,
        center_wy: float,
        cx: float,
        cy: float,
    ) -> QPointF:
        wx, wy = self._latlon_to_world_px(lat, lon, self.zoom)
        dx = wx - center_wx
        dy = wy - center_wy
        rad = math.radians(-self.heading_deg)
        cos_a, sin_a = math.cos(rad), math.sin(rad)
        rx = dx * cos_a - dy * sin_a
        ry = dx * sin_a + dy * cos_a
        return QPointF(cx + rx, cy + ry)

    def _get_tile(self, style: str, z: int, x: int, y: int) -> Optional[QPixmap]:
        max_tile = 1 << z
        if y < 0 or y >= max_tile:
            return None
        x_wrap = x % max_tile
        key = (style, z, x_wrap, y)

        if key in self._mem_cache:
            return self._mem_cache[key]

        disk_path = os.path.join(self._cache_dir, f"{style}_{z}_{x_wrap}_{y}.png")
        if os.path.isfile(disk_path):
            pm = QPixmap(disk_path)
            if not pm.isNull():
                self._mem_cache[key] = pm
                return pm

        if key not in self._pending:
            self._pending.add(key)
            url = self.TILE_URLS[style].format(z=z, x=x_wrap, y=y)
            threading.Thread(
                target=self._download_tile, args=(style, z, x_wrap, y, url, disk_path), daemon=True
            ).start()
        return None

    def _download_tile(self, style: str, z: int, x: int, y: int, url: str, disk_path: str) -> None:
        headers = {
            "User-Agent": "Mozilla/5.0 (X11; Linux x86_64) GCSPA-UAV-GCS/1.0",
            "Accept": "image/png,image/*;q=0.8",
        }
        try:
            req = urllib.request.Request(url, headers=headers)
            try:
                with urllib.request.urlopen(req, timeout=10, context=self._ssl_ctx) as resp:
                    raw = resp.read()
            except ssl.SSLError:
                # Fallback if local Python environment lacks root CA certificates
                unverified = ssl._create_unverified_context()
                with urllib.request.urlopen(req, timeout=10, context=unverified) as resp:
                    raw = resp.read()
            with open(disk_path, "wb") as f:
                f.write(raw)
            self._tile_ready.emit(style, z, x, y, raw)
        except Exception as exc:
            self._pending.discard((style, z, x, y))
            err_key = f"{style}:{type(exc).__name__}:{exc}"
            if err_key not in self._logged_errors:
                self._logged_errors.add(err_key)
                print(f"[Map] Failed to load {style} tile ({z}/{x}/{y}) from {url}: {exc}")

    def _on_tile_ready(self, style: str, z: int, x: int, y: int, raw: bytes) -> None:
        key = (style, z, x, y)
        self._pending.discard(key)
        pm = QPixmap()
        if pm.loadFromData(raw):
            self._mem_cache[key] = pm
            self.update()

    def paintEvent(self, event) -> None:
        w = float(self.width())
        h = float(self.height())
        if w <= 1 or h <= 1:
            return

        cx, cy = w / 2.0, h / 2.0
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)

        clip_path = QPainterPath()
        clip_path.addRoundedRect(QRectF(0, 0, w, h), self.CORNER_RADIUS, self.CORNER_RADIUS)
        painter.setClipPath(clip_path)

        # Base dark background
        painter.fillRect(QRectF(0, 0, w, h), QColor("#1f2326"))

        has_fix = abs(self.lat) > 1e-4 or abs(self.lon) > 1e-4
        if not has_fix:
            # Draw subtle tactical grid while waiting for GPS fix
            painter.setPen(QPen(QColor(255, 255, 255, 22), 1))
            step = 48.0
            for r_step in range(1, int(max(w, h) / step) + 1):
                r = r_step * step
                painter.drawEllipse(QPointF(cx, cy), r, r)
            painter.setPen(QColor(255, 255, 255, 110))
            font = QFont("Sono", 10)
            painter.setFont(font)
            painter.drawText(QRectF(0, h - 34, w, 24), Qt.AlignmentFlag.AlignCenter, "Waiting for GPS Fix...")
            painter.end()
            return

        if not self._logged_fix:
            self._logged_fix = True
            print(f"[Map] GPS fix active: lat={self.lat:.6f}, lon={self.lon:.6f}, zoom={self.zoom}, style={self.style}")

        # Draw subtle range rings beneath tiles so loading/offline states stay readable
        painter.setPen(QPen(QColor(255, 255, 255, 22), 1))
        for r_step in range(1, int(max(w, h) / 48.0) + 1):
            r = r_step * 48.0
            painter.drawEllipse(QPointF(cx, cy), r, r)

        # --- Draw rotated Web Mercator tiles (heading-up) ---
        center_wx, center_wy = self._latlon_to_world_px(self.lat, self.lon, self.zoom)
        half_diag = math.hypot(w, h) / 2.0 + self.TILE_SIZE
        min_tx = int(math.floor((center_wx - half_diag) / self.TILE_SIZE))
        max_tx = int(math.floor((center_wx + half_diag) / self.TILE_SIZE))
        min_ty = int(math.floor((center_wy - half_diag) / self.TILE_SIZE))
        max_ty = int(math.floor((center_wy + half_diag) / self.TILE_SIZE))

        painter.save()
        painter.translate(cx, cy)
        painter.rotate(-self.heading_deg)
        for tx in range(min_tx, max_tx + 1):
            for ty in range(min_ty, max_ty + 1):
                tile_pm = self._get_tile(self.style, self.zoom, tx, ty)
                if tile_pm is not None:
                    rx = tx * self.TILE_SIZE - center_wx
                    ry = ty * self.TILE_SIZE - center_wy
                    painter.drawPixmap(int(round(rx)), int(round(ry)), self.TILE_SIZE, self.TILE_SIZE, tile_pm)
        painter.restore()

        # Subtle dark scrim so compass overlay & markers remain crisp over bright tiles
        painter.fillRect(QRectF(0, 0, w, h), QColor(0, 0, 0, 60))

        # --- Draw UAV Flight Trail ---
        if len(self.trail) >= 2:
            trail_pen = QPen(QColor("#00e5ff"), 2.5)
            trail_pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            trail_pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            painter.setPen(trail_pen)
            path = QPainterPath()
            p0 = self._to_screen_rotated(self.trail[0][0], self.trail[0][1], center_wx, center_wy, cx, cy)
            path.moveTo(p0)
            for lat_p, lon_p in self.trail[1:]:
                path.lineTo(self._to_screen_rotated(lat_p, lon_p, center_wx, center_wy, cx, cy))
            painter.drawPath(path)

        # --- Draw Mission Route & Waypoint Markers ---
        valid_wps = [wp for wp in self.waypoints if abs(wp.lat) > 1e-4 or abs(wp.lon) > 1e-4]
        if len(valid_wps) >= 2:
            route_pen = QPen(QColor("#ffca28"), 2.0, Qt.PenStyle.DashLine)
            painter.setPen(route_pen)
            for a, b in zip(valid_wps[:-1], valid_wps[1:]):
                pa = self._to_screen_rotated(a.lat, a.lon, center_wx, center_wy, cx, cy)
                pb = self._to_screen_rotated(b.lat, b.lon, center_wx, center_wy, cx, cy)
                painter.drawLine(pa, pb)

        wp_font = QFont("Sono", 9)
        wp_font.setBold(True)
        painter.setFont(wp_font)
        for wp in valid_wps:
            pt = self._to_screen_rotated(wp.lat, wp.lon, center_wx, center_wy, cx, cy)
            is_target = wp.index == self.target_wp
            radius = 12.0 if is_target else 10.0
            fill = QColor("#ff5722") if is_target else QColor("#ffca28")
            painter.setPen(QPen(QColor("#111111"), 1.5))
            painter.setBrush(fill)
            painter.drawEllipse(pt, radius, radius)
            painter.setPen(QColor("#111111"))
            painter.drawText(
                QRectF(pt.x() - radius, pt.y() - radius, radius * 2, radius * 2),
                Qt.AlignmentFlag.AlignCenter,
                str(wp.index),
            )

        # --- Draw Home Marker ---
        if abs(self.home_lat) > 1e-4 or abs(self.home_lon) > 1e-4:
            hp = self._to_screen_rotated(self.home_lat, self.home_lon, center_wx, center_wy, cx, cy)
            painter.setPen(QPen(QColor("#111111"), 1.5))
            painter.setBrush(QColor("#00ff00"))
            painter.drawEllipse(hp, 10.0, 10.0)
            painter.setPen(QColor("#111111"))
            painter.drawText(QRectF(hp.x() - 10, hp.y() - 10, 20, 20), Qt.AlignmentFlag.AlignCenter, "H")

        painter.end()


# ==============================================================================
# 6. ND PROPORTIONAL VIEWBOX COMPASS WIDGET
# ==============================================================================
class NDCompassViewBoxWidget(QWidget):
    """Scales and rotates the ND compass rose, track dial, wind dial, and crosshair."""

    DESIGN_W = 620.0
    DESIGN_H = 460.0

    def __init__(self, parent: QWidget, pixmaps: Dict[str, QPixmap]) -> None:
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self.pixmaps = pixmaps

        self.heading_deg = 0.0
        self.track_deg = 0.0
        self.groundspeed_ms = 0.0
        self.wind_dir_deg = 0.0
        self.wind_speed_ms = 0.0

    def set_state(self, data: TelemetryData) -> None:
        self.heading_deg = data.heading_deg
        self.track_deg = data.track_deg
        self.groundspeed_ms = data.groundspeed_ms
        self.wind_dir_deg = data.wind_dir_deg
        self.wind_speed_ms = data.wind_speed_ms
        self.update()

    def paintEvent(self, event) -> None:
        w = float(self.width())
        h = float(self.height())
        if w <= 1 or h <= 1:
            return

        s = min(w / self.DESIGN_W, h / self.DESIGN_H)
        cx, cy = w / 2.0, h / 2.0
        rose_rect = QRectF(-225.0 * s, -225.0 * s, 450.0 * s, 450.0 * s)

        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)

        # 1. Compass Rose (rotates -heading)
        pm_hsi = self.pixmaps.get("NDHSI_Img")
        if pm_hsi is not None and not pm_hsi.isNull():
            painter.save()
            painter.translate(cx, cy)
            painter.rotate(-self.heading_deg)
            painter.drawPixmap(rose_rect, pm_hsi, QRectF(pm_hsi.rect()))
            painter.restore()

        # 2. GPS Track Dial (hidden when groundspeed < 1.0 m/s)
        if self.groundspeed_ms >= 1.0:
            pm_trk = self.pixmaps.get("NDHSITrackDial_Img")
            if pm_trk is not None and not pm_trk.isNull():
                painter.save()
                painter.translate(cx, cy)
                painter.rotate(self.track_deg - self.heading_deg)
                painter.drawPixmap(rose_rect, pm_trk, QRectF(pm_trk.rect()))
                painter.restore()

        # 3. Wind Dial (hidden when wind_speed < 1.0 m/s)
        if self.wind_speed_ms >= 1.0:
            pm_wnd = self.pixmaps.get("NDHSIWindDial_Img")
            if pm_wnd is not None and not pm_wnd.isNull():
                painter.save()
                painter.translate(cx, cy)
                painter.rotate(self.wind_dir_deg - self.heading_deg)
                painter.drawPixmap(rose_rect, pm_wnd, QRectF(pm_wnd.rect()))
                painter.restore()

        # 4. Fixed UAV Crosshair
        pm_cross = self.pixmaps.get("NDHSICrosshair_Img")
        if pm_cross is not None and not pm_cross.isNull():
            painter.save()
            painter.translate(cx, cy)
            painter.drawPixmap(rose_rect, pm_cross, QRectF(pm_cross.rect()))
            painter.restore()

        # 5. Heading readout box
        font = QFont("Sono", max(8, int(round(11 * s))))
        font.setBold(True)
        painter.setFont(font)
        painter.setPen(QColor("#ffffff"))
        hdg_text = f"{int(round(self.heading_deg)) % 360:03d}"
        painter.drawText(
            QRectF(cx - 30.0 * s, cy - (225.0 - 46.0) * s, 60.0 * s, 22.0 * s),
            Qt.AlignmentFlag.AlignCenter,
            hdg_text,
        )
        painter.end()


# ==============================================================================
# 7. UI UPDATER & ANIMATION LOGIC
# ==============================================================================
class GCSUIUpdater:
    """Updates PFD/ND ViewBox widgets, map overlays, HUD labels, and telemetry readouts."""

    def __init__(
        self,
        ui: GCSUIElements,
        pfd_view: PFDViewBoxWidget,
        nd_map: NDMapWidget,
        nd_compass: NDCompassViewBoxWidget,
    ) -> None:
        self.ui = ui
        self.pfd_view = pfd_view
        self.nd_map = nd_map
        self.nd_compass = nd_compass
        self.pfd_scale = 1.0
        self._last_is_multi: Optional[bool] = None
        self._rudder_base_pm = (
            self.ui.PFDFCSRudder_Img.pixmap().copy()
            if self.ui.PFDFCSRudder_Img.pixmap() is not None and not self.ui.PFDFCSRudder_Img.pixmap().isNull()
            else None
        )

    def update(self, data: TelemetryData) -> None:
        self.ui.MissionTime_Lbl.setText(data.mission_time_str)

        # --- Animated ViewBox PFD, ND Map & ND Compass ---
        self.pfd_view.set_state(data)
        self.nd_map.set_state(data)
        self.nd_compass.set_state(data)

        # --- Wind Readouts ---
        self.ui.PFDWindSpeed_Lbl.setText(f"{data.wind_speed_ms:.1f} m/s")
        self.ui.PFDWindDirection_Lbl.setText(
            "- °" if data.wind_speed_ms < 1.0 else f"{data.wind_dir_deg:.0f} °"
        )

        # --- Speeds & Altitudes ---
        self.ui.PFDAirspeed_Lbl.setText(f"AS {data.airspeed_ms:3.0f}")
        self.ui.PFDGroundspeed_Lbl.setText(f"GS {data.groundspeed_ms:3.0f}")
        self.ui.PFDVerticalSpeed_Lbl.setText(f"VS {data.vertical_speed_ms:+5.1f}")
        self.ui.PFDPressAltitude_Lbl.setText(f"BAR {data.baro_alt_m:4.0f}")
        self.ui.PFDGPSAltitude_Lbl.setText(f"GPS {data.gps_alt_m:4.0f}")
        self.ui.PFDGNDAltitude_Lbl.setText(f"GND {data.gnd_alt_m:4.0f}")

        # --- Mode, Arm State & Health Badges ---
        self.ui.PFDUAVMode_Lbl.setText(data.uav_mode)
        self.ui.PFDUAVState_Lbl.setText("ARMED" if data.armed else "DISARMED")
        s = self.pfd_scale
        self.ui.PFDUAVState_Lbl.setStyleSheet(
            f"color: {'#ffff00' if data.armed else '#00ff00'}; font-size: {max(8, round(14 * s))}px; font-weight: bold;"
        )
        self.ui.ReadyToArm_Lbl.setText("READY TO ARM" if data.is_armable else "NOT READY TO ARM")
        self.ui.ReadyToArm_Lbl.setStyleSheet(
            f"color: {'#00ff00' if data.is_armable else '#ff0000'}; font-size: {max(7, round(12 * s))}px; font-weight: bold;"
        )
        self.ui.EKFStatus_Lbl.setStyleSheet(
            f"color: {'#00ff00' if data.ekf_ok else '#ff0000'}; font-size: {max(7, round(12 * s))}px; font-weight: bold;"
        )
        self.ui.VibeStatus_Lbl.setStyleSheet(
            f"color: {'#00ff00' if data.vibe_ok else '#ffa500'}; font-size: {max(7, round(12 * s))}px; font-weight: bold;"
        )

        # --- Navigation Display Readouts ---
        self.ui.NDUAVDist_Lbl.setText(self._fmt_dist(data.uav_dist_m))
        self.ui.NDUAVBear_Lbl.setText(f"{data.uav_bear_deg:.0f} °")
        self.ui.NDGPSHDOP_Lbl.setText(f"{data.gps_hdop_m:.1f} m")
        self.ui.NDSatNum_Lbl.setText(str(data.gps_sats))
        self.ui.NDTGTWP_Lbl.setText(str(data.target_wp))
        self.ui.NDWPDist_Lbl.setText(self._fmt_dist(data.wp_dist_m))
        self.ui.NDWPBear_Lbl.setText(f"{data.wp_bear_deg:.0f} °")

        # --- Adaptive PFDFCS* Labels & Animation ---
        if self._last_is_multi is not data.is_multirotor:
            self._last_is_multi = data.is_multirotor
            if data.is_multirotor:
                self.ui.lblFcsAilL.setText("ROL")
                self.ui.lblFcsAilR.setText("ROL")
                self.ui.lblFcsEleL.setText("PIT")
                self.ui.lblFcsEleR.setText("PIT")
                self.ui.lblFcsRud.setText("YAW")
            else:
                self.ui.lblFcsAilL.setText("AIL")
                self.ui.lblFcsAilR.setText("AIL")
                self.ui.lblFcsEleL.setText("ELE")
                self.ui.lblFcsEleR.setText("ELE")
                self.ui.lblFcsRud.setText("RUD")
            self.ui.lblFcsThr.setText("THR")

        self._animate_fcs(data, s)

        # --- Bottom Left Telemetry Readouts ---
        # 1. Battery Status
        self.ui.BatteryStatus_ProgBar.setValue(max(0, min(100, data.batt_level_pct)))
        self.ui.BatteryStatus_Lbl.setText(f"{data.batt_voltage_v:.1f}V {data.batt_current_a:.1f}A")
        # 2. Power Draw
        self.ui.PowerDraw_Lbl.setText(f"{data.power_draw_w:.1f} W")
        # 3. GPS Fix Type
        gps_fix_map = {
            0: ("NO GPS", "#ff0000"),
            1: ("NO FIX", "#ff0000"),
            2: ("2D FIX", "#ffa500"),
            3: ("3D FIX", "#00ff00"),
            4: ("DGPS", "#00ff00"),
            5: ("RTK FLOAT", "#00e5ff"),
            6: ("RTK FIXED", "#00e5ff"),
        }
        fix_text, fix_color = gps_fix_map.get(data.gps_fix_type, (f"TYPE {data.gps_fix_type}", "#cccccc"))
        self.ui.GPSFixType_Lbl.setText(fix_text)
        self.ui.GPSFixType_Lbl.setStyleSheet(f"color: {fix_color};")
        # 4. System State (vehicle.system_status.state)
        state_color = "#00ff00" if data.system_state in ("ACTIVE", "STANDBY") else "#ffa500"
        if data.system_state in ("CRITICAL", "EMERGENCY", "POWEROFF"):
            state_color = "#ff0000"
        self.ui.SystemState_Lbl.setText(data.system_state)
        self.ui.SystemState_Lbl.setStyleSheet(f"color: {state_color};")
        # 5. Link Heartbeat
        if data.last_heartbeat_s < 0:
            self.ui.LinkHeartbeat_Lbl.setText("-- s")
            self.ui.LinkHeartbeat_Lbl.setStyleSheet("color: #aaaaaa;")
        else:
            hb_color = "#00ff00" if data.last_heartbeat_s < 1.5 else ("#ffa500" if data.last_heartbeat_s < 3.0 else "#ff0000")
            self.ui.LinkHeartbeat_Lbl.setText(f"{data.last_heartbeat_s:.1f} s")
            self.ui.LinkHeartbeat_Lbl.setStyleSheet(f"color: {hb_color};")
        # 6. Vehicle Type
        self.ui.VehicleType_Lbl.setText(data.vehicle_type_display)

    def _animate_fcs(self, data: TelemetryData, s: float) -> None:
        # Base coordinates match controlSurfacesCard in gcspa_ui.ui
        ail_l_y = int(round((36.0 - data.aileron_left * 18.0) * s))
        ail_r_y = int(round((36.0 - data.aileron_right * 18.0) * s))
        thr_y = int(round((63.0 - max(0.0, min(1.0, data.throttle_left)) * 44.0) * s))
        ele_l_y = int(round((108.0 - data.elevator_left * 14.0) * s))
        ele_r_y = int(round((108.0 - data.elevator_right * 14.0) * s))

        self.ui.PFDFCSAileronLeft_Img.move(int(round(12 * s)), ail_l_y)
        self.ui.PFDFCSAileronRight_Img.move(int(round(92 * s)), ail_r_y)
        self.ui.PFDFCSThrottleLeft_Img.move(int(round(48 * s)), thr_y)
        self.ui.PFDFCSThrottleRight_Img.move(int(round(56 * s)), thr_y)
        self.ui.PFDFCSElevatorLeft_Img.move(int(round(12 * s)), ele_l_y)
        self.ui.PFDFCSElevatorRight_Img.move(int(round(92 * s)), ele_r_y)

        if self._rudder_base_pm is not None:
            rot = self._rudder_base_pm.transformed(
                QTransform().rotate(data.rudder * 45.0),
                Qt.TransformationMode.SmoothTransformation,
            )
            dx = (rot.width() - self._rudder_base_pm.width()) // 2
            dy = (rot.height() - self._rudder_base_pm.height()) // 2
            self.ui.PFDFCSRudder_Img.setPixmap(
                rot.copy(dx, dy, self._rudder_base_pm.width(), self._rudder_base_pm.height())
            )

    def set_connection_visuals(self, connected: bool, status_text: str) -> None:
        color = "#00ff00" if connected else "#ff0000"
        self.ui.ConnectionStatus_Border.setStyleSheet(
            f"background-color: {color}; border-radius: 6px;"
        )
        self.ui.ConnectTCP_Btn.setText("Disconnect" if connected else "Connect")
        self.ui.RCPAConnectionStatus_Lbl.setText(status_text)
        self.ui.RCPAConnectionStatus_Lbl.setStyleSheet(f"color: {color};")

    def set_available_modes(self, modes: List[str], current_mode: str) -> None:
        cb = self.ui.FlightMode_ComboBox
        cb.blockSignals(True)
        cb.clear()
        cb.addItems(modes)
        idx = cb.findText(current_mode)
        if idx >= 0:
            cb.setCurrentIndex(idx)
        cb.blockSignals(False)

    def populate_mission_table(self, waypoints: List[WaypointItem]) -> None:
        table = self.ui.FPMonitoring_DataGrid
        table.setRowCount(len(waypoints))
        for row, wp in enumerate(waypoints):
            values = [
                str(wp.index),
                wp.name,
                f"{wp.lat:.6f}",
                f"{wp.lon:.6f}",
                f"{wp.alt:.1f}",
                f"{wp.speed:.1f}",
                wp.remarks,
                "Active" if row == 0 else "",
            ]
            for col, text in enumerate(values):
                table.setItem(row, col, QTableWidgetItem(text))

    @staticmethod
    def _fmt_dist(dist_m: float) -> str:
        return f"{dist_m / 1000.0:.2f} km" if dist_m >= 1000.0 else f"{dist_m:.0f} m"


# ==============================================================================
# 8. DRONEKIT COMMAND CONTROLLER
# ==============================================================================
class DroneKitCommandController:
    """Handles all UI button presses, map controls, and autopilot inputs."""

    COMMON_FLIGHT_MODES = [
        "MANUAL",
        "FBWA",
        "FBWB",
        "CRUISE",
        "AUTO",
        "GUIDED",
        "RTL",
        "LOITER",
        "STABILIZE",
        "LAND",
    ]

    def __init__(
        self,
        ui: GCSUIElements,
        provider: DroneKitTelemetryProvider,
        updater: GCSUIUpdater,
        nd_map: NDMapWidget,
    ) -> None:
        self.ui = ui
        self.provider = provider
        self.updater = updater
        self.nd_map = nd_map
        self._vel_timer = QTimer(provider)
        self._vel_timer.setInterval(1000)
        self._vel_timer.timeout.connect(self._send_quad_velocity_keepalive)
        self._last_mode = ""
        self._init_controls()
        self._connect_signals()

    def _init_controls(self) -> None:
        if self.ui.FlightMode_ComboBox.count() == 0:
            self.ui.FlightMode_ComboBox.addItems(self.COMMON_FLIGHT_MODES)
        if not self.ui.IPAddress_LineEdit.text().strip():
            self.ui.IPAddress_LineEdit.setText("127.0.0.1")
        if not self.ui.Port_LineEdit.text().strip():
            self.ui.Port_LineEdit.setText("5760")

        # Only commit typed AP spinbox values on Enter / focus loss (avoids partial-digit spam)
        for spin in (
            self.ui.AP_Airspeed_IntUpDn,
            self.ui.AP_Heading_IntUpDn,
            self.ui.AP_Altitude_IntUpDn,
            self.ui.AP_Latitude_DecUpDn,
            self.ui.AP_Longitude_DecUpDn,
        ):
            spin.setKeyboardTracking(False)

        # Circular wrapping on heading (0-359) and coordinates
        self.ui.AP_Heading_IntUpDn.setRange(0.0, 359.0)
        self.ui.AP_Heading_IntUpDn.setWrapping(True)

        self.ui.AP_Latitude_DecUpDn.setRange(-90.0, 90.0)
        self.ui.AP_Longitude_DecUpDn.setRange(-180.0, 180.0)
        # Fine coordinate increment: 0.000001 deg (~0.11 m at equator)
        for coord_spin in (self.ui.AP_Latitude_DecUpDn, self.ui.AP_Longitude_DecUpDn):
            coord_spin.setDecimals(6)
            coord_spin.setSingleStep(0.000001)
            coord_spin.setWrapping(True)

    def _connect_signals(self) -> None:
        self.ui.ConnectTCP_Btn.clicked.connect(self.on_connect_tcp_clicked)
        self.ui.Set_FlightMode_Btn.clicked.connect(self.on_set_flight_mode_clicked)
        self.ui.Set_TargetWP_Btn.clicked.connect(self.on_set_target_wp_clicked)
        self.ui.ToggleArm_Btn.clicked.connect(self.on_toggle_arm_clicked)
        self.ui.MissionRead_Btn.clicked.connect(self.on_mission_read_clicked)
        self.ui.TakeOff_Btn.clicked.connect(self.on_takeoff_clicked)
        self.ui.RTL_Btn.clicked.connect(self.on_rtl_clicked)
        self.ui.RebootFC_Btn.clicked.connect(self.on_reboot_fc_clicked)
        self.ui.Land_Btn.clicked.connect(self.on_land_clicked)

        # Map controls
        self.ui.NDZoomIn_Btn.clicked.connect(self.on_nd_zoom_in_clicked)
        self.ui.NDZoomOut_Btn.clicked.connect(self.on_nd_zoom_out_clicked)
        self.ui.NDMapStyle_ComboBox.currentTextChanged.connect(self.on_nd_map_style_changed)

        # Guided override controls (checkbox + live spin/Enter updates)
        self.ui.AP_Airspeed_CheckBox.toggled.connect(self.on_ap_airspeed_toggled)
        self.ui.AP_Heading_CheckBox.toggled.connect(self.on_ap_heading_toggled)
        self.ui.AP_Altitude_CheckBox.toggled.connect(self.on_ap_altitude_toggled)
        self.ui.AP_Coordinate_CheckBox.toggled.connect(self.on_ap_coordinate_toggled)

        self.ui.AP_Airspeed_IntUpDn.valueChanged.connect(self._on_ap_airspeed_changed)
        self.ui.AP_Heading_IntUpDn.valueChanged.connect(self._on_ap_heading_changed)
        self.ui.AP_Altitude_IntUpDn.valueChanged.connect(self._on_ap_altitude_changed)
        self.ui.AP_Latitude_DecUpDn.valueChanged.connect(self._on_ap_coordinate_changed)
        self.ui.AP_Longitude_DecUpDn.valueChanged.connect(self._on_ap_coordinate_changed)

    # --- Implemented DroneKit & Map Actions ---
    def on_connect_tcp_clicked(self) -> None:
        if self.provider.vehicle is not None:
            self.provider.disconnect_tcp()
            return
        ip = self.ui.IPAddress_LineEdit.text().strip() or "127.0.0.1"
        try:
            port = int(self.ui.Port_LineEdit.text().strip() or "5760")
        except ValueError:
            print("[Action] Invalid TCP port number.")
            return
        self.provider.connect_tcp(ip, port)

    def on_set_flight_mode_clicked(self) -> None:
        v = self._require_vehicle("Set Flight Mode")
        if v is None:
            return
        mode_name = self.ui.FlightMode_ComboBox.currentText()
        v.mode = VehicleMode(mode_name)
        print(f"[DroneKit] Set flight mode -> {mode_name}")

    def on_set_target_wp_clicked(self) -> None:
        v = self._require_vehicle("Set Target WP")
        if v is None:
            return
        wp_idx = self.ui.Set_TargetWP_IntUpDn.value()
        v.commands.next = wp_idx
        print(f"[DroneKit] Set target waypoint -> {wp_idx}")

    def on_toggle_arm_clicked(self) -> None:
        v = self._require_vehicle("ARM / DISARM")
        if v is None:
            return
        target_arm = not v.armed
        v.armed = target_arm
        print(f"[DroneKit] Requested {'ARM' if target_arm else 'DISARM'}")

    def on_mission_read_clicked(self) -> None:
        v = self._require_vehicle("Read Mission")
        if v is None:
            return

        def _download() -> None:
            print("[DroneKit] Downloading mission from UAV...")
            cmds = v.commands
            cmds.download()
            cmds.wait_ready()
            items = [
                WaypointItem(
                    index=i + 1,
                    name=f"WP {i + 1}",
                    lat=cmd.x,
                    lon=cmd.y,
                    alt=cmd.z,
                    remarks=f"CMD {cmd.command}",
                )
                for i, cmd in enumerate(cmds)
            ]
            self.provider.set_waypoints(items)
            self.provider.mission_loaded.emit(items)
            print(f"[DroneKit] Downloaded {len(items)} mission item(s).")

        threading.Thread(target=_download, daemon=True).start()

    def on_takeoff_clicked(self) -> None:
        v = self._require_vehicle("Take Off")
        if v is None:
            return
        target_alt = self.ui.AP_Altitude_IntUpDn.value() or 10.0
        v.mode = VehicleMode("GUIDED")
        v.simple_takeoff(target_alt)
        print(f"[DroneKit] Simple takeoff to {target_alt:.1f} m")

    def on_rtl_clicked(self) -> None:
        v = self._require_vehicle("RTL")
        if v is None:
            return
        v.mode = VehicleMode("RTL")
        print("[DroneKit] Switched mode to RTL")

    def on_land_clicked(self) -> None:
        v = self._require_vehicle("Land")
        if v is None:
            return
        v.mode = VehicleMode("LAND")
        print("[DroneKit] Switched mode to LAND")

    def on_reboot_fc_clicked(self) -> None:
        v = self._require_vehicle("Reboot FC")
        if v is None:
            return
        msg = v.message_factory.command_long_encode(
            0, 0, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0
        )
        v.send_mavlink(msg)
        v.flush()
        print("[DroneKit] Sent MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN")

    def on_nd_zoom_in_clicked(self) -> None:
        self.nd_map.zoom_in()
        print(f"[Map] Zoom -> {self.nd_map.zoom}")

    def on_nd_zoom_out_clicked(self) -> None:
        self.nd_map.zoom_out()
        print(f"[Map] Zoom -> {self.nd_map.zoom}")

    def on_nd_map_style_changed(self, style: str) -> None:
        self.nd_map.set_style(style)
        print(f"[Map] Style -> {style}")

    # --- Implemented Guided Autopilot Controls (GUIDED mode) ---
    def _require_guided(self, checkbox: QCheckBox, action_name: str) -> Optional[Vehicle]:
        v = self.provider.vehicle
        if v is None or v.mode is None or v.mode.name != "GUIDED":
            print(f"[AP] Staged '{action_name}' (inactive until vehicle enters GUIDED mode).")
            return None
        return v

    def on_mode_changed(self, new_mode: str) -> None:
        """Stops velocity timer when leaving GUIDED; auto-applies staged AP_* checks on entering GUIDED."""
        if new_mode == self._last_mode:
            return
        prev_mode = self._last_mode
        self._last_mode = new_mode

        if new_mode != "GUIDED":
            if self._vel_timer.isActive():
                self._vel_timer.stop()
                print(f"[AP] Left GUIDED ({prev_mode} -> {new_mode}); velocity keep-alive stopped.")
            return

        # Entered GUIDED: apply any pre-checked AP_* controls in safe order
        has_staged = any((
            self.ui.AP_Coordinate_CheckBox.isChecked(),
            self.ui.AP_Altitude_CheckBox.isChecked(),
            self.ui.AP_Heading_CheckBox.isChecked(),
            self.ui.AP_Airspeed_CheckBox.isChecked(),
        ))
        if not has_staged:
            return

        print("[AP] Entered GUIDED mode -> applying staged AP_* commands.")
        if self.ui.AP_Coordinate_CheckBox.isChecked():
            self.on_ap_coordinate_toggled(True)
        elif self.ui.AP_Altitude_CheckBox.isChecked():
            self.on_ap_altitude_toggled(True)

        if self.ui.AP_Heading_CheckBox.isChecked() and not self.ui.AP_Coordinate_CheckBox.isChecked():
            self.on_ap_heading_toggled(True)

        if self.ui.AP_Airspeed_CheckBox.isChecked():
            self.on_ap_airspeed_toggled(True)

    @staticmethod
    def _set_checkbox_silent(checkbox: QCheckBox, state: bool) -> None:
        checkbox.blockSignals(True)
        checkbox.setChecked(state)
        checkbox.blockSignals(False)

    def _on_ap_airspeed_changed(self, _value: float) -> None:
        if self.ui.AP_Airspeed_CheckBox.isChecked():
            self.on_ap_airspeed_toggled(True)

    def _on_ap_heading_changed(self, _value: float) -> None:
        if self.ui.AP_Heading_CheckBox.isChecked():
            self.on_ap_heading_toggled(True)

    def _on_ap_altitude_changed(self, _value: float) -> None:
        if self.ui.AP_Altitude_CheckBox.isChecked():
            self.on_ap_altitude_toggled(True)

    def _on_ap_coordinate_changed(self, _value: float) -> None:
        if self.ui.AP_Coordinate_CheckBox.isChecked():
            self.on_ap_coordinate_toggled(True)

    def _send_ned_velocity(self, v: Vehicle, vn: float, ve: float, vd: float = 0.0) -> None:
        """Sends velocity-only SET_POSITION_TARGET_LOCAL_NED in GUIDED mode."""
        # Ignore position (bits 0-2), accel (bits 6-8), yaw/yaw_rate (bits 10-11)
        type_mask = 0b0000111111000111
        msg = v.message_factory.set_position_target_local_ned_encode(
            0, 0, 0,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0.0, 0.0, 0.0,
            vn, ve, vd,
            0.0, 0.0, 0.0,
            0.0, 0.0,
        )
        v.send_mavlink(msg)
        v.flush()

    def _send_quad_velocity_keepalive(self) -> None:
        """Refreshes forward NED velocity at 1 Hz so ArduCopter doesn't time out (~3 s)."""
        if (
            not self.ui.AP_Airspeed_CheckBox.isChecked()
            or self.ui.AP_Coordinate_CheckBox.isChecked()
            or not self.provider.data.is_multirotor
        ):
            self._vel_timer.stop()
            return
        v = self.provider.vehicle
        if v is None or v.mode is None or v.mode.name != "GUIDED":
            self._vel_timer.stop()
            return
        speed_ms = float(self.ui.AP_Airspeed_IntUpDn.value())
        heading_deg = (
            float(self.ui.AP_Heading_IntUpDn.value())
            if self.ui.AP_Heading_CheckBox.isChecked()
            else float(self.provider.data.heading_deg)
        )
        rad = math.radians(heading_deg % 360.0)
        vn = speed_ms * math.cos(rad)
        ve = speed_ms * math.sin(rad)
        self._send_ned_velocity(v, vn, ve, 0.0)

    def on_ap_airspeed_toggled(self, checked: bool) -> None:
        if not checked:
            self._vel_timer.stop()
            v = self.provider.vehicle
            if v is not None and self.provider.data.is_multirotor and v.mode and v.mode.name == "GUIDED":
                self._send_ned_velocity(v, 0.0, 0.0, 0.0)
                print("[AP] Speed override released -> velocity zeroed (hover).")
            else:
                print("[AP] Speed override released.")
            return

        v = self._require_guided(self.ui.AP_Airspeed_CheckBox, "AP Speed")
        if v is None:
            self._vel_timer.stop()
            return

        speed_ms = float(self.ui.AP_Airspeed_IntUpDn.value())
        if self.provider.data.is_multirotor and not self.ui.AP_Coordinate_CheckBox.isChecked():
            heading_deg = (
                float(self.ui.AP_Heading_IntUpDn.value())
                if self.ui.AP_Heading_CheckBox.isChecked()
                else float(self.provider.data.heading_deg)
            )
            rad = math.radians(heading_deg % 360.0)
            vn = speed_ms * math.cos(rad)
            ve = speed_ms * math.sin(rad)
            self._send_ned_velocity(v, vn, ve, 0.0)
            if not self._vel_timer.isActive():
                self._vel_timer.start()
            print(f"[AP] Quad forward velocity -> {speed_ms:.1f} m/s @ {heading_deg:.1f} deg (vn={vn:.2f}, ve={ve:.2f})")
        else:
            # Fixed-wing or quadcopter in coordinate-goto mode: set cruise speed limit
            self._vel_timer.stop()
            speed_type = 1 if self.provider.data.is_multirotor else 0
            msg = v.message_factory.command_long_encode(
                0, 0,
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                0, speed_type, speed_ms, -1, 0, 0, 0, 0,
            )
            v.send_mavlink(msg)
            v.flush()
            print(f"[AP] Sent target speed -> {speed_ms:.1f} m/s (type={speed_type})")

    def on_ap_heading_toggled(self, checked: bool) -> None:
        if checked and self.ui.AP_Coordinate_CheckBox.isChecked():
            self._set_checkbox_silent(self.ui.AP_Coordinate_CheckBox, False)
        if not checked:
            print("[AP] Heading override released.")
            return
        v = self._require_guided(self.ui.AP_Heading_CheckBox, "AP Heading")
        if v is None:
            return
        heading_deg = float(self.ui.AP_Heading_IntUpDn.value()) % 360.0
        msg = v.message_factory.command_long_encode(
            0, 0,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            0, heading_deg, 25.0, 0, 0, 0, 0, 0,
        )
        v.send_mavlink(msg)
        v.flush()
        print(f"[AP] Sent target heading -> {heading_deg:.1f} deg")
        # Keep forward velocity aligned with the new heading if quad speed override is active
        if self.provider.data.is_multirotor and self.ui.AP_Airspeed_CheckBox.isChecked():
            self._send_quad_velocity_keepalive()

    def on_ap_altitude_toggled(self, checked: bool) -> None:
        if not checked:
            print("[AP] Altitude override released.")
            return
        v = self._require_guided(self.ui.AP_Altitude_CheckBox, "AP Altitude")
        if v is None:
            return
        target_alt = float(self.ui.AP_Altitude_IntUpDn.value())
        if self.ui.AP_Coordinate_CheckBox.isChecked():
            lat = float(self.ui.AP_Latitude_DecUpDn.value())
            lon = float(self.ui.AP_Longitude_DecUpDn.value())
        else:
            loc = v.location.global_relative_frame
            if loc is None or loc.lat is None or loc.lon is None:
                print("[AP] Cannot set altitude: no GPS position yet.")
                self._set_checkbox_silent(self.ui.AP_Altitude_CheckBox, False)
                return
            lat, lon = float(loc.lat), float(loc.lon)
        v.simple_goto(LocationGlobalRelative(lat, lon, target_alt))
        print(f"[AP] Sent GUIDED altitude target -> ({lat:.6f}, {lon:.6f}, {target_alt:.1f} m)")

    def on_ap_coordinate_toggled(self, checked: bool) -> None:
        if checked and self.ui.AP_Heading_CheckBox.isChecked():
            self._set_checkbox_silent(self.ui.AP_Heading_CheckBox, False)
        if checked:
            self._vel_timer.stop()
        if not checked:
            print("[AP] Coordinate override released.")
            return
        v = self._require_guided(self.ui.AP_Coordinate_CheckBox, "AP Coordinate")
        if v is None:
            return
        lat = float(self.ui.AP_Latitude_DecUpDn.value())
        lon = float(self.ui.AP_Longitude_DecUpDn.value())
        if self.ui.AP_Altitude_CheckBox.isChecked():
            alt = float(self.ui.AP_Altitude_IntUpDn.value())
        else:
            loc = v.location.global_relative_frame
            alt = float(loc.alt) if loc and loc.alt is not None else 10.0
        v.simple_goto(LocationGlobalRelative(lat, lon, alt))
        print(f"[AP] Sent GUIDED goto -> ({lat:.6f}, {lon:.6f}, {alt:.1f} m)")

    def _require_vehicle(self, action_name: str) -> Optional[Vehicle]:
        if self.provider.vehicle is None:
            print(f"[Action] Cannot execute '{action_name}': UAV not connected.")
            return None
        return self.provider.vehicle


# ==============================================================================
# 9. MAIN APPLICATION WINDOW
# ==============================================================================
class GCSMainWindow(QMainWindow):
    """Loads gcspa_ui.ui, mounts proportional ViewBox PFD/ND overlays, and refreshes at 20 Hz."""

    def __init__(self, ui_path: str) -> None:
        super().__init__()
        self.setWindowTitle("GCSPA - Ground Control Station")

        ui_file = QFile(ui_path)
        if not ui_file.open(QFile.OpenModeFlag.ReadOnly):
            raise FileNotFoundError(f"Cannot open UI file: {ui_path}")
        loader = QUiLoader()
        central = loader.load(ui_file, self)
        ui_file.close()
        self.setCentralWidget(central)

        # Qt resources (:/Assets/...) are loaded via `import resources_rc`
        self.ui = GCSUIElements(central)

        # Collect pixmaps for ViewBox painters, then hide static image layers
        pfd_pixmaps = {
            "PFDPitch_Img": self.ui.PFDPitch_Img.pixmap(),
            "PFDRoll_Img": self.ui.PFDRoll_Img.pixmap(),
            "PFDRollDial_Img": self.ui.PFDRollDial_Img.pixmap(),
            "PFDCrosshair_Img": self.ui.PFDCrosshair_Img.pixmap(),
            "PFDHSI_Img": self.ui.PFDHSI_Img.pixmap(),
            "PFDHSITrackDial_Img": self.ui.PFDHSITrackDial_Img.pixmap(),
            "PFDHSIDial_Img": self.ui.PFDHSIDial_Img.pixmap(),
        }
        nd_pixmaps = {
            "NDHSI_Img": self.ui.NDHSI_Img.pixmap(),
            "NDHSITrackDial_Img": self.ui.NDHSITrackDial_Img.pixmap(),
            "NDHSIWindDial_Img": self.ui.NDHSIWindDial_Img.pixmap(),
            "NDHSICrosshair_Img": self.ui.NDHSICrosshair_Img.pixmap(),
        }

        self.ui.pfdGraphicsLayer.hide()
        self.ui.pfdHsiCenterLayer.hide()
        self.ui.ndCompassLayer.hide()
        self.ui.NDMap.hide()

        # Clear static sky/ground gradient on pfdFrame so animated PFDViewBoxWidget renders it
        self.ui.pfdFrame.setStyleSheet(
            "QFrame#pfdFrame { background: transparent; border: none; border-radius: 16px; }"
        )
        self.ui.mapFrame.setStyleSheet(
            "QFrame#mapFrame { background: transparent; border: none; border-radius: 16px; }"
        )

        # Mount custom ViewBox widgets inside pfdFrame and mapFrame
        self.pfd_view = PFDViewBoxWidget(self.ui.pfdFrame, pfd_pixmaps)
        self.nd_map = NDMapWidget(self.ui.mapFrame)
        self.nd_compass = NDCompassViewBoxWidget(self.ui.mapFrame, nd_pixmaps)

        self.ui.pfdHudOverlay.raise_()
        self.nd_map.lower()
        self.nd_compass.raise_()
        self.ui.mapHudOverlay.raise_()

        self.provider = DroneKitTelemetryProvider()
        self.updater = GCSUIUpdater(self.ui, self.pfd_view, self.nd_map, self.nd_compass)

        # Snapshot base HUD fonts/sizes so text overlays scale proportionally like ViewBox
        self._hud_metrics: dict[int, dict] = {}
        self._fcs_base_geoms: list[tuple[QWidget, object]] = []
        self._capture_hud_metrics(self.ui.pfdHudOverlay)
        self._capture_hud_metrics(self.ui.mapHudOverlay)

        # Keep overlays matched to parent frame size on resize/maximize
        self.ui.pfdFrame.installEventFilter(self)
        self.ui.mapFrame.installEventFilter(self)
        self._sync_overlay_geometries()
        self.controller = DroneKitCommandController(self.ui, self.provider, self.updater, self.nd_map)

        # Wire provider signals to UI
        self.provider.connection_changed.connect(self.updater.set_connection_visuals)
        self.provider.status_message.connect(self.ui.SystemMessage_Lbl.setText)
        self.provider.mission_loaded.connect(self.updater.populate_mission_table)
        self.provider.modes_available.connect(self.updater.set_available_modes)

        # 20 Hz UI refresh timer
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(50)

    def _capture_hud_metrics(self, overlay: QWidget) -> None:
        """Saves original stylesheet, font size, and constraints for proportional HUD scaling."""
        fcs_card = overlay.findChild(QFrame, "controlSurfacesCard")
        for w in overlay.findChildren(QWidget):
            ss = w.styleSheet() or ""
            m = re.search(r"font-size\s*:\s*(\d+(?:\.\d+)?)px", ss)
            base_px = float(m.group(1)) if m else 11.0
            self._hud_metrics[id(w)] = {
                "widget": w,
                "base_ss": ss,
                "has_font_px": m is not None,
                "base_px": base_px,
                "min_w": w.minimumWidth(),
                "min_h": w.minimumHeight(),
                "max_w": w.maximumWidth(),
                "max_h": w.maximumHeight(),
            }
            if fcs_card is not None and w.parent() is fcs_card:
                self._fcs_base_geoms.append((w, w.geometry()))
                if isinstance(w, QLabel) and w.pixmap() is not None and not w.pixmap().isNull():
                    w.setScaledContents(True)

    def _apply_hud_scale(self, overlay: QWidget, s: float) -> None:
        """Scales HUD overlay fonts, card constraints, and FCS indicators proportionally."""
        s = max(0.75, s)
        fcs_card = overlay.findChild(QFrame, "controlSurfacesCard")
        for w in overlay.findChildren(QWidget):
            info = self._hud_metrics.get(id(w))
            if info is None:
                continue
            if info["has_font_px"] or isinstance(w, (QLabel, QPushButton, QComboBox)):
                scaled_px = max(7, int(round(info["base_px"] * s)))
                base_ss = info["base_ss"]
                if info["has_font_px"]:
                    new_ss = re.sub(
                        r"font-size\s*:\s*\d+(?:\.\d+)?px",
                        f"font-size: {scaled_px}px",
                        base_ss,
                    )
                else:
                    new_ss = f"{base_ss}; font-size: {scaled_px}px;" if base_ss else f"font-size: {scaled_px}px;"
                w.setStyleSheet(new_ss)

            if 0 < info["min_w"] < 1000000:
                w.setMinimumWidth(int(round(info["min_w"] * s)))
            if 0 < info["min_h"] < 1000000:
                w.setMinimumHeight(int(round(info["min_h"] * s)))
            if 0 < info["max_w"] < 1000000:
                w.setMaximumWidth(int(round(info["max_w"] * s)))
            if 0 < info["max_h"] < 1000000:
                w.setMaximumHeight(int(round(info["max_h"] * s)))

        if fcs_card is not None:
            for child, geom in self._fcs_base_geoms:
                child.setGeometry(
                    int(round(geom.x() * s)),
                    int(round(geom.y() * s)),
                    int(round(geom.width() * s)),
                    int(round(geom.height() * s)),
                )

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        if event.type() == QEvent.Type.Resize:
            if watched is self.ui.pfdFrame:
                rect = self.ui.pfdFrame.rect()
                self.pfd_view.setGeometry(rect)
                pfd_s = min(rect.width() / 620.0, rect.height() / 460.0)
                self.updater.pfd_scale = max(0.75, pfd_s)
                self._apply_hud_scale(self.ui.pfdHudOverlay, pfd_s)
                self.ui.pfdHudOverlay.raise_()
            elif watched is self.ui.mapFrame:
                rect = self.ui.mapFrame.rect()
                self.nd_map.setGeometry(rect)
                self.nd_compass.setGeometry(rect)
                nd_s = min(rect.width() / 620.0, rect.height() / 460.0)
                self._apply_hud_scale(self.ui.mapHudOverlay, nd_s)
                self.ui.mapHudOverlay.raise_()
        return super().eventFilter(watched, event)

    def _sync_overlay_geometries(self) -> None:
        pfd_rect = self.ui.pfdFrame.rect()
        self.pfd_view.setGeometry(pfd_rect)
        if pfd_rect.width() > 0 and pfd_rect.height() > 0:
            pfd_s = min(pfd_rect.width() / 620.0, pfd_rect.height() / 460.0)
            self.updater.pfd_scale = max(0.75, pfd_s)
            self._apply_hud_scale(self.ui.pfdHudOverlay, pfd_s)

        map_rect = self.ui.mapFrame.rect()
        self.nd_map.setGeometry(map_rect)
        self.nd_compass.setGeometry(map_rect)
        if map_rect.width() > 0 and map_rect.height() > 0:
            nd_s = min(map_rect.width() / 620.0, map_rect.height() / 460.0)
            self._apply_hud_scale(self.ui.mapHudOverlay, nd_s)

    def _on_tick(self) -> None:
        snapshot = self.provider.sample_telemetry()
        self.controller.on_mode_changed(snapshot.uav_mode)
        self.updater.update(snapshot)

    def closeEvent(self, event) -> None:
        self._timer.stop()
        self.provider.disconnect_tcp()
        super().closeEvent(event)


def main() -> int:
    app = QApplication(sys.argv)
    ui_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gcspa_ui.ui")
    window = GCSMainWindow(ui_path)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())