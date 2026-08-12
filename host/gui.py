"""
Roboterarm GUI v4 – Inbetriebnahme-orientierte Tkinter-Oberfläche.

Aufbau:
    ┌─────────────────────────────────────────────────────────────┐
    │ Header: Port · Verbinden · Zustands-Badge · Stop · NOTAUS   │
    ├─────────────────────────────────────────────────────────────┤
    │ Tabs:                                                        │
    │   Achsen         – 6 Slider, Jog ±, Alle fahren, Tempo      │
    │   Inbetriebnahme – Bus-Scan, Enable, Homing, Einzeltest,    │
    │                    Alarm-Übersicht                          │
    │   Teach-In       – Positionen speichern/anfahren/Sequenz    │
    │   Einstellungen  – Geschwindigkeiten (global + pro Achse),  │
    │                    Rampen, Sicherheit, Homing-Freigabe      │
    │   Log            – Live-Log mit Level-Filter                │
    ├─────────────────────────────────────────────────────────────┤
    │ Statusleiste: Meldung · TCP-Position · Busy                 │
    └─────────────────────────────────────────────────────────────┘

Threading-Regeln:
    - Jeder Controller-Aufruf (Modbus-I/O) läuft in einem Worker-Thread.
    - GUI-Updates erfolgen ausschließlich über root.after(...) im Main-Thread.
    - Controller-Callbacks (Watchdog-Thread) werden über root.after entkoppelt.

Einstellungen werden in gui_settings.json persistiert (Bedienparameter).
Hardware-Parameter (Getriebe, Limits, DH) bleiben in robot_config.yaml.
"""

import json
import queue
import logging
import threading
import re
import tkinter as tk
from tkinter import ttk, messagebox
from tkinter.scrolledtext import ScrolledText
from pathlib import Path
from typing import Callable, List, Optional

import numpy as np

from robot_controller import RobotController, RobotState
from kinematics import get_position as fk_position
from config import (
    JOINT_NAMES, JOINT_ADDRESSES, JOINT_LIMITS_DEG,
    DEFAULT_JOINT_SPEED_DEG_S, TEST_MAX_JOINT_SPEED_DEG_S,
    SERIAL_PORT, EXTERNAL_HOMING_INPUT_CONFIRMED,
    joint_deg_per_sec_to_motor_rpm,
)

logger = logging.getLogger(__name__)

_SETTINGS_FILE = Path(__file__).parent / "gui_settings.json"
_YAML_FILE = Path(__file__).parent / "robot_config.yaml"

# Farbschema für die Zustands-Badge: (Hintergrund, Schrift)
STATE_COLORS = {
    RobotState.DISCONNECTED: ("#e0e0e0", "#555555"),
    RobotState.CONNECTED:    ("#ffe0b2", "#7a4f00"),
    RobotState.ENABLING:     ("#ffe0b2", "#7a4f00"),
    RobotState.ENABLED:      ("#bbdefb", "#0d47a1"),
    RobotState.HOMING:       ("#e1bee7", "#4a148c"),
    RobotState.READY:        ("#c8e6c9", "#1b5e20"),
    RobotState.MOVING:       ("#a5d6a7", "#1b5e20"),
    RobotState.ERROR:        ("#ffcdd2", "#b71c1c"),
    RobotState.STOPPED:      ("#ffcdd2", "#b71c1c"),
}

MAX_TEST_STEP_DEG = 10.0      # Obergrenze Einzeltest-Schritt (Inbetriebnahme)
TEST_MOVE_SPEED_DEG_S = 5.0   # Feste, langsame Geschwindigkeit für Einzeltest


# =============================================================================
# Einstellungen (persistiert in gui_settings.json)
# =============================================================================
class GuiSettings:
    """Bedienparameter der GUI. Hardware-Parameter bleiben in der YAML."""

    def __init__(self):
        self.global_speed_deg_s: float = DEFAULT_JOINT_SPEED_DEG_S
        self.axis_speed_deg_s: List[float] = [DEFAULT_JOINT_SPEED_DEG_S] * 6
        self.speed_factor_pct: int = 50          # 5–100 %
        self.test_mode: bool = True
        self.collision_check: bool = True
        self.jog_step_deg: float = 5.0
        self.accel_override_ms: int = 0          # 0 = automatisch (proportional)
        self.sequence_pause_s: float = 0.5

    def load(self):
        try:
            if _SETTINGS_FILE.exists():
                data = json.loads(_SETTINGS_FILE.read_text(encoding="utf-8"))
                self.global_speed_deg_s = float(data.get(
                    "global_speed_deg_s", self.global_speed_deg_s))
                axis = data.get("axis_speed_deg_s", self.axis_speed_deg_s)
                if isinstance(axis, list) and len(axis) == 6:
                    self.axis_speed_deg_s = [float(v) for v in axis]
                self.speed_factor_pct = int(data.get(
                    "speed_factor_pct", self.speed_factor_pct))
                self.test_mode = bool(data.get("test_mode", self.test_mode))
                self.collision_check = bool(data.get(
                    "collision_check", self.collision_check))
                self.jog_step_deg = float(data.get("jog_step_deg", self.jog_step_deg))
                self.accel_override_ms = int(data.get(
                    "accel_override_ms", self.accel_override_ms))
                self.sequence_pause_s = float(data.get(
                    "sequence_pause_s", self.sequence_pause_s))
                logger.info("GUI-Einstellungen geladen")
        except Exception as e:
            logger.warning(f"GUI-Einstellungen nicht lesbar ({e}) – Standardwerte")

    def save(self):
        data = {
            "global_speed_deg_s": self.global_speed_deg_s,
            "axis_speed_deg_s": self.axis_speed_deg_s,
            "speed_factor_pct": self.speed_factor_pct,
            "test_mode": self.test_mode,
            "collision_check": self.collision_check,
            "jog_step_deg": self.jog_step_deg,
            "accel_override_ms": self.accel_override_ms,
            "sequence_pause_s": self.sequence_pause_s,
        }
        _SETTINGS_FILE.write_text(
            json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
        logger.info("GUI-Einstellungen gespeichert")


# =============================================================================
# Log-Handler: Records → Queue → Log-Tab (Thread-sicher)
# =============================================================================
class QueueLogHandler(logging.Handler):
    def __init__(self, log_queue: queue.Queue):
        super().__init__(level=logging.DEBUG)
        self.log_queue = log_queue
        self.setFormatter(logging.Formatter(
            "%(asctime)s [%(levelname)s] %(name)s: %(message)s",
            datefmt="%H:%M:%S"))

    def emit(self, record):
        try:
            self.log_queue.put_nowait((record.levelno, self.format(record)))
        except queue.Full:
            pass


# =============================================================================
# Haupt-GUI
# =============================================================================
class RobotGUI:
    """Hauptfenster der Roboterarm-Steuerung (v4)."""

    def __init__(self):
        self.controller = RobotController()
        self.settings = GuiSettings()
        self.settings.load()

        self.root = tk.Tk()
        self.root.title("Roboterarm 6-Achs – Inbetriebnahme & Steuerung")
        self.root.geometry("1180x800")
        self.root.minsize(980, 660)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._closing = False

        self._setup_style()

        # Laufzeitzustand
        self._last_positions: List[Optional[float]] = [None] * 6
        self._action_buttons: List[tk.Widget] = []   # bei Busy deaktiviert
        self._log_queue: queue.Queue = queue.Queue(maxsize=5000)

        # Controller-Callbacks (kommen aus dem Watchdog-Thread!)
        self.controller.on_status_update = self._cb_status_update
        self.controller.on_busy_changed = self._cb_busy_changed
        self.controller.on_state_changed = self._cb_state_changed
        self.controller.on_alarm = self._cb_alarm
        self.controller.on_connection_lost = self._cb_connection_lost

        # Tk-Variablen
        self._port_var = tk.StringVar(value=SERIAL_PORT)
        self._state_var = tk.StringVar(value=RobotState.DISCONNECTED.name)
        self._status_var = tk.StringVar(value="Bereit.")
        self._tcp_var = tk.StringVar(value="TCP: –")
        self._busy_var = tk.StringVar(value="")

        self._joint_target_vars: List[tk.DoubleVar] = []
        self._joint_actual_vars: List[tk.StringVar] = []

        self._speed_var = tk.DoubleVar(value=self.settings.global_speed_deg_s)
        self._factor_var = tk.IntVar(value=self.settings.speed_factor_pct)
        self._test_mode_var = tk.BooleanVar(value=self.settings.test_mode)
        self._collision_var = tk.BooleanVar(value=self.settings.collision_check)
        self._jog_step_var = tk.DoubleVar(value=self.settings.jog_step_deg)
        self._accel_var = tk.IntVar(value=self.settings.accel_override_ms)
        self._seq_pause_var = tk.DoubleVar(value=self.settings.sequence_pause_s)
        self._axis_speed_vars: List[tk.DoubleVar] = [
            tk.DoubleVar(value=v) for v in self.settings.axis_speed_deg_s
        ]

        self._teach_name_var = tk.StringVar(value="")
        self._test_axis_var = tk.StringVar(value=JOINT_NAMES[0])
        self._test_step_var = tk.DoubleVar(value=5.0)
        self._home_axis_var = tk.StringVar(value=JOINT_NAMES[0])
        self._log_level_var = tk.StringVar(value="INFO")
        self._scan_labels: List[tk.Label] = []

        self._build_gui()
        self._apply_settings_to_controller()
        self._poll_log_queue()
        logger.info("GUI v4 gestartet")

    # =========================================================================
    # Style
    # =========================================================================

    def _setup_style(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TNotebook.Tab", padding=(14, 6))
        style.configure("TLabelframe", padding=8)
        style.configure("TLabelframe.Label", font=("", 10, "bold"))
        style.configure("Header.TFrame", background="#263238")
        style.configure("Header.TLabel", background="#263238",
                        foreground="#eceff1")
        style.configure("Actual.TLabel", font=("Courier", 13, "bold"))
        style.configure("Small.TLabel", foreground="#666666")
        style.configure("Hint.TLabel", foreground="#8a6d00")
        style.configure("Danger.TLabel", foreground="#b71c1c")
        style.configure("Ok.TLabel", foreground="#1b5e20")

    # =========================================================================
    # GUI-Aufbau
    # =========================================================================

    def _build_gui(self):
        self._build_header()

        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=6, pady=(4, 0))

        self.tab_axes = ttk.Frame(self.notebook, padding=8)
        self.tab_setup = ttk.Frame(self.notebook, padding=8)
        self.tab_teach = ttk.Frame(self.notebook, padding=8)
        self.tab_settings = ttk.Frame(self.notebook, padding=8)
        self.tab_log = ttk.Frame(self.notebook, padding=8)

        self.notebook.add(self.tab_axes, text="  Achsen  ")
        self.notebook.add(self.tab_setup, text="  Inbetriebnahme  ")
        self.notebook.add(self.tab_teach, text="  Teach-In  ")
        self.notebook.add(self.tab_settings, text="  Einstellungen  ")
        self.notebook.add(self.tab_log, text="  Log  ")

        self._build_tab_axes()
        self._build_tab_setup()
        self._build_tab_teach()
        self._build_tab_settings()
        self._build_tab_log()
        self._build_statusbar()

    # ------------------------------------------------------------- Header ---

    def _build_header(self):
        header = ttk.Frame(self.root, style="Header.TFrame", padding=(10, 8))
        header.pack(fill=tk.X)

        ttk.Label(header, text="Port:", style="Header.TLabel").pack(side=tk.LEFT)
        ttk.Entry(header, textvariable=self._port_var, width=14).pack(
            side=tk.LEFT, padx=(4, 8))
        self._btn_connect = ttk.Button(header, text="Verbinden",
                                       command=self._connect)
        self._btn_connect.pack(side=tk.LEFT)
        self._btn_disconnect = ttk.Button(header, text="Trennen",
                                          command=self._disconnect,
                                          state="disabled")
        self._btn_disconnect.pack(side=tk.LEFT, padx=(4, 12))

        ttk.Label(header, text="Zustand:", style="Header.TLabel").pack(
            side=tk.LEFT)
        self._lbl_state = tk.Label(
            header, textvariable=self._state_var, font=("", 11, "bold"),
            padx=12, pady=3, bg="#e0e0e0", fg="#555555")
        self._lbl_state.pack(side=tk.LEFT, padx=(6, 0))

        # NOTAUS und Stop: immer aktiv, nie in _action_buttons
        self._btn_estop = tk.Button(
            header, text="  ⚠  NOTAUS  ⚠  ", bg="#c62828", fg="white",
            activebackground="#8e0000", activeforeground="white",
            font=("", 13, "bold"), relief=tk.RAISED, bd=3,
            command=self._emergency_stop)
        self._btn_estop.pack(side=tk.RIGHT, padx=4)

        self._btn_stop = tk.Button(
            header, text="  Stop  ", bg="#ef6c00", fg="white",
            activebackground="#b53d00", activeforeground="white",
            font=("", 11, "bold"), command=self._stop_all)
        self._btn_stop.pack(side=tk.RIGHT, padx=8)

    # ---------------------------------------------------------- Tab Achsen ---

    def _build_tab_axes(self):
        frame = self.tab_axes

        axes = ttk.LabelFrame(frame, text="Manuelle Achssteuerung (Grad)")
        axes.pack(fill=tk.BOTH, expand=True)
        axes.columnconfigure(3, weight=1)

        hdr_font = ("", 9, "bold")
        for col, text in enumerate(
                ["Achse", "Ist", "Limits", "Ziel wählen", "Ziel", "", "Jog"]):
            ttk.Label(axes, text=text, font=hdr_font).grid(
                row=0, column=col, padx=4, pady=(2, 6), sticky="w")

        for i in range(6):
            lim_lo = float(JOINT_LIMITS_DEG[i][0])
            lim_hi = float(JOINT_LIMITS_DEG[i][1])
            target = tk.DoubleVar(value=0.0)
            actual = tk.StringVar(value="    –.–°")
            self._joint_target_vars.append(target)
            self._joint_actual_vars.append(actual)
            row = i + 1

            ttk.Label(axes, text=f"{JOINT_NAMES[i]}", width=17).grid(
                row=row, column=0, sticky="w", padx=(6, 2), pady=3)
            ttk.Label(axes, textvariable=actual, style="Actual.TLabel",
                      width=9, anchor="e").grid(row=row, column=1, padx=2)
            ttk.Label(axes, text=f"[{lim_lo:.0f}…{lim_hi:.0f}]",
                      style="Small.TLabel").grid(row=row, column=2, padx=(2, 6))

            slider = ttk.Scale(axes, from_=lim_lo, to=lim_hi, variable=target,
                               orient=tk.HORIZONTAL)
            slider.grid(row=row, column=3, sticky="ew", padx=4)

            spin = ttk.Spinbox(axes, from_=lim_lo, to=lim_hi, increment=0.5,
                               textvariable=target, width=7, format="%.1f")
            spin.grid(row=row, column=4, padx=4)

            btn_go = ttk.Button(axes, text="Fahre", width=6,
                                command=lambda idx=i: self._move_single(idx))
            btn_go.grid(row=row, column=5, padx=(4, 10))
            self._action_buttons.append(btn_go)

            jog = ttk.Frame(axes)
            jog.grid(row=row, column=6, padx=(0, 6))
            btn_minus = ttk.Button(jog, text="−", width=3,
                                   command=lambda idx=i: self._jog(idx, -1))
            btn_minus.pack(side=tk.LEFT, padx=1)
            btn_plus = ttk.Button(jog, text="＋", width=3,
                                  command=lambda idx=i: self._jog(idx, +1))
            btn_plus.pack(side=tk.LEFT, padx=1)
            self._action_buttons.extend([btn_minus, btn_plus])

        # --- Fußzeile: Tempo + Gruppenbewegung -------------------------------
        foot = ttk.Frame(frame)
        foot.pack(fill=tk.X, pady=(8, 0))

        grp_speed = ttk.LabelFrame(foot, text="Tempo")
        grp_speed.pack(side=tk.LEFT, padx=(0, 8))
        ttk.Label(grp_speed, text="Geschwindigkeit [°/s]:").grid(
            row=0, column=0, sticky="w")
        ttk.Spinbox(grp_speed, from_=1, to=90, increment=1,
                    textvariable=self._speed_var, width=5).grid(
            row=0, column=1, padx=(4, 12))
        ttk.Label(grp_speed, text="Faktor:").grid(row=0, column=2)
        ttk.Scale(grp_speed, from_=5, to=100, variable=self._factor_var,
                  orient=tk.HORIZONTAL, length=140,
                  command=lambda _v: self._on_factor_changed()).grid(
            row=0, column=3, padx=4)
        self._lbl_factor = ttk.Label(grp_speed, width=5)
        self._lbl_factor.grid(row=0, column=4)
        self._update_factor_label()
        ttk.Checkbutton(grp_speed,
                        text=f"Testmodus (max {TEST_MAX_JOINT_SPEED_DEG_S:.0f}°/s)",
                        variable=self._test_mode_var,
                        command=self._on_test_mode_changed).grid(
            row=0, column=5, padx=(12, 4))

        grp_move = ttk.LabelFrame(foot, text="Gruppenbewegung")
        grp_move.pack(side=tk.LEFT)
        btn_all = ttk.Button(grp_move, text="▶ Alle fahren",
                             command=self._move_all)
        btn_all.grid(row=0, column=0, padx=4)
        btn_zero = ttk.Button(grp_move, text="Nullstellung",
                              command=self._go_zero)
        btn_zero.grid(row=0, column=1, padx=4)
        btn_sync = ttk.Button(grp_move, text="Slider = Ist",
                              command=self._sync_sliders_to_actual)
        btn_sync.grid(row=0, column=2, padx=4)
        self._action_buttons.extend([btn_all, btn_zero])

        ttk.Label(
            frame, style="Hint.TLabel",
            text="Hinweis: Fahren ist erst nach Referenzfahrt (Zustand READY) "
                 "möglich. Für Tests ohne Homing → Tab „Inbetriebnahme“.").pack(
            anchor="w", pady=(6, 0))

    # -------------------------------------------------- Tab Inbetriebnahme ---

    def _build_tab_setup(self):
        frame = self.tab_setup
        left = ttk.Frame(frame)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))
        right = ttk.Frame(frame)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Schritt 1: Bus-Diagnose
        s1 = ttk.LabelFrame(left, text="Schritt 1 – RS485-Bus prüfen")
        s1.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(
            s1, text="Scannt die Adressen 1–6 – funktioniert auch, wenn nicht\n"
                     "alle Motoren antworten (Diagnose bei Busproblemen).",
            style="Small.TLabel").grid(
            row=0, column=0, columnspan=6, sticky="w", pady=(0, 4))
        for i in range(6):
            f = ttk.Frame(s1)
            f.grid(row=1, column=i, padx=5)
            ttk.Label(f, text=f"Adr. {JOINT_ADDRESSES[i]}",
                      style="Small.TLabel").pack()
            lbl = tk.Label(f, text="?", width=3, font=("", 12, "bold"),
                           bg="#eeeeee", fg="#555555")
            lbl.pack()
            self._scan_labels.append(lbl)
        ttk.Button(s1, text="Bus scannen", command=self._diagnose_scan).grid(
            row=2, column=0, columnspan=2, pady=(6, 2), sticky="w")

        # Schritt 2: Motoren aktivieren
        s2 = ttk.LabelFrame(left, text="Schritt 2 – Motoren aktivieren")
        s2.pack(fill=tk.X, pady=(0, 8))
        btn_en = ttk.Button(s2, text="Alle aktivieren (Enable)",
                            command=self._enable_all)
        btn_en.grid(row=0, column=0, padx=4, pady=2)
        btn_dis = ttk.Button(s2, text="Alle deaktivieren",
                             command=self._disable_all)
        btn_dis.grid(row=0, column=1, padx=4, pady=2)
        self._action_buttons.extend([btn_en, btn_dis])
        ttk.Label(s2, style="Danger.TLabel",
                  text="Deaktivieren macht die Motoren stromlos – "
                       "der Arm kann absacken!").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(2, 0))

        # Schritt 3: Referenzfahrt
        s3 = ttk.LabelFrame(left, text="Schritt 3 – Referenzfahrt (Homing)")
        s3.pack(fill=tk.X, pady=(0, 8))
        self._lbl_homing_gate = ttk.Label(s3)
        self._lbl_homing_gate.grid(row=0, column=0, columnspan=3, sticky="w")
        btn_home_all = ttk.Button(s3, text="⌂ Alle Achsen referenzieren",
                                  command=self._homing_all)
        btn_home_all.grid(row=1, column=0, padx=4, pady=4, sticky="w")
        self._action_buttons.append(btn_home_all)
        ttk.Combobox(s3, textvariable=self._home_axis_var, width=17,
                     values=list(JOINT_NAMES), state="readonly").grid(
            row=1, column=1, padx=(12, 4))
        btn_home_one = ttk.Button(s3, text="Einzelne Achse",
                                  command=self._homing_single)
        btn_home_one.grid(row=1, column=2, padx=4)
        self._action_buttons.append(btn_home_one)

        # Schritt 4: Einzeltest
        s4 = ttk.LabelFrame(left, text="Schritt 4 – Einzeltest (ohne Homing)")
        s4.pack(fill=tk.X)
        ttk.Label(
            s4, style="Danger.TLabel",
            text="⚠ Fährt eine Achse relativ zur Istposition – OHNE\n"
                 "Kollisionsprüfung! Nur mit freiem Arm und Hand am Not-Aus.").grid(
            row=0, column=0, columnspan=5, sticky="w", pady=(0, 4))
        ttk.Combobox(s4, textvariable=self._test_axis_var, width=17,
                     values=list(JOINT_NAMES), state="readonly").grid(
            row=1, column=0, padx=4)
        ttk.Label(s4, text="Schritt [°]:").grid(row=1, column=1, padx=(8, 2))
        ttk.Spinbox(s4, from_=0.5, to=MAX_TEST_STEP_DEG, increment=0.5,
                    textvariable=self._test_step_var, width=5).grid(
            row=1, column=2, padx=2)
        btn_tm = ttk.Button(s4, text="− Schritt",
                            command=lambda: self._test_move(-1))
        btn_tm.grid(row=1, column=3, padx=(8, 2))
        btn_tp = ttk.Button(s4, text="+ Schritt",
                            command=lambda: self._test_move(+1))
        btn_tp.grid(row=1, column=4, padx=2)
        self._action_buttons.extend([btn_tm, btn_tp])
        ttk.Label(s4, style="Small.TLabel",
                  text=f"Feste Testgeschwindigkeit: {TEST_MOVE_SPEED_DEG_S:.0f}°/s "
                       f"· max. Schritt ±{MAX_TEST_STEP_DEG:.0f}°").grid(
            row=2, column=0, columnspan=5, sticky="w", pady=(4, 0))

        # Rechts: Alarm-/Statusübersicht
        alarms = ttk.LabelFrame(right, text="Achsstatus & Alarme")
        alarms.pack(fill=tk.BOTH, expand=True)
        cols = ("axis", "addr", "pos", "err")
        self._alarm_tree = ttk.Treeview(alarms, columns=cols, show="headings",
                                        height=7)
        self._alarm_tree.heading("axis", text="Achse")
        self._alarm_tree.heading("addr", text="Adr.")
        self._alarm_tree.heading("pos", text="Ist [°]")
        self._alarm_tree.heading("err", text="Fehler")
        self._alarm_tree.column("axis", width=140, anchor="w")
        self._alarm_tree.column("addr", width=45, anchor="center")
        self._alarm_tree.column("pos", width=70, anchor="e")
        self._alarm_tree.column("err", width=230, anchor="w")
        self._alarm_tree.tag_configure("alarm", background="#ffcdd2")
        for i in range(6):
            self._alarm_tree.insert("", "end", iid=str(i), values=(
                JOINT_NAMES[i], JOINT_ADDRESSES[i], "–", "–"))
        self._alarm_tree.pack(fill=tk.BOTH, expand=True, pady=(0, 6))

        btns = ttk.Frame(alarms)
        btns.pack(fill=tk.X)
        btn_clear = ttk.Button(btns, text="Alarme löschen (Clear Error)",
                               command=self._clear_error)
        btn_clear.pack(side=tk.LEFT, padx=(0, 6))
        ttk.Button(btns, text="Überwachung neu starten",
                   command=self._restart_watchdog).pack(side=tk.LEFT)
        self._action_buttons.append(btn_clear)

        self._update_homing_gate_label()

    # -------------------------------------------------------- Tab Teach-In ---

    def _build_tab_teach(self):
        frame = self.tab_teach

        cols = ("name",) + tuple(f"j{i+1}" for i in range(6))
        self._teach_tree = ttk.Treeview(frame, columns=cols, show="headings",
                                        selectmode="extended", height=12)
        self._teach_tree.heading("name", text="Name")
        self._teach_tree.column("name", width=160, anchor="w")
        for i in range(6):
            self._teach_tree.heading(f"j{i+1}", text=f"J{i+1} [°]")
            self._teach_tree.column(f"j{i+1}", width=80, anchor="e")
        self._teach_tree.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        row1 = ttk.Frame(frame)
        row1.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(row1, text="Name:").pack(side=tk.LEFT)
        ttk.Entry(row1, textvariable=self._teach_name_var, width=18).pack(
            side=tk.LEFT, padx=(4, 8))
        btn_save = ttk.Button(row1, text="＋ Aktuelle Position speichern",
                              command=self._teach_save)
        btn_save.pack(side=tk.LEFT, padx=2)
        btn_go = ttk.Button(row1, text="▶ Anfahren", command=self._teach_go)
        btn_go.pack(side=tk.LEFT, padx=2)
        ttk.Button(row1, text="✕ Löschen", command=self._teach_delete).pack(
            side=tk.LEFT, padx=2)
        self._action_buttons.extend([btn_save, btn_go])

        row2 = ttk.Frame(frame)
        row2.pack(fill=tk.X)
        btn_seq = ttk.Button(row2, text="▶▶ Sequenz abspielen (Auswahl)",
                             command=self._teach_sequence)
        btn_seq.pack(side=tk.LEFT, padx=2)
        self._action_buttons.append(btn_seq)
        ttk.Label(row2, text="Pause zwischen Punkten [s]:").pack(
            side=tk.LEFT, padx=(12, 2))
        ttk.Spinbox(row2, from_=0.0, to=10.0, increment=0.5,
                    textvariable=self._seq_pause_var, width=5).pack(side=tk.LEFT)

        self._refresh_teach_tree()

    # --------------------------------------------------- Tab Einstellungen ---

    def _build_tab_settings(self):
        frame = self.tab_settings
        left = ttk.Frame(frame)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))
        right = ttk.Frame(frame)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Globale Geschwindigkeit
        g1 = ttk.LabelFrame(left, text="Geschwindigkeit (global)")
        g1.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(g1, text="Standard [°/s]:").grid(row=0, column=0, sticky="w")
        ttk.Spinbox(g1, from_=1, to=90, increment=1, textvariable=self._speed_var,
                    width=6).grid(row=0, column=1, padx=4, pady=2, sticky="w")
        ttk.Label(g1, text="Tempo-Faktor [%]:").grid(row=1, column=0, sticky="w")
        ttk.Scale(g1, from_=5, to=100, variable=self._factor_var,
                  orient=tk.HORIZONTAL, length=160,
                  command=lambda _v: self._on_factor_changed()).grid(
            row=1, column=1, padx=4, sticky="w")
        ttk.Label(
            g1, style="Small.TLabel",
            text=f"Testmodus begrenzt zusätzlich auf "
                 f"{TEST_MAX_JOINT_SPEED_DEG_S:.0f}°/s (aus robot_config.yaml).").grid(
            row=2, column=0, columnspan=2, sticky="w")

        # Achsgeschwindigkeiten
        g2 = ttk.LabelFrame(left, text="Maximale Achsgeschwindigkeit [°/s]")
        g2.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(
            g2, style="Small.TLabel",
            text="Gilt für Einzelachs-Fahrten und Jog: Es wird das Minimum\n"
                 "aus globaler und Achsgeschwindigkeit verwendet.").grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 4))
        for i in range(6):
            f = ttk.Frame(g2)
            f.grid(row=1 + i // 3, column=i % 3, padx=6, pady=2, sticky="w")
            ttk.Label(f, text=f"J{i+1}:", width=4).pack(side=tk.LEFT)
            ttk.Spinbox(f, from_=1, to=90, increment=1,
                        textvariable=self._axis_speed_vars[i], width=5).pack(
                side=tk.LEFT)

        # Bewegung
        g3 = ttk.LabelFrame(left, text="Bewegung")
        g3.pack(fill=tk.X)
        ttk.Label(g3, text="Jog-Schrittweite [°]:").grid(row=0, column=0,
                                                         sticky="w")
        ttk.Spinbox(g3, from_=0.1, to=30.0, increment=0.1,
                    textvariable=self._jog_step_var, width=6).grid(
            row=0, column=1, padx=4, pady=2, sticky="w")
        ttk.Label(g3, text="Rampen-Override [ms] (0 = auto):").grid(
            row=1, column=0, sticky="w")
        ttk.Spinbox(g3, from_=0, to=2000, increment=50,
                    textvariable=self._accel_var, width=6).grid(
            row=1, column=1, padx=4, pady=2, sticky="w")
        ttk.Label(g3, style="Small.TLabel",
                  text="Der Rampen-Override wirkt nur auf „Alle fahren“.").grid(
            row=2, column=0, columnspan=2, sticky="w")

        # Sicherheit
        g4 = ttk.LabelFrame(right, text="Sicherheit")
        g4.pack(fill=tk.X, pady=(0, 8))
        ttk.Checkbutton(g4, text="Testmodus (Geschwindigkeit limitiert)",
                        variable=self._test_mode_var,
                        command=self._on_test_mode_changed).pack(anchor="w")
        ttk.Checkbutton(g4, text="Kollisionsprüfung aktiv",
                        variable=self._collision_var,
                        command=self._on_collision_changed).pack(anchor="w")
        ttk.Label(
            g4, style="Danger.TLabel",
            text="Die Kollisionsprüfung nur zu Diagnosezwecken deaktivieren!").pack(
            anchor="w", pady=(2, 0))

        # Homing-Freigabe
        g5 = ttk.LabelFrame(right, text="Homing-Freigabe (robot_config.yaml)")
        g5.pack(fill=tk.X, pady=(0, 8))
        self._lbl_gate_settings = ttk.Label(g5)
        self._lbl_gate_settings.pack(anchor="w")
        ttk.Label(
            g5, style="Small.TLabel",
            text="Die Referenzfahrt ist gesperrt, bis der 24-V-Origin-Eingang\n"
                 "an jedem ESS-RS laut Funktionshandbuch konfiguriert wurde.").pack(
            anchor="w", pady=(2, 4))
        self._btn_gate = ttk.Button(g5, command=self._toggle_homing_gate)
        self._btn_gate.pack(anchor="w")
        self._update_homing_gate_label()

        # Persistenz
        g6 = ttk.LabelFrame(right, text="Einstellungen")
        g6.pack(fill=tk.X)
        ttk.Button(g6, text="💾 Speichern", command=self._save_settings).pack(
            side=tk.LEFT, padx=(0, 6), pady=2)
        ttk.Button(g6, text="Zurücksetzen (Standardwerte)",
                   command=self._reset_settings).pack(side=tk.LEFT, pady=2)
        ttk.Label(g6, style="Small.TLabel",
                  text="Gespeichert in host/gui_settings.json").pack(
            side=tk.LEFT, padx=10)

    # -------------------------------------------------------------- Tab Log ---

    def _build_tab_log(self):
        frame = self.tab_log
        top = ttk.Frame(frame)
        top.pack(fill=tk.X, pady=(0, 4))
        ttk.Label(top, text="Mindest-Level:").pack(side=tk.LEFT)
        ttk.Combobox(top, textvariable=self._log_level_var, width=9,
                     values=["DEBUG", "INFO", "WARNING", "ERROR"],
                     state="readonly").pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Leeren", command=self._clear_log).pack(
            side=tk.LEFT, padx=8)

        self._log_text = ScrolledText(frame, height=20, state="disabled",
                                      font=("Courier", 10))
        self._log_text.pack(fill=tk.BOTH, expand=True)
        self._log_text.tag_configure("WARNING", foreground="#b26a00")
        self._log_text.tag_configure("ERROR", foreground="#b71c1c")
        self._log_text.tag_configure("CRITICAL", foreground="#b71c1c",
                                     underline=True)

    # -------------------------------------------------------- Statusleiste ---

    def _build_statusbar(self):
        bar = ttk.Frame(self.root, padding=(8, 3))
        bar.pack(fill=tk.X, side=tk.BOTTOM)
        ttk.Label(bar, textvariable=self._status_var, anchor="w").pack(
            side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(bar, textvariable=self._busy_var,
                  style="Hint.TLabel").pack(side=tk.RIGHT, padx=(8, 0))
        ttk.Label(bar, textvariable=self._tcp_var,
                  style="Small.TLabel").pack(side=tk.RIGHT)

    # =========================================================================
    # Async-Helfer: Controller-Aufrufe nie im Main-Thread
    # =========================================================================

    def _run_async(self, label: str, fn: Callable,
                   on_success: Optional[Callable] = None):
        """Führt fn in einem Worker-Thread aus; Fehler → Dialog + Statusleiste."""
        self._set_status(f"⏳ {label}…")

        def worker():
            try:
                result = fn()
            except Exception as e:
                logger.error(f"{label} fehlgeschlagen: {e}")

                def report_error():
                    self._set_status(f"✗ {label} fehlgeschlagen")
                    messagebox.showerror(label, str(e), parent=self.root)
                self._ui(report_error)
                return

            def report_success():
                self._set_status(f"✓ {label} abgeschlossen")
                if on_success:
                    on_success(result)
            self._ui(report_success)

        threading.Thread(target=worker, daemon=True,
                         name=f"gui-{label[:20]}").start()

    def _ui(self, fn: Callable):
        """Plant fn im Tk-Main-Thread ein (Thread-sicher, robust beim Beenden)."""
        if self._closing:
            return
        try:
            self.root.after(0, fn)
        except (tk.TclError, RuntimeError):
            pass

    def _set_status(self, text: str):
        self._status_var.set(text)

    # =========================================================================
    # Controller-Callbacks (Watchdog-Thread → Main-Thread)
    # =========================================================================

    def _cb_status_update(self, statuses: List[dict]):
        def update():
            positions = []
            for i, s in enumerate(statuses):
                if i >= 6:
                    break
                if "error" in s:
                    self._joint_actual_vars[i].set("   ERR  ")
                    self._last_positions[i] = None
                    positions.append(None)
                    self._alarm_tree.item(str(i), values=(
                        JOINT_NAMES[i], JOINT_ADDRESSES[i], "–",
                        str(s["error"])[:60]), tags=("alarm",))
                else:
                    pos = s.get("position_deg", 0.0)
                    self._last_positions[i] = pos
                    positions.append(pos)
                    self._joint_actual_vars[i].set(f"{pos:8.2f}°")
                    err_code = s.get("error_code", 0)
                    err_text = s.get("error_text", "–")
                    tags = ("alarm",) if err_code else ()
                    self._alarm_tree.item(str(i), values=(
                        JOINT_NAMES[i], JOINT_ADDRESSES[i], f"{pos:.2f}",
                        err_text), tags=tags)
            # TCP-Position lokal per Vorwärtskinematik (kein Bus-Zugriff)
            if len(positions) == 6 and all(p is not None for p in positions):
                try:
                    xyz = fk_position(np.radians(positions))
                    self._tcp_var.set(
                        f"TCP: x={xyz[0]:+.3f}  y={xyz[1]:+.3f}  "
                        f"z={xyz[2]:+.3f} m")
                except Exception:
                    self._tcp_var.set("TCP: –")
        self._ui(update)

    def _cb_busy_changed(self, busy: bool):
        def update():
            state = "disabled" if busy else "normal"
            for btn in self._action_buttons:
                try:
                    btn.configure(state=state)
                except tk.TclError:
                    pass
            self._busy_var.set("⏳ Bewegung läuft…" if busy else "")
            if not busy:
                self._sync_sliders_to_actual()
        self._ui(update)

    def _cb_state_changed(self, old: RobotState, new: RobotState):
        def update():
            self._state_var.set(new.name)
            bg, fg = STATE_COLORS.get(new, ("#e0e0e0", "#555555"))
            self._lbl_state.configure(bg=bg, fg=fg)
            connected = new != RobotState.DISCONNECTED
            self._btn_connect.configure(
                state="disabled" if connected else "normal")
            self._btn_disconnect.configure(
                state="normal" if connected else "disabled")
        self._ui(update)

    def _cb_alarm(self, joint_idx: int, status: dict):
        def show():
            messagebox.showwarning(
                "Motor-Alarm",
                f"{JOINT_NAMES[joint_idx]}: "
                f"{status.get('error_text', 'Unbekannter Fehler')}\n\n"
                f"Alle Achsen wurden gestoppt. Die Statusüberwachung ist\n"
                f"pausiert – nach „Alarme löschen“ (Tab Inbetriebnahme)\n"
                f"wird sie automatisch neu gestartet.",
                parent=self.root)
        self._ui(show)

    def _cb_connection_lost(self):
        def show():
            messagebox.showerror(
                "Verbindung verloren",
                "Die Kommunikation zum Roboter ist abgerissen!\n"
                "RS485-Kabel und Spannungsversorgung prüfen,\n"
                "dann neu verbinden.",
                parent=self.root)
        self._ui(show)

    # =========================================================================
    # Aktionen: Verbindung
    # =========================================================================

    def _connect(self):
        port = self._port_var.get().strip()

        def done(found):
            self._set_status(f"Verbunden – Motoren auf Adressen {found}")
            for i, addr in enumerate(JOINT_ADDRESSES):
                self._mark_scan_result(i, addr in found)
        self._run_async("Verbinden", lambda: self.controller.connect(port), done)

    def _disconnect(self):
        self._run_async("Trennen", self.controller.disconnect)

    def _diagnose_scan(self):
        port = self._port_var.get().strip()

        def scan():
            if self.controller.is_connected:
                return self.controller.conn.scan_bus()
            from modbus_comm import ModbusConnection
            conn = ModbusConnection()
            conn.connect(port)
            try:
                return conn.scan_bus()
            finally:
                conn.disconnect()

        def done(found):
            for i, addr in enumerate(JOINT_ADDRESSES):
                self._mark_scan_result(i, addr in found)
            missing = [a for a in JOINT_ADDRESSES if a not in found]
            if missing:
                self._set_status(
                    f"Scan: {len(found)}/6 Motoren – fehlend: {missing}")
            else:
                self._set_status("Scan: Alle 6 Motoren antworten ✓")
        self._run_async("Bus-Scan", scan, done)

    def _mark_scan_result(self, index: int, found: bool):
        lbl = self._scan_labels[index]
        if found:
            lbl.configure(text="✓", bg="#c8e6c9", fg="#1b5e20")
        else:
            lbl.configure(text="✗", bg="#ffcdd2", fg="#b71c1c")

    # =========================================================================
    # Aktionen: Inbetriebnahme
    # =========================================================================

    def _enable_all(self):
        self._run_async("Motoren aktivieren", self.controller.enable_all)

    def _disable_all(self):
        if not messagebox.askyesno(
                "Motoren deaktivieren",
                "Alle Motoren stromlos schalten?\n\n"
                "⚠ Der Arm kann durch sein Eigengewicht absacken!",
                parent=self.root):
            return
        self._run_async("Motoren deaktivieren", self.controller.disable_all)

    def _homing_all(self):
        if not EXTERNAL_HOMING_INPUT_CONFIRMED:
            self._show_homing_gate_info()
            return
        if not messagebox.askyesno(
                "Referenzfahrt",
                "Referenzfahrt aller Achsen starten?\n\n"
                "• Arbeitsraum frei?\n• Hand am Not-Aus?",
                parent=self.root):
            return
        self._run_async("Referenzfahrt", self.controller.home_all)

    def _homing_single(self):
        if not EXTERNAL_HOMING_INPUT_CONFIRMED:
            self._show_homing_gate_info()
            return
        idx = JOINT_NAMES.index(self._home_axis_var.get())
        self._run_async(f"Referenzfahrt {JOINT_NAMES[idx]}",
                        lambda: self.controller.home_joint(idx))

    def _show_homing_gate_info(self):
        messagebox.showinfo(
            "Homing gesperrt",
            "Die Referenzfahrt ist gesperrt, weil die Origin-Eingänge der\n"
            "ESS-RS Treiber noch nicht als konfiguriert bestätigt wurden.\n\n"
            "1. Referenzschalter an den 24-V-Eingang jedes Treibers führen\n"
            "2. Eingang laut ESS-RS Funktionshandbuch als Origin einrichten\n"
            "3. Freigabe im Tab „Einstellungen“ setzen (oder in\n"
            "   robot_config.yaml: homing.external_input_confirmed: true)\n"
            "4. Programm neu starten",
            parent=self.root)

    def _test_move(self, direction: int):
        """Einzeltest: kleine Relativbewegung ohne Homing (Experten-Funktion)."""
        idx = JOINT_NAMES.index(self._test_axis_var.get())
        step = min(abs(float(self._test_step_var.get())),
                   MAX_TEST_STEP_DEG) * direction
        if step == 0:
            return

        def do_move():
            if not self.controller.is_connected or not self.controller.motors:
                raise RuntimeError("Nicht verbunden.")
            if self.controller.is_busy:
                raise RuntimeError("Roboter ist beschäftigt.")
            motor = self.controller.motors[idx]
            motor.enable()
            current = motor.get_position_deg()
            target = current + step
            lim = JOINT_LIMITS_DEG[idx]
            if target < lim[0] or target > lim[1]:
                raise ValueError(
                    f"Ziel {target:.1f}° läge außerhalb der Limits "
                    f"[{lim[0]:.0f}°, {lim[1]:.0f}°].")
            rpm = joint_deg_per_sec_to_motor_rpm(idx, TEST_MOVE_SPEED_DEG_S)
            motor.move_to_position(target_deg=target, speed_rpm=rpm,
                                   wait=True, timeout=30.0)

        self._run_async(
            f"Testbewegung {JOINT_NAMES[idx]} {step:+.1f}°", do_move)

    def _clear_error(self):
        def do_clear():
            self.controller.clear_error()
            # Der Watchdog beendet sich bei Alarm selbst → neu starten
            self.controller.start_watchdog()
        self._run_async("Alarme löschen", do_clear)

    def _restart_watchdog(self):
        if not self.controller.is_connected:
            messagebox.showinfo("Überwachung", "Nicht verbunden.",
                                parent=self.root)
            return
        self.controller.start_watchdog()
        self._set_status("Statusüberwachung gestartet")

    # =========================================================================
    # Aktionen: Achsen
    # =========================================================================

    def _single_axis_speed(self, idx: int) -> float:
        """Effektive Geschwindigkeit für Einzelachs-Fahrten:
        Minimum aus globaler und achsspezifischer Geschwindigkeit."""
        return min(float(self._speed_var.get()),
                   float(self._axis_speed_vars[idx].get()))

    def _move_single(self, idx: int):
        target = float(self._joint_target_vars[idx].get())
        speed = self._single_axis_speed(idx)
        self._run_async(
            f"{JOINT_NAMES[idx]} → {target:.1f}°",
            lambda: self.controller.move_joint(idx, target, speed_deg_s=speed))

    def _jog(self, idx: int, direction: int):
        if self._last_positions[idx] is None:
            messagebox.showinfo(
                "Jog", "Keine Istposition bekannt – erst verbinden.",
                parent=self.root)
            return
        step = float(self._jog_step_var.get()) * direction
        lim = JOINT_LIMITS_DEG[idx]
        target = max(float(lim[0]), min(float(lim[1]),
                                        self._last_positions[idx] + step))
        self._joint_target_vars[idx].set(round(target, 2))
        speed = self._single_axis_speed(idx)
        self._run_async(
            f"Jog {JOINT_NAMES[idx]} {step:+.1f}°",
            lambda: self.controller.move_joint(idx, target, speed_deg_s=speed))

    def _move_all(self):
        targets = [float(v.get()) for v in self._joint_target_vars]
        speed = float(self._speed_var.get())
        accel = int(self._accel_var.get()) or None
        self._run_async(
            "Alle Achsen fahren",
            lambda: self.controller.move_joints(
                targets, speed_deg_s=speed, accel_ms=accel, wait=True))

    def _go_zero(self):
        for v in self._joint_target_vars:
            v.set(0.0)
        self._move_all()

    def _sync_sliders_to_actual(self):
        for i, pos in enumerate(self._last_positions):
            if pos is not None:
                self._joint_target_vars[i].set(round(pos, 1))

    def _stop_all(self):
        self._run_async("Stop", self.controller.stop_all)

    def _emergency_stop(self):
        # NOTAUS: sofort im Worker senden, keine Rückfragen
        threading.Thread(target=self._do_estop, daemon=True,
                         name="gui-estop").start()
        self._set_status("⚠ NOTAUS ausgelöst")

    def _do_estop(self):
        try:
            self.controller.emergency_stop_all()
        except Exception as e:
            logger.error(f"NOTAUS-Fehler: {e}")

            def show():
                messagebox.showerror("NOTAUS", str(e), parent=self.root)
            self._ui(show)

    # =========================================================================
    # Aktionen: Teach-In
    # =========================================================================

    def _refresh_teach_tree(self):
        self._teach_tree.delete(*self._teach_tree.get_children())
        for name, vals in self.controller.teach_list().items():
            self._teach_tree.insert("", "end", iid=name, values=(
                name, *[f"{v:.1f}" for v in vals]))

    def _teach_save(self):
        name = self._teach_name_var.get().strip()
        if not name:
            messagebox.showwarning("Teach-In", "Bitte einen Namen eingeben.",
                                   parent=self.root)
            return
        self._run_async(
            f"Position '{name}' speichern",
            lambda: self.controller.teach_save(name),
            lambda _r: self._refresh_teach_tree())

    def _selected_teach_names(self) -> List[str]:
        return [str(iid) for iid in self._teach_tree.selection()]

    def _teach_go(self):
        names = self._selected_teach_names()
        if len(names) != 1:
            messagebox.showinfo("Teach-In",
                                "Bitte genau eine Position auswählen.",
                                parent=self.root)
            return
        speed = float(self._speed_var.get())
        self._run_async(
            f"Anfahren '{names[0]}'",
            lambda: self.controller.teach_move(names[0], speed_deg_s=speed))

    def _teach_delete(self):
        names = self._selected_teach_names()
        if not names:
            return
        if not messagebox.askyesno(
                "Teach-In", f"{len(names)} Position(en) löschen?",
                parent=self.root):
            return
        for name in names:
            self.controller.teach_delete(name)
        self._refresh_teach_tree()
        self._set_status(f"{len(names)} Teach-Position(en) gelöscht")

    def _teach_sequence(self):
        # Reihenfolge = Anzeige-Reihenfolge in der Liste
        selected = set(self._selected_teach_names())
        names = [str(iid) for iid in self._teach_tree.get_children()
                 if str(iid) in selected]
        if len(names) < 2:
            messagebox.showinfo(
                "Sequenz", "Mindestens zwei Positionen auswählen "
                           "(Strg/Umschalt + Klick).", parent=self.root)
            return
        speed = float(self._speed_var.get())
        pause = float(self._seq_pause_var.get())
        self._run_async(
            f"Sequenz ({len(names)} Punkte)",
            lambda: self.controller.teach_play_sequence(
                names, speed_deg_s=speed, pause_s=pause))

    # =========================================================================
    # Aktionen: Einstellungen
    # =========================================================================

    def _apply_settings_to_controller(self):
        self.controller.test_mode = bool(self._test_mode_var.get())
        self.controller.collision_check_enabled = bool(self._collision_var.get())
        factor = max(5, min(100, int(self._factor_var.get())))
        self.controller.set_speed_factor(factor / 100.0)

    def _on_factor_changed(self):
        self._update_factor_label()
        factor = max(5, min(100, int(self._factor_var.get())))
        try:
            self.controller.set_speed_factor(factor / 100.0)
        except ValueError as e:
            logger.warning(f"Tempo-Faktor abgelehnt: {e}")

    def _update_factor_label(self):
        if hasattr(self, "_lbl_factor"):
            self._lbl_factor.configure(text=f"{int(self._factor_var.get())} %")

    def _on_test_mode_changed(self):
        self.controller.test_mode = bool(self._test_mode_var.get())
        state = "aktiv" if self.controller.test_mode else "AUS"
        self._set_status(f"Testmodus {state}")

    def _on_collision_changed(self):
        enabled = bool(self._collision_var.get())
        if not enabled:
            if not messagebox.askyesno(
                    "Kollisionsprüfung",
                    "Kollisionsprüfung wirklich deaktivieren?\n\n"
                    "⚠ Der Arm kann sich selbst oder die Basis treffen!",
                    parent=self.root):
                self._collision_var.set(True)
                return
        self.controller.collision_check_enabled = enabled

    def _save_settings(self):
        self._collect_settings()
        try:
            self.settings.save()
            self._set_status("Einstellungen gespeichert (gui_settings.json)")
        except Exception as e:
            messagebox.showerror("Einstellungen", str(e), parent=self.root)

    def _collect_settings(self):
        try:
            self.settings.global_speed_deg_s = float(self._speed_var.get())
            self.settings.axis_speed_deg_s = [
                float(v.get()) for v in self._axis_speed_vars]
            self.settings.speed_factor_pct = int(self._factor_var.get())
            self.settings.test_mode = bool(self._test_mode_var.get())
            self.settings.collision_check = bool(self._collision_var.get())
            self.settings.jog_step_deg = float(self._jog_step_var.get())
            self.settings.accel_override_ms = int(self._accel_var.get())
            self.settings.sequence_pause_s = float(self._seq_pause_var.get())
        except (tk.TclError, ValueError) as e:
            logger.warning(f"Ungültige Eingabe in Einstellungen: {e}")

    def _reset_settings(self):
        defaults = GuiSettings()
        self._speed_var.set(defaults.global_speed_deg_s)
        for i, v in enumerate(self._axis_speed_vars):
            v.set(defaults.axis_speed_deg_s[i])
        self._factor_var.set(defaults.speed_factor_pct)
        self._test_mode_var.set(defaults.test_mode)
        self._collision_var.set(defaults.collision_check)
        self._jog_step_var.set(defaults.jog_step_deg)
        self._accel_var.set(defaults.accel_override_ms)
        self._seq_pause_var.set(defaults.sequence_pause_s)
        self._update_factor_label()
        self._apply_settings_to_controller()
        self._set_status("Einstellungen auf Standardwerte zurückgesetzt")

    # --- Homing-Freigabe (YAML-Zeile patchen, kommentarerhaltend) -----------

    def _update_homing_gate_label(self):
        confirmed = EXTERNAL_HOMING_INPUT_CONFIRMED
        text = ("✓ Freigabe gesetzt – Referenzfahrt möglich" if confirmed
                else "✗ Freigabe NICHT gesetzt – Referenzfahrt gesperrt")
        style = "Ok.TLabel" if confirmed else "Danger.TLabel"
        if hasattr(self, "_lbl_homing_gate"):
            self._lbl_homing_gate.configure(text=text, style=style)
        if hasattr(self, "_lbl_gate_settings"):
            self._lbl_gate_settings.configure(text=text, style=style)
        if hasattr(self, "_btn_gate"):
            self._btn_gate.configure(
                text=("Freigabe zurücknehmen…" if confirmed
                      else "Freigabe setzen…"))

    def _toggle_homing_gate(self):
        new_value = not EXTERNAL_HOMING_INPUT_CONFIRMED
        if new_value:
            ok = messagebox.askyesno(
                "Homing-Freigabe setzen",
                "Hiermit bestätigst du:\n\n"
                "• Der Referenzschalter jeder Achse ist am 24-V-Eingang\n"
                "  des jeweiligen ESS-RS angeschlossen.\n"
                "• Der Eingang ist laut Funktionshandbuch als\n"
                "  Origin/Homing-Eingang konfiguriert.\n\n"
                "Ohne diese Konfiguration kann die Referenzfahrt\n"
                "unkontrolliert in den Anschlag fahren!\n\nFortfahren?",
                icon="warning", parent=self.root)
            if not ok:
                return
        try:
            self._patch_yaml_homing_gate(new_value)
        except Exception as e:
            messagebox.showerror("Homing-Freigabe", str(e), parent=self.root)
            return
        messagebox.showinfo(
            "Homing-Freigabe",
            f"external_input_confirmed wurde auf "
            f"{'true' if new_value else 'false'} gesetzt.\n\n"
            "Die Änderung wird erst nach einem NEUSTART des\n"
            "Programms wirksam.",
            parent=self.root)

    @staticmethod
    def _patch_yaml_homing_gate(value: bool):
        """Ersetzt nur die Zeile 'external_input_confirmed:' in der YAML –
        alle Kommentare bleiben erhalten."""
        text = _YAML_FILE.read_text(encoding="utf-8")
        pattern = re.compile(
            r"^(\s*external_input_confirmed\s*:\s*)(true|false)\b",
            re.MULTILINE)
        if not pattern.search(text):
            raise RuntimeError(
                "Schlüssel 'external_input_confirmed' nicht in "
                "robot_config.yaml gefunden – bitte manuell setzen.")
        new_text = pattern.sub(
            lambda m: m.group(1) + ("true" if value else "false"), text,
            count=1)
        _YAML_FILE.write_text(new_text, encoding="utf-8")
        logger.info(f"robot_config.yaml: external_input_confirmed = {value}")

    # =========================================================================
    # Log-Tab
    # =========================================================================

    def _poll_log_queue(self):
        if self._closing:
            return
        min_level = getattr(logging, self._log_level_var.get(), logging.INFO)
        lines = []
        try:
            while True:
                levelno, text = self._log_queue.get_nowait()
                if levelno >= min_level:
                    lines.append((levelno, text))
        except queue.Empty:
            pass
        if lines:
            self._log_text.configure(state="normal")
            for levelno, text in lines:
                tag = logging.getLevelName(levelno)
                self._log_text.insert(
                    "end", text + "\n",
                    (tag,) if levelno >= logging.WARNING else ())
            # Puffer begrenzen
            line_count = int(self._log_text.index("end-1c").split(".")[0])
            if line_count > 2000:
                self._log_text.delete("1.0", f"{line_count - 2000}.0")
            self._log_text.see("end")
            self._log_text.configure(state="disabled")
        self.root.after(200, self._poll_log_queue)

    def _clear_log(self):
        self._log_text.configure(state="normal")
        self._log_text.delete("1.0", "end")
        self._log_text.configure(state="disabled")

    # =========================================================================
    # Lifecycle
    # =========================================================================

    def _on_close(self):
        if self.controller.is_connected:
            if not messagebox.askyesno(
                    "Beenden",
                    "Der Roboter ist noch verbunden.\n"
                    "Verbindung trennen und beenden?",
                    parent=self.root):
                return
        self._collect_settings()
        try:
            self.settings.save()
        except Exception:
            pass
        self._closing = True

        def shutdown():
            try:
                self.controller.disconnect()
            except Exception:
                pass
            try:
                self.root.after(0, self.root.destroy)
            except (tk.TclError, RuntimeError):
                pass
        threading.Thread(target=shutdown, daemon=True,
                         name="gui-shutdown").start()
        # Sicherheitsnetz: Fenster nach 3 s auf jeden Fall schließen
        self.root.after(3000, self._force_destroy)

    def _force_destroy(self):
        try:
            self.root.destroy()
        except tk.TclError:
            pass

    def run(self):
        handler = QueueLogHandler(self._log_queue)
        logging.getLogger().addHandler(handler)
        try:
            self.root.mainloop()
        finally:
            logging.getLogger().removeHandler(handler)


# =============================================================================
# Logging-Setup (Konsole + rotierendes Logfile)
# =============================================================================
def setup_logging():
    """Konfiguriert Console + File Logging (RotatingFileHandler)."""
    from logging.handlers import RotatingFileHandler

    log_dir = Path(__file__).parent / "logs"
    log_dir.mkdir(exist_ok=True)
    log_file = log_dir / "roboterarm.log"

    fmt = logging.Formatter(
        "%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S")

    console = logging.StreamHandler()
    console.setLevel(logging.INFO)
    console.setFormatter(fmt)

    file_handler = RotatingFileHandler(
        log_file, maxBytes=5 * 1024 * 1024, backupCount=3, encoding="utf-8")
    file_handler.setLevel(logging.DEBUG)
    file_handler.setFormatter(fmt)

    root_logger = logging.getLogger()
    root_logger.setLevel(logging.DEBUG)
    root_logger.addHandler(console)
    root_logger.addHandler(file_handler)

    logging.info(f"Logfile: {log_file}")


if __name__ == "__main__":
    setup_logging()
    app = RobotGUI()
    app.run()
