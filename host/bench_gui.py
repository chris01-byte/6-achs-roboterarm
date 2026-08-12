"""Standalone-GUI für die schrittweise Inbetriebnahme einzelner Achsen."""

from __future__ import annotations

import logging
import queue
import sys
import threading
import tkinter as tk
from tkinter import messagebox, ttk

from app_paths import active_config_path, log_dir
from bench_controller import BenchCancelled, BenchController, BenchState
from bus_trace import BusTraceRecorder
from config import (
    DEFAULT_ACCEL_TIME_MS,
    HOMING_MODES,
    JOINT_ADDRESSES,
    JOINT_NAMES,
    SERIAL_PORT,
)


logger = logging.getLogger(__name__)


class BenchGUI:
    def __init__(self):
        self.trace = BusTraceRecorder(max_events=20_000)
        self.controller = BenchController(self.trace)
        self.controller.on_state_changed = self._on_state_changed

        self.root = tk.Tk()
        self.root.title("ESS17-RS Einzelachsen-Bench – Aufbau & Diagnose")
        self.root.geometry("1180x820")
        self.root.minsize(980, 680)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._closing = False
        self._action_running = False
        self._status_poll_running = False
        self._trace_sequence = 0
        self._ui_queue: queue.Queue = queue.Queue()

        self._make_variables()
        self._setup_style()
        self._build()
        self._poll_ui_queue()
        self._poll_status()
        self._poll_trace()

    def _make_variables(self):
        self.port_var = tk.StringVar(value=SERIAL_PORT)
        self.address_var = tk.IntVar(value=JOINT_ADDRESSES[0])
        self.profile_var = tk.StringVar(value=JOINT_NAMES[0])
        self.scan_from_var = tk.IntVar(value=1)
        self.scan_to_var = tk.IntVar(value=6)
        self.state_var = tk.StringVar(value=BenchState.DISCONNECTED.name)
        self.message_var = tk.StringVar(value="Bereit – noch nicht verbunden.")

        self.unit_var = tk.StringVar(value="Motorumdrehungen")
        self.step_var = tk.DoubleVar(value=0.05)
        self.speed_var = tk.IntVar(value=5)
        self.accel_var = tk.IntVar(value=DEFAULT_ACCEL_TIME_MS)
        self.session_limit_var = tk.DoubleVar(value=1.0)
        self.stall_timeout_var = tk.DoubleVar(value=2.0)

        self.cycle_amplitude_var = tk.DoubleVar(value=0.25)
        self.cycle_count_var = tk.IntVar(value=10)
        self.cycle_dwell_var = tk.DoubleVar(value=0.25)
        self.cycle_progress_var = tk.DoubleVar(value=0.0)
        self.cycle_text_var = tk.StringVar(value="Kein Zyklustest aktiv.")

        self.home_mode_var = tk.IntVar(value=HOMING_MODES[0])
        self.home_speed_var = tk.IntVar(value=5)
        self.home_return_var = tk.IntVar(value=2)
        self.home_timeout_var = tk.DoubleVar(value=60.0)
        self.home_confirm_var = tk.BooleanVar(value=False)

        self.register_var = tk.StringVar(value="0x0007")
        self.register_result_var = tk.StringVar(value="–")
        self.recording_var = tk.StringVar(value="CSV-Aufzeichnung: aus")

        self.status_vars = {
            "position_pulses": tk.StringVar(value="–"),
            "position_motor_revs": tk.StringVar(value="–"),
            "position_deg": tk.StringVar(value="–"),
            "session_offset_motor_revs": tk.StringVar(value="–"),
            "speed_rpm": tk.StringVar(value="–"),
            "motion_status": tk.StringVar(value="–"),
            "error_text": tk.StringVar(value="–"),
            "target_error_pulses": tk.StringVar(value="–"),
        }

    def _setup_style(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Header.TFrame", background="#263238")
        style.configure("Header.TLabel", background="#263238", foreground="#eceff1")
        style.configure("State.TLabel", font=("", 11, "bold"), padding=(8, 3))
        style.configure("Danger.TLabel", foreground="#b71c1c")
        style.configure("Hint.TLabel", foreground="#735c00")
        style.configure("Value.TLabel", font=("Courier", 11, "bold"))
        style.configure("TLabelframe.Label", font=("", 10, "bold"))

    def _build(self):
        self._build_header()
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        self.control_tab = ttk.Frame(self.notebook, padding=10)
        self.cycle_tab = ttk.Frame(self.notebook, padding=10)
        self.home_tab = ttk.Frame(self.notebook, padding=10)
        self.bus_tab = ttk.Frame(self.notebook, padding=8)
        self.notebook.add(self.control_tab, text="  Einzelachse  ")
        self.notebook.add(self.cycle_tab, text="  Schmierung & Blockadetest  ")
        self.notebook.add(self.home_tab, text="  Homing & Register  ")
        self.notebook.add(self.bus_tab, text="  Bus-Log  ")

        self._build_control_tab()
        self._build_cycle_tab()
        self._build_home_tab()
        self._build_bus_tab()

        bar = ttk.Frame(self.root, padding=(8, 4))
        bar.pack(fill=tk.X, side=tk.BOTTOM)
        ttk.Label(bar, textvariable=self.message_var).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(bar, textvariable=self.recording_var).pack(side=tk.RIGHT)

    def _build_header(self):
        header = ttk.Frame(self.root, style="Header.TFrame", padding=8)
        header.pack(fill=tk.X)
        ttk.Label(header, text="Port:", style="Header.TLabel").grid(row=0, column=0)
        ttk.Entry(header, textvariable=self.port_var, width=14).grid(row=0, column=1, padx=(4, 10))
        ttk.Label(header, text="Adresse:", style="Header.TLabel").grid(row=0, column=2)
        ttk.Spinbox(header, from_=1, to=247, textvariable=self.address_var, width=5).grid(row=0, column=3, padx=(4, 10))
        ttk.Label(header, text="Achsprofil:", style="Header.TLabel").grid(row=0, column=4)
        profile = ttk.Combobox(header, textvariable=self.profile_var,
                               values=list(JOINT_NAMES), state="readonly", width=17)
        profile.grid(row=0, column=5, padx=(4, 8))
        profile.bind("<<ComboboxSelected>>", self._profile_changed)
        ttk.Button(header, text="Verbinden", command=self._connect).grid(row=0, column=6, padx=2)
        ttk.Button(header, text="Trennen", command=self._disconnect).grid(row=0, column=7, padx=2)
        self.state_label = ttk.Label(header, textvariable=self.state_var, style="State.TLabel")
        self.state_label.grid(row=1, column=0, columnspan=2, sticky="w", pady=(6, 0))
        ttk.Button(header, text="■ STOP", command=lambda: self._stop(False)).grid(row=1, column=6, padx=3, pady=(6, 0))
        tk.Button(header, text="⚠ NOTAUS", bg="#c62828", fg="white",
                  font=("", 10, "bold"), command=lambda: self._stop(True)).grid(row=1, column=7, padx=3, pady=(6, 0))
        header.columnconfigure(5, weight=1)

    def _build_control_tab(self):
        left = ttk.Frame(self.control_tab)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))
        right = ttk.Frame(self.control_tab)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        scan = ttk.LabelFrame(left, text="Bus finden")
        scan.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(scan, text="Adressbereich:").grid(row=0, column=0, padx=4, pady=5)
        ttk.Spinbox(scan, from_=1, to=247, textvariable=self.scan_from_var, width=5).grid(row=0, column=1)
        ttk.Label(scan, text="bis").grid(row=0, column=2, padx=3)
        ttk.Spinbox(scan, from_=1, to=247, textvariable=self.scan_to_var, width=5).grid(row=0, column=3)
        ttk.Button(scan, text="Scannen", command=self._scan).grid(row=0, column=4, padx=8)
        ttk.Label(scan, text="Der Scan funktioniert mit einem einzelnen angeschlossenen Motor.",
                  style="Hint.TLabel").grid(row=1, column=0, columnspan=5, sticky="w", padx=4)

        power = ttk.LabelFrame(left, text="Motorfreigabe")
        power.pack(fill=tk.X, pady=(0, 8))
        ttk.Button(power, text="Enable", command=lambda: self._action("Enable", self.controller.enable)).pack(side=tk.LEFT, padx=5, pady=6)
        ttk.Button(power, text="Disable (stromlos)", command=self._disable).pack(side=tk.LEFT, padx=5)
        ttk.Button(power, text="Clear Error", command=lambda: self._action("Clear Error", self.controller.clear_alarm)).pack(side=tk.LEFT, padx=5)

        limits = ttk.LabelFrame(left, text="Bewegungsgrenzen dieser Aufbau-Session")
        limits.pack(fill=tk.X, pady=(0, 8))
        ttk.Label(limits, text="Max. Abstand vom Startpunkt [Motor-U]:").grid(row=0, column=0, sticky="w", padx=4, pady=4)
        ttk.Spinbox(limits, from_=0.01, to=100.0, increment=0.05,
                    textvariable=self.session_limit_var, width=8).grid(row=0, column=1, padx=4)
        ttk.Button(limits, text="Aktuelle Position als neues Zentrum",
                   command=lambda: self._action("Zentrum setzen", self.controller.rebase_session_center)).grid(row=1, column=0, columnspan=2, sticky="w", padx=4, pady=4)
        ttk.Label(limits, text="Jede nicht referenzierte Bewegung wird zusätzlich gegen diese Hülle geprüft.",
                  style="Hint.TLabel").grid(row=2, column=0, columnspan=2, sticky="w", padx=4)

        move = ttk.LabelFrame(left, text="Langsame Einzelbewegung")
        move.pack(fill=tk.X)
        ttk.Label(move, text="Einheit:").grid(row=0, column=0, sticky="w", padx=4, pady=4)
        units = ttk.Combobox(move, textvariable=self.unit_var,
                             values=["Motorumdrehungen", "Gelenkgrad (Achsprofil)"],
                             state="readonly", width=23)
        units.grid(row=0, column=1, columnspan=2, sticky="w", padx=4)
        units.bind("<<ComboboxSelected>>", self._unit_changed)
        ttk.Label(move, text="Schritt:").grid(row=1, column=0, sticky="w", padx=4)
        ttk.Spinbox(move, from_=0.001, to=360.0, increment=0.01,
                    textvariable=self.step_var, width=8).grid(row=1, column=1, sticky="w", padx=4)
        ttk.Label(move, text="Motor-rpm:").grid(row=2, column=0, sticky="w", padx=4)
        ttk.Spinbox(move, from_=1, to=60, textvariable=self.speed_var, width=8).grid(row=2, column=1, sticky="w", padx=4)
        ttk.Label(move, text="Rampe [ms]:").grid(row=3, column=0, sticky="w", padx=4)
        ttk.Spinbox(move, from_=50, to=10000, increment=50,
                    textvariable=self.accel_var, width=8).grid(row=3, column=1, sticky="w", padx=4)
        ttk.Label(move, text="Blockade nach [s] ohne Fortschritt:").grid(row=4, column=0, sticky="w", padx=4)
        ttk.Spinbox(move, from_=0.5, to=30.0, increment=0.5,
                    textvariable=self.stall_timeout_var, width=8).grid(row=4, column=1, sticky="w", padx=4)
        ttk.Button(move, text="◀ − Schritt", command=lambda: self._move_step(-1)).grid(row=5, column=0, padx=4, pady=8)
        ttk.Button(move, text="+ Schritt ▶", command=lambda: self._move_step(1)).grid(row=5, column=1, padx=4, pady=8)

        status = ttk.LabelFrame(right, text="Live-Status der ausgewählten Achse")
        status.pack(fill=tk.BOTH, expand=True)
        rows = [
            ("Position [Pulse]", "position_pulses"),
            ("Motorposition [U]", "position_motor_revs"),
            ("Gelenkwinkel laut Profil [°]", "position_deg"),
            ("Abstand Session-Zentrum [Motor-U]", "session_offset_motor_revs"),
            ("Istgeschwindigkeit [rpm]", "speed_rpm"),
            ("Motion Status", "motion_status"),
            ("Restfehler [Pulse]", "target_error_pulses"),
            ("Treiberfehler", "error_text"),
        ]
        for row, (label, key) in enumerate(rows):
            ttk.Label(status, text=label + ":").grid(row=row, column=0, sticky="w", padx=6, pady=6)
            ttk.Label(status, textvariable=self.status_vars[key], style="Value.TLabel").grid(row=row, column=1, sticky="w", padx=6)
        ttk.Label(status, text="Die Blockadeerkennung stoppt bei Motoralarm, Timeout oder ausbleibender Positionsänderung.",
                  style="Hint.TLabel", wraplength=420).grid(row=len(rows), column=0, columnspan=2, sticky="w", padx=6, pady=10)

    def _build_cycle_tab(self):
        info = ttk.LabelFrame(self.cycle_tab, text="Langsamer Pendeltest")
        info.pack(fill=tk.X, pady=(0, 10))
        ttk.Label(info, wraplength=1050, justify=tk.LEFT,
                  text="Der Motor fährt abwechselnd um die aktuelle Position. Das eignet sich zum Verteilen von Schmiermittel und zum Erkennen schwergängiger Stellen. Jede Teilfahrt überwacht Alarm, Zielabweichung und Positionsfortschritt; am Ende wird zur Startposition zurückgefahren.").pack(anchor="w", padx=6, pady=6)

        params = ttk.LabelFrame(self.cycle_tab, text="Parameter (immer in Motorumdrehungen)")
        params.pack(fill=tk.X, pady=(0, 10))
        fields = [
            ("Amplitude ± [Motor-U]", self.cycle_amplitude_var, 0.001, 100.0, 0.05),
            ("Zyklen", self.cycle_count_var, 1, 1000, 1),
            ("Pause an Endpunkten [s]", self.cycle_dwell_var, 0.0, 60.0, 0.1),
            ("Motor-rpm", self.speed_var, 1, 60, 1),
            ("Blockade-Zeit [s]", self.stall_timeout_var, 0.5, 30.0, 0.5),
        ]
        for row, (label, var, lower, upper, step) in enumerate(fields):
            ttk.Label(params, text=label + ":").grid(row=row, column=0, sticky="w", padx=6, pady=4)
            ttk.Spinbox(params, from_=lower, to=upper, increment=step,
                        textvariable=var, width=10).grid(row=row, column=1, sticky="w", padx=6)
        ttk.Button(params, text="▶ Zyklustest starten", command=self._start_cycle).grid(row=6, column=0, padx=6, pady=10, sticky="w")
        ttk.Button(params, text="■ Test stoppen", command=lambda: self._stop(False)).grid(row=6, column=1, padx=6, pady=10, sticky="w")

        progress = ttk.LabelFrame(self.cycle_tab, text="Fortschritt")
        progress.pack(fill=tk.X)
        ttk.Progressbar(progress, variable=self.cycle_progress_var, maximum=100).pack(fill=tk.X, padx=8, pady=8)
        ttk.Label(progress, textvariable=self.cycle_text_var).pack(anchor="w", padx=8, pady=(0, 8))

    def _build_home_tab(self):
        home = ttk.LabelFrame(self.home_tab, text="Kontrollierter Homing-Test dieser Einzelachse")
        home.pack(fill=tk.X, pady=(0, 10))
        ttk.Label(home, text="Der Test gilt nur für die oben gewählte Modbus-Adresse und das Achsprofil.",
                  style="Hint.TLabel").grid(row=0, column=0, columnspan=3, sticky="w", padx=6, pady=4)
        fields = [
            ("Homing-Modus aus ESS17-RS-Handbuch", self.home_mode_var, 0, 65535, 1),
            ("Suchgeschwindigkeit [rpm]", self.home_speed_var, 1, 60, 1),
            ("Rückfahrgeschwindigkeit [rpm]", self.home_return_var, 1, 60, 1),
            ("Timeout [s]", self.home_timeout_var, 1, 600, 1),
        ]
        for row, (label, var, lower, upper, step) in enumerate(fields, start=1):
            ttk.Label(home, text=label + ":").grid(row=row, column=0, sticky="w", padx=6, pady=4)
            ttk.Spinbox(home, from_=lower, to=upper, increment=step,
                        textvariable=var, width=10).grid(row=row, column=1, sticky="w", padx=6)
        ttk.Checkbutton(
            home, variable=self.home_confirm_var,
            text="Ich bestätige: Origin-Eingang und Referenzschalter dieser Achse sind verdrahtet und im Treiber konfiguriert."
        ).grid(row=5, column=0, columnspan=3, sticky="w", padx=6, pady=8)
        ttk.Button(home, text="⌂ Homing-Test starten", command=self._start_home).grid(row=6, column=0, padx=6, pady=8, sticky="w")

        register = ttk.LabelFrame(self.home_tab, text="Read-only Registerdiagnose")
        register.pack(fill=tk.X)
        ttk.Label(register, text="Registeradresse (hex oder dezimal):").grid(row=0, column=0, padx=6, pady=8)
        ttk.Entry(register, textvariable=self.register_var, width=12).grid(row=0, column=1, padx=4)
        ttk.Button(register, text="Register lesen", command=self._read_register).grid(row=0, column=2, padx=6)
        ttk.Label(register, textvariable=self.register_result_var, style="Value.TLabel").grid(row=0, column=3, padx=10)
        ttk.Label(register, text="Bewusst nur lesend: beliebige Registerschreibzugriffe sind in diesem Tool gesperrt.",
                  style="Hint.TLabel").grid(row=1, column=0, columnspan=4, sticky="w", padx=6, pady=(0, 8))

    def _build_bus_tab(self):
        controls = ttk.Frame(self.bus_tab)
        controls.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(controls, text="● CSV-Aufzeichnung starten", command=self._start_recording).pack(side=tk.LEFT, padx=3)
        ttk.Button(controls, text="■ Aufzeichnung stoppen", command=self._stop_recording).pack(side=tk.LEFT, padx=3)
        ttk.Button(controls, text="Anzeige leeren", command=self._clear_trace).pack(side=tk.LEFT, padx=3)
        ttk.Label(controls, text="RAW = echtes RTU-Telegramm · OP = dekodierter Registerzugriff",
                  style="Hint.TLabel").pack(side=tk.RIGHT, padx=6)

        cols = ("time", "dir", "layer", "slave", "operation", "address", "data", "message")
        self.trace_tree = ttk.Treeview(self.bus_tab, columns=cols, show="headings", height=24)
        headings = {
            "time": "Zeit", "dir": "Richtung", "layer": "Ebene",
            "slave": "Adr.", "operation": "Operation", "address": "Register",
            "data": "Daten / RAW Hex", "message": "Info",
        }
        widths = {"time": 95, "dir": 62, "layer": 55, "slave": 45,
                  "operation": 155, "address": 70, "data": 360, "message": 190}
        for col in cols:
            self.trace_tree.heading(col, text=headings[col])
            self.trace_tree.column(col, width=widths[col], anchor="w")
        scroll = ttk.Scrollbar(self.bus_tab, orient=tk.VERTICAL, command=self.trace_tree.yview)
        self.trace_tree.configure(yscrollcommand=scroll.set)
        self.trace_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

    def _profile_changed(self, _event=None):
        index = JOINT_NAMES.index(self.profile_var.get())
        self.address_var.set(JOINT_ADDRESSES[index])
        self.home_mode_var.set(HOMING_MODES[index])

    def _unit_changed(self, _event=None):
        self.step_var.set(0.05 if self.unit_var.get() == "Motorumdrehungen" else 1.0)

    def _queue_ui(self, fn):
        self._ui_queue.put(fn)

    def _poll_ui_queue(self):
        if self._closing:
            return
        try:
            while True:
                self._ui_queue.get_nowait()()
        except queue.Empty:
            pass
        self.root.after(50, self._poll_ui_queue)

    def _action(self, label, fn, done=None):
        if self._action_running:
            messagebox.showinfo("Bench", "Eine Aktion läuft bereits.", parent=self.root)
            return
        self._action_running = True
        self.message_var.set(f"{label} läuft …")

        def worker():
            try:
                result = fn()
            except BenchCancelled as error:
                self._queue_ui(
                    lambda error=error: self.message_var.set(str(error)))
            except Exception as error:
                logger.exception("Bench-Aktion fehlgeschlagen")
                self._queue_ui(lambda error=error: self._show_error(label, error))
            else:
                self._queue_ui(lambda result=result: self._action_done(label, result, done))
            finally:
                self._queue_ui(lambda: setattr(self, "_action_running", False))

        threading.Thread(target=worker, daemon=True, name=f"bench-{label}").start()

    def _action_done(self, label, result, done):
        self.message_var.set(f"{label} abgeschlossen.")
        if done:
            done(result)

    def _show_error(self, label, error):
        self.message_var.set(f"{label} fehlgeschlagen: {error}")
        messagebox.showerror(label, str(error), parent=self.root)

    def _connect(self):
        index = JOINT_NAMES.index(self.profile_var.get())
        self._action(
            "Verbinden",
            lambda: self.controller.connect(
                self.port_var.get(), int(self.address_var.get()), index),
        )

    def _disconnect(self):
        self._action("Trennen", self.controller.disconnect)

    def _scan(self):
        start, end = int(self.scan_from_var.get()), int(self.scan_to_var.get())
        if start > end:
            start, end = end, start
        self._action(
            "Bus-Scan",
            lambda: self.controller.scan(self.port_var.get(), range(start, end + 1)),
            lambda found: self.message_var.set(f"Bus-Scan: gefunden {found or 'keine Adresse'}"),
        )

    def _disable(self):
        if messagebox.askyesno(
            "Motor deaktivieren",
            "Ausgewählten Motor stromlos schalten? Ein montiertes Segment kann absacken.",
            parent=self.root,
        ):
            self._action("Disable", self.controller.disable)

    def _move_step(self, direction):
        step = abs(float(self.step_var.get())) * direction
        kwargs = {
            "speed_rpm": int(self.speed_var.get()),
            "accel_ms": int(self.accel_var.get()),
            "session_limit_revs": float(self.session_limit_var.get()),
            "stall_timeout_s": float(self.stall_timeout_var.get()),
        }
        if self.unit_var.get() == "Motorumdrehungen":
            def move():
                return self.controller.move_relative_motor_revs(step, **kwargs)
        else:
            def move():
                return self.controller.move_relative_joint_degrees(step, **kwargs)
        self._action(f"Schritt {step:+g}", move)

    def _start_cycle(self):
        self.cycle_progress_var.set(0)
        self.cycle_text_var.set("Zyklustest startet …")

        def progress(current, total, result):
            self._queue_ui(lambda: self._update_cycle_progress(current, total, result))

        self._action(
            "Zyklustest",
            lambda: self.controller.run_cycle_test(
                amplitude_revs=float(self.cycle_amplitude_var.get()),
                cycles=int(self.cycle_count_var.get()),
                speed_rpm=int(self.speed_var.get()),
                accel_ms=int(self.accel_var.get()),
                dwell_s=float(self.cycle_dwell_var.get()),
                session_limit_revs=float(self.session_limit_var.get()),
                stall_timeout_s=float(self.stall_timeout_var.get()),
                progress=progress,
            ),
            lambda result: self.cycle_text_var.set(
                f"Fertig: {result['cycles']} Zyklen, {result['duration_s']:.1f} s"),
        )

    def _update_cycle_progress(self, current, total, result):
        self.cycle_progress_var.set(current / total * 100)
        self.cycle_text_var.set(
            f"Teilfahrt {current}/{total} · {result['duration_s']:.2f} s · "
            f"Restfehler {result['final_error_pulses']} Pulse"
        )

    def _start_home(self):
        if not self.home_confirm_var.get():
            messagebox.showwarning(
                "Homing-Test",
                "Bitte die Verdrahtungs-/Konfigurationsbestätigung aktivieren.",
                parent=self.root,
            )
            return
        if not messagebox.askyesno(
            "Homing-Test starten",
            "Ist die einzelne Achse frei beweglich und der Hardware-Not-Aus erreichbar?",
            icon="warning", parent=self.root,
        ):
            return
        self._action(
            "Homing-Test",
            lambda: self.controller.home_test(
                confirmed=True,
                mode=int(self.home_mode_var.get()),
                speed_rpm=int(self.home_speed_var.get()),
                return_speed_rpm=int(self.home_return_var.get()),
                accel_ms=int(self.accel_var.get()),
                timeout_s=float(self.home_timeout_var.get()),
            ),
            lambda result: self.message_var.set(
                f"Homing bestätigt: {result['position_pulses']} Pulse, "
                f"{result['duration_s']:.1f} s"),
        )

    def _read_register(self):
        def read():
            address = int(self.register_var.get().strip(), 0)
            return address, self.controller.read_register(address)

        self._action(
            "Register lesen", read,
            lambda result: self.register_result_var.set(
                f"0x{result[0]:04X} = 0x{result[1]:04X} ({result[1]})"),
        )

    def _stop(self, emergency):
        def worker():
            try:
                self.controller.stop(emergency=emergency)
            except Exception as error:
                self._queue_ui(lambda error=error: self._show_error("NOTAUS" if emergency else "Stop", error))
            else:
                self._queue_ui(lambda: self.message_var.set("NOTAUS ausgelöst." if emergency else "Bewegung gestoppt."))
        threading.Thread(target=worker, daemon=True, name="bench-stop").start()

    def _on_state_changed(self, state):
        self._queue_ui(lambda: self._set_state_display(state))

    def _set_state_display(self, state):
        self.state_var.set(state.name)
        colors = {
            BenchState.DISCONNECTED: ("#eeeeee", "#555555"),
            BenchState.CONNECTED: ("#ffe0b2", "#7a4f00"),
            BenchState.ENABLED: ("#bbdefb", "#0d47a1"),
            BenchState.MOVING: ("#c8e6c9", "#1b5e20"),
            BenchState.HOMING: ("#e1bee7", "#4a148c"),
            BenchState.STOPPED: ("#ffcdd2", "#b71c1c"),
            BenchState.ERROR: ("#ffcdd2", "#b71c1c"),
        }
        bg, fg = colors[state]
        self.state_label.configure(background=bg, foreground=fg)

    def _poll_status(self):
        if self._closing:
            return
        if (self.controller.state != BenchState.DISCONNECTED and
                not self._status_poll_running):
            self._status_poll_running = True

            def worker():
                try:
                    status = self.controller.get_status()
                except Exception:
                    pass
                else:
                    self._queue_ui(lambda: self._display_status(status))
                finally:
                    self._status_poll_running = False
            threading.Thread(target=worker, daemon=True, name="bench-status").start()
        self.root.after(300, self._poll_status)

    def _display_status(self, status):
        self.status_vars["position_pulses"].set(str(status["position_pulses"]))
        self.status_vars["position_motor_revs"].set(f"{status['position_motor_revs']:.5f}")
        self.status_vars["position_deg"].set(f"{status['position_deg']:.3f}")
        self.status_vars["session_offset_motor_revs"].set(f"{status['session_offset_motor_revs']:+.5f}")
        self.status_vars["speed_rpm"].set(str(status["speed_rpm"]))
        self.status_vars["motion_status"].set(f"0x{status['motion_status']:04X}")
        self.status_vars["error_text"].set(status["error_text"])
        error = status.get("target_error_pulses")
        self.status_vars["target_error_pulses"].set("–" if error is None else str(error))

    def _poll_trace(self):
        if self._closing:
            return
        events = self.trace.snapshot(self._trace_sequence)
        for event in events:
            self._trace_sequence = max(self._trace_sequence, event.sequence)
            timestamp = event.timestamp.split("T")[-1][:12]
            address = "" if event.address is None else f"0x{event.address:04X}"
            data = event.payload_hex or event.values
            self.trace_tree.insert("", "end", values=(
                timestamp, event.direction, event.layer,
                "" if event.slave_id is None else event.slave_id,
                event.operation, address, data, event.message,
            ))
        children = self.trace_tree.get_children()
        if len(children) > 2000:
            self.trace_tree.delete(*children[:len(children) - 2000])
        if events:
            self.trace_tree.yview_moveto(1.0)
        self.root.after(150, self._poll_trace)

    def _start_recording(self):
        path = self.trace.start_recording()
        self.recording_var.set(f"CSV: {path.name}")
        self.message_var.set(f"Busaufzeichnung läuft: {path}")

    def _stop_recording(self):
        path = self.trace.stop_recording()
        self.recording_var.set("CSV-Aufzeichnung: aus")
        if path:
            self.message_var.set(f"Buslog gespeichert: {path}")

    def _clear_trace(self):
        self.trace.clear()
        self.trace_tree.delete(*self.trace_tree.get_children())

    def _on_close(self):
        self._closing = True
        try:
            self.trace.close()
        finally:
            try:
                self.controller.disconnect()
            except Exception:
                pass
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def setup_logging():
    from logging.handlers import RotatingFileHandler

    formatter = logging.Formatter(
        "%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    console = logging.StreamHandler()
    console.setFormatter(formatter)
    file_handler = RotatingFileHandler(
        log_dir() / "bench_tool.log", maxBytes=5 * 1024 * 1024,
        backupCount=3, encoding="utf-8")
    file_handler.setFormatter(formatter)
    logging.basicConfig(level=logging.INFO, handlers=[console, file_handler])


def application_self_test() -> int:
    """Prüft ein App-Bundle ohne Buszugriff oder Motorbefehle."""
    import serial  # noqa: F401 - stellt das gebündelte RTU-Backend sicher

    config_path = active_config_path()
    if not config_path.is_file():
        raise RuntimeError(f"Konfiguration fehlt: {config_path}")
    target = log_dir() / ".write-test"
    target.write_text("ok", encoding="utf-8")
    target.unlink()
    return 0


def main(argv=None) -> int:
    arguments = sys.argv[1:] if argv is None else list(argv)
    if "--self-test" in arguments:
        return application_self_test()
    setup_logging()
    BenchGUI().run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
