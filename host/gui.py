"""
Roboterarm GUI v3 – Tkinter-Oberfläche mit:
    - Zustandsanzeige (State Machine)
    - Busy-Flag: Buttons deaktiviert während Bewegung
    - Geschwindigkeit in °/s
    - Slider-Sync: Ist-Position → Slider nach Bewegung
    - Teach-In: Positionen speichern/laden/abspielen
    - Homing-Status pro Achse
    - NOTAUS-Button (immer aktiv)
"""

import tkinter as tk
from tkinter import ttk, messagebox
import logging
import threading
from typing import List

from robot_controller import RobotController, RobotState
from config import (
    JOINT_NAMES, JOINT_LIMITS_DEG, DEFAULT_JOINT_SPEED_DEG_S, SERIAL_PORT,
)

logger = logging.getLogger(__name__)


class RobotGUI:
    """Hauptfenster der Roboterarm-Steuerung."""

    def __init__(self):
        self.controller = RobotController()
        self.root = tk.Tk()
        self.root.title("Roboterarm 6-Achs – v3")
        self.root.geometry("1100x750")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # Callbacks
        self.controller.on_status_update = self._on_status_update
        self.controller.on_busy_changed = self._on_busy_changed
        self.controller.on_state_changed = self._on_state_changed
        self.controller.on_alarm = self._on_alarm
        self.controller.on_connection_lost = self._on_connection_lost

        # Variablen
        self._joint_vars: List[tk.DoubleVar] = []
        self._joint_actual: List[tk.StringVar] = []
        self._speed_var = tk.DoubleVar(value=DEFAULT_JOINT_SPEED_DEG_S)
        self._speed_factor_var = tk.DoubleVar(value=0.5)
        self._test_mode_var = tk.BooleanVar(value=True)
        self._state_var = tk.StringVar(value="DISCONNECTED")
        self._port_var = tk.StringVar(value=SERIAL_PORT)
        self._collision_var = tk.BooleanVar(value=True)
        self._teach_name_var = tk.StringVar(value="")

        # Buttons die bei Busy deaktiviert werden
        self._action_buttons: List[tk.Widget] = []

        self._build_gui()
        logger.info("GUI gestartet")

    # =========================================================================
    # GUI Aufbau
    # =========================================================================

    def _build_gui(self):
        # Oberer Bereich: Verbindung + Status
        top = ttk.Frame(self.root, padding=5)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Port:").pack(side=tk.LEFT)
        ttk.Entry(top, textvariable=self._port_var, width=10).pack(side=tk.LEFT, padx=5)
        self._btn_connect = ttk.Button(top, text="Verbinden", command=self._connect)
        self._btn_connect.pack(side=tk.LEFT, padx=5)
        self._btn_disconnect = ttk.Button(top, text="Trennen", command=self._disconnect)
        self._btn_disconnect.pack(side=tk.LEFT)

        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=10)
        ttk.Label(top, text="Zustand:").pack(side=tk.LEFT)
        self._lbl_state = ttk.Label(top, textvariable=self._state_var, font=("", 11, "bold"))
        self._lbl_state.pack(side=tk.LEFT, padx=5)

        # NOTAUS – immer aktiv, rote Farbe
        self._btn_estop = tk.Button(
            top, text="\u26A0 NOTAUS \u26A0", bg="red", fg="white",
            font=("", 12, "bold"), command=self._emergency_stop
        )
        self._btn_estop.pack(side=tk.RIGHT, padx=10)

        # Achsen-Bereich
        axes_frame = ttk.LabelFrame(self.root, text="Achsen (Grad)", padding=10)
        axes_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        for i in range(6):
            row = ttk.Frame(axes_frame)
            row.pack(fill=tk.X, pady=2)

            lim = JOINT_LIMITS_DEG[i]
            var = tk.DoubleVar(value=0.0)
            actual = tk.StringVar(value="?")
            self._joint_vars.append(var)
            self._joint_actual.append(actual)

            ttk.Label(row, text=f"{JOINT_NAMES[i]}:", width=12).pack(side=tk.LEFT)
            ttk.Label(row, textvariable=actual, width=8).pack(side=tk.LEFT)
            slider = ttk.Scale(
                row, from_=lim[0], to=lim[1], variable=var,
                orient=tk.HORIZONTAL, length=400
            )
            slider.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=5)
            ttk.Label(row, textvariable=var, width=8).pack(side=tk.LEFT)
            btn = ttk.Button(row, text="Go", width=4,
                             command=lambda idx=i: self._move_single(idx))
            btn.pack(side=tk.LEFT, padx=2)
            self._action_buttons.append(btn)

        # Steuerungsbereich
        ctrl_frame = ttk.Frame(self.root, padding=5)
        ctrl_frame.pack(fill=tk.X, padx=5)

        # Geschwindigkeit
        speed_frame = ttk.LabelFrame(ctrl_frame, text="Geschwindigkeit", padding=5)
        speed_frame.pack(side=tk.LEFT, padx=5)

        ttk.Label(speed_frame, text="\u00B0/s:").grid(row=0, column=0)
        ttk.Spinbox(speed_frame, from_=1, to=360, textvariable=self._speed_var,
                    width=5).grid(row=0, column=1, padx=3)
        ttk.Label(speed_frame, text="Faktor:").grid(row=0, column=2, padx=(10, 0))
        ttk.Scale(
            speed_frame, from_=0.1, to=1.0, variable=self._speed_factor_var,
            orient=tk.HORIZONTAL, length=100,
            command=lambda _value: self._update_speed_factor(),
        ).grid(row=0, column=3)
        ttk.Checkbutton(speed_frame, text="Test-Modus (limitiert)",
                        variable=self._test_mode_var,
                        command=self._update_test_mode).grid(row=0, column=4, padx=10)

        # Aktionen
        action_frame = ttk.LabelFrame(ctrl_frame, text="Aktionen", padding=5)
        action_frame.pack(side=tk.LEFT, padx=5)

        btn_homing = ttk.Button(action_frame, text="Homing", command=self._homing)
        btn_homing.pack(side=tk.LEFT, padx=3)
        self._action_buttons.append(btn_homing)

        btn_go_all = ttk.Button(action_frame, text="Alle fahren", command=self._move_all)
        btn_go_all.pack(side=tk.LEFT, padx=3)
        self._action_buttons.append(btn_go_all)

        btn_zero = ttk.Button(action_frame, text="Null", command=self._go_zero)
        btn_zero.pack(side=tk.LEFT, padx=3)
        self._action_buttons.append(btn_zero)

        btn_stop = ttk.Button(action_frame, text="Stop", command=self._stop_all)
        btn_stop.pack(side=tk.LEFT, padx=3)

        ttk.Checkbutton(action_frame, text="Kollision", variable=self._collision_var,
                        command=self._update_collision).pack(side=tk.LEFT, padx=5)

        # Teach-In Bereich
        teach_frame = ttk.LabelFrame(self.root, text="Teach-In", padding=5)
        teach_frame.pack(fill=tk.X, padx=5, pady=5)

        ttk.Label(teach_frame, text="Name:").pack(side=tk.LEFT)
        ttk.Entry(teach_frame, textvariable=self._teach_name_var, width=15).pack(
            side=tk.LEFT, padx=5)
        btn_save = ttk.Button(teach_frame, text="Speichern", command=self._teach_save)
        btn_save.pack(side=tk.LEFT, padx=3)
        self._action_buttons.append(btn_save)
        btn_go_teach = ttk.Button(teach_frame, text="Anfahren", command=self._teach_go)
        btn_go_teach.pack(side=tk.LEFT, padx=3)
        self._action_buttons.append(btn_go_teach)
        ttk.Button(teach_frame, text="Liste", command=self._teach_list).pack(
            side=tk.LEFT, padx=3)

        # Statusleiste
        self._status_bar = ttk.Label(self.root, text="Bereit", relief=tk.SUNKEN, anchor=tk.W)
        self._status_bar.pack(fill=tk.X, side=tk.BOTTOM)

    # =========================================================================
    # Callbacks
    # =========================================================================

    def _on_status_update(self, statuses: List[dict]):
        """Wird vom Watchdog aufgerufen – Ist-Werte aktualisieren."""
        def update():
            for i, s in enumerate(statuses):
                if "error" in s:
                    self._joint_actual[i].set("ERR")
                else:
                    pos = s.get("position_deg", 0.0)
                    self._joint_actual[i].set(f"{pos:.1f}\u00B0")
        self.root.after(0, update)

    def _on_busy_changed(self, busy: bool):
        """Buttons aktivieren/deaktivieren je nach Busy-Flag."""
        def update():
            state = "disabled" if busy else "normal"
            for btn in self._action_buttons:
                btn.configure(state=state)
            if busy:
                self._status_bar.config(text="\u23F3 Bewegung l\u00E4uft...")
            else:
                self._status_bar.config(text="\u2713 Bereit")
                self._sync_sliders_to_actual()
        self.root.after(0, update)

    def _on_state_changed(self, old: RobotState, new: RobotState):
        """State-Machine Anzeige aktualisieren."""
        def update():
            self._state_var.set(new.name)
            colors = {
                RobotState.DISCONNECTED: "gray",
                RobotState.CONNECTED: "orange",
                RobotState.ENABLING: "orange",
                RobotState.ENABLED: "blue",
                RobotState.HOMING: "purple",
                RobotState.READY: "green",
                RobotState.MOVING: "darkgreen",
                RobotState.ERROR: "red",
                RobotState.STOPPED: "red",
            }
            self._lbl_state.config(foreground=colors.get(new, "black"))
        self.root.after(0, update)

    def _on_alarm(self, joint_idx: int, status: dict):
        def show():
            messagebox.showwarning(
                "Motor-Alarm",
                f"{JOINT_NAMES[joint_idx]}: {status.get('error_text', 'Unbekannt')}"
            )
        self.root.after(0, show)

    def _on_connection_lost(self):
        def show():
            messagebox.showerror(
                "Verbindung verloren",
                "Kommunikation zum Roboter unterbrochen!\n"
                "Pr\u00FCfen Sie das RS485-Kabel und starten Sie neu."
            )
        self.root.after(0, show)

    # =========================================================================
    # Aktionen
    # =========================================================================

    def _connect(self):
        try:
            found = self.controller.connect(self._port_var.get())
            self._status_bar.config(text=f"Verbunden \u2013 {len(found)} Motoren gefunden")
        except Exception as e:
            messagebox.showerror("Verbindungsfehler", str(e))

    def _disconnect(self):
        self.controller.disconnect()
        self._status_bar.config(text="Getrennt")

    def _homing(self):
        def run():
            try:
                self.controller.home_all()
                self.root.after(0, lambda: self._status_bar.config(
                    text="\u2713 Homing abgeschlossen"))
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("Homing-Fehler", str(e)))
        threading.Thread(target=run, daemon=True).start()

    def _move_all(self):
        targets = [v.get() for v in self._joint_vars]
        def run():
            try:
                self.controller.move_joints(targets, speed_deg_s=self._speed_var.get())
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("Fehler", str(e)))
        threading.Thread(target=run, daemon=True).start()

    def _move_single(self, idx: int):
        angle = self._joint_vars[idx].get()
        def run():
            try:
                self.controller.move_joint(idx, angle, speed_deg_s=self._speed_var.get())
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("Fehler", str(e)))
        threading.Thread(target=run, daemon=True).start()

    def _go_zero(self):
        for v in self._joint_vars:
            v.set(0.0)
        self._move_all()

    def _stop_all(self):
        self.controller.stop_all()

    def _emergency_stop(self):
        self.controller.emergency_stop_all()
        self._status_bar.config(text="\u26A0 NOTAUS AUSGEL\u00D6ST")

    def _update_test_mode(self):
        self.controller.test_mode = self._test_mode_var.get()

    def _update_speed_factor(self):
        self.controller.set_speed_factor(self._speed_factor_var.get())

    def _update_collision(self):
        self.controller.collision_check_enabled = self._collision_var.get()

    def _sync_sliders_to_actual(self):
        """Slider auf aktuelle Ist-Position setzen (nach Bewegung)."""
        try:
            positions = self.controller.get_joint_positions_deg()
            for i, pos in enumerate(positions):
                self._joint_vars[i].set(round(pos, 1))
        except Exception:
            pass

    # Teach-In
    def _teach_save(self):
        name = self._teach_name_var.get().strip()
        if not name:
            messagebox.showwarning("Teach-In", "Bitte Name eingeben!")
            return
        try:
            self.controller.teach_save(name)
            self._status_bar.config(text=f"'{name}' gespeichert")
        except Exception as e:
            messagebox.showerror("Fehler", str(e))

    def _teach_go(self):
        name = self._teach_name_var.get().strip()
        if not name:
            messagebox.showwarning("Teach-In", "Bitte Name eingeben!")
            return
        def run():
            try:
                self.controller.teach_move(name, speed_deg_s=self._speed_var.get())
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("Fehler", str(e)))
        threading.Thread(target=run, daemon=True).start()

    def _teach_list(self):
        points = self.controller.teach_list()
        if not points:
            messagebox.showinfo("Teach-In", "Keine Positionen gespeichert.")
            return
        text = "\n".join(
            f"  {name}: [{', '.join(f'{v:.1f}\u00B0' for v in vals)}]"
            for name, vals in points.items()
        )
        messagebox.showinfo("Teach-In Positionen", text)

    # =========================================================================
    # Lifecycle
    # =========================================================================

    def _on_close(self):
        if self.controller.is_connected:
            if messagebox.askyesno("Beenden", "Roboter ist verbunden. Wirklich beenden?"):
                self.controller.disconnect()
                self.root.destroy()
        else:
            self.root.destroy()

    def run(self):
        self.root.mainloop()


# =============================================================================
# Logging-Setup
# =============================================================================
def setup_logging():
    """Konfiguriert Console + File Logging (RotatingFileHandler)."""
    from logging.handlers import RotatingFileHandler
    from pathlib import Path

    log_dir = Path(__file__).parent / "logs"
    log_dir.mkdir(exist_ok=True)
    log_file = log_dir / "roboterarm.log"

    fmt = logging.Formatter(
        "%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S"
    )

    console = logging.StreamHandler()
    console.setLevel(logging.INFO)
    console.setFormatter(fmt)

    file_handler = RotatingFileHandler(
        log_file, maxBytes=5*1024*1024, backupCount=3, encoding="utf-8"
    )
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
