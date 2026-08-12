"""Thread-sicheres Modbus-RTU-Tracing für Inbetriebnahme und Diagnose.

Der Recorder speichert zwei Ebenen:

* RAW: die von pymodbus gesendeten/empfangenen RTU-Frames als Hex-Bytes
* OP:  dekodierte Registeroperationen aus :mod:`modbus_comm`

Die Ereignisse bleiben in einem begrenzten Speicherpuffer und können parallel
als CSV geschrieben werden. Der Callback für ``trace_packet`` gibt die Bytes
unverändert zurück, wie es pymodbus erwartet.
"""

from __future__ import annotations

import csv
import threading
from collections import deque
from collections.abc import Callable, Iterable
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional


@dataclass(frozen=True)
class BusTraceEvent:
    sequence: int
    timestamp: str
    direction: str
    layer: str
    operation: str = ""
    slave_id: Optional[int] = None
    address: Optional[int] = None
    values: str = ""
    payload_hex: str = ""
    message: str = ""
    success: bool = True


class BusTraceRecorder:
    """Ringpuffer und optionaler CSV-Schreiber für Busereignisse."""

    CSV_FIELDS = tuple(BusTraceEvent.__dataclass_fields__.keys())

    def __init__(self, max_events: int = 10_000):
        if not isinstance(max_events, int) or max_events < 100:
            raise ValueError("max_events muss eine ganze Zahl >= 100 sein.")
        self._events: deque[BusTraceEvent] = deque(maxlen=max_events)
        self._lock = threading.RLock()
        self._sequence = 0
        self._csv_file = None
        self._csv_writer = None
        self._recording_path: Optional[Path] = None
        self._listeners: list[Callable[[BusTraceEvent], None]] = []

    @property
    def recording_path(self) -> Optional[Path]:
        with self._lock:
            return self._recording_path

    @property
    def is_recording(self) -> bool:
        with self._lock:
            return self._csv_file is not None

    def add_listener(self, listener: Callable[[BusTraceEvent], None]) -> None:
        with self._lock:
            if listener not in self._listeners:
                self._listeners.append(listener)

    def remove_listener(self, listener: Callable[[BusTraceEvent], None]) -> None:
        with self._lock:
            if listener in self._listeners:
                self._listeners.remove(listener)

    def _new_event(self, **kwargs) -> BusTraceEvent:
        with self._lock:
            self._sequence += 1
            sequence = self._sequence
        return BusTraceEvent(
            sequence=sequence,
            timestamp=datetime.now().astimezone().isoformat(timespec="milliseconds"),
            **kwargs,
        )

    def record(self, event: BusTraceEvent) -> BusTraceEvent:
        with self._lock:
            self._events.append(event)
            if self._csv_writer is not None:
                self._csv_writer.writerow(asdict(event))
                self._csv_file.flush()
            listeners = tuple(self._listeners)
        for listener in listeners:
            try:
                listener(event)
            except Exception:
                # Diagnose-Listener dürfen niemals die Buskommunikation stören.
                pass
        return event

    def record_raw(self, sending: bool, payload: bytes) -> bytes:
        raw = bytes(payload)
        self.record(self._new_event(
            direction="TX" if sending else "RX",
            layer="RAW",
            operation="RTU frame",
            payload_hex=raw.hex(" ").upper(),
            message=f"{len(raw)} Byte",
        ))
        return payload

    def record_operation(
        self,
        direction: str,
        operation: str,
        *,
        slave_id: Optional[int] = None,
        address: Optional[int] = None,
        values: Optional[Iterable[int]] = None,
        message: str = "",
        success: bool = True,
    ) -> BusTraceEvent:
        value_text = "" if values is None else " ".join(
            f"0x{int(value) & 0xFFFF:04X}" for value in values
        )
        return self.record(self._new_event(
            direction=direction,
            layer="OP",
            operation=operation,
            slave_id=slave_id,
            address=address,
            values=value_text,
            message=message,
            success=success,
        ))

    def record_info(self, message: str, *, success: bool = True) -> BusTraceEvent:
        return self.record(self._new_event(
            direction="INFO" if success else "ERROR",
            layer="APP",
            operation="Status",
            message=message,
            success=success,
        ))

    def snapshot(self, after_sequence: int = 0) -> list[BusTraceEvent]:
        with self._lock:
            return [event for event in self._events
                    if event.sequence > after_sequence]

    def clear(self) -> None:
        with self._lock:
            self._events.clear()

    def start_recording(self, path: Optional[Path] = None) -> Path:
        with self._lock:
            if self._csv_file is not None:
                return self._recording_path
            if path is None:
                log_dir = Path(__file__).parent / "logs"
                log_dir.mkdir(parents=True, exist_ok=True)
                stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
                path = log_dir / f"bus_trace_{stamp}.csv"
            path = Path(path).expanduser().resolve()
            path.parent.mkdir(parents=True, exist_ok=True)
            self._csv_file = path.open("w", newline="", encoding="utf-8")
            self._csv_writer = csv.DictWriter(
                self._csv_file, fieldnames=self.CSV_FIELDS)
            self._csv_writer.writeheader()
            self._csv_file.flush()
            self._recording_path = path
        self.record_info(f"Busaufzeichnung gestartet: {path}")
        return path

    def stop_recording(self) -> Optional[Path]:
        with self._lock:
            if self._csv_file is None:
                return self._recording_path
            path = self._recording_path
        self.record_info(f"Busaufzeichnung beendet: {path}")
        with self._lock:
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None
        return path

    def close(self) -> None:
        self.stop_recording()
