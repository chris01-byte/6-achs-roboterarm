"""
Modbus RTU Kommunikationsschicht für ESS17-RS Motoren.

Diese Klasse kapselt die gesamte Modbus-Kommunikation über RS485.
Sie stellt Low-Level-Methoden zum Lesen/Schreiben von Registern bereit
und bietet Motor-spezifische Hilfsfunktionen.

Verdrahtung:
    Jetson USB -> isolierter USB-RS485-Adapter -> Daisy-Chain -> ESS17-RS (1-6)
    Am letzten Motor: 120-Ohm-Abschlusswiderstand aktivieren.

Protokoll:
    - Funktionscode 03: Read Holding Register
    - Funktionscode 06: Write Single Register
    - Funktionscode 16 (0x10): Write Multiple Registers
    - 8N1, CRC-gesichert
"""

import time
import threading
import logging
from typing import Optional, List

from pymodbus.client import ModbusSerialClient
from config import (
    SERIAL_PORT, BAUDRATE, PARITY, STOPBITS, BYTESIZE,
    MODBUS_TIMEOUT, COMM_TIMEOUT_MAX_RETRIES
)

logger = logging.getLogger(__name__)


class ModbusConnection:
    """
    Verwaltet die RS485/Modbus-RTU-Verbindung zu den ESS17-RS Motoren.
    
    Thread-sicher durch internes Lock. Alle Register-Operationen
    werden serialisiert, da Modbus RTU ein Halbduplex-Protokoll ist.
    
    Verwendung:
        conn = ModbusConnection()
        conn.connect("/dev/ttyUSB0")
        value = conn.read_register(slave_id=1, address=0x000A)
        conn.write_register(slave_id=1, address=0x0023, value=60)
        conn.disconnect()
    """

    def __init__(self, port: str = None, baudrate: int = None):
        self.port = port or SERIAL_PORT
        self.baudrate = baudrate or BAUDRATE
        self.client: Optional[ModbusSerialClient] = None
        self.connected = False
        self._lock = threading.Lock()

    def connect(self, port: str = None) -> bool:
        """
        Verbindung zum RS485-Bus herstellen.
        
        Args:
            port: Serieller Port (z.B. "/dev/ttyUSB0" oder "COM3").
                  Wenn None, wird der konfigurierte Standardport verwendet.
        
        Returns:
            True bei Erfolg.
        
        Raises:
            ConnectionError: Wenn Verbindung fehlschlägt.
        """
        if port:
            self.port = port

        self.client = ModbusSerialClient(
            port=self.port,
            baudrate=self.baudrate,
            parity=PARITY,
            stopbits=STOPBITS,
            bytesize=BYTESIZE,
            timeout=MODBUS_TIMEOUT,
        )

        if not self.client.connect():
            raise ConnectionError(
                f"Kann RS485-Port '{self.port}' nicht öffnen. "
                f"Adapter angeschlossen? Port korrekt?"
            )

        self.connected = True
        logger.info(f"RS485-Verbindung hergestellt auf {self.port} @ {self.baudrate} Baud")
        return True

    def disconnect(self):
        """Verbindung trennen und Port freigeben."""
        if self.client:
            self.client.close()
        self.connected = False
        logger.info("RS485-Verbindung getrennt")

    def _check_connected(self):
        """Prüft ob Verbindung besteht."""
        if not self.connected or not self.client:
            raise ConnectionError("Nicht verbunden! Erst connect() aufrufen.")

    # =========================================================================
    # Low-Level Register-Operationen
    # =========================================================================

    def read_register(self, slave_id: int, address: int) -> int:
        """
        Liest ein einzelnes Holding Register (Funktionscode 03).
        
        Args:
            slave_id: Modbus-Adresse des Motors (1-6)
            address: Registeradresse (z.B. 0x000A für Istposition High)
        
        Returns:
            16-Bit Registerwert (unsigned)
        
        Raises:
            ConnectionError: Bei Kommunikationsfehler
        """
        self._check_connected()

        with self._lock:
            for attempt in range(COMM_TIMEOUT_MAX_RETRIES):
                try:
                    result = self.client.read_holding_registers(
                        address=address, count=1, device_id=slave_id
                    )
                    if result.isError():
                        logger.warning(
                            f"Modbus-Fehler Achse {slave_id}, Reg 0x{address:04X}: "
                            f"{result} (Versuch {attempt+1})"
                        )
                        time.sleep(0.05)
                        continue
                    return result.registers[0]
                except Exception as e:
                    logger.warning(f"Kommunikationsfehler: {e} (Versuch {attempt+1})")
                    time.sleep(0.05)

        raise ConnectionError(
            f"Register 0x{address:04X} von Achse {slave_id} nicht lesbar "
            f"nach {COMM_TIMEOUT_MAX_RETRIES} Versuchen"
        )

    def read_registers(self, slave_id: int, address: int, count: int) -> List[int]:
        """
        Liest mehrere aufeinanderfolgende Holding Register.
        
        Args:
            slave_id: Modbus-Adresse des Motors (1-6)
            address: Startadresse
            count: Anzahl Register
        
        Returns:
            Liste von 16-Bit Registerwerten
        """
        self._check_connected()

        with self._lock:
            for attempt in range(COMM_TIMEOUT_MAX_RETRIES):
                try:
                    result = self.client.read_holding_registers(
                        address=address, count=count, device_id=slave_id
                    )
                    if result.isError():
                        logger.warning(
                            f"Modbus-Fehler beim Lesen von {count} Registern "
                            f"ab 0x{address:04X}, Achse {slave_id}: {result}"
                        )
                        time.sleep(0.05)
                        continue
                    return list(result.registers)
                except Exception as e:
                    logger.warning(f"Kommunikationsfehler: {e} (Versuch {attempt+1})")
                    time.sleep(0.05)

        raise ConnectionError(
            f"Register ab 0x{address:04X} von Achse {slave_id} nicht lesbar"
        )

    def write_register(self, slave_id: int, address: int, value: int) -> bool:
        """
        Schreibt ein einzelnes Holding Register (Funktionscode 06).
        
        Args:
            slave_id: Modbus-Adresse des Motors (1-6)
            address: Registeradresse
            value: 16-Bit Wert (0-65535)
        
        Returns:
            True bei Erfolg
        """
        self._check_connected()

        with self._lock:
            for attempt in range(COMM_TIMEOUT_MAX_RETRIES):
                try:
                    result = self.client.write_register(
                        address=address, value=value, device_id=slave_id
                    )
                    if result.isError():
                        logger.warning(
                            f"Schreibfehler Reg 0x{address:04X}={value}, "
                            f"Achse {slave_id}: {result}"
                        )
                        time.sleep(0.05)
                        continue
                    return True
                except Exception as e:
                    logger.warning(f"Kommunikationsfehler: {e} (Versuch {attempt+1})")
                    time.sleep(0.05)

        raise ConnectionError(
            f"Register 0x{address:04X} auf Achse {slave_id} nicht beschreibbar"
        )

    def write_registers(self, slave_id: int, address: int, values: List[int]) -> bool:
        """
        Schreibt mehrere aufeinanderfolgende Register (Funktionscode 0x10).
        
        Nützlich z.B. für 32-Bit Zielposition (High/Low in einem Telegramm).
        
        Args:
            slave_id: Modbus-Adresse des Motors
            address: Startadresse
            values: Liste von 16-Bit Werten
        
        Returns:
            True bei Erfolg
        """
        self._check_connected()

        with self._lock:
            for attempt in range(COMM_TIMEOUT_MAX_RETRIES):
                try:
                    result = self.client.write_registers(
                        address=address, values=values, device_id=slave_id
                    )
                    if result.isError():
                        logger.warning(
                            f"Mehrfach-Schreibfehler ab 0x{address:04X}, "
                            f"Achse {slave_id}: {result}"
                        )
                        time.sleep(0.05)
                        continue
                    return True
                except Exception as e:
                    logger.warning(f"Kommunikationsfehler: {e} (Versuch {attempt+1})")
                    time.sleep(0.05)

        raise ConnectionError(
            f"Register ab 0x{address:04X} auf Achse {slave_id} nicht beschreibbar"
        )

    # =========================================================================
    # 32-Bit Hilfsfunktionen
    # =========================================================================

    def read_32bit(self, slave_id: int, address_high: int) -> int:
        """
        Liest einen 32-Bit-Wert aus zwei aufeinanderfolgenden Registern.
        High-Word bei address_high, Low-Word bei address_high+1.
        
        Returns:
            Vorzeichenbehafteter 32-Bit-Wert (signed)
        """
        regs = self.read_registers(slave_id, address_high, 2)
        value = (regs[0] << 16) | regs[1]
        # Signed 32-Bit
        if value >= 0x80000000:
            value -= 0x100000000
        return value

    def write_32bit(self, slave_id: int, address_high: int, value: int) -> bool:
        """
        Schreibt einen 32-Bit-Wert in zwei aufeinanderfolgende Register.
        
        Args:
            slave_id: Modbus-Adresse
            address_high: Adresse des High-Word Registers
            value: Vorzeichenbehafteter 32-Bit-Wert
        """
        if not -(2**31) <= value <= 2**31 - 1:
            raise ValueError(
                f"32-Bit-Wert außerhalb des zulässigen Bereichs: {value}"
            )

        # Signed -> Unsigned
        if value < 0:
            value += 0x100000000
        high = (value >> 16) & 0xFFFF
        low = value & 0xFFFF
        return self.write_registers(slave_id, address_high, [high, low])

    # =========================================================================
    # Verbindungstest
    # =========================================================================

    def ping(self, slave_id: int) -> bool:
        """
        Prüft ob ein Motor auf dem Bus antwortet.
        Liest dazu das Statusregister.
        
        Args:
            slave_id: Modbus-Adresse des Motors
        
        Returns:
            True wenn der Motor antwortet
        """
        try:
            self.read_register(slave_id, 0x0007)
            return True
        except ConnectionError:
            return False

    def scan_bus(self) -> List[int]:
        """
        Scannt den Bus nach antwortenden Motoren (Adressen 1-6).
        
        Returns:
            Liste der gefundenen Modbus-Adressen
        """
        found = []
        for addr in range(1, 7):
            if self.ping(addr):
                found.append(addr)
                logger.info(f"Motor auf Adresse {addr} gefunden")
            else:
                logger.debug(f"Keine Antwort auf Adresse {addr}")
        return found
