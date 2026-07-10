"""
ROS2 Foxy Node: Roboterarm 6-Achs Steuerung.

Dieses Node bildet die Brücke zwischen ROS2 und dem Python-basierten
Roboterarm-Controller (Modbus RTU → ESS17-RS Motoren).

Topics (Published):
    ~/joint_states          sensor_msgs/JointState      – Aktuelle Gelenkwinkel (10 Hz)
    ~/tcp_position          geometry_msgs/PointStamped  – Aktuelle TCP-Position
    ~/robot_state           std_msgs/String             – Zustandsautomat-Status

Topics (Subscribed):
    ~/joint_command         sensor_msgs/JointState      – Zielwinkel (Radiant) in .position[]
    ~/cartesian_command     geometry_msgs/PointStamped  – Kartesisches Ziel [m]

Services:
    ~/connect               std_srvs/Trigger            – RS485-Verbindung aufbauen
    ~/enable                std_srvs/Trigger            – Motoren aktivieren
    ~/disable               std_srvs/Trigger            – Motoren deaktivieren
    ~/home                  std_srvs/Trigger            – Referenzfahrt starten
    ~/stop                  std_srvs/Trigger            – Normaler Stop
    ~/emergency_stop        std_srvs/Trigger            – Sofort-Stop
    ~/clear_error           std_srvs/Trigger            – Alarm löschen

Parameters:
    ~/port                  string      – Serieller Port (default: /dev/ttyUSB0)
    ~/speed_deg_s           double      – Geschwindigkeit in °/s
    ~/test_mode             bool        – Testmodus (limitierte Geschwindigkeit)
    ~/speed_factor          double      – Geschwindigkeitsfaktor 0.1–1.0
    ~/publish_rate_hz       double      – JointState Publish-Rate
    ~/auto_connect          bool        – Automatisch verbinden beim Start
"""

import sys
import math
import os
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ament_index_python.packages import get_package_share_directory

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

# Host-Schicht einbinden. Bei einer regulären Colcon-Installation liegt sie
# unter share/roboterarm_ros2/host; die Umgebungsvariable ist für Entwicklung
# und Service-Deployments ein expliziter Override.
def _resolve_host_path() -> Path:
    override = os.environ.get('ROBOTERARM_HOST_PATH')
    if override:
        candidate = Path(override).expanduser().resolve()
        if not candidate.is_dir():
            raise RuntimeError(f"ROBOTERARM_HOST_PATH existiert nicht: {candidate}")
        return candidate

    try:
        installed = Path(get_package_share_directory('roboterarm_ros2')) / 'host'
        if installed.is_dir():
            return installed
    except Exception:
        pass

    source_tree = Path(__file__).resolve().parents[4] / 'host'
    if source_tree.is_dir():
        return source_tree
    raise RuntimeError("Die Host-Schicht wurde nicht gefunden. ROS-Paket erneut bauen.")


HOST_PATH = str(_resolve_host_path())
if HOST_PATH not in sys.path:
    sys.path.insert(0, HOST_PATH)

from robot_controller import RobotController, RobotState
from config import JOINT_NAMES, JOINT_LIMITS_DEG

JOINT_IDS = [f'J{index}' for index in range(1, 7)]


class RobotArmNode(Node):
    """
    Haupt-ROS2-Node für den 6-Achs Roboterarm.
    
    Architektur:
        ROS2 Topics/Services ↔ RobotArmNode ↔ RobotController ↔ Modbus RTU ↔ Motoren
    """

    def __init__(self):
        super().__init__('roboterarm_node')

        # === Parameter deklarieren ===
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('speed_deg_s', 30.0)
        self.declare_parameter('test_mode', True)
        self.declare_parameter('speed_factor', 0.5)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('auto_connect', False)

        # Parameter lesen
        self._port = self.get_parameter('port').get_parameter_value().string_value
        self._speed = self.get_parameter('speed_deg_s').get_parameter_value().double_value
        self._test_mode = self.get_parameter('test_mode').get_parameter_value().bool_value
        self._speed_factor = self.get_parameter('speed_factor').get_parameter_value().double_value
        self._rate_hz = self.get_parameter('publish_rate_hz').get_parameter_value().double_value
        self._auto_connect = self.get_parameter('auto_connect').get_parameter_value().bool_value
        if not math.isfinite(self._rate_hz) or self._rate_hz <= 0:
            raise ValueError('publish_rate_hz muss positiv und endlich sein.')

        # === Controller instanziieren ===
        self.controller = RobotController()
        self.controller.test_mode = self._test_mode
        self.controller.set_speed_factor(self._speed_factor)
        self.controller.on_state_changed = self._on_state_changed

        # === Publisher ===
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_joint_state = self.create_publisher(JointState, '~/joint_states', qos)
        self.pub_tcp = self.create_publisher(PointStamped, '~/tcp_position', qos)
        self.pub_state = self.create_publisher(String, '~/robot_state', qos)

        # === Subscriber ===
        self.create_subscription(
            JointState, '~/joint_command', self._cb_joint_command, qos)
        self.create_subscription(
            PointStamped, '~/cartesian_command', self._cb_cartesian_command, qos)

        # === Services ===
        self.create_service(Trigger, '~/connect', self._srv_connect)
        self.create_service(Trigger, '~/enable', self._srv_enable)
        self.create_service(Trigger, '~/disable', self._srv_disable)
        self.create_service(Trigger, '~/home', self._srv_home)
        self.create_service(Trigger, '~/stop', self._srv_stop)
        self.create_service(Trigger, '~/emergency_stop', self._srv_emergency_stop)
        self.create_service(Trigger, '~/clear_error', self._srv_clear_error)

        # === Timer für JointState Publishing ===
        period = 1.0 / self._rate_hz
        self._timer = self.create_timer(period, self._publish_state)

        # === Auto-Connect ===
        if self._auto_connect:
            self._do_connect()

        self.get_logger().info(
            f"RobotArmNode gestartet (Port={self._port}, "
            f"Speed={self._speed}°/s, TestMode={self._test_mode})"
        )

    # =========================================================================
    # Verbindung
    # =========================================================================

    def _do_connect(self):
        """Verbindung zum Roboter herstellen."""
        if self.controller.is_connected:
            return
        try:
            found = self.controller.connect(self._port)
            self.get_logger().info(f"Verbunden! Motoren gefunden: {found}")
        except Exception as e:
            self.get_logger().error(f"Verbindung fehlgeschlagen: {e}")

    # =========================================================================
    # Zyklisches Publishing (Timer-Callback)
    # =========================================================================

    def _publish_state(self):
        """Publiziert JointState, TCP und Robot-State mit konfigurierbarer Rate."""
        if not self.controller.is_connected:
            return

        # JointState
        try:
            positions_deg = self.controller.get_joint_positions_deg()
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINT_IDS)
            msg.position = [math.radians(p) for p in positions_deg]  # ROS nutzt rad
            msg.velocity = []
            msg.effort = []
            self.pub_joint_state.publish(msg)
        except Exception as e:
            self.get_logger().warn(f"JointState publish Fehler: {e}", throttle_duration_sec=5.0)
            return

        # TCP Position
        try:
            tcp = self.controller.get_tcp_position()
            tcp_msg = PointStamped()
            tcp_msg.header.stamp = msg.header.stamp
            tcp_msg.header.frame_id = 'base_link'
            tcp_msg.point.x = float(tcp[0])
            tcp_msg.point.y = float(tcp[1])
            tcp_msg.point.z = float(tcp[2])
            self.pub_tcp.publish(tcp_msg)
        except Exception:
            pass

        # Robot State
        state_msg = String()
        state_msg.data = self.controller.state.name
        self.pub_state.publish(state_msg)

    # =========================================================================
    # Subscriber Callbacks
    # =========================================================================

    def _cb_joint_command(self, msg: JointState):
        """
        Empfängt Zielwinkel über ~/joint_command Topic.
        
        Erwartet: msg.position mit 6 Winkeln in RADIANT (ROS-Konvention).
        """
        if len(msg.position) != len(JOINT_IDS) or len(msg.name) != len(JOINT_IDS):
            self.get_logger().warn(
                f"joint_command: Erwartet {len(JOINT_IDS)} Namen und Winkel, "
                f"erhalten {len(msg.name)} Namen und {len(msg.position)} Winkel"
            )
            return

        if self.controller.is_busy:
            self.get_logger().warn("joint_command ignoriert: Roboter beschäftigt")
            return

        # ROS JointState ist nicht positionsgebunden: Namen werden geprüft und
        # auf die feste J1..J6-Reihenfolge normalisiert.
        name_to_index = {name: index for index, name in enumerate(JOINT_IDS)}
        name_to_index.update({name: index for index, name in enumerate(JOINT_NAMES)})
        if len(set(msg.name)) != len(msg.name) or any(name not in name_to_index for name in msg.name):
            self.get_logger().error(
                f"joint_command: Unbekannte oder doppelte Gelenknamen: {list(msg.name)}"
            )
            return

        targets_deg = [None] * len(JOINT_IDS)
        for name, position_rad in zip(msg.name, msg.position):
            if not math.isfinite(position_rad):
                self.get_logger().error(f"joint_command: Nicht-endlicher Winkel für {name}")
                return
            targets_deg[name_to_index[name]] = math.degrees(position_rad)
        if any(target is None for target in targets_deg):
            self.get_logger().error("joint_command: Nicht alle J1..J6 wurden geliefert")
            return

        # Limits prüfen
        for i, (angle, lim) in enumerate(zip(targets_deg, JOINT_LIMITS_DEG)):
            if angle < lim[0] or angle > lim[1]:
                self.get_logger().error(
                    f"Joint {JOINT_NAMES[i]} außerhalb Limit: {angle:.1f}° "
                    f"(erlaubt: {lim[0]}..{lim[1]})"
                )
                return

        self.get_logger().info(f"Joint-Befehl: {[f'{a:.1f}°' for a in targets_deg]}")
        try:
            self.controller.move_joints(
                targets_deg, speed_deg_s=self._speed, wait=False
            )
        except Exception as e:
            self.get_logger().error(f"move_joints Fehler: {e}")

    def _cb_cartesian_command(self, msg: PointStamped):
        """
        Empfängt kartesisches Ziel über ~/cartesian_command Topic.
        
        Erwartet: point.x/y/z in Metern.
        """
        if self.controller.is_busy:
            self.get_logger().warn("cartesian_command ignoriert: Roboter beschäftigt")
            return
        if msg.header.frame_id not in ('', 'base_link'):
            self.get_logger().error(
                f"cartesian_command: Frame '{msg.header.frame_id}' wird nicht unterstützt; erwartet base_link"
            )
            return

        x, y, z = msg.point.x, msg.point.y, msg.point.z
        self.get_logger().info(f"Kartesischer Befehl: ({x:.3f}, {y:.3f}, {z:.3f}) m")
        try:
            self.controller.move_to_xyz(
                x, y, z, linear=False, speed_deg_s=self._speed, wait=False
            )
        except Exception as e:
            self.get_logger().error(f"move_to_xyz Fehler: {e}")

    # =========================================================================
    # Service Callbacks
    # =========================================================================

    def _srv_connect(self, request, response):
        try:
            self._do_connect()
            response.success = self.controller.is_connected
            response.message = "Mit allen ESS-RS Antrieben verbunden" if response.success else "Verbindung fehlgeschlagen"
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response

    def _srv_enable(self, request, response):
        try:
            self.controller.enable_all()
            response.success = True
            response.message = "Motoren aktiviert"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def _srv_disable(self, request, response):
        try:
            self.controller.disable_all()
            response.success = True
            response.message = "Motoren deaktiviert (ACHTUNG: Arm sackt ab!)"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def _srv_home(self, request, response):
        if self.controller.is_busy:
            response.success = False
            response.message = "Roboter ist bereits beschäftigt"
            return response

        def run_homing():
            try:
                self.controller.home_all()
                self.get_logger().info("Homing abgeschlossen")
            except Exception as error:
                self.get_logger().error(f"Homing fehlgeschlagen: {error}")

        threading.Thread(target=run_homing, daemon=True, name='robot-homing').start()
        response.success = True
        response.message = "Homing gestartet"
        return response

    def _srv_stop(self, request, response):
        try:
            self.controller.stop_all()
            response.success = True
            response.message = "Stop ausgeführt"
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response

    def _srv_emergency_stop(self, request, response):
        try:
            self.controller.emergency_stop_all()
            response.success = True
            response.message = "NOTAUS ausgelöst"
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response

    def _srv_clear_error(self, request, response):
        try:
            self.controller.clear_error()
            response.success = True
            response.message = "Alarme gelöscht"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    # =========================================================================
    # Interne Callbacks
    # =========================================================================

    def _on_state_changed(self, old: RobotState, new: RobotState):
        self.get_logger().info(f"State: {old.name} → {new.name}")

    # =========================================================================
    # Shutdown
    # =========================================================================

    def destroy_node(self):
        self.get_logger().info("Shutting down – Roboter trennen...")
        try:
            self.controller.disconnect()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotArmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Strg+C – Herunterfahren...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
