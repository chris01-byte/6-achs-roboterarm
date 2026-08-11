"""
ROS2 Foxy Hilfsnode: Sendet Gelenkbefehle an den Roboter-Node.

Nutzung als CLI-Tool zum Testen:
    ros2 run roboterarm_ros2 joint_commander -- 0 0 0 0 0 0
    ros2 run roboterarm_ros2 joint_commander -- 45 -30 60 0 0 0

Die 6 Argumente sind Zielwinkel in GRAD (werden intern in rad konvertiert).
"""

import sys
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointCommander(Node):
    """Einmal-Publisher: Sendet einen Joint-Befehl und beendet sich."""

    def __init__(self, targets_deg: list):
        super().__init__('joint_commander')
        self.pub = self.create_publisher(
            JointState, '/roboterarm_node/joint_command', 10
        )
        # Kurz warten bis Publisher aktiv
        self._send_timer = self.create_timer(0.5, lambda: self._send(targets_deg))

    def _send(self, targets_deg):
        self._send_timer.cancel()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']
        msg.position = [math.radians(d) for d in targets_deg]
        self.pub.publish(msg)
        self.get_logger().info(f"Gesendet: {[f'{d:.1f}°' for d in targets_deg]}")
        # Nach kurzer Verzögerung beenden. Dieser Timer wird ebenfalls nur
        # einmal ausgeführt, damit der Publisher wirklich nur einen Befehl sendet.
        self._shutdown_timer = self.create_timer(0.5, self._shutdown)

    def _shutdown(self):
        self._shutdown_timer.cancel()
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)

    # Argumente parsen (6 Winkel in Grad)
    cli_args = sys.argv[1:]
    if len(cli_args) != 6:
        print("Verwendung: joint_commander <J1> <J2> <J3> <J4> <J5> <J6>")
        print("Beispiel:   joint_commander 0 -45 30 0 0 0")
        print("Winkel in Grad.")
        rclpy.shutdown()
        return

    try:
        targets = [float(a) for a in cli_args]
    except ValueError:
        print("Fehler: Alle 6 Argumente müssen Zahlen sein!")
        rclpy.shutdown()
        return

    node = JointCommander(targets)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
