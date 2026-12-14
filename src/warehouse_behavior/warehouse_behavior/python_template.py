#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

# 1. Benötigte Nachrichtentypen importieren (je nach Aufgabe anpassen)
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import TwistStamped


class MeinStandardNode(Node):
    def __init__(self):
        # Name des Nodes im ROS2-Netzwerk (erscheint bei 'ros2 node list')
        super().__init__('mein_standard_node')

        # 2. Parameter oder Zustandsvariablen einmalig anlegen
        self.letzter_wert = None

        # 3. Subscriber anlegen: (Nachrichtentyp, '/topic_name', callback_funktion, queue_size)
        self.sub = self.create_subscription(
            String,
            '/eingangs_topic',
            self.topic_callback,
            10
        )

        # 4. Publisher anlegen: (Nachrichtentyp, '/topic_name', queue_size)
        self.pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_base_controller/cmd_vel',
            10
        )

        # 5. Optional: Timer für regelmäßige Aufgaben (z. B. 0.1 s = 10 Hz Steuerbefehle)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Node erfolgreich gestartet!')

    def topic_callback(self, msg):
        """Wird automatisch aufgerufen, sobald eine neue Nachricht auf /eingangs_topic ankommt."""
        self.letzter_wert = msg.data
        self.get_logger().info(f'Empfangen: {self.letzter_wert}')

    def control_loop(self):
        """Wird alle 0.1 Sekunden vom Timer aufgerufen (ideal für Fahrbefehle)."""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        # Hier deine Steuerlogik einsetzen:
        cmd.twist.linear.x = 0.0   # Vorwärtsgeschwindigkeit [m/s]
        cmd.twist.angular.z = 0.0  # Drehgeschwindigkeit [rad/s]

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MeinStandardNode()

    try:
        # Hält den Node am Leben und verarbeitet eingehende Callbacks & Timer
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Sauberes Aufräumen beim Beenden mit Strg+C
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
