#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray


class LineSensorEval(Node):
    def __init__(self):
        super().__init__('line_sensor_eval')


        self.letzte_zeit = 0.0  

        self.sub = self.create_subscription(
            LaserScan,
            '/line_sensor/scan',
            self.topic_callback,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            Float32MultiArray,
            '/lidar_sektoren',
            10
        )

        self.get_logger().info('Node "line_sensor_eval" erfolgreich gestartet!')

    def topic_callback(self, msg):
        """Wird automatisch aufgerufen, sobald eine neue Nachricht auf /eingangs_topic ankommt."""

        aktuelle_zeit = self.get_clock().now().nanoseconds / 1e9  # Zeit in Sekunden

       
        self.ranges = msg.ranges
        self.angle_min = msg.angle_min
        self.angle_increment = msg.angle_increment
        self.range_min = msg.range_min
        self.range_max = msg.range_max

        links = []
        mitte_links = []
        mitte = []
        mitte_rechts = []
        rechts = []
        korridor = []  

        for i, r in enumerate(self.ranges):
            if math.isfinite(r) and 0.20 <= r <= 1.5:

                # Aufteilen der Winkel in linke, mittlere und rechte Bereiche
                winkel_rad = self.angle_min + (i * self.angle_increment)
                winkel_i = math.degrees(winkel_rad)

                if winkel_i > 60:
                    links.append(r)
                elif winkel_i > 20:
                    mitte_links.append(r)
                elif winkel_i > -20:
                    mitte.append(r)
                elif winkel_i > -60:
                    mitte_rechts.append(r)
                else:
                    rechts.append(r)


                punkt_x = r * math.cos(winkel_rad)
                punkt_y = r * math.sin(winkel_rad)

                if punkt_x > 0.0 and abs(punkt_y) < 0.32:
                    korridor.append(punkt_x)

        min_links = min(links, default=float('inf'))
        min_mitte_links = min(mitte_links, default=float('inf'))
        min_mitte = min(mitte, default=float('inf'))
        min_mitte_rechts = min(mitte_rechts, default=float('inf'))
        min_rechts = min(rechts, default=float('inf'))


        min_mitte = min(min_mitte, min(korridor, default=float('inf')))

        out_msg = Float32MultiArray()
        out_msg.data = [
            float(min_links),
            float(min_mitte),
            float(min_rechts),
            float(min_mitte_links),
            float(min_mitte_rechts)
        ]
        self.pub.publish(out_msg)

        #if aktuelle_zeit - self.letzte_zeit >= 1:  # Alle 1 Sekunden ausgeben
        #    self.get_logger().info(f'Min Links: {min_links:.2f}, Min Mitte: {min_mitte:.2f}, Min Rechts: {min_rechts:.2f}, Min Mitte Links: {min_mitte_links:.2f}, Min Mitte Rechts: {min_mitte_rechts:.2f}')
        #    self.letzte_zeit = aktuelle_zeit
            



def main(args=None):
    rclpy.init(args=args)
    node = LineSensorEval()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
