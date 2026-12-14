#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from std_msgs.msg import Int32


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')

        self.bridge = CvBridge()
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create()
        self.gefunde_ids = set()

        self.sub = self.create_subscription(
            Image,
            '/camera/image',
            self.topic_callback,
            10
        )

        self.pub = self.create_publisher(
             Int32,
            '/detected_package_id',
            10
        )


        self.get_logger().info('Node erfolgreich gestartet!')

    def topic_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        _, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.aruco_params)

        if ids is not None:
            for tag_id in ids.flatten().tolist():
                if tag_id not in self.gefunde_ids:
                    
                    self.gefunde_ids.add(tag_id)
                    self.get_logger().info(f'Neuer ArUco-Tag erkannt: {tag_id}')

                    out_msg = Int32()
                    out_msg.data = int(tag_id)
                    self.pub.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()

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
