#!/usr/bin/env python3
import csv
import os
from datetime import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import Int32
from std_msgs.msg import Bool



class WarehouseManager(Node):
    def __init__(self):
        super().__init__('warehouse_manager')
        self.gesammelte_ids = []
        self.csv_pfad = os.path.expanduser('~/detected_packages.csv')
        self.start_timer = self.create_timer(1.0, lambda: self.kamera_ausrichten(1.57, 0.22))  # Startet die Mission nach 1 Sekunden

        with open(self.csv_pfad, mode='w', newline='', encoding='utf-8') as datei:
            writer = csv.writer(datei, delimiter=';')
            writer.writerow(['id', 'zeit', 'status'])


        self.sub = self.create_subscription(
            Int32,
            '/detected_package_id',
            self.id_callback,
            10
        )


        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(
            Bool,
            '/mission_start',
            latched_qos
        )

        self.pan_client = ActionClient(self, FollowJointTrajectory, '/camera_pan_controller/follow_joint_trajectory')
        self.tilt_client = ActionClient(self, FollowJointTrajectory, '/camera_tilt_controller/follow_joint_trajectory')

        #Kamera bewegungs Logik
        self.kamera_links = True
        self.create_subscription(Bool,
            '/round_complete', 
            self.runde_callback, 
            10)

        self.get_logger().info('Node "warehouse_manager" erfolgreich gestartet!')

    def kamera_ausrichten(self, pan_position, tilt_position):
        if not (self.pan_client.server_is_ready() and self.tilt_client.server_is_ready()):
            self.get_logger().info('Warte auf Kamera-Controller ...')
            return

        self.start_timer.cancel()  # Timer beenden, damit die Kamera nur einmal ausgerichtet wird

        tilt_goal = FollowJointTrajectory.Goal()
        tilt_goal.trajectory.joint_names = ['top_ptz_camera_tilt_joint']
        punkt_t = JointTrajectoryPoint()
        punkt_t.positions = [tilt_position]
        punkt_t.time_from_start = Duration(sec=2, nanosec=0)
        tilt_goal.trajectory.points = [punkt_t]
        self.tilt_client.send_goal_async(tilt_goal)

        pan_goal = FollowJointTrajectory.Goal()
        pan_goal.trajectory.joint_names = ['top_ptz_camera_pan_joint']
        punkt_p = JointTrajectoryPoint()
        punkt_p.positions = [pan_position]
        punkt_p.time_from_start = Duration(sec=6, nanosec=0)
        pan_goal.trajectory.points = [punkt_p]
        send_goal_future = self.pan_client.send_goal_async(pan_goal)
        send_goal_future.add_done_callback(self.pan_angenommen_callback)


    def runde_callback(self, msg):
            self.kamera_links = not self.kamera_links
            
            if self.kamera_links:
                self.kamera_ausrichten(1.57, 0.22)
            else:
                self.kamera_ausrichten(-1.57, 0.22)


    def pan_angenommen_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Pan-Auftrag wurde abgelehnt!')
            return
          
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.pan_fertig_callback)

    def pan_fertig_callback(self, future):
        self.mission_start()
    

    def id_callback(self, msg):
        neue_id = msg.data
        self.gesammelte_ids.append(neue_id)

        zeit = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        
        with open(self.csv_pfad, mode='a', newline='', encoding='utf-8') as datei:
            writer = csv.writer(datei, delimiter=';')
            writer.writerow([neue_id, zeit, 'Vorhanden'])

        self.get_logger().info(f'Paket {neue_id} in CSV gespeichert! Gesamt: {len(self.gesammelte_ids)}')


    def mission_start(self):
        self.start_timer.cancel()  # Timer beenden, damit die Mission nur einmal gestartet wird
        msg = Bool()
        msg.data = True
        self.pub.publish(msg)
        self.get_logger().info('Mission gestartet!')

def main(args=None):
    rclpy.init(args=args)
    node = WarehouseManager()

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
