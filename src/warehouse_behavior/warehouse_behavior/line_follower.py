#!/usr/bin/env python3
import cv2
import rclpy
import math
import numpy as np  
# BasicNavigator ersetzt durch einen eigenen ActionClient (wie im warehouse_manager für die Kamera).
# BasicNavigator ist für Skripte gedacht und blockiert, wenn man ihn in einem Callback benutzt.
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

from tf2_ros import Buffer, TransformListener
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from cv_bridge import CvBridge
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped, PoseStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')

        self.bridge = CvBridge()

        self.state = 'WARTEN'
        self.verloren_zaehler = 0
        self.wende_zaehler = 0
        self.letztes_cx = 320  #zuletzter ort der schwarzen linie


        # Nav2-ActionClient: hält nicht das ganze programm auf
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.lidar_sektoren = [float('inf')] * 5
        self.lidar_zeit = None             #nur neue Lidar Daten nutzen
        self.vorheriger_state = 'RUNDE'

        # Zustand des Ausweichmanövers
        self.nav_status = None             
        self.nav_goal_handle = None
        self.start_pose = None             # (x, y, yaw) beim Erkennen des Hindernisses
        self.hindernis_abstand = 0.0       # hindernis beim Erkennen
        self.ausweich_versuch = 0          # ausweich versuch
        self.schonfrist_bis = 0.0          #zeit speicher var

        # Settings fürs Ausweichen
        self.HINDERNIS_SCHWELLE = 1.05     
        self.LIDAR_X = -0.12               # Lidar 12cm versatz
        self.TIEFE_ANNAHME = 1.0           # gesetzte koordinaten annahme zum ausweichen
        self.SICHERHEIT_HINTEN = 0.6       #
        self.ZUSATZ_PRO_VERSUCH = 1.0      # nach fehlschlag neue position
        self.MAX_VERSUCHE = 3
        self.SCHONFRIST = 3.0              # Sekunden nach dem Ausweichen

        # Rundkurs
        self.zurueck = False               # True = nach der runde bei station stehen bleiben
        self.marker_frames = 0             # wie viele bilder roter marker gesehen wurde
        self.runden = 0
        self.such_richtung = 0.4           # drehrichtugn wenn der marker verloren geht


        self.sub = self.create_subscription(
            Image,
            '/camera/image_2',
            self.image_callback,
            10
        )


        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.startsub = self.create_subscription(
            Bool,
            '/mission_start',
            self.start_callback,
            latched_qos
        )


        self.basissub = self.create_subscription(
            Bool,
            '/zurueck_zur_basis',
            self.basis_callback,
            10
        )   

        self.evalsub = self.create_subscription(
            Float32MultiArray,
            '/lidar_sektoren',
            self.lidar_callback,
            10
        )

        self.drivepub = self.create_publisher(
            TwistStamped,
            '/diff_drive_base_controller/cmd_vel',
            10
        )

        self.roundpub = self.create_publisher(
            Bool,
            '/round_complete',
            10
        )

        self.get_logger().info('Node "line_follower" mit HSV-Filter gestartet!')
    #startsignal wenn Warehouse Manager gestartet wird
    def start_callback(self, msg):
        if msg.data and self.state == 'WARTEN':
            self.get_logger().info('Startsignal empfangen -> Fahre los!')
            self.state = 'RUNDE'

    #topic mit rückruf (keine spezifische node, per terminal
    def basis_callback(self, msg):
        self.zurueck = msg.data
        self.get_logger().info(f'Zurück zur Basis: {self.zurueck}')

    def send_vel(self, linear_x, angular_z):
        #hilfsfunktion, um fahrbefehle zu senden.
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.drivepub.publish(msg)

    def image_callback(self, msg):
        if self.state == 'WARTEN' or self.state == 'FERTIG':
            self.send_vel(0.0, 0.0)
            return

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width = frame.shape[:2]

        # nur untere bildhälfte 
        roi = frame[int(height * 0.5):height, :]

        #HSV Filter um nur schwarz der linie heraus zu filtern
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 0, 0), (180, 60, 60))

        # schwerpunkt der linie am bild
        moments = cv2.moments(mask)
        flaeche = moments['m00']


        #ausweichen mittels Nav2 und Pos hinter Objekt
        jetzt = self.get_clock().now().nanoseconds / 1e9
        in_schonfrist = jetzt < self.schonfrist_bis

        if self.state == 'AUSWEICHEN':
            if self.nav_status is None:
                return

            if self.nav_status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'Hindernis umfahren -> Weiter mit {self.vorheriger_state}')
                self.state = self.vorheriger_state
                self.verloren_zaehler = 0
                self.schonfrist_bis = jetzt + self.SCHONFRIST
                return

            # versuch fehlgeschlagen
            self.ausweich_versuch += 1
            if self.ausweich_versuch < self.MAX_VERSUCHE:
                self.get_logger().warn(
                    f'Nav2 Status {self.nav_status} -> Versuch {self.ausweich_versuch + 1} '
                    f'mit Ziel weiter hinten')
                self.sende_ausweich_ziel()
            else:
                self.get_logger().error('Hindernis nicht umfahrbar, Roboter bleibt stehen')
                self.state = 'BLOCKIERT'
                self.send_vel(0.0, 0.0)
            return

        if self.state == 'BLOCKIERT':
            self.send_vel(0.0, 0.0)
            return

        # Lidar-Daten nur benutzen, wenn aktuell
        lidar_frisch = self.lidar_zeit is not None and (jetzt - self.lidar_zeit) < 1.0

        if (self.state == 'RUNDE' and lidar_frisch and not in_schonfrist and self.lidar_sektoren[1] < self.HINDERNIS_SCHWELLE):
            if self.nav_client.server_is_ready():
                self.send_vel(0.0, 0.0)
                self.vorheriger_state = self.state
                self.state = 'AUSWEICHEN'
                self.hindernis_abstand = self.lidar_sektoren[1]
                self.ausweich_versuch = 0
                self.get_logger().info(
                    f'Hindernis im Korridor bei {self.hindernis_abstand:.2f} m -> Umfahren mit Nav2')
                self.sende_ausweich_ziel()
            else:
                self.get_logger().warn('Hindernis erkannt, aber Nav2 nicht bereit -> warte', throttle_duration_sec=2.0)
                self.send_vel(0.0, 0.0)
            return

        #Linie verloren
        if flaeche < 10000:
            # nach dem Ausweichen: langsam geradeaus, linie vor/unter uns
            if in_schonfrist:
                self.send_vel(0.1, 0.0)
                return
            #linie suchen per drehung
            self.verloren_zaehler += 1
            if self.verloren_zaehler > 5:
                self.send_vel(0.0, self.such_richtung)
            return

        self.verloren_zaehler = 0
        cx = int(moments['m10'] / flaeche)

        #letzte ecke merken um zu wissen in welche richtung gesucht werden soll
        oben = mask[: mask.shape[0] * 2 // 3, :]
        if np.count_nonzero(oben[:, -20:]) > 200:
            self.such_richtung = -0.4
        elif np.count_nonzero(oben[:, :20]) > 200:
            self.such_richtung = 0.4

        error = cx - (width / 2)

        linear_x = 0.25
        angular_z = -0.005 * error

        #nur nach dŕoter  farbe filtern für stations marker
        rot = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
        if np.count_nonzero(rot) > 5000:
            self.marker_frames += 6
        elif self.marker_frames >= 3:


            self.marker_frames = 0
            self.letzte_runde = self.runden
            self.runden += 1
            self.get_logger().info(f'Runde {self.runden} fertig')
            self.roundpub.publish(Bool(data=True))

            if self.zurueck:
                self.get_logger().info('Basis erreicht -> Roboter stoppt!')
                self.state = 'FERTIG'
                self.send_vel(0.0, 0.0)
                return
        else:
            self.marker_frames = 0

        self.send_vel(linear_x, angular_z)

    def lidar_callback(self, msg):
        self.lidar_sektoren = msg.data
        self.lidar_zeit = self.get_clock().now().nanoseconds / 1e9  #zeitstempel ??
        #self.get_logger().info(f'Empfangene Lidar-Sektoren: {self.lidar_sektoren}')

    def roboter_pose(self):
        #aktuelle pose (x, y, yaw) in der Karte oder none
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'TF-Transformation noch nicht bereit: {e}')
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def sende_ausweich_ziel(self):
        if self.ausweich_versuch == 0:
            self.start_pose = self.roboter_pose()
            if self.start_pose is None:
                self.get_logger().error('Keine Pose -> Ausweichen abgebrochen, bleibe stehen')
                self.state = 'BLOCKIERT'
                return

        x0, y0, yaw = self.start_pose

        # Abstand base_link -> Hindernis-Vorderseite + geschätzte Länge + Sicherheit hinten
        vorne = (self.hindernis_abstand + self.LIDAR_X + self.TIEFE_ANNAHME
                 + self.SICHERHEIT_HINTEN + self.ausweich_versuch * self.ZUSATZ_PRO_VERSUCH)

        ziel = PoseStamped()
        ziel.header.frame_id = 'map'
        ziel.header.stamp = self.get_clock().now().to_msg()
        ziel.pose.position.x = x0 + vorne * math.cos(yaw)
        ziel.pose.position.y = y0 + vorne * math.sin(yaw)
        ziel.pose.orientation.z = math.sin(yaw / 2.0)   # gleiche blickrichtung wie auf der Linie
        ziel.pose.orientation.w = math.cos(yaw / 2.0)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = ziel

        self.nav_status = None
        self.get_logger().info(f'Nav2-Ziel: {vorne:.2f} m geradeaus auf der Linie')
        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.nav_goal_antwort)

    def nav_goal_antwort(self, future):

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 hat das Ziel abgelehnt')
            self.nav_status = GoalStatus.STATUS_ABORTED
            return
        self.nav_goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self.nav_ergebnis)

    def nav_ergebnis(self, future):
        self.nav_status = future.result().status

    def erstelle_relatives_ziel(self, vorne, links):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'TF-Transformation noch nicht bereit: {e}')
            return None

        rob_x = tf.transform.translation.x
        rob_y = tf.transform.translation.y

        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = rob_x + vorne * math.cos(yaw) - links * math.sin(yaw)
        goal.pose.position.y = rob_y + vorne * math.sin(yaw) + links * math.cos(yaw)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        return goal


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_vel(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
