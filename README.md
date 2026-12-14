# Warehouse-Roboter (ROS 2 Jazzy + Gazebo Harmonic)

Der Roboter (rbwatcher) fährt in einer Lagerhalle Runden auf einer schwarzen Linie,
scannt mit einer schwenkbaren Kamera die ArUco-Tags an den Paketen in den Regalen,
umfährt Hindernisse auf der Linie mit Nav2 und kehrt auf Befehl zur Basis zurück.

## Voraussetzungen

- Ubuntu 24.04
- ROS 2 Jazzy (`ros-jazzy-desktop`)
- Gazebo Harmonic (wird mit `ros-jazzy-ros-gz` installiert)

## Installation

Im Terminal:

    git clone --recurse-submodules https://github.com/SatyrDummkopf95/msrob_warehouse_robot.git
    cd msrob_warehouse_robot
    source /opt/ros/jazzy/setup.bash
    rosdep install --from-paths src -y --ignore-src
    colcon build --symlink-install
    source install/setup.bash

Falls beim Klonen `--recurse-submodules` vergessen wurde (Ordner `src/robotnik_description`
und `src/robotnik_sensors` sind leer):

    git submodule update --init --recursive

Falls rosdep noch nie benutzt wurde:

    sudo apt install python3-rosdep
    sudo rosdep init
    rosdep update

Hinweis: OpenCV bitte über apt (`python3-opencv`, installiert rosdep automatisch) verwenden und
**nicht** per `pip install opencv-python`. Die ArUco-Erkennung nutzt die OpenCV-Version von Ubuntu 24.04.

## Simulation starten

**Jedes neue Terminal vorher sourcen:**

    cd msrob_warehouse_robot
    source install/setup.bash

**Terminal 1 – Simulation starten** (Gazebo, RViz, SLAM, Nav2, line_follower, line_sensor_eval, aruco_detector):

    ros2 launch stretch_robot stretch.launch.py


**Terminal 2 – Warehouse Manager starten** (erst wenn Gazebo vollständig geladen ist, ca. 30 s):

    ros2 run warehouse_behavior warehouse_manager

Der Manager dreht die Kamera zur Seite und gibt danach das Startsignal. Der Roboter fährt aus
der Basis, biegt links ab und fährt Runden auf der schwarzen Linie.

**Terminal 3 – Zurück zur Basis schicken** (wann immer gewünscht):

    ros2 topic pub --once /zurueck_zur_basis std_msgs/msg/Bool "{data: true}"

Der Roboter fährt die aktuelle Runde zu Ende und bleibt an der Basis stehen
(erkannt über die rote Markierung auf der Linie). Den Befehl wieder aufheben (weiter Runden fahren),
solange er noch nicht an der Basis angekommen ist:

    ros2 topic pub --once /zurueck_zur_basis std_msgs/msg/Bool "{data: false}"

## Verhalten

- **Linie folgen:** Kamera `/camera/image_2`, HSV-Filter auf Schwarz, P-Regler auf den Schwerpunkt der Linie.
- **Kurven:** Läuft die Linie am Bildrand hinaus, merkt sich der Roboter die Richtung und dreht
  in diese Richtung, falls er die Linie verliert.
- **Hindernisse:** Der Lidar (`line_sensor_eval`) prüft einen Korridor vor dem Roboter. Ist ein
  Hindernis näher als 1,05 m, wird mit Nav2 ein Ziel auf der Linie hinter dem Hindernis angefahren.
- **ArUco-Tags:** Die schwenkbare Kamera (`/camera/image`) zeigt zur Seite. Nach jeder Runde dreht sie
  um 180° auf die andere Seite, so wird jede Regalseite einmal gescannt. Erkannte IDs werden in
  `~/detected_packages.csv` gespeichert.
- **Karte:** `slam_toolbox` erstellt die Karte während der Fahrt (es wird keine fertige Karte geladen).
- **Basis:** Rote Markierung auf der Linie. Jedes Überfahren zählt als eine Runde.


## Roboter von Hand steuern (Teleoperation)

Der Fahr-Controller erwartet `TwistStamped`-Nachrichten. Darum muss Teleop mit `stamped:=true`
und umgeleitetem Topic gestartet werden:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/diff_drive_base_controller/cmd_vel


