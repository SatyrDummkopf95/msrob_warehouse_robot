import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            GroupAction, IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from ros_gz_bridge.actions import RosGzBridge
from launch.launch_description_sources import PythonLaunchDescriptionSource



def generate_launch_description():

    pkg_path = get_package_share_directory('stretch_robot')

    # --- Launch-Argumente (beim Start änderbar, z. B. 'headless:=true') ---
    # use_nvidia: Bei Laptops mit zwei Grafikchips (Intel + NVIDIA, "Optimus") laufen
    # Programme sonst auf dem schwachen Intel-Chip. Standard: automatisch erkennen, ob
    # ein NVIDIA-Treiber geladen ist. Auf Rechnern ohne NVIDIA bleibt alles wie gehabt.
    nvidia_vorhanden = os.path.exists('/proc/driver/nvidia/version')
    use_nvidia = LaunchConfiguration('use_nvidia')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('rviz')

    launch_args = [
        DeclareLaunchArgument(
            'use_nvidia',
            default_value='true' if nvidia_vorhanden else 'false',
            description='Gazebo und RViz auf der NVIDIA-Grafikkarte rendern (Standard: automatisch)',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Gazebo ohne 3D-Oberfläche starten (spart viel Rechenleistung)',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Die beiden RViz-Fenster starten',
        ),
    ]

    # Diese zwei Variablen sagen OpenGL: "Benutze die NVIDIA-Karte".
    # Nur gesetzt, wenn use_nvidia true ist; sonst würden Rechner ohne NVIDIA abstürzen.
    nvidia_env = [
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1', condition=IfCondition(use_nvidia)),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia', condition=IfCondition(use_nvidia)),
    ]

    robotnik_description_path = get_package_share_directory(
        'robotnik_description'
    )

    robotnik_sensors_path = get_package_share_directory(
        'robotnik_sensors'
    )

    resource_paths = [
        os.path.dirname(pkg_path),
        os.path.dirname(robotnik_description_path),
        os.path.dirname(robotnik_sensors_path),
    ]

    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join(resource_paths),
        separator=os.pathsep
    )

    world_file = os.path.join(
        pkg_path,
        'world',
        'industrial-warehouse.sdf'
    )

    urdf_file = os.path.join(
        pkg_path,
        'models',
        'rbwatcher.urdf',
    )

    rviz_file = os.path.join(
          pkg_path,
          'world',
          'stretch_robot_backup.rviz'
    )

    map_file = os.path.join(
          pkg_path,
          'world',
          'map.rviz'
    )

    complete_map_file = os.path.join(
        pkg_path,
        'world',
        'complete_map.yaml'
    )

    config_file = os.path.join(
        pkg_path,
        'config',
        'ros_gz_bridge_stretch.yaml'
    )

    bridge = RosGzBridge(
        bridge_name='ros_gz_bridge_stretch',
        config_file=config_file,
    )

    nav2_params_file = os.path.join(pkg_path, 'config', 'nav2_params.yaml')


    with open(urdf_file, 'r') as infp:
            robot_desc = infp.read()

    controller_yaml = os.path.join(pkg_path, 'config', 'controller.yaml')
    robot_desc = robot_desc.replace('CONTROLLER_YAML', controller_yaml)

    # Normal: Gazebo mit 3D-Oberfläche
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
        condition=UnlessCondition(headless),
    )

    # headless:=true -> nur der Simulations-Server (-s), ohne Oberfläche
    gazebo_headless = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', world_file],
        output='screen',
        condition=IfCondition(headless),
    )

    spawn_robot = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'industrial-warehouse',
                '-string', robot_desc,
                '-name', 'Stretch_4',
                '-x', '5',
                '-y', '2.2',
                '-z', '0.03',
                '-Y', '3.14159'
            ],
            output='screen'
        )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }]
    )

    # EIN Spawner für alle Controller statt vier gleichzeitig. Bei vier parallelen Spawnern hat der
    # controller_manager beim Start manchmal zu spät geantwortet -> der Spawner für den Fahr-Controller
    # brach ab, der Roboter fuhr nicht und SLAM bekam keine Odometrie.
    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'diff_drive_base_controller',
            'camera_pan_controller',
            'camera_tilt_controller',
            '--controller-manager', '/controller_manager',
            '--service-call-timeout', '30',          # so lange auf eine Antwort warten (Standard 10 s)
            '--switch-timeout', '30',                # so lange aufs Aktivieren warten (Standard 5 s)
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    teleop_node = Node(
    package='teleop_twist_keyboard',
    executable='teleop_twist_keyboard',
    name='teleop_twist_keyboard',
    output='screen',
    prefix='gnome-terminal -- ',
    remappings=[
        ('/cmd_vel', '/diff_drive_base_controller/cmd_vel')
    ],
    parameters=[
        {'stamped': True},
        {'speed': 3.2},
        {'turn': 3.3}
    ]
)

    # --- Eigene Nodes aus dem Paket warehouse_behavior ---
    # Der warehouse_manager wird bewusst NICHT hier gestartet (manuell mit
    # 'ros2 run warehouse_behavior warehouse_manager'), er gibt das Startsignal.
    line_follower_node = Node(
        package='warehouse_behavior',
        executable='line_follower',
        name='line_follower',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    aruco_detector_node = Node(
        package='warehouse_behavior',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # Wertet den Nahfeld-Scan aus und liefert /lidar_sektoren an den line_follower (Hinderniserkennung)
    line_sensor_eval_node = Node(
        package='warehouse_behavior',
        executable='line_sensor_eval',
        name='line_sensor_eval',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'target_frame': 'top_3d_laser_link',
            'transform_tolerance': 0.05,
            # -0.41 statt -0.35: Der Lidar-Frame stimmt jetzt (Punkte nicht mehr 6,35 cm zu hoch).
            # -0.41 ab top_3d_laser_link (0,56 m) = ab ca. 15 cm über Boden, wie vorher.
            'min_height': -0.41,
            'max_height': 1.0,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            # Muss zum 3D-Lidar passen: 2*pi / 512 Strahlen, 10 Hz -> 0.1 s
            'angle_increment': 0.0122718,
            'scan_time': 0.1,
            'range_min': 0.15,
            'range_max': 300.0,
            'use_inf': True,
        }],
        remappings=[
            ('cloud_in', '/lidar/points'),
            ('scan', '/scan')
        ]
    )

    # Zweiter Ausschnitt aus derselben 3D-Punktwolke, nur für die Nahfelderkennung
    # (line_sensor_eval). /lidar/points und /scan (Nav2/AMCL) bleiben unverändert.
    nahfeld_scan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='nahfeld_scan',  # eigener Name, sonst zwei Nodes 'pointcloud_to_laserscan'
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'target_frame': 'top_3d_laser_link',  # ca. 0,56 m über Boden
            'transform_tolerance': 0.01,
            # Höhen relativ zu target_frame: -0.35 = ca. 21 cm über Boden (Boden fällt weg),
            # 0.20 = ca. 76 cm über Boden
            'min_height': -0.35,
            'max_height': 0.20,
            'angle_min': -1.8,   # ca. -103° (rechts)
            'angle_max': 1.8,    # ca. +103° (links)
            'angle_increment': 0.01745,  # 1°
            'scan_time': 0.1,
            'range_min': 0.6,    # = Lidar-Totzone
            'range_max': 2.0,
            'use_inf': True,
        }],
        remappings=[
            ('cloud_in', '/lidar/points'),
            ('scan', '/line_sensor/scan')
        ]
    )

    slam_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('slam_toolbox'),
                    'launch',
                    'online_async_launch.py'
                )
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'autostart': 'true',
                'slam_params_file': os.path.join(pkg_path, 'config', 'slam_params.yaml'),
            }.items()
        )

    map_rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', map_file],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'yaml_filename': complete_map_file},
        ],
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            nav2_params_file,
            {'use_sim_time': True},
        ],
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server', 'amcl']},
        ],
    )

    nav2_nodes = GroupAction(
        actions = [
                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    output='screen',
                    parameters=[nav2_params_file],
                    remappings=[('cmd_vel', 'cmd_vel_nav')]
                ),
                Node(
                    package='nav2_planner',
                    executable='planner_server',
                    name='planner_server',
                    output='screen',
                    parameters=[nav2_params_file]
                ),
                Node(
                    package='nav2_behaviors',
                    executable='behavior_server',
                    name='behavior_server',
                    output='screen',
                    parameters=[nav2_params_file],
                    remappings=[('cmd_vel', '/diff_drive_base_controller/cmd_vel')]
                ),
                Node(
                    package='nav2_bt_navigator',
                    executable='bt_navigator',
                    name='bt_navigator',
                    output='screen',
                    parameters=[nav2_params_file]
                ),
                Node(
                    package='nav2_velocity_smoother',
                    executable='velocity_smoother',
                    name='velocity_smoother',
                    output='screen',
                    parameters=[nav2_params_file],
                    remappings=[
                        ('cmd_vel', 'cmd_vel_nav'),
                        ('cmd_vel_smoothed', '/diff_drive_base_controller/cmd_vel')
                    ]
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': [
                            'controller_server',
                            'planner_server',
                            'behavior_server',
                            'bt_navigator',
                            'velocity_smoother',
                        ]
                    }]
                ),
            ]
        )

    return LaunchDescription([
        *launch_args,
        *nvidia_env,  # muss VOR Gazebo und RViz stehen, damit die Variablen dort ankommen
        set_gz_resource_path,
        gazebo,
        gazebo_headless,
        robot_state_publisher,
        spawn_robot,
        controller_spawner,
        rviz,
        bridge,
        pointcloud_to_laserscan_node,
        nahfeld_scan_node,
        slam_node,
        map_rviz,
        nav2_nodes,
        #map_server_node,
        #amcl_node,
        #lifecycle_manager_node,
        line_follower_node,
        aruco_detector_node,
        line_sensor_eval_node,
    ])
