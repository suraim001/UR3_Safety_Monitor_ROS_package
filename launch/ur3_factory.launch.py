import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # --- ENVIRONMENT FIX FOR GAZEBO MESHES ---
    # Programmatically find where factory_world is installed and inject it into Gazebo's search path
    # try:
    #     factory_world_share = get_package_share_directory('factory_world')
    #     # We need the parent directory of the package folder so 'package://factory_world' resolves correctly
    #     gazebo_resource_base = os.path.dirname(factory_world_share)
        
    #     current_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    #     if gazebo_resource_base not in current_gz_path:
    #         os.environ['GZ_SIM_RESOURCE_PATH'] = f"{current_gz_path}:{gazebo_resource_base}" if current_gz_path else gazebo_resource_base
    # except Exception as e:
    #     print(f"Warning: Could not automatically append GZ_SIM_RESOURCE_PATH: {e}")
    # ----------------------------------------

    # Detect if we are running inside a Docker container by checking for the presence of the /.dockerenv file
    in_docker = os.path.exists('/.dockerenv')
    terminal_prefix = ['xterm', '-e'] if in_docker else ['gnome-terminal', '--']

    # 1. Path to your custom factory room
    factory_world_path = PathJoinSubstitution([
        FindPackageShare('factory_world'),
        'worlds',
        'factory_room.sdf'
    ])

    # 2. Include the official UR Gazebo launch file
    ur_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_simulation_gz'),
                'launch',
                'ur_sim_control.launch.py'
            ])
        ),
        launch_arguments={
            'world_file': factory_world_path,
            'x': '0.0',
            'y': '0.0',
            'z': '0.75',
            'roll': '0.0',
            'pitch': '0.0',
            'yaw': '1.57',
            'launch_rviz': 'false',
        }.items()
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/rgb_camera1@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera1@sensor_msgs/msg/Image[gz.msgs.Image',
            '/model/human_shadow/pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
        ],
        output='screen',
    )

    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_static_tf',
        arguments=[
            '--x', '-5.8',
            '--y', '-5.8',
            '--z', '3.5',
            '--roll', '0.0',
            '--pitch', '0.4',
            '--yaw', '0.8',
            '--frame-id', 'world',
            '--child-frame-id', 'camera1/link/depth1',
        ]
    )

    human_tf_broadcaster = Node(
        package='ur3_safety_monitor',
        executable='human_tf_broadcaster.py',
        name='human_tf_broadcaster',
        output='screen',
    )

    ur3_motion = Node(
        package='ur3_safety_monitor',
        executable='ur3_motion_node.py',
        name='ur3_motion_node',
        output='screen',
    )

    # 6. FIXED FOR BOTH NATIVE AND DOCKER: YOLO Node running explicitly inside your venv
    # We chain commands to source ROS 2, your workspace, activate yolo_env, and launch the node.
    yolo_cmd =[
        'bash', '-c',
        'source /opt/ros/jazzy/setup.bash && '
        'source ~/ur3_ws/install/setup.bash && '
        'source ~/ur3_ws/yolo_env/bin/activate && '
        'cd ~/ur3_ws/yolo_env && '
        'ros2 run ur3_safety_monitor yolo_human_detection_node.py; '
        'exec bash'
    ]

    yolo_detection = ExecuteProcess(
        cmd=terminal_prefix + yolo_cmd,
        output='screen'
    )

    # 7. FIXED: Teleop Keyboard (Spawns an interactive window)
    # We add '; exec bash' at the end so the terminal doesn't instantly close if it hits an error.
    teleop_cmd = [
        'bash', '-c',
        'source /opt/ros/jazzy/setup.bash && '
        'source ~/ur3_ws/install/setup.bash && '
        'ros2 run teleop_twist_keyboard teleop_twist_keyboard; '
        'exec bash'
    ]

    teleop_keyboard = ExecuteProcess(
        cmd=terminal_prefix + teleop_cmd,
        output='screen'
    )

    return LaunchDescription([
        ur_sim_launch,
        gz_bridge,
        camera_tf,
        human_tf_broadcaster,
        ur3_motion,
        yolo_detection,
        teleop_keyboard
    ])
