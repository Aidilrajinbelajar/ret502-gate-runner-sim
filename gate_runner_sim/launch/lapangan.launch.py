import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, IncludeLaunchDescription,
                            TimerAction)
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('gate_runner_sim')
    world = os.path.join(pkg, 'worlds', 'lapangan.sdf')
    # penanda 'kuning' -> model_kuning.sdf, selain itu -> model.sdf (marker ArUco)
    penanda = LaunchConfiguration('penanda')
    robot = [os.path.join(pkg, 'models', 'robot_gerbang') + '/',
             PythonExpression(["'model_kuning.sdf' if '", penanda, "' == 'kuning' else 'model.sdf'"])]
    gz_sim = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    # supaya Gazebo bisa menemukan model://robot_gerbang/... (tekstur marker)
    resource = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models'))

    gui = LaunchConfiguration('gui')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim),
        launch_arguments={'gz_args': ['-r ', PythonExpression(["'-s ' if '", gui, "' == 'false' else ''"]), world]}.items(),
    )

    # robot muncul di titik start (panah di peta), menghadap +y (atas)
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'lapangan', '-file', robot,
                   '-name', 'robot_gerbang',
                   '-x', '-0.55', '-y', '-0.50', '-z', '0.01', '-Y', '1.5708'],
    )

    # ] = ROS -> Gazebo, [ = Gazebo -> ROS
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/kamera_atas/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/kamera_atas/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('penanda', default_value='kuning'),
        resource,
        sim,
        TimerAction(period=3.0, actions=[spawn]),   # tunggu Gazebo siap
        bridge,
    ])
