import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('gate_runner_sim')
    sim_time = {'use_sim_time': True}

    lapangan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'lapangan.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'penanda': LaunchConfiguration('penanda')}.items())

    # penanda:=kuning (default) -> kuning_pose; penanda:=aruco -> aruco_pose
    penanda = LaunchConfiguration('penanda')
    aruco = Node(package='gate_runner_sim', executable='aruco_pose',
                 parameters=[sim_time], output='screen',
                 condition=IfCondition(PythonExpression(["'", penanda, "' != 'kuning'"])))
    kuning = Node(package='gate_runner_sim', executable='kuning_pose',
                  parameters=[sim_time], output='screen',
                  condition=IfCondition(PythonExpression(["'", penanda, "' == 'kuning'"])))
    detektor = Node(package='gate_runner_sim', executable='gate_detector',
                    parameters=[sim_time], output='screen')
    zona = Node(package='gate_runner_sim', executable='zona_led',
                parameters=[sim_time], output='screen')
    kontrol = Node(package='gate_runner_sim', executable='gate_controller',
                   parameters=[sim_time], output='screen')
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(pkg, 'rviz', 'lapangan.rviz')],
                parameters=[sim_time],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('penanda', default_value='kuning'),
        lapangan,
        TimerAction(period=6.0, actions=[aruco, kuning, detektor, zona, rviz]),
        TimerAction(period=9.0, actions=[kontrol]),
    ])
