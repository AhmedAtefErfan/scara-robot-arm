import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share = get_package_share_directory('scara_writes_ahmed')
    urdf = open(os.path.join(share, 'urdf', 'scara.urdf')).read()
    gz_share = get_package_share_directory('ros_gz_sim')
    headless = LaunchConfiguration('headless')
    gz_args = ['-r ', os.path.join(share, 'worlds', 'ahmed_world.sdf')]
    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
            os.path.dirname(share) + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('speed_scale', default_value='1.0'),
        DeclareLaunchArgument('world_file', default_value='ahmed_world.sdf'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ['-r ', os.path.join(share, 'worlds', ''), LaunchConfiguration('world_file')]}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'scara', '-topic', 'robot_description', '-z', '0.0']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        TimerAction(period=2.0, actions=[
            Node(package='scara_writes_ahmed', executable='writer_node', output='screen',
                 parameters=[{'use_sim_time': True,
                              'speed_scale': LaunchConfiguration('speed_scale')}])]),
    ])
