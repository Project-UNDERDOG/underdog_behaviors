from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    
    lifecycle_nodes = ['map_server']
    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value="false")
    autostart = True

    start_lifecycle_manager = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            output='screen',
            emulate_tty=True,  # https://github.com/ros2/launch/issues/188
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')},
                        {'autostart': autostart},
                        {'node_names': lifecycle_nodes}])
    

    return LaunchDescription([
        use_sim_time,
        Node(
            package="underdog_behaviors",
            executable="action_recognition",
            output='screen'
        ),
        Node(
            package="underdog_behaviors",
            executable="orchestrator",
            output='screen'
        ),
        Node(
            package="underdog_behaviors",
            executable="mapper",
            output='screen'
        ),
        # Node(
        #     package='nav2_map_server',
        #     executable='map_server',
        #     name='map_server',
        #     parameters=[{"yaml_filename": LaunchConfiguration('map_yaml')}],
        #     output='screen'
        # ),
        Node(package='underdog_behaviors',
                executable='navigator',
                name='navigator',
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
                emulate_tty=True,  # https://github.com/ros2/launch/issues/188
                output='screen'),
        start_lifecycle_manager
    ])