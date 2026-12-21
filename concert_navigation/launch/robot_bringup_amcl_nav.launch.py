import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def localization_launch_file(share_dir):
    """Prefer the current AMCL entry point, with support for older overlays."""
    launch_dir = os.path.join(share_dir, 'launch')
    for name in ('amcl_localization.launch.py', 'localization.launch.py'):
        candidate = os.path.join(launch_dir, name)
        if os.path.isfile(candidate):
            return candidate
    raise FileNotFoundError(
        f'Expected amcl_localization.launch.py or localization.launch.py in {launch_dir}. '
        'Build and source the concert_localization workspace.'
    )


def generate_launch_description():
    default_map_file = os.path.join(
        get_package_share_directory('concert_mapping'),
        'maps',
        'map_test',
        'my_map.yaml'
    )

    # Never substitute a different environment when the historical map is absent.
    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value=default_map_file if os.path.isfile(default_map_file) else None,
        description='Absolute path to the occupancy grid YAML for this environment'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value=EnvironmentVariable(name='USE_SIM_TIME', default_value='true'),
        description='Use simulation time for all included navigation bringup nodes'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Get share directories
    odom_share_dir = get_package_share_directory('concert_odometry_ros2')
    navigation_share_dir = get_package_share_directory('concert_navigation')
    localization_share_dir = get_package_share_directory('concert_localization')
    perception_share_dir = get_package_share_directory('perception_utils_ros2')

    # Launch odometry
    odom_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(odom_share_dir, 'launch', 'concert_odometry.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # Launch lidar
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share_dir, 'launch', 'master_lidar_conversion_fuse.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # AMCL for localization with the saved map
    amcl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            localization_launch_file(localization_share_dir)
        ),
        launch_arguments={
            'map_file': LaunchConfiguration('map_file'),
            'use_sim_time': use_sim_time
        }.items()
    )

    # Path planner for navigation
    path_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_share_dir, 'launch', 'path_planner.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    return LaunchDescription([
        map_file_arg,
        use_sim_time_arg,
        odom_launch,
        lidar_launch,
        amcl_launch,
        path_planner_launch
    ])
