"""Check a sourced CONCERT overlay without launching nodes or publishing goals."""

import argparse
from pathlib import Path
import sys

import yaml


COMMON = {
    'concert_odometry_ros2': ['launch/concert_odometry.launch.py'],
    'perception_utils_ros2': ['launch/master_lidar_conversion_fuse.launch.py'],
}


def check_map(path):
    if not path.is_absolute():
        raise ValueError('Pass an absolute map YAML path.')
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or not isinstance(data.get('image'), str) or not data['image']:
        raise ValueError(f'Missing image path in {path}')
    image = path.parent / data['image']
    if not image.is_file():
        raise ValueError(f'Missing map image: {image}')


def requirements(mode, gazebo):
    packages = dict(COMMON)
    packages['concert_navigation'] = [f'launch/robot_bringup_{mode}.launch.py']
    if mode == 'map_nav':
        packages['concert_navigation'].append('launch/master_mapping_slam_saver.launch.py')
        packages['concert_mapping'] = ['launch/slam_toolbox_sync.launch.py', 'launch/map_saver.launch.py']
        packages['slam_toolbox'] = []
    elif mode == 'amcl_nav':
        packages['concert_mapping'] = []
        packages['concert_localization'] = []
        packages['nav2_amcl'] = []
    else:
        packages['perception_utils_ros2'] = COMMON['perception_utils_ros2'] + ['launch/cloud_multi_merger.launch.py']
        packages['concert_mapping'] = ['launch/rtab_vlp16.launch.py']
        for name in ('rtabmap_odom', 'rtabmap_slam', 'rtabmap_viz'):
            packages[name] = []
    if mode != 'rtab_map':
        for name in ('nav2_map_server', 'nav2_lifecycle_manager', 'nav2_controller',
                     'nav2_planner', 'nav2_smac_planner', 'nav2_mppi_controller',
                     'nav2_behaviors', 'nav2_bt_navigator', 'nav2_smoother',
                     'nav2_velocity_smoother', 'nav2_collision_monitor', 'nav2_costmap_2d'):
            packages[name] = []
        packages['concert_navigation'] += ['launch/path_planner.launch.py', 'behavior_tree/behavior.xml']
    if gazebo:
        packages['concert_gazebo'] = ['launch/modular.launch.py', 'world/small_warehouse.sdf']
        packages['concert_examples'] = ['concert_example.py']
    return packages


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = {'slam': 'map_nav', 'amcl': 'amcl_nav', 'rtab': 'rtab_map'}
    parser.add_argument('--mode', choices=modes, required=True)
    parser.add_argument('--gazebo', action='store_true', help='also check simulation resources')
    parser.add_argument('--map', type=Path, help='absolute occupancy grid YAML for AMCL')
    args = parser.parse_args()
    if args.mode == 'amcl' and args.map is None:
        parser.error('specify --map for AMCL')
    if args.map and args.mode != 'amcl':
        parser.error('--map is only used with --mode amcl')

    try:
        from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    except ImportError:
        print('Source ROS 2 and the workspace overlay first (ament_index_python missing).', file=sys.stderr)
        return 2

    errors = []
    for package, paths in requirements(modes[args.mode], args.gazebo).items():
        try:
            share = Path(get_package_share_directory(package))
        except PackageNotFoundError:
            errors.append(f'Package not found: {package}')
            continue
        print(f'{package}  {share}')
        for relative in paths:
            if not (share / relative).is_file():
                errors.append(f'Missing file: {share / relative}')
        if package == 'concert_localization':
            options = ['amcl_localization.launch.py', 'localization.launch.py']
            if not any((share / 'launch' / name).is_file() for name in options):
                errors.append(f'Missing AMCL launch file in {share / "launch"}')
    if args.map:
        try:
            check_map(args.map)
        except (OSError, ValueError, yaml.YAMLError) as error:
            errors.append(str(error))
    for error in errors:
        print(error, file=sys.stderr)
    if errors:
        return 1
    print('Requested package and file checks passed. No ROS nodes were started.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
