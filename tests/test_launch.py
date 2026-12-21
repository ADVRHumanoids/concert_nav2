"""Inspect launch wiring with lightweight stand-ins for ROS launch objects."""

from pathlib import Path
import runpy
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

from test_navigation import PACKAGE


class LaunchWiring(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.share = Path(tmp.name)
        self.localization = self.share / 'concert_localization' / 'launch'
        self.localization.mkdir(parents=True)
        self.current = self.localization / 'amcl_localization.launch.py'
        self.legacy = self.localization / 'localization.launch.py'
        self.current.touch()
        self.map_dir = self.share / 'concert_mapping' / 'maps' / 'map_test'
        self.map_dir.mkdir(parents=True)
        self.map_dir.joinpath('myworld.yaml').touch()

    def load(self, entry):
        def share(name):
            return str(PACKAGE if name == 'concert_navigation' else self.share / name)

        modules = {
            'ament_index_python.packages': Mock(get_package_share_directory=share),
            'launch': Mock(LaunchDescription=list),
            'launch.actions': Mock(
                DeclareLaunchArgument=lambda name, **kw: dict(argument=name, **kw),
                IncludeLaunchDescription=lambda path, launch_arguments, **kw: dict(
                    path=Path(path), arguments=dict(launch_arguments), **kw)),
            'launch.conditions': Mock(IfCondition=str),
            'launch.launch_description_sources': Mock(PythonLaunchDescriptionSource=str),
            'launch.substitutions': Mock(LaunchConfiguration=str),
            'launch_ros.actions': Mock(Node=dict),
        }
        with patch.dict(sys.modules, modules):
            launch = runpy.run_path(str(PACKAGE / 'launch' / (entry + '.launch.py')))
            return launch['generate_launch_description']()

    def test_amcl_precedence_and_legacy_support(self):
        self.legacy.touch()
        for expected in [self.current, self.legacy]:
            nodes = self.load('robot_bringup_amcl_nav')
            amcl, = [x for x in nodes if x.get('path') == expected]
            self.assertEqual(amcl['arguments'], {'map_file': 'map_file', 'use_sim_time': 'use_sim_time'})
            expected.unlink()
        with self.assertRaisesRegex(FileNotFoundError, 'concert_localization'):
            self.load('robot_bringup_amcl_nav')

    def test_no_silent_map_substitution(self):
        def default_map():
            return next(x['default_value'] for x in self.load('robot_bringup_amcl_nav')
                        if x.get('argument') == 'map_file')

        self.assertIsNone(default_map())
        legacy_map = self.map_dir / 'my_map.yaml'
        legacy_map.touch()
        self.assertEqual(default_map(), str(legacy_map))

    def test_includes_forward_clock_and_gate_navigation(self):
        for entry in ['robot_bringup_map_nav', 'robot_bringup_rtab_map',
                      'master_mapping_slam_saver', 'robot_bringup_amcl_nav']:
            includes = [x for x in self.load(entry) if 'path' in x]
            self.assertTrue(includes)
            for item in includes:
                self.assertEqual(item['arguments']['use_sim_time'], 'use_sim_time')
                if PACKAGE in item['path'].parents:
                    self.assertTrue(item['path'].is_file())
            if entry == 'robot_bringup_map_nav':
                gated = [x for x in includes if x.get('condition') == 'map_nav']
                self.assertEqual([x['path'].name for x in gated], ['path_planner.launch.py'])

    def test_lifecycle_and_installed_resources(self):
        description = self.load('path_planner')
        nodes = {x['name']: x for x in description if 'package' in x}
        deps = {dep.text for dep in ET.parse(PACKAGE / 'package.xml').findall('exec_depend')}
        resources = set()
        for name, node in nodes.items():
            self.assertIn(node['package'], deps)
            self.assertIn({'use_sim_time': 'use_sim_time'}, node['parameters'])
            resources.update(Path(p) for p in node['parameters'] if isinstance(p, str))
        self.assertEqual(resources, set((PACKAGE / 'config').glob('*.yaml')))
        manager = nodes.pop('lifecycle_manager_navigation')
        managed = next(p['node_names'] for p in manager['parameters'] if 'node_names' in p)
        self.assertCountEqual(managed, nodes.keys())
        for name in ['controller_server', 'recoveries_server', 'velocity_smoother']:
            self.assertIn(('cmd_vel', 'cmd_vel_nav'), nodes[name]['remappings'])
        self.assertIn({'default_nav_to_pose_bt_xml': str(PACKAGE / 'behavior_tree' / 'behavior.xml')},
                      nodes['bt_navigator']['parameters'])
