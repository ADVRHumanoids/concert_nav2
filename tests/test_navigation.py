"""Cross-check Nav2 configuration without starting ROS or commanding a robot."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1] / 'concert_navigation'


def parameters(filename):
    data = yaml.safe_load((PACKAGE / 'config' / (filename + '.yaml')).read_text())
    # Costmaps use a namespace and a node of the same name.
    node, = data
    return data[node].get(node, data[node])['ros__parameters']


class NavigationConfig(unittest.TestCase):
    def setUp(self):
        tree = ET.parse(PACKAGE / 'behavior_tree' / 'behavior.xml').getroot()
        self.bt = tree.find("BehaviorTree[@ID='%s']" % tree.attrib['main_tree_to_execute'])
        self.assertIsNotNone(self.bt)

    def test_action_plugin_ids(self):
        for action, attribute, filename, group in [
            ('ComputePathToPose', 'planner_id', 'planner_server', 'planner_plugins'),
            ('SmoothPath', 'smoother_id', 'smoother_server', 'smoother_plugins'),
            ('FollowPath', 'controller_id', 'controller', 'controller_plugins'),
            ('FollowPath', 'goal_checker_id', 'controller', 'goal_checker_plugins'),
        ]:
            with self.subTest(action=action, attribute=attribute):
                config = parameters(filename)
                actions = self.bt.findall('.//' + action)
                self.assertTrue(actions)
                for element in actions:
                    plugin = element.attrib[attribute]
                    self.assertIn(plugin, config[group])
                    self.assertTrue(config[plugin]['plugin'])

    def test_smoothed_path_reaches_controller(self):
        plan = self.bt.find('.//ComputePathToPose').attrib
        smooth = self.bt.find('.//SmoothPath').attrib
        follow = self.bt.find('.//FollowPath').attrib
        self.assertEqual(plan['path'], smooth['unsmoothed_path'])
        self.assertEqual(smooth['smoothed_path'], follow['path'])
        self.assertNotEqual(plan['path'], follow['path'])

    def test_navigator_error_keys(self):
        navigator = parameters('bt_navigator')
        self.assertIn('navigate_to_pose', navigator['navigators'])
        for action in self.bt.iter():
            if 'error_code_id' in action.attrib:
                key = action.attrib['error_code_id'].strip('{}')
                self.assertIn(key, navigator['error_code_names'])

    def test_frames_and_footprint(self):
        local = parameters('local_costmap')
        global_map = parameters('global_costmap')
        nav = parameters('bt_navigator')
        recovery = parameters('recovery')
        monitor = parameters('collision_monitor')
        self.assertEqual(local['global_frame'], monitor['odom_frame_id'])
        self.assertEqual(local['global_frame'], recovery['local_frame'])
        self.assertEqual(global_map['global_frame'], nav['global_frame'])
        self.assertEqual(global_map['global_frame'], recovery['global_frame'])
        for config in [local, global_map, recovery, parameters('smoother_server'), nav]:
            self.assertEqual(config['robot_base_frame'], monitor['base_frame_id'])
        self.assertEqual(yaml.safe_load(local['footprint']), yaml.safe_load(global_map['footprint']))
        self.assertEqual(local['footprint_padding'], global_map['footprint_padding'])

    def test_scan_and_odometry_sources(self):
        monitor = parameters('collision_monitor')
        self.assertIn('scan', monitor['observation_sources'])
        self.assertTrue(monitor['scan']['enabled'])
        for filename, layer in [('global_costmap', 'obstacle_layer'), ('local_costmap', 'voxel_layer')]:
            config = parameters(filename)
            self.assertIn(layer, config['plugins'])
            self.assertTrue(config[layer]['enabled'])
            self.assertIn('scan', config[layer]['observation_sources'].split())
            self.assertEqual(config[layer]['scan']['topic'], monitor['scan']['topic'])
        for node in ['bt_navigator', 'velocity_smoother']:
            self.assertEqual(parameters(node)['odom_topic'], parameters('controller')['odom_topic'])

    def test_velocity_chain(self):
        monitor = parameters('collision_monitor')
        self.assertEqual(monitor['cmd_vel_in_topic'], 'cmd_vel_smoothed')
        self.assertEqual(monitor['cmd_vel_out_topic'], 'omnisteering/cmd_vel')
        for component in ['controller', 'recovery', 'velocity_smoother', 'collision_monitor']:
            self.assertIs(parameters(component)['enable_stamped_cmd_vel'], False)
        active = {monitor[key]['action_type'] for key in monitor['polygons'] if monitor[key]['enabled']}
        self.assertTrue({'stop', 'slowdown', 'approach'}.issubset(active))
