"""Test the offline parts of the workspace checker."""

from pathlib import Path
import tempfile
import unittest

from tools.check_workspace import check_map, requirements


class WorkspaceChecks(unittest.TestCase):
    def test_map_image_relative_to_yaml(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'map.yaml'
            path.write_text('image: floor.pgm')
            with self.assertRaisesRegex(ValueError, 'Missing map image'):
                check_map(path)
            path.with_name('floor.pgm').touch()
            check_map(path)

    def test_missing_image_key_and_relative_map(self):
        with self.assertRaisesRegex(ValueError, 'absolute'):
            check_map(Path('map.yaml'))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'map.yaml'
            path.write_text('resolution: 0.05')
            with self.assertRaisesRegex(ValueError, 'Missing image path'):
                check_map(path)

    def test_workflows_are_independent(self):
        rtab = requirements('rtab_map', False)
        slam = requirements('map_nav', True)
        amcl = requirements('amcl_nav', False)
        self.assertIn('rtabmap_slam', rtab)
        self.assertNotIn('nav2_amcl', rtab)
        self.assertIn('concert_gazebo', slam)
        self.assertNotIn('concert_gazebo', amcl)
        self.assertIn('nav2_amcl', amcl)
        self.assertNotIn('slam_toolbox', amcl)
        self.assertNotIn('launch/cloud_multi_merger.launch.py', slam['perception_utils_ros2'])
