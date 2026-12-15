"""Check Gazebo systems generated from exported controller parameters."""

from pathlib import Path
import runpy
import unittest
from xml.etree import ElementTree as ET


motion_systems = runpy.run_path(str(
    Path(__file__).resolve().parents[1] / 'freecad/cross/gazebo_motion.py'
))['motion_systems']


class GazeboMotionTest(unittest.TestCase):
    def test_controller_names_and_geometry(self):
        config = {
            'controller_manager': {'ros__parameters': {
                'drive': {'type': 'diff_drive_controller/DiffDriveController'},
                'slide': {'type': 'forward_command_controller/ForwardCommandController'},
            }},
            'drive': {'ros__parameters': {'left_wheel_names': ['a'], 'right_wheel_names': ['b'],
                                         'wheel_radius': 0.1, 'wheel_separation': 0.7}},
            'slide': {'ros__parameters': {'joints': ['c'], 'interface_name': 'position'}},
        }
        xml, bridges = motion_systems(config, {'a': {}, 'b': {}, 'c': {'effort': 5000, 'stiffness': 240000}}, 'body')
        gazebo = ET.fromstring(xml)
        self.assertEqual(gazebo.findtext('plugin/left_joint'), 'a')
        self.assertEqual(gazebo.findtext('plugin/child_frame_id'), 'body')
        self.assertIn('/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist', bridges)
        self.assertIn('/slide/c/position@std_msgs/msg/Float64]gz.msgs.Double', bridges)
        self.assertEqual(gazebo.findtext('plugin/cmd_max'), '5000')
        self.assertEqual(motion_systems(config, {}, 'body'), ('', []))
