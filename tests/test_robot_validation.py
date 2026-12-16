"""Exercise the export checks in a FreeCAD Python environment."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree as ET

import FreeCAD as fc

from freecad.cross.joint_proxy import make_joint
from freecad.cross.link_proxy import make_link
from freecad.cross.robot_proxy import make_robot
from freecad.cross.robot_starter import differential_drive_description
from freecad.cross.robot_validation import check_robot, tree_problems
from freecad.cross.wb_utils import ros_name


class RobotValidationTest(unittest.TestCase):
    def setUp(self):
        self.doc = fc.newDocument('RobotValidationTest')
        self.robot = make_robot('Robot', self.doc)
        self.base = make_link('base', self.doc)
        self.wheel = make_link('wheel', self.doc)
        for link in (self.base, self.wheel):
            self.robot.addObject(link)
        self.joint = make_joint('wheel_joint', self.doc, self.robot)
        self.doc.recompute()

    def tearDown(self):
        fc.closeDocument(self.doc.Name)

    def test_export_stops_before_creating_output_for_incomplete_joint(self):
        self.joint.Parent = ros_name(self.base)
        self.assertTrue(any(issue.obj == self.joint for issue in check_robot(self.robot)))
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'output'
            self.robot.ExportTo = 'Custom Folder'
            self.robot.CustomFolder = str(path)
            self.assertIsNone(self.robot.Proxy.export_urdf())
            self.assertFalse(path.exists())

        self.joint.Child = ros_name(self.wheel)
        self.assertEqual([], check_robot(self.robot))

    def test_cycle_with_a_separate_root(self):
        roots, multiple_parents, cycle = tree_problems(
            ['base', 'a', 'b'], [('a', 'b'), ('b', 'a')],
        )
        self.assertEqual(['base'], roots)
        self.assertEqual([], multiple_parents)
        self.assertEqual({'a', 'b'}, cycle)

    def test_starter_drive_wheels_have_nonzero_limits(self):
        robot = ET.fromstring(differential_drive_description(240, 160, 50, 210))
        for name in ('left_wheel_joint', 'right_wheel_joint'):
            joint = robot.find(f"./joint[@name='{name}']")
            self.assertEqual('continuous', joint.get('type'))
            self.assertGreater(float(joint.find('limit').get('effort')), 0)
            self.assertGreater(float(joint.find('limit').get('velocity')), 0)
