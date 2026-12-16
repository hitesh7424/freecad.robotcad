"""Check the automatic ground frame using a FreeCAD robot model."""

import unittest
from xml.etree import ElementTree as ET

import FreeCAD as fc

from freecad.cross.gazebo_extras import inject_base_footprint
from freecad.cross.joint_proxy import make_joint
from freecad.cross.link_proxy import make_link
from freecad.cross.robot_proxy import make_robot


class BaseFootprintTest(unittest.TestCase):
    def test_wheel_collision_defines_ground_in_root_frame(self):
        doc = fc.newDocument('FootprintTest')
        try:
            robot = make_robot('Robot', doc)
            chassis = make_link('base_link', doc)
            wheel = make_link('wheel', doc)
            robot.addObject(chassis)
            robot.addObject(wheel)
            box = doc.addObject('Part::Box', 'Chassis')
            chassis.Collision = [box]
            cylinder = doc.addObject('Part::Cylinder', 'WheelCollision')
            cylinder.Radius = 120
            cylinder.Height = 75
            wheel.Collision = [cylinder]
            joint = make_joint('wheel_joint', doc, robot)
            joint.Parent = chassis.Label
            joint.Child = wheel.Label
            joint.Origin = fc.Placement(fc.Vector(100, 0, 24),
                                        fc.Rotation(fc.Vector(1, 0, 0), 90))
            robot.Placement = fc.Placement(fc.Vector(0, 0, 300), fc.Rotation())
            doc.recompute()

            self.assertAlmostEqual(robot.Proxy.get_base_footprint_offset(), 0.096)
        finally:
            fc.closeDocument(doc.Name)

    def test_existing_footprint_survives_export(self):
        urdf = ET.fromstring('<robot><link name="base_footprint"/></robot>')
        inject_base_footprint(urdf, 'base_link', 0.096)
        self.assertEqual(len(urdf.findall('link')), 1)
        self.assertIsNone(urdf.find('joint'))
