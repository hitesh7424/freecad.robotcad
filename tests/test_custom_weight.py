"""Run in a FreeCAD Python environment with the RobotCAD workbench loaded."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import FreeCAD as fc
import Part

from freecad.cross.link_proxy import make_link
from freecad.cross.mass_properties import apply_custom_weight
from freecad.cross.robot_proxy import make_robot


class CustomWeightTest(unittest.TestCase):
    def setUp(self):
        self.doc = fc.newDocument('CustomWeightTest')
        self.robot = make_robot('Robot', self.doc)
        self.links = []
        for length in (10, 20):
            solid = self.doc.addObject('Part::Feature', 'Box')
            solid.Shape = Part.makeBox(length, 10, 10)
            link = make_link(f'Box{length}', self.doc)
            link.Real = [solid]
            self.robot.addObject(link)
            self.links.append(link)
        self.doc.recompute()

    def tearDown(self):
        fc.closeDocument(self.doc.Name)

    def test_volume_distribution_and_manual_mass(self):
        self.robot.CustomWeight = '3000 g'
        small, large = self.links
        self.assertAlmostEqual(small.Mass.Value, 1)
        self.assertAlmostEqual(large.Mass.Value, 2)
        self.assertAlmostEqual(large.Iyy, 2 * (0.02**2 + 0.01**2) / 12)
        self.assertAlmostEqual(self.robot.CalculatedDensity.getValueAs('kg/m^3').Value, 1e6)

        small.CalculateInertiaBasedOnMass = True
        small.Mass = '0.5 kg'
        apply_custom_weight(self.robot)
        self.assertAlmostEqual(small.Mass.Value, 0.5)
        self.assertAlmostEqual(large.Mass.Value, 2.5)
        self.robot.CustomWeight = '0.4 kg'
        with self.assertRaises(ValueError):
            apply_custom_weight(self.robot)
        self.assertAlmostEqual(large.Mass.Value, 2.5)

    def test_weight_units_survive_restore(self):
        self.robot.CustomWeight = '3 kg'
        with TemporaryDirectory() as folder:
            filename = str(Path(folder) / 'weight.FCStd')
            self.doc.saveAs(filename)
            fc.closeDocument(self.doc.Name)
            self.doc = fc.openDocument(filename)
            robot = self.doc.getObject('Robot')
            self.assertAlmostEqual(robot.CustomWeight.getValueAs('g').Value, 3000)
            robot.CustomWeight = '0 kg'
            self.assertEqual(robot.CalculatedDensity.Value, 0)
