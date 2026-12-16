"""Check lidar selection and reserved topic routing in generated packages."""

from pathlib import Path
import runpy
import unittest


export_options = runpy.run_path(str(
    Path(__file__).resolve().parents[1] / 'freecad/cross/gazebo_extras.py'
))['scan_merge_export_options']


def sensor(sensor_type, topic, rows=3):
    return {'gazebo': {'sensor': {
        '@type': sensor_type,
        'topic': topic,
        'lidar': {'scan': {'vertical': {'samples': rows}}},
    }}}


class ScanMergeExportTest(unittest.TestCase):
    def test_selection_and_raw_topic_collision(self):
        sensors = {
            'front': sensor('gpu_lidar', 'scan'),
            'rear': sensor('lidar', '/rear/scan'),
            'lift': sensor('gpu_lidar', '/lift/scan'),
            'camera': sensor('camera', '/scan/raw'),
        }
        self.assertEqual(
            export_options(sensors, ['front', '/rear/scan']),
            ('/scan/raw_raw,/rear/scan,/lift/scan', '/scan/raw_raw,/rear/scan', '/scan/raw_raw,/lift/scan',
             {'/scan': '/scan/raw_raw'}),
        )

    def test_single_vertical_row_uses_laser_scan(self):
        sensors = {'front': sensor('gpu_lidar', '/front', rows=1)}
        self.assertEqual(export_options(sensors, ['*']), ('/front', '/front', '', {}))

    def test_all_and_disabled_defaults(self):
        sensors = {
            'left': sensor('gpu_lidar', '/left'),
            'right': sensor('gpu_lidar', '/right'),
        }
        self.assertEqual(export_options(sensors, ['*']), ('/left,/right', '/left,/right', '/left,/right', {}))
        self.assertEqual(export_options(sensors, []), ('/left,/right', '', '/left,/right', {}))
        self.assertEqual(export_options({}, ['*']), ('', '', '', {}))
