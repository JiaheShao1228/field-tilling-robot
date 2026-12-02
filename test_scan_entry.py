"""Ingress must use mapped free space; the painted region still limits scanning."""
import json
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from coverage_core import inside_polygon
from scan_entry import choose_scan_entry
from scan_region import load_region, region_for_map, save_region


class ScanEntryTest(unittest.TestCase):
    def setUp(self):
        self.map = np.zeros((100, 100), dtype=np.int8)
        self.region = [(2.2, .5), (4.5, .5), (4.5, 4.5), (2.2, 4.5)]

    def test_outside_robot_gets_mapped_entry_and_can_finish_there(self):
        home = (.8, 2.5, 0.0)
        entry, path = choose_scan_entry(self.map, .05, (0, 0, 0),
                                        home, self.region)
        self.assertTrue(bool(inside_polygon(np.asarray(entry[0]),
                                            np.asarray(entry[1]), self.region)))
        self.assertGreater(entry[0], 2.2)
        self.assertAlmostEqual(path[0][0], home[0], delta=.05)
        self.assertAlmostEqual(path[-1][0], entry[0], places=4)

    def test_inside_robot_keeps_its_original_pose(self):
        home = (3.0, 2.5, .7)
        entry, _ = choose_scan_entry(self.map, .05, (0, 0, 0),
                                     home, self.region)
        self.assertEqual(entry, home)

    def test_wall_blocks_false_entry(self):
        self.map[:, 30:34] = 100
        with self.assertRaisesRegex(ValueError, '可到达'):
            choose_scan_entry(self.map, .05, (0, 0, 0),
                              (.8, 2.5, 0), self.region)


class ScanRegionTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.maps = os.path.join(self.root, 'maps')
        self.regions = os.path.join(self.root, 'config')
        os.makedirs(self.maps)
        os.makedirs(self.regions)
        self.polygon = [(0.5, 0.5), (1.5, 0.5), (1.5, 1.5)]

    def tearDown(self):
        shutil.rmtree(self.root)

    def write_map(self, name, image):
        with open(os.path.join(self.maps, name + '.pgm'), 'wb') as target:
            target.write(image)
        with open(os.path.join(self.maps, name + '.yaml'), 'w') as target:
            target.write('image: %s.pgm\nresolution: 0.05\n' % name)

    def test_saved_region_is_reusable(self):
        path = os.path.join(self.regions, 'room_1_scan_region.json')
        save_region(path, 'room_1', self.polygon)
        self.assertEqual(load_region(path, 'room_1'),
                         [(0.5, 0.5), (1.5, 0.5), (1.5, 1.5)])

    def test_autosave_inherits_region_from_identical_map(self):
        self.write_map('room_1', b'P5 2 2 255\x00\x01\x02\x03')
        self.write_map('room_autosave_A', b'P5 2 2 255\x00\x01\x02\x03')
        save_region(os.path.join(self.regions, 'room_1_scan_region.json'),
                    'room_1', self.polygon)
        path = region_for_map('room_autosave_A', self.maps, self.regions)
        self.assertTrue(path.endswith('room_autosave_A_scan_region.json'))
        self.assertEqual(load_region(path, 'room_autosave_A'),
                         [(0.5, 0.5), (1.5, 0.5), (1.5, 1.5)])

    def test_autosave_with_different_map_keeps_no_region(self):
        self.write_map('room_1', b'P5 2 2 255\x00\x01\x02\x03')
        self.write_map('room_autosave_A', b'P5 2 2 255\x09\x08\x07\x06')
        save_region(os.path.join(self.regions, 'room_1_scan_region.json'),
                    'room_1', self.polygon)
        self.assertEqual(region_for_map('room_autosave_A', self.maps,
                                        self.regions), '')

    def test_stale_autosave_region_is_not_reused(self):
        self.write_map('room_1', b'P5 2 2 255\x00\x01\x02\x03')
        self.write_map('room_autosave_A', b'P5 2 2 255\x00\x01\x02\x03')
        save_region(os.path.join(self.regions, 'room_1_scan_region.json'),
                    'room_1', self.polygon)
        self.assertTrue(region_for_map('room_autosave_A', self.maps,
                                       self.regions))
        self.write_map('room_autosave_A', b'P5 2 2 255\x09\x08\x07\x06')
        self.assertEqual(region_for_map('room_autosave_A', self.maps,
                                        self.regions), '')

    def test_non_autosave_without_file_keeps_no_region(self):
        self.write_map('room_2', b'P5 2 2 255\x00\x01\x02\x03')
        self.assertEqual(region_for_map('room_2', self.maps, self.regions), '')

    def test_save_region_rejects_bad_polygon(self):
        with self.assertRaises(ValueError):
            save_region(os.path.join(self.regions, 'x.json'), 'x',
                        [(0., 0.), (1., 1.)])


if __name__ == '__main__':
    unittest.main()
