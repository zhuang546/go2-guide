"""Validate the real mat dimensions, generated maps and CLI without ROS."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import re
import unittest

import mat_navigate
from map_model import DestinationRegistry

ROOT = Path(__file__).resolve().parent


class MatLayoutTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = DestinationRegistry(mat_navigate.CONFIG)
        cls.layout = json.loads((ROOT / 'mat_map/layout.json').read_text(encoding='utf8'))

    def test_physical_extent_resolution_and_boundary(self):
        model = self.registry.map
        self.assertEqual((self.layout['columns'], self.layout['rows'], self.layout['mat_size_m']), (14,27,.5))
        self.assertEqual((model.width, model.height, model.resolution), (140,270,.05))
        self.assertAlmostEqual(model.width * model.resolution, 7.)
        self.assertAlmostEqual(model.height * model.resolution, 13.5)
        for y in range(model.height):
            for x in range(model.width):
                self.assertEqual(model.occupancy[y*model.width+x],
                    100 if x in (0,model.width-1) or y in (0,model.height-1) else 0)
        self.assertFalse(self.registry.config['map_coordinates_verified'])

    def test_every_destination_matches_fifty_cm_mat_center(self):
        self.assertEqual(len(self.registry.destinations), 300)
        self.assertEqual(len(self.registry.config['rejected_mats']), 78)
        for name in self.registry.destinations:
            point = self.registry.resolve(name)
            column, row = ord(name[0])-ord('A'), int(name[1:])-1
            self.assertEqual((point['x'],point['y']), ((column+.5)*.5,(row+.5)*.5))
        self.assertEqual(self.registry.resolve('G14')['x'], 3.25)
        self.assertEqual(self.registry.resolve('G14')['y'], 6.75)

    def test_csv_and_browser_coordinates_agree(self):
        with (ROOT/'mat_map/mat_coordinates.csv').open(encoding='utf-8-sig') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows),378)
        self.assertEqual((float(rows[0]['x_m']),float(rows[0]['y_m'])),(.25,.25))
        self.assertEqual((float(rows[-1]['x_m']),float(rows[-1]['y_m'])),(6.75,13.25))
        page = (ROOT/'mat_map/classroom_mat_map.html').read_text(encoding='utf8')
        data = json.loads(re.search(r'const mats=(.*?);function select',page).group(1))
        self.assertEqual(len(data),378)
        for row, entry in zip(rows,data):
            self.assertEqual(row['id'],entry['id'])
            self.assertEqual((float(row['x_m']),float(row['y_m'])),(entry['x_m'],entry['y_m']))
        self.assertIn('toFixed(2)',page)
        self.assertIn('1枚50 cm四方',page)

    def test_coordinate_cli_and_neighbor_path_use_new_dimensions(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(mat_navigate.main(['--goal','G14','--resolve-only']),0)
        data = json.loads(output.getvalue())
        self.assertEqual((data['destination']['x'],data['destination']['y']),(3.25,6.75))
        self.assertFalse(data['robot_commands_sent'])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(mat_navigate.main(['--goal','B03','--offline-start-mat','B02']),0)
        data = json.loads(output.getvalue())
        self.assertAlmostEqual(data['length_m'],.5)
        self.assertFalse(data['robot_commands_sent'])


if __name__ == '__main__':
    unittest.main()
