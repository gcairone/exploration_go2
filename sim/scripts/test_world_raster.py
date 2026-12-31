"""Offline tests for the exploration coverage metric."""
import unittest

import numpy as np

from world_raster import coverage


class CoverageTest(unittest.TestCase):
    def test_points_just_outside_the_map(self):
        grid = np.array([[0]], dtype=np.int8)
        # Only the origin is inside. The other points lie just left of,
        # below, or on the exclusive upper edges of this half-metre cell.
        px = np.array([-2., -2.25, -1.75, -1.5, -1.75])
        py = np.array([1., 1.25, 0.75, 1.25, 1.5])
        self.assertEqual(coverage(grid, 0.5, -2., 1., px, py), 1 / 5)

    def test_free_and_occupied_cells_are_known(self):
        grid = np.array([[0, -1, 100]], dtype=np.int8)
        px = np.array([0.5, 1.5, 2.5])
        py = np.full(3, 0.5)
        self.assertEqual(coverage(grid, 1., 0., 0., px, py), 2 / 3)
