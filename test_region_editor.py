"""Check that hand drawn boundaries preserve the intended area."""
import unittest

from region_editor import simplify_stroke, validate_polygon


class RegionEditorTest(unittest.TestCase):
    def test_freehand_outline_keeps_concave_notch(self):
        stroke = [(0, 0), (50, 0), (100, 0), (100, 40), (75, 40),
                  (75, 70), (100, 70), (100, 100), (0, 100), (0, 0)]
        simplified = simplify_stroke(stroke[:-1], tolerance=3)
        self.assertIn((75, 40), simplified)
        self.assertIn((75, 70), simplified)
        self.assertAlmostEqual(validate_polygon(simplified), 9250.0)

    def test_crossed_or_tiny_boundary_rejected(self):
        with self.assertRaisesRegex(ValueError, '交叉'):
            validate_polygon([[0, 0], [2, 2], [0, 2], [2, 0]])
        with self.assertRaisesRegex(ValueError, '太小'):
            validate_polygon([[0, 0], [.1, 0], [.1, .1], [0, .1]])

    def test_separate_collinear_edges_do_not_false_intersect(self):
        self.assertEqual(validate_polygon([[0, 0], [1, 0], [2, 0],
                                           [2, 1], [0, 1]]), 2.0)


if __name__ == '__main__':
    unittest.main()
