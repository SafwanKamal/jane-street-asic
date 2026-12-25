"""Run with the IHP checks venv: unittest discover -s test -p test_agg_contacts.py."""
from collections import Counter
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
try:
    from agg_contacts import verify_splits
except ModuleNotFoundError as exc:
    if exc.name != 'klayout':
        raise
    raise unittest.SkipTest('requires the IHP checks venv with klayout.db') from exc


def boxes(*rectangles, rule='Cnt.c'):
    return Counter((rule, f'({x},{y};{u},{v})') for x, y, u, v in rectangles)


class ContactPartition(unittest.TestCase):
    parent = boxes((0, 0, 10, 10))
    left = boxes((0, 0, 5, 10))
    right = boxes((5, 0, 10, 10))

    def test_exact_and_tiled(self):
        exact = boxes((30, 40, 60, 70))
        pieces = self.left + boxes((5, 0, 10, 3), (5, 3, 10, 10))
        result = verify_splits(self.parent + exact, pieces + exact)
        self.assertEqual(result, dict(exact=1, split_parents=1, pieces=3, parents_by_piece_count={3: 1}))

    def test_wrong_rule_or_location(self):
        for piece in (boxes((5, 0, 10, 10), rule='Cnt.c SRAM exception'), boxes((6, 0, 11, 10))):
            with self.assertRaises(ValueError):
                verify_splits(self.parent, self.left + piece)

    def test_same_area_with_gap_and_overlap(self):
        with self.assertRaises(ValueError):
            verify_splits(self.parent, self.left + boxes((4, 0, 9, 10)))

    def test_same_union_with_duplicate_or_overlap(self):
        for extra in (self.left, boxes((2, 0, 6, 10))):
            with self.assertRaises(ValueError):
                verify_splits(self.parent, self.left + self.right + extra)

    def test_disallow_merge_and_missing(self):
        for expected, observed in ((self.left + self.right, self.parent), (self.parent, self.left),
                                   (self.parent + self.parent, self.parent), (self.parent, Counter())):
            with self.assertRaises(ValueError):
                verify_splits(expected, observed)
