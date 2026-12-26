import unittest

from sitl_bridge import Link


class Transport(unittest.TestCase):
    def test_transfer(self):
        for down in (False, True):
            link = Link("2440-50", down)
            source = bytes(range(250)) * 16
            self.assertEqual(link.transfer(source), source)
            self.assertGreater(link.count, 0)
            self.assertEqual(link.errors, 0)
