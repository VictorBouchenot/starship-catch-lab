import math
import unittest
from starship_catch.entry_reference import (EARTH_GEOPOTENTIAL_RADIUS_M as RE,
    standard_atmosphere, cold_wall_stagnation_reference as flux)


class EntryReferenceTests(unittest.TestCase):
    def test_standard_sea_level(self):
        a = standard_atmosphere(0)
        self.assertEqual(a['temperature_k'], 288.15)
        self.assertEqual(a['pressure_pa'], 101325.)
        self.assertAlmostEqual(a['density_kg_m3'], 1.225, places=5)

    def test_geopotential_layer_base(self):
        z = RE * 11000 / (RE - 11000)
        a = standard_atmosphere(z)
        self.assertAlmostEqual(a['temperature_k'], 216.65, places=6)
        self.assertAlmostEqual(a['pressure_pa'], 22632., delta=.1)

    def test_layer_continuity(self):
        for h in [11000., 20000., 32000., 47000., 51000., 71000.]:
            z = RE * h / (RE - h)
            a, b = (standard_atmosphere(z + d) for d in [-.001, .001])
            self.assertLess(abs(a['density_kg_m3'] / b['density_kg_m3'] - 1), 1e-5)

    def test_domain_guards(self):
        for z in [-1, 80001, math.nan]:
            with self.assertRaises(ValueError): standard_atmosphere(z)
        for rho, v, r in [(1, 120, 1), (0, 7000, 1), (1, 7000, 0), (1, math.nan, 1)]:
            with self.assertRaises(ValueError): flux(rho, v, r)

    def test_scaling_and_units(self):
        q = flux(.0001, 7000, 1)
        self.assertAlmostEqual(q, 597344.79, places=2)
        self.assertAlmostEqual(flux(.0001, 14000, 1) / q, 8.)
        self.assertAlmostEqual(flux(.0004, 7000, 1) / q, 2.)
        self.assertAlmostEqual(flux(.0001, 7000, 4) / q, .5)
