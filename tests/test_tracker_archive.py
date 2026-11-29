import unittest
from types import SimpleNamespace
import numpy as np
from starship_catch.tracker_archive import (geodetic_ecef, enu_rotation,
    finite_stencil_velocity, intersect_interval_unions, admissible_hud_clock_shifts)


class TrackerGeometryTests(unittest.TestCase):
    def test_wgs84_equator(self):
        np.testing.assert_allclose(geodetic_ecef(0,0,10), [6378147,0,0], atol=1e-7)

    def test_enu_is_right_handed_orthonormal(self):
        r=enu_rotation(25.996882,-97.158027)
        np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-14)
        self.assertAlmostEqual(np.linalg.det(r),1)

    def test_unequal_quadratic_derivative(self):
        t=np.array([0.,2.,5.]);p=np.c_[t*t,3*t*t+2*t, -t*t]
        v=finite_stencil_velocity(t,p,1)
        np.testing.assert_allclose(v['velocity_ecef_m_s'],[4,14,-4],atol=1e-12)
        self.assertEqual((v['support_start_s'],v['support_end_s']),(0.,5.))

    def test_missing_position_is_not_reconstructed(self):
        p=np.zeros((3,3));p[0,0]=np.nan
        self.assertIsNone(finite_stencil_velocity([0,30,60],p,1))

    def test_gap_and_endpoints_rejected(self):
        p=np.zeros((3,3))
        for t,i in [([0,46,76],1),([0,0,30],1),([0,30,60],0),([0,30,60],2)]:
            self.assertIsNone(finite_stencil_velocity(t,p,i))

    def test_clock_interval_holes_preserved(self):
        self.assertEqual(intersect_interval_unions([[0,1],[2,3]],[[.5,2.5]]), [[.5,1.],[2.,2.5]])

    def test_clock_calibration_not_gap_fill(self):
        alt=[SimpleNamespace(start_mission_s=103.,end_mission_s=103.5,value=1.)]
        r=admissible_hud_clock_shifts([{'met_sched':100.,'alt':1000.}],alt,search=(0,6))
        self.assertEqual(r['common_shift_intervals_s'], [[3.,3.5]])
        self.assertFalse(admissible_hud_clock_shifts([{'met_sched':100.,'alt':1300.}],alt)['common_shift_intervals_s'])


if __name__=='__main__':unittest.main()
