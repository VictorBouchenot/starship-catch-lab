import unittest
import numpy as np
from scipy.integrate import trapezoid
from starship_catch.trajectory_diagnostics import acceleration_vectors,gas_stagnation_rise,derive
from starship_catch.dynamics import Config,G0
from starship_catch.contact import simulate_contact


class TrajectoryDiagnosticsTests(unittest.TestCase):
    def test_free_fall_has_zero_proper_acceleration(self):
        zero=np.zeros(3);g=np.array([0.,0.,-G0]);net,proper=acceleration_vectors(zero,zero,zero,1000.,g)
        np.testing.assert_array_equal(proper,zero);np.testing.assert_array_equal(net,g)

    def test_hover_has_one_g_proper_acceleration(self):
        zero=np.zeros(3);g=np.array([0.,0.,-G0]);net,proper=acceleration_vectors(-1000*g,zero,zero,1000,g)
        np.testing.assert_allclose(net,zero,atol=1e-12);self.assertAlmostEqual(np.linalg.norm(proper)/G0,1.)

    def test_stagnation_rise_is_gas_kinetic_energy_relation(self):
        self.assertEqual(gas_stagnation_rise(0),0)
        self.assertAlmostEqual(gas_stagnation_rise(200),4*gas_stagnation_rise(100))

    def test_integrated_flow_matches_mass_loss(self):
        c=Config(attitude_kd=6.);h,_=simulate_contact(c,dt=.02,end=12.)
        rows=derive(h,c);flow=np.array([r['propellant_flow_kg_s'] for r in rows]);times=np.array([r['time_s'] for r in rows])
        integrated=trapezoid(flow,times)
        self.assertLess(abs(integrated-rows[-1]['propellant_used_kg']),.1)
        self.assertTrue(all(r['drag_dissipation_power_w']>=0 for r in rows))

if __name__=='__main__':unittest.main()
