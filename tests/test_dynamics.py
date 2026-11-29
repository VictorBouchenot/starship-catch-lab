import unittest
import numpy as np
from starship_catch.dynamics import *

class DynamicsTests(unittest.TestCase):
    def test_q_rotation(self):
        q=np.array([1.,0.,0.,0.]);np.testing.assert_allclose(matrix(q),np.eye(3))
        np.testing.assert_allclose(matrix(q),matrix(-q))
    def test_drag_dissipates_relative_motion(self):
        c=Config(wind_x=7.,wind_y=-2.);s=initial_state(c)
        F,D,g,tau,I,meta=forces(0,s,c)
        self.assertLess(D@(s[3:6]-np.array([7.,-2.,0.])),0.)
    def test_mass_flow(self):
        c=Config();s=initial_state(c,tilt=0.)
        deriv=rhs(15,s,c);meta=forces(15,s,c)[-1]
        self.assertAlmostEqual(deriv[13],-meta['thrust_n']/(c.isp*G0))
    def test_no_fuel_no_thrust(self):
        c=Config();s=initial_state(c,tilt=0.);s[13]=c.dry_mass
        self.assertEqual(forces(15,s,c)[-1]['thrust_n'],0.)
    def test_quaternion_norm(self):
        h,r=simulate(Config(target_time=30),dt=.04,end=35.)
        np.testing.assert_allclose(np.linalg.norm(h[:,7:11],axis=1),1.,atol=1e-12)
    def test_vacuum_energy(self):
        c=Config(cd_axial=0,cd_broadside=0,flap_moment_coefficient=0,ignition=1000,catch_height=-1e6)
        h,r=simulate(c,end=2.,dt=.04,powered=False)
        R=6_371_000.;mu=G0*R*R
        energy=np.sum(h[:,4:7]**2,axis=1)/2-mu/(R+h[:,3])
        self.assertLess(np.ptp(energy),1e-5)
    def test_step_convergence(self):
        # Refinement must preserve the endpoint inside the intentionally coarse model envelope.
        c=Config(target_time=30)
        a,ra=simulate(c,dt=.04,end=35.);b,rb=simulate(c,dt=.02,end=35.)
        self.assertLess(abs(ra['time_s']-rb['time_s']),.2)
        self.assertLess(np.linalg.norm(np.array(ra['pos_m'])-rb['pos_m']),.5)
    def test_propulsion_disabled_misses(self):
        _,r=simulate(Config(target_time=30),dt=.04,end=40.,powered=False)
        self.assertFalse(r['caught'])

if __name__=='__main__':unittest.main()
