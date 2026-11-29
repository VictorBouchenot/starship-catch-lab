import unittest
import numpy as np
from starship_catch.dynamics import Config
from starship_catch.actuated import Actuators,actuated_initial,actual
from starship_catch.contact import CatchRig,contact_forces,simulate_contact

class ContactTests(unittest.TestCase):
    def test_unilateral_no_tension(self):
        c=Config();s=actuated_initial(c,tilt=0,x=0.,z=110,vz=1.)
        F,tau,loads,gaps,closed=contact_forces(30,s,CatchRig())
        np.testing.assert_allclose(F,0)
        s[2]=100.6
        self.assertTrue(all(x==0 for x in contact_forces(30,s,CatchRig())[2]))
    def test_no_catch_from_below(self):
        s=actuated_initial(Config(),tilt=0,x=0.,z=80.)
        self.assertEqual(sum(contact_forces(30,s,CatchRig())[2]),0.)
    def test_friction_dissipates(self):
        c=Config();s=actuated_initial(c,tilt=0,x=0.,z=100.3,vx=2.,vz=-1.)
        F,tau,loads,gaps,closed=contact_forces(30,s,CatchRig())
        self.assertTrue(min(loads)>0)
        self.assertLess(F[:2]@s[3:5],0.)
    def test_open_arms_do_not_support(self):
        s=actuated_initial(Config(),tilt=0,x=0.,z=100.3)
        self.assertEqual(sum(contact_forces(20,s,CatchRig())[2]),0)
    def test_thrust_rate_is_bounded(self):
        c=Config();a=Actuators();s=actuated_initial(c,tilt=0)
        out=actual(15,s,c,a)
        self.assertLessEqual(np.max(abs(out[5][:3])),c.thrust_per_engine*a.thrust_slew_fraction_per_s)
        self.assertEqual(out[-1]['thrust_n'],0.)
    def test_empty_vehicle_has_no_thrust(self):
        c=Config();s=actuated_initial(c);s[13]=c.dry_mass;s[14:17]=1e6
        self.assertEqual(actual(15,s,c,Actuators())[-1]['thrust_n'],0.)
    def test_contact_refinement(self):
        a,ra=simulate_contact(dt=.02,end=35.)
        b,rb=simulate_contact(dt=.01,end=35.)
        self.assertTrue(ra['supported'] and rb['supported'])
        self.assertLess(abs(ra['contact_time_s']-rb['contact_time_s']),.1)
        self.assertLess(np.linalg.norm(a[-1,1:4]-b[-1,1:4]),.05)
        np.testing.assert_allclose(ra['peak_each_support_n'],rb['peak_each_support_n'],rtol=.12)
        self.assertLess(b[-1,19],100.)

if __name__=='__main__':unittest.main()
