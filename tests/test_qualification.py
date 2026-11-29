import unittest
from dataclasses import replace
import numpy as np
from starship_catch.dynamics import Config,forces,initial_state
from starship_catch.actuated import Actuators,actuated_initial,derivative,simulate_actuated


class QualificationTests(unittest.TestCase):
    def test_default_engine_schedule_is_preserved(self):
        c=Config();s=initial_state(c)
        for t,n in [(8.9,0),(9.,3),(21.9,3),(22.,2),(26.9,2),(27.,1)]:
            self.assertEqual(forces(t,s,c)[-1]['engines'],n)

    def test_staged_engine_schedule(self):
        c=Config(ignition=8.7,ignition_offsets=(0.,.6,1.),three_engine_duration=10.9,two_engine_end_after_ignition=17.3)
        s=initial_state(c)
        for t,n in [(8.69,0),(8.71,1),(9.29,1),(9.31,2),(9.69,2),(9.71,3),(19.59,3),(19.61,2),(25.99,2),(26.01,1)]:
            self.assertEqual(forces(t,s,c)[-1]['engines'],n)

    def test_zero_active_engines_in_delayed_ignition_gap(self):
        c=Config(ignition_offsets=(.2,.4,.6));s=initial_state(c)
        answer=forces(9.1,s,c)
        self.assertEqual(answer[-1]['engines'],0)
        self.assertEqual(answer[-1]['thrust_n'],0.)
        self.assertTrue(np.isfinite(answer[-1]['throttle']))

    def test_force_mass_scaling_is_a_kinematic_ambiguity(self):
        # A structural mathematical ambiguity, NOT a set of real flight parameters.
        # Known absolute masses or calibrated thrust measurements would constrain it.
        c=Config();scale=1.2
        scaled=replace(c,dry_mass=c.dry_mass*scale,fuel_mass=c.fuel_mass*scale,thrust_per_engine=c.thrust_per_engine*scale,cd_axial=c.cd_axial*scale,cd_broadside=c.cd_broadside*scale,flap_moment_coefficient=c.flap_moment_coefficient*scale)
        s=actuated_initial(c,z=600,vz=-60,tilt=10.)
        s[10:13]=[.1,-.1,.02];s[14:17]=[1e6,1e6,1e6];s[17:19]=[.01,-.02];s[19:22]=[1e5,-1e5,1e4]
        ss=s.copy();ss[13:17]*=scale;ss[19:22]*=scale
        a=Actuators();d=derivative(15.,s,c,a);dd=derivative(15.,ss,scaled,a)
        np.testing.assert_allclose(dd[:13],d[:13],rtol=1e-10,atol=1e-10)
        np.testing.assert_allclose(dd[13:17],scale*d[13:17],rtol=1e-10,atol=1e-7)
        np.testing.assert_allclose(dd[17:19],d[17:19],atol=1e-12)
        np.testing.assert_allclose(dd[19:22],scale*d[19:22],rtol=1e-10,atol=1e-7)

if __name__=='__main__':unittest.main()
