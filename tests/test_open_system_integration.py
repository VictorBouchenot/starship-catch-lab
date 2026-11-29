import unittest
import numpy as np
from starship_catch.open_system import angular_acceleration,exit_specific_inertia
from starship_catch.actuated import Config,Actuators,actuated_initial,actual,derivative

class OpenSystemIntegrationTests(unittest.TestCase):
 def test_zero_flow_reduces_to_rigid_euler(self):
  w=np.array([.1,.2,.3]);I=np.array([2.,3.,4.]);tau=np.array([1.,2.,3.])
  np.testing.assert_allclose(angular_acceleration(w,tau,I,5,0,[6,6,0]),(tau-np.cross(w,I*w))/I)
 def test_matched_flux_cancels_inertia_change(self):
  np.testing.assert_allclose(angular_acceleration([0,.2,0],[0,0,0],[2,2,1],5,1,[.4,.4,.2]),0,atol=1e-15)
 def test_full_derivative_transport_matches_formula(self):
  c=Config();s=actuated_initial(c);s[10:13]=[.1,.2,.03];s[14:17]=100000
  a=Actuators(open_system_rotation=True,exit_radius_m=1.5);F,D,g,tau,I,_,meta=actual(10,s,c,a)
  np.testing.assert_allclose(derivative(10,s,c,a)[10:13],angular_acceleration(s[10:13],tau,I,s[13],meta['thrust_n']/(c.isp*9.80665),exit_specific_inertia(c.length*.4,1.5)))
 def test_actual_flap_authority_vanishes_at_zero_translation(self):
  c=Config();s=actuated_initial(c,vx=0,vy=0,vz=0);s[19:22]=[1000,-2000,3000]
  tau=actual(0,s,c,Actuators(bound_actual_flap=True))[3]
  np.testing.assert_allclose(tau,0)
 def test_default_retains_legacy_flap_state(self):
  c=Config();s=actuated_initial(c,vx=0,vy=0,vz=0);s[19:22]=[1000,-2000,3000]
  np.testing.assert_allclose(actual(0,s,c,Actuators())[3],s[19:22])
 def test_bad_scales_rejected(self):
  c=Config();s=actuated_initial(c)
  with self.assertRaises(ValueError):actual(0,s,c,Actuators(transverse_inertia_scale=0))
if __name__=='__main__':unittest.main()
