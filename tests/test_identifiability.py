import unittest
from dataclasses import replace
import numpy as np
from starship_catch.dynamics import Config
from starship_catch.actuated import Actuators,actuated_initial,derivative

class ModelScaleTests(unittest.TestCase):
 def test_free_force_mass_scale_symmetry_before_contact(self):
  c=Config(attitude_kd=6.);a=Actuators();s=actuated_initial(c)
  s[14:17]=[1.1e6,1.3e6,.9e6];s[17:19]=[.05,-.03];s[19:22]=[1.2e5,-1.1e5,2e4]
  scale_indices=[13,14,15,16,19,20,21]
  for t in [3.,10.,22.5,28.]:
   d=derivative(t,s,c,a)
   for k in [.8,1.2]:
    cc=replace(c,dry_mass=c.dry_mass*k,fuel_mass=c.fuel_mass*k,thrust_per_engine=c.thrust_per_engine*k,cd_axial=c.cd_axial*k,cd_broadside=c.cd_broadside*k,flap_moment_coefficient=c.flap_moment_coefficient*k)
    ss=s.copy();ss[scale_indices]*=k;expected=d.copy();expected[scale_indices]*=k
    np.testing.assert_allclose(derivative(t,ss,cc,a),expected,rtol=1e-12,atol=1e-8)
