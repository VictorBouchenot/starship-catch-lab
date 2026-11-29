import unittest
import numpy as np
from starship_catch.flow_display import cylinder_velocity,RADIUS,red_intensity,advect_display
class FlowDisplayTests(unittest.TestCase):
 def test_cylinder_has_zero_normal_velocity(self):
  a=np.linspace(0,2*np.pi,200);p=np.c_[RADIUS*np.cos(a),RADIUS*np.sin(a),np.zeros_like(a)];v=cylinder_velocity(p,np.array([80.,19.,5.]))
  self.assertLess(np.max(abs(np.sum(v[:,:2]*p[:,:2]/RADIUS,axis=1))),1e-10)
 def test_far_field_is_relative_freestream(self):
  U=np.array([10.,22.,3.]);np.testing.assert_allclose(cylinder_velocity([[1e8,0,0]],U)[0],U,atol=1e-8)
 def test_red_vanishes_with_attitude(self):
  self.assertEqual(red_intensity(0),0);self.assertEqual(red_intensity(10),0);self.assertGreater(red_intensity(88),.7)
  v=[red_intensity(x)for x in range(91)];self.assertTrue(all(a<=b for a,b in zip(v,v[1:])))
 def test_world_tracers_deterministic_and_finite(self):
  h=np.array([[0,0,0,1000,0,0,-100,.707106781,0,.707106781,0,90],[1,0,0,900,0,0,-100,.707106781,0,.707106781,0,90]])
  a,q=advect_display(h);b,_=advect_display(h);self.assertEqual(a,b);self.assertEqual(len(a),21);self.assertTrue(np.isfinite(np.array([x[2]for x in a])).all())
