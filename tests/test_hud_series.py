import unittest
from starship_catch.hud_series import decode,observed_at

class HudSeriesTests(unittest.TestCase):
    def test_delta_decode_and_real_gaps(self):
        rows=decode({'t':[100,50,200],'d':[40,0,50],'v':[10,2,-3],'s':10,'n':3})
        self.assertEqual([(r.start_mission_s,r.end_mission_s,r.value) for r in rows],[(1.,1.4,1.),(1.5,1.5,1.2),(3.5,4.,.9)])
        self.assertIsNone(observed_at(rows,1.45));self.assertEqual(observed_at(rows,1.5),1.2)
    def test_negative_duration_excluded_but_deltas_preserved(self):
        rows=decode({'t':[100,50,200],'d':[40,-1,50],'v':[10,2,-3],'s':10})
        self.assertEqual(len(rows),2);self.assertEqual(rows[-1].value,.9);self.assertEqual(rows[-1].start_mission_s,3.5)
    def test_out_of_order_corrections_sorted(self):
        rows=decode({'t':[200,-100],'d':[10,10],'v':[10,2],'s':1})
        self.assertEqual([r.start_mission_s for r in rows],[1.,2.]);self.assertEqual(rows[0].value,12)
    def test_invalid_lengths_rejected(self):
        with self.assertRaises(ValueError):decode({'t':[0],'d':[],'v':[1],'s':1})
    def test_zero_scale_rejected(self):
        with self.assertRaises(ValueError):decode({'t':[],'d':[],'v':[],'s':0})

if __name__=='__main__':unittest.main()
