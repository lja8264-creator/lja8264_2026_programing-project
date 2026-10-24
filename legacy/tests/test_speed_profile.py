import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'mgeo_lanes'))
from speed_profile import SpeedProfile
class Tests(unittest.TestCase):
 def test_straight_and_end(self):
  s=SpeedProfile(np.column_stack([np.arange(201.),np.zeros(201)]))
  self.assertAlmostEqual(s.at(0),50);self.assertEqual(s.at(200),0);self.assertLess(s.at(190),50)
 def test_corner_and_approach(self):
  straight=np.column_stack([np.arange(0,81,.5),np.zeros(162)])
  t=np.linspace(0,np.pi/2,80);curve=np.column_stack([80.5+15*np.sin(t),15-15*np.cos(t)])
  xy=np.vstack([straight,curve[1:],np.column_stack([np.full(80,95.5),np.linspace(15.5,55,80)])])
  s=SpeedProfile(xy);self.assertAlmostEqual(s.at(0),50)
  self.assertLess(s.at(65),50);self.assertLessEqual(s.at(90),20.00001)
  ds=np.diff(s.arc);v=s.speed_kmh/3.6
  self.assertTrue(np.all(v[:-1]**2<=v[1:]**2+4*ds+1e-8))
