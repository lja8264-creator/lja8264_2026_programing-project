import json,math,struct,unittest
from pathlib import Path
import numpy as np
from control_bridge import packet,RouteWindow

class AdapterTests(unittest.TestCase):
 def test_morai_units_steer_sign_and_layout(self):
  for version,length in [(181,23),(245,27)]:
   p=packet(.5,math.radians(18.125),status_length=version)
   self.assertEqual(p[:14],b'#MoraiCtrlCmd$');self.assertEqual(struct.unpack_from('<I',p,14)[0],length)
   mode,gear,kind,velocity,acceleration,accel,brake,steer=struct.unpack_from('<BBBfffff',p,30)
   self.assertEqual((mode,gear,kind),(2,4,2));self.assertAlmostEqual(velocity,1.8,places=5);self.assertAlmostEqual(steer,-.5);self.assertEqual(brake,0.)
 def test_terminal_brake_and_speed_limit(self):
  p=packet(20.,2.,stop=True);v=struct.unpack_from('<BBBfffff',p,30)
  self.assertEqual(v[2],1);self.assertEqual(v[6],1.);self.assertEqual(v[7],0.)
  p=packet(20.,2.);self.assertAlmostEqual(struct.unpack_from('<f',p,33)[0],3.)
  with self.assertRaises(ValueError):packet(float('nan'),0.)
 def test_route_progress_does_not_jump_at_crossing(self):
  # Same XY occurs twice; limited search must retain current segment.
  xy=[[0,0],[1,0],[2,0],[3,0],[4,0],[4,1],[4,2],[3,2],[2,2],[1,2],[0,2],[0,1],[0,0],[1,0],[2,0]]
  route={'points':[[x,y,0] for x,y in xy],'yaw':[0]*len(xy)};w=RouteWindow(route)
  self.assertAlmostEqual(w.update(.1,0,0,0,.05),.1)
  self.assertLess(w.update(.2,0,0,0,.05),1.)
  with self.assertRaises(ValueError):w.update(100,100,0,0,.05)
 def test_alignment_fault_and_original_route(self):
  r=json.loads((Path(__file__).parent/'katri_v2/route.json').read_text());w=RouteWindow(r);start=r['start']
  self.assertLess(w.update(start[0],start[1],start[3],0,.05),.01)
  with self.assertRaises(ValueError):RouteWindow(r).update(start[0],start[1],start[3]+math.pi,0,.05)
  with self.assertRaises(ValueError):RouteWindow(r).update(10000,10000,0,0,.05)
if __name__=='__main__':unittest.main()
