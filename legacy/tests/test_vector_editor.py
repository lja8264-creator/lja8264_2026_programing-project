import sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'vector_map'))
from editor import build,connect,export
ROOT=Path(__file__).resolve().parents[1]
class EditorTests(unittest.TestCase):
 def test_actual_routes(self):
  g=build([ROOT/'routes/new_lane_01.csv',ROOT/'routes/new_lane_02.csv'])
  self.assertEqual(g['connections'],[['lane_01','lane_02']])
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'out.csv';export(g,p);self.assertGreater(len(p.read_text().splitlines()),150)
 def test_disconnect_rejected(self):
  g=build([ROOT/'routes/new_lane_01.csv',ROOT/'routes/new_lane_02.csv']);g['connections']=[]
  with tempfile.TemporaryDirectory() as d:
   with self.assertRaises(ValueError):export(g,Path(d)/'out.csv')
 def test_far_connection_rejected(self):
  g=build([ROOT/'routes/new_lane_01.csv',ROOT/'routes/new_lane_02.csv']);g['lanes'][1]['points'][0]=[0,0]
  with self.assertRaises(ValueError):connect(g,'lane_01','lane_02')
