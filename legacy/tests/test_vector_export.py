import unittest,sys,json,csv,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'vector_map'))
from export_vector_map import convert
class ExportTests(unittest.TestCase):
 def test_references_coordinates_chain(self):
  g=json.loads((ROOT/'vector_map/network.json').read_text())
  with tempfile.TemporaryDirectory() as tmp:
   out=Path(tmp)/'map';info=convert(g,out)
   def read(name):
    with (out/name).open() as f:return list(csv.DictReader(f))
   points=read('point.csv');nodes=read('node.csv');lanes=read('lane.csv');dt=read('dtlane.csv')
   self.assertEqual(float(points[0]['Ly']),g['lanes'][0]['points'][0][0])
   self.assertEqual(float(points[0]['Bx']),g['lanes'][0]['points'][0][1])
   self.assertEqual(len(lanes),len(points)-1)
   for i,l in enumerate(lanes):
    self.assertEqual(int(l['BNID']),i+1);self.assertEqual(int(l['FNID']),i+2)
    self.assertEqual(int(l['DID']),int(dt[i]['DID']))
    self.assertEqual(int(nodes[i]['PID']),int(points[i]['PID']))
    self.assertEqual(int(l['FLID']),i+2 if i<len(lanes)-1 else 0)
    self.assertEqual(int(l['BLID']),i if i else 0)
   with self.assertRaises(FileExistsError):convert(g,out)
