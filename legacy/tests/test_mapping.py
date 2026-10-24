import sys, unittest, tempfile, struct
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'lidar'))
from map_record import parse, transform, save_pcd
class MappingTests(unittest.TestCase):
 def test_transform(self):
  p=np.array([[1,0,0,42.]])
  out=transform(p,np.array([10,20,30,0,0,90]),np.array([10,20,30]),np.array([1,0,0]),[0,0,0])
  np.testing.assert_allclose(out,[[0,2,0,42]],atol=1e-6)
 def test_parse(self):
  b=bytearray(245);b[:11]=b'#MoraiInfo$';b[-2:]=b'\r\n';struct.pack_into('<I',b,11,216)
  struct.pack_into('<6f',b,77,1,2,3,4,5,6)
  np.testing.assert_equal(parse(b)[0],[1,2,3,4,5,6]);b[-1]=0;self.assertIsNone(parse(b))
 def test_pcd(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'map.pcd';a=np.array([[1,2,3,4]],dtype='<f4');save_pcd(p,a)
   content=p.read_bytes();head,body=content.split(b'DATA binary\n')
   self.assertIn(b'POINTS 1',head);self.assertEqual(body,a.tobytes())
if __name__=='__main__':unittest.main()

class FeatureFilterTests(unittest.TestCase):
 def test_ground_lane_wall_and_roi(self):
  from map_record import filter_features
  points=np.array([[5,0,0,20],[5,1,0,200],[5,2,1,10],
                   [30,0,1,200],[5,0,4,200],[5,0,-1,200]],dtype=float)
  result=filter_features(points,np.zeros(6),np.zeros(3),[0,0,0])
  np.testing.assert_array_equal(result,points[[1,2]])
 def test_empty(self):
  from map_record import filter_features
  self.assertEqual(filter_features(np.empty((0,4)),np.zeros(6),np.zeros(3),[0,0,0]).shape,(0,4))

class LaneModeTests(unittest.TestCase):
 def test_lane_mode_rejects_wall_and_dark_ground(self):
  from map_record import filter_features
  pts=np.array([[5,0,0,28],[5,1,0,117],[5,2,1,200]],dtype=float)
  result=filter_features(pts,np.zeros(6),np.zeros(3),[0,0,0],ground_z=0,lane_intensity=100,features='lanes')
  np.testing.assert_array_equal(result,pts[[1]])
