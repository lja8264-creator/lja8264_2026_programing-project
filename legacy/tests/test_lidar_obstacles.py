import importlib.util
from pathlib import Path
import unittest
import numpy as np

spec = importlib.util.spec_from_file_location('obstacles', Path(__file__).resolve().parents[1]/'openplanner_runtime/shared/lidar_obstacle_core.py')
core = importlib.util.module_from_spec(spec)
spec.loader.exec_module(core)


def ground(slope=0.):
    x, y = np.meshgrid(np.linspace(-18, 18, 75), np.linspace(-15, 15, 60))
    return np.column_stack((x.ravel(), y.ravel(), slope*x.ravel()))


def object_points(center):
    x, y, z = np.meshgrid(np.linspace(-.5,.5,7), np.linspace(-.4,.4,7), np.linspace(.4,1.6,9))
    return np.column_stack((x.ravel()+center[0], y.ravel()+center[1], z.ravel()))


class ObstacleTests(unittest.TestCase):
    def test_flat_and_sloping_ground_are_removed(self):
        for slope in (0., .1):
            points, boxes, info = core.extract(ground(slope), [0,0,0], [0,0,0])
            self.assertEqual(info['state'], 'OK')
            self.assertEqual(len(points), 0)
            self.assertEqual(boxes, [])

    def test_distinct_objects_are_clustered_separately(self):
        cloud = np.vstack((ground(), object_points((6,3)), object_points((-8,4))))
        points, boxes, info = core.extract(cloud, [0,0,0], [0,0,0])
        self.assertEqual(len(boxes), 2)
        self.assertTrue(np.all(points[:,2] > .25))
        centers = sorted([box['center'][0] for box in boxes])
        self.assertAlmostEqual(centers[0], -8., delta=.2)
        self.assertAlmostEqual(centers[1], 6., delta=.2)

    def test_sensor_rotation_and_translation_preserve_body_results(self):
        body = np.vstack((ground(), object_points((6,3))))
        xyz, rpy = [1.066,-.005,1.535], [0,10,90]
        sensor = np.dot(body-np.array(xyz), core.rotation(rpy))
        points, boxes, _ = core.extract(sensor, xyz, rpy)
        self.assertEqual(len(boxes), 1)
        self.assertAlmostEqual(boxes[0]['center'][0], 6., delta=.3)

    def test_ego_and_sparse_noise_are_removed(self):
        cloud = np.vstack((ground(), object_points((2.6,0)), [[10,10,1.],[12,12,1.5]], [[np.nan,0,0]]))
        points, boxes, _ = core.extract(cloud, [0,0,0], [0,0,0])
        self.assertEqual(len(points), 0)
        self.assertEqual(boxes, [])

    def test_wall_cannot_be_assumed_to_be_ground(self):
        y,z = np.meshgrid(np.linspace(-10,10,70),np.linspace(-1,3,40))
        wall=np.column_stack((np.full(y.size,6.),y.ravel(),z.ravel()))
        points, boxes, info = core.extract(wall,[0,0,0],[0,0,0])
        self.assertEqual(info['state'],'NO_RELIABLE_GROUND')
        self.assertEqual(len(boxes),0)

    def test_empty_and_nonfinite_input_are_safe(self):
        for cloud in ([], [[np.nan,0,0]], [[np.inf,0,1]]):
            points, boxes, _ = core.extract(cloud,[0,0,0],[0,0,0])
            self.assertEqual(len(points),0)
            self.assertEqual(boxes,[])


if __name__ == '__main__':
    unittest.main()
