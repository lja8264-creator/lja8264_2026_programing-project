import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('ros1_navigation_worker', ROOT/'openplanner_runtime/ros1_navigation_worker.py')
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        (self.folder/'node_set.json').write_text(json.dumps([
            {'idx':'a', 'point':[0,0,0]}, {'idx':'b', 'point':[30,0,0]}]))
        (self.folder/'link_set.json').write_text(json.dumps([
            {'idx':'road', 'from_node_idx':'a', 'to_node_idx':'b',
             'points':[[i*.5,0,0] for i in range(61)]}]))
        self.engine = worker.NavigationEngine(self.folder, drive_enabled=True)

    def tearDown(self):
        self.tmp.cleanup()

    @staticmethod
    def status(x=1., y=0., yaw=0., speed=0., received=10., map_id=1):
        return {'pose':[x,y,yaw,speed], 'received_at':received, 'map_id':map_id, 'packet_length':245}

    def plan(self):
        return self.engine.request({'op':'plan', 'vehicle':self.status(), 'goal':[25,0,0]}, now=10.)

    def engage(self):
        result = self.plan()
        self.engine.request({'op':'start', 'generation':result['generation'], 'vehicle':self.status()}, now=10., monotonic=20.)
        return result

    def test_plan_is_preview_until_explicit_start(self):
        result = self.plan()
        self.assertFalse(self.engine.active)
        self.assertGreater(result['length_m'], 20)
        self.assertEqual(result['links'], ['road'])

    def test_invalid_replan_clears_previous_startable_route(self):
        self.engage()
        with self.assertRaises(ValueError):
            self.engine.request({'op':'plan', 'vehicle':self.status(), 'goal':[25,20,0]}, now=10.)
        self.assertFalse(self.engine.active)
        self.assertIsNone(self.engine.follower)

    def test_stale_map_change_and_old_route_id_stop_tracking(self):
        for change in ('stale','map','generation'):
            result = self.engage()
            status = self.status(received=10.05)
            generation = result['generation']
            if change == 'stale': status['received_at']=9.
            if change == 'map': status['map_id']=2
            if change == 'generation': generation-=1
            with self.assertRaises(ValueError):
                self.engine.request({'op':'tick','vehicle':status,'generation':generation},now=10.05,monotonic=20.05)
            self.assertFalse(self.engine.active)

    def test_control_timeout_stops(self):
        result = self.engage()
        with self.assertRaises(ValueError):
            self.engine.request({'op':'tick','vehicle':self.status(received=11.),'generation':result['generation']},now=11.,monotonic=21.)
        self.assertFalse(self.engine.active)

    def test_disabled_drive_and_bad_entry_are_rejected(self):
        result = self.plan()
        self.engine.drive_enabled = False
        with self.assertRaises(ValueError):
            self.engine.request({'op':'start','vehicle':self.status(),'generation':result['generation']},now=10.)
        self.engine.drive_enabled = True
        with self.assertRaises(ValueError):
            self.engine.request({'op':'start','vehicle':self.status(y=4),'generation':result['generation']},now=10.)

    def test_closed_loop_reaches_goal_at_limited_speed_and_stops(self):
        result = self.engage()
        x, speed = 1., 0.
        finished = False
        for i in range(1, 1501):
            now = 10. + i*.05
            command = self.engine.request({'op':'tick','vehicle':self.status(x=x,speed=speed,received=now),
                                           'generation':result['generation']},now=now,monotonic=20.+i*.05)
            self.assertLessEqual(command['speed'], 3.)
            self.assertLessEqual(abs(command['steer']), .6)
            if command['stop']:
                finished = True
                break
            speed = command['speed']/3.6
            x += speed*.05
        self.assertTrue(finished)
        self.assertEqual(command['reason'], 'FINISHED')
        self.assertFalse(self.engine.active)

    def test_explicit_stop_prevents_further_ticks(self):
        result = self.engage()
        self.engine.request({'op':'stop'})
        self.assertFalse(self.engine.active)
        with self.assertRaises(ValueError):
            self.engine.request({'op':'tick','vehicle':self.status(),'generation':result['generation']},now=10.,monotonic=20.05)


if __name__ == '__main__':
    unittest.main()
