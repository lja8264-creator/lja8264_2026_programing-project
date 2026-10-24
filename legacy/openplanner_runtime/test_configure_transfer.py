import importlib.util
from pathlib import Path
import tempfile
import unittest
import yaml

spec = importlib.util.spec_from_file_location('configure', Path(__file__).with_name('configure_transfer.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class ConfigTest(unittest.TestCase):
    def test_adds_both_groups_once_when_other_groups_exist(self):
        original_path = module.config
        with tempfile.TemporaryDirectory() as directory:
            module.config = Path(directory) / 'computing.yaml'
            module.config.write_text('subs:\n- subs :\n  - name: Existing\n- subs : []\n')
            try:
                module.main()
                first = module.config.read_text()
                module.main()
                self.assertEqual(first, module.config.read_text())
                groups = yaml.safe_load(first)['subs'][0]['subs']
                self.assertEqual(groups[-3:], [module.group, module.mgeo_group, module.bev_group])
            finally:
                module.config = original_path

if __name__ == '__main__':
    unittest.main()
