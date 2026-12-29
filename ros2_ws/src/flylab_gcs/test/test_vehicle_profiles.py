from pathlib import Path
import unittest
from tempfile import TemporaryDirectory

import yaml

from flylab_gcs.config.registry import PX4_MODELS
from flylab_gcs.config.vehicle_profiles import load_profile, profile_args, resolve_target


class VehicleProfiles(unittest.TestCase):
    def test_registered_profiles(self):
        for model in PX4_MODELS:
            target = model['target']
            with self.subTest(target=target):
                params = load_profile(target)
                self.assertIn(f'vehicle_profile:={target}', profile_args(params))
                self.assertEqual(resolve_target(target, None), target)

    def test_identification(self):
        self.assertEqual(resolve_target(None, 'default'), 'none_iris')
        self.assertEqual(resolve_target(None, 'BP_X100'), 'none_fucker_coax_x100')
        for sources in [(None, None), ('none_iris', 'BP_X100'), (None, 'BP_X999')]:
            with self.assertRaises(ValueError):
                resolve_target(*sources)

    def test_invalid_profiles(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            with self.assertRaises(FileNotFoundError):
                load_profile('none_iris', root)
            for change in [{'vehicle_profile': 'wrong'}, {'so3_kp_z': float('nan')},
                           {'thrust_span': 0.5}, {'so3_accel': False}, {'typo': 1}]:
                params = load_profile('none_iris')
                params.update(change)
                doc = {'teleop_node': {'ros__parameters': params}}
                (root / 'none_iris.yaml').write_text(yaml.safe_dump(doc))
                with self.assertRaises(ValueError):
                    load_profile('none_iris', root)
