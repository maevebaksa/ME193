import copy
import json
from pathlib import Path
import unittest
from me193.shared import validate_gait, sample_gait
from me193.updates import build_bundle, download_gaits
from unittest.mock import patch

class SharedTests(unittest.TestCase):
    def setUp(self):
        self.gait=json.loads(Path('gaits/demo-trot.json').read_text())
    def test_nonfinite_rejected(self):
        self.gait['frequency_hz']=float('nan')
        with self.assertRaises(ValueError): validate_gait(self.gait)
    def test_path_rejected(self):
        self.gait['id']='../bad'
        with self.assertRaises(ValueError): validate_gait(self.gait)
    def test_periodic(self):
        a=sample_gait(self.gait,.2); b=sample_gait(self.gait,.2+1/self.gait['frequency_hz'])
        for n in a:self.assertAlmostEqual(a[n],b[n])
    def test_release_roundtrip_and_model_guard(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); build_bundle(['gaits/demo-trot.json'],root)
            assets={n:'https://github.com/a/b/releases/download/v1/'+n for n in ['gaits.json','manifest.json']}
            with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda u:(root/u.rsplit('/',1)[1]).read_bytes()):
                with self.assertRaises(ValueError):download_gaits('a/b',root/'bad','wrong')
                paths=download_gaits('a/b',root/'out',self.gait['model_id'])
                self.assertEqual(json.loads(paths[0].read_text()),self.gait)
