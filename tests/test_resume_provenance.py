import copy
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app/run_experiment/common'))
from resume import assert_compatible

class Resume(unittest.TestCase):
    def test_numerical_changes_cannot_relabel_cached_predictions(self):
        original=dict(config_sha256='abc',selection='vqf-paper',proposed_revision='current',
                      calibration_seconds=30.,source_sha256={'src/core/Eskf.c':'version1'})
        assert_compatible(original,copy.deepcopy(original))
        for field,value in [('calibration_seconds',20.),('config_sha256','def'),
                            ('source_sha256',{'src/core/Eskf.c':'version2'}),('selection','all')]:
            changed=copy.deepcopy(original);changed[field]=value
            with self.subTest(field=field),self.assertRaisesRegex(ValueError,field):assert_compatible(original,changed)

if __name__=='__main__':unittest.main()
