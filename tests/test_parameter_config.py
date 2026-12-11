"""Sparse-profile equivalence and explicit rejection of removed configuration keys."""
import ctypes as C
from pathlib import Path
import subprocess
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[1]

class ParameterConfig(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory();cls.folder=Path(cls.temp.name)
        bridge=cls.folder/'bridge.c'
        bridge.write_text('''#include "options_file.h"
int accepts(const char *path) {
 fusion_options_t o; options_default(&o);char error[256];
 return options_load_file(path,&o,error,sizeof(error))==0;
}
int equal_options(const char *a,const char *b) {
 fusion_options_t x,y;options_default(&x);options_default(&y);char error[256];
 if(options_load_file(a,&x,error,sizeof(error)) || options_load_file(b,&y,error,sizeof(error)))return 0;
 if(x.frame!=y.frame || x.dof!=y.dof)return 0;
 #define OPTION_FLOAT(member,value,lo,hi) if(x.member!=y.member)return 0;
 #define OPTION_NAMED_FLOAT(key,member,value,lo,hi) OPTION_FLOAT(member,value,lo,hi)
 #include "fusion_option_fields.def"
 return 1;
}
''')
        subprocess.run(['cc','-O2','-shared','-fPIC','-std=c11',
                        *['-I'+str(ROOT/p) for p in ['src/core','src/config','src/math','app/run_experiment/common']],
                        str(bridge),str(ROOT/'src/config/fusion_options.c'),str(ROOT/'app/run_experiment/common/options_file.c'),
                        '-lm','-o',str(cls.folder/'bridge.so')],check=True)
        cls.lib=C.CDLL(str(cls.folder/'bridge.so'));cls.lib.accepts.argtypes=[C.c_char_p]
        cls.lib.equal_options.argtypes=[C.c_char_p,C.c_char_p]
    @classmethod
    def tearDownClass(cls):cls.temp.cleanup()
    def write(self,text):
        path=self.folder/'candidate.conf';path.write_text(text);return str(path).encode()
    def test_sparse_profile_keeps_effective_values(self):
        text=(ROOT/'config/config.conf').read_text()
        self.assertEqual(self.lib.equal_options(str(ROOT/'config/config.conf').encode(),self.write(text+'\n'+text)),1)
    def test_removed_keys_are_not_silently_ignored(self):
        for key in ['adaptive.rest_gyro_variance','adaptive.rest_accel_variance','adaptive.rest_mag_variance',
                    'motion.mag_tolerance','motion.startup_gyro_norm_sq',
                    'adaptive.gyro_ceiling','adaptive.accel_ceiling','adaptive.mag_ceiling',
                    'adaptive.mag_rejection_factor','ekf.heading_innovation_weighting',
                    'adaptive.mag_statistical_gate','adaptive.mag_adaptive_thresholds','adaptive.mag_separate_weights',
                    'adaptive.mag_gyro_consistency','adaptive.mag_covariance_gate']:
            with self.subTest(key=key):self.assertEqual(self.lib.accepts(self.write(key+' = 0.1\n')),0)
    def test_timing_fields_are_runtime_configurable(self):
        base=(ROOT/'config/config.conf').read_text()
        for key in ['adaptive.mag_ref_tau', 'adaptive.sensor_tau', 'adaptive.rest_min_time', 'adaptive.bias_forgetting_time', 'adaptive.rest_window_duration', 'adaptive.mag_new_time', 'adaptive.mag_max_reject_time', 'adaptive.mag_clean_time', 'ekf.gravity_observation_tau', 'bias.stable_duration']:
            with self.subTest(key=key):
                value=next(float(line.split('=',1)[1]) for line in base.splitlines() if line.startswith(key+' ='))
                path=self.write(base+'\n'+key+' = '+str(value+0.123)+'\n')
                self.assertEqual(self.lib.accepts(path),1)
                self.assertEqual(self.lib.equal_options(str(ROOT/'config/config.conf').encode(),path),0)
    def test_noise_validation_remains_active(self):
        for text in ['ekf.gyro_initial_variance = nan','ekf.accel_floor = -1',
                     'ekf.mag_floor = 2','ekf.gyro_initial_variance = 1e-12']:
            with self.subTest(text=text):self.assertEqual(self.lib.accepts(self.write(text+'\n')),0)

if __name__=='__main__':unittest.main()
