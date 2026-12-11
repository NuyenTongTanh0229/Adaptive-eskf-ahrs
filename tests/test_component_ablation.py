"""Behavioral component checks with active assertions, independent of C NDEBUG."""
import ctypes as C
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'app/run_experiment'))
from ablation import compile_variant
from run import ptr

class Components(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory();cls.folder=Path(cls.tmp.name)
        cls.config=cls.folder/'config.conf';cls.config.write_bytes((ROOT/'config/config.conf').read_bytes())
        cls.libs={name:compile_variant(ROOT,cls.folder/(name+'.so'),flags) for name,flags in {
            'blocked':{'FUSION_MOTION_BIAS':0},'full':{},
            'fixed':{'FUSION_ADAPTIVE_NOISE':0},'nobias':{'FUSION_ESTIMATE_BIAS':0}}.items()}
    @classmethod
    def tearDownClass(cls):cls.tmp.cleanup()
    def replay(self,name,moving=True,gravity_only=False):
        n=6000;dt=np.full(n,.01);t=np.arange(n)*.01
        yaw=np.deg2rad(20)*t if moving else t*0
        acc=np.tile([0.,0.,1.],(n,1));gyro=np.zeros((n,3));gyro[:,2]=np.deg2rad(20.2 if moving else .2)
        mag=np.column_stack([np.sin(yaw),np.cos(yaw),np.full(n,.3)])
        config=self.config
        if gravity_only:
            config=self.folder/'gravity.conf'
            config.write_text(self.config.read_text().replace('ekf.DOF = 9','ekf.DOF = 6'))
            acc=np.column_stack([np.zeros(n),np.sin(yaw),np.cos(yaw)])
            gyro[:,0]=gyro[:,2];gyro[:,2]=0;mag[:]=0
        fresh=np.ones(n,dtype=np.uint8);q=np.empty((n,4));trace=np.empty((n,16))
        code=self.libs[name].trace_proposed(str(config).encode(),n,*map(ptr,[dt,acc,gyro,mag,fresh,q,trace]))
        self.assertEqual(code,0);self.assertTrue(np.isfinite(trace).all());self.assertTrue(np.isfinite(q).all())
        np.testing.assert_allclose(np.linalg.norm(q,axis=1),1,atol=2e-6)
        return q,trace
    def test_moving_heading_updates_bias_without_rest(self):
        _,old=self.replay('blocked');_,new=self.replay('full')
        self.assertFalse(new[:,3].any());self.assertFalse(new[:,4].any())
        self.assertEqual(np.count_nonzero(old[:,:3]),0)
        self.assertGreater(np.count_nonzero(np.linalg.norm(np.diff(new[:,:3],axis=0),axis=1)>1e-10),100)
        # Known positive yaw gyro offset; accepted heading should estimate its sign.
        self.assertGreater(new[-1,2],0)
        self.assertLess(abs(np.rad2deg(new[-1,2])-.2),.1)
    def test_disabled_bias_stays_exactly_zero_at_rest_and_in_motion(self):
        for moving in [False,True]:
            _,trace=self.replay('nobias',moving)
            self.assertEqual(np.count_nonzero(trace[:,:3]),0)
            self.assertFalse(trace[:,4].any())
    def test_fixed_noise_keeps_variances_and_rest_detection(self):
        _,trace=self.replay('fixed',False)
        np.testing.assert_array_equal(trace[:,8:14],np.tile(trace[0,8:14],(len(trace),1)))
        self.assertTrue(trace[:,3].any())
    def test_enabled_noise_really_learns(self):
        _,trace=self.replay('full',False)
        self.assertGreater(np.max(np.abs(trace[:,8:11]-trace[0,8:11])),1e-5)
    def test_moving_gravity_updates_bias_without_magnetometer(self):
        _,old=self.replay('blocked',gravity_only=True)
        _,new=self.replay('full',gravity_only=True)
        self.assertFalse(new[:,3].any());self.assertFalse(new[:,5].any())
        self.assertEqual(np.count_nonzero(old[:,:3]),0)
        self.assertGreater(np.count_nonzero(np.linalg.norm(np.diff(new[:,:3],axis=0),axis=1)>1e-10),100)
        self.assertGreater(new[-1,0],0)

if __name__=='__main__':unittest.main()
