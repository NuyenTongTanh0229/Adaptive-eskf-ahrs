"""Meaningful checks for scoring, frame registration and input conventions."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('experiment', ROOT/'app/run_experiment/run.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

class Experiments(unittest.TestCase):
    def test_quaternion_sign_and_known_errors(self):
        q=Rotation.from_euler('z',[0,90,180],degrees=True).as_quat()[:,[3,0,1,2]]
        ref=np.tile([1.,0,0,0],(3,1))
        np.testing.assert_allclose(m.errors(q,ref)[:,0],[0,90,180],atol=1e-6)
        np.testing.assert_allclose(m.errors(q,ref),m.errors(-q,ref),atol=1e-6)

    def test_registration_does_not_fit_evaluation(self):
        ref=np.tile([1.,0,0,0],(100,1))
        q=Rotation.from_euler('z',np.r_[np.full(20,30),np.full(80,50)],degrees=True).as_quat()[:,[3,0,1,2]]
        aligned,_=m.register(q,ref,np.arange(100)<20)
        np.testing.assert_allclose(m.errors(aligned,ref)[20:,0],20,atol=1e-6)

    def test_repoimu_causal_resampling_and_invalid_reference(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'sample.csv'
            x=np.zeros((5,14));x[:,0]=[0,.01,.022,.032,.045];x[:,1]=1
            x[:,5]=[1,2,3,4,5];x[:,7]=9.81
            np.savetxt(path,x,delimiter=';',header='header\nunits',comments='')
            data=m.repoimu.load(path)
            # At the first replay point beyond t=.01, only second sensor sample is available.
            indices=np.clip(np.searchsorted(x[:,0],data['time'],side='right')-1,0,len(x)-1)
            np.testing.assert_allclose(data['acc'][:,0],x[indices,5]/9.81)
            x[:,1:5]=0;np.savetxt(path,x,delimiter=';',header='header\nunits',comments='')
            with self.assertRaisesRegex(ValueError,'No optical ground truth'):m.repoimu.load(path)

    def test_oxiod_specific_force(self):
        x=np.zeros((2,16));x[:,9]=-1
        acc,gyro,mag=m.oxiod.phone_channels(x)
        np.testing.assert_allclose(acc,[[0,0,1],[0,0,1]])

    def test_oxiod_heading_alignment_preserves_tilt(self):
        time=np.arange(1000)/100.
        q=Rotation.from_euler('zx',[40,12],degrees=True).as_quat()[[3,0,1,2]]
        q=np.tile(q,(len(time),1));ref=np.tile([1.,0,0,0],(len(time),1))
        aligned,_=m.align_heading(q,ref,time,np.ones(len(time),dtype=bool),5.)
        # A yaw-only world correction cannot erase a 12-degree tilt mismatch.
        np.testing.assert_allclose(m.errors(aligned,ref)[:,2],12,atol=1e-6)
        before=m.rotation(q).inv().apply([0,0,1])
        after=m.rotation(aligned).inv().apply([0,0,1])
        np.testing.assert_allclose(before,after,atol=1e-12)

    def test_oxiod_android_axes_and_schema(self):
        x=np.zeros((2,10));x[:,1:4]=[1.,2.,9.81];x[:,4:7]=[.1,.2,.3];x[:,7:10]=[4.,5.,6.]
        acc,gyr,mag=m.oxiod.phone_channels(x)
        np.testing.assert_allclose(acc,x[:,1:4]/9.81)
        np.testing.assert_allclose(gyr,x[:,4:7]);np.testing.assert_allclose(mag,x[:,7:10])
        with self.assertRaisesRegex(ValueError,'schema'):m.oxiod.phone_channels(np.zeros((2,13)))

    def test_repoimu_partial_reference_not_imputed(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'partial.csv'
            x=np.zeros((5,14));x[:,0]=np.arange(5)*.01;x[:,1]=1;x[:,7]=9.81
            x[2,1:5]=0
            np.savetxt(path,x,delimiter=';',header='header\nunits',comments='')
            data=m.repoimu.load(path)
            self.assertTrue(np.isnan(data['ref'][2]).all())
            self.assertEqual(data['meta']['native_ground_truth_invalid_samples'],1)

    def test_repoimu_body_mount_cannot_be_replaced_by_world_alignment(self):
        time=np.arange(2000)/100.
        angles=np.column_stack([.7*np.sin(.8*time),.5*np.sin(1.1*time),.4*np.sin(.6*time)])
        imu=Rotation.from_euler('xyz',angles)
        mount=Rotation.from_euler('y',180,degrees=True)
        optical=imu*mount.inv()
        midpoint=(time[1:]+time[:-1])/2
        omega=(imu[:-1].inv()*imu[1:]).as_rotvec()/.01
        gyro=np.column_stack([np.interp(time,midpoint,omega[:,j]) for j in range(3)])
        raw=optical.as_quat()[:,[3,0,1,2]]
        data=dict(time=time,ref=raw,valid=np.ones(len(time),dtype=bool),gyro=gyro)
        corrected,meta=m.repoimu.mount_reference(data,10.)
        fitted=Rotation.from_quat(meta['marker_from_imu_xyzw'])
        self.assertLess(np.rad2deg((fitted*mount.inv()).magnitude()),.1)
        q=imu.as_quat()[:,[3,0,1,2]]
        aligned,_=m.register(q,raw,time<10)
        self.assertGreater(m.errors(aligned[time>=10],raw[time>=10])[:,0].mean(),10)
        self.assertLess(m.errors(q,corrected)[:,0].max(),.1)

    def test_paper_recording_exclusions(self):
        from dataset_selection import paper_exclusion
        from pathlib import Path
        for name in ['TStick_Test05_Trial1','TStick_Test06_Trial1','TStick_Test10_Trial2','TStick_Test01_Static']:
            self.assertIsNotNone(paper_exclusion('repoimu',Path('data/RepoIMU/TStick')/(name+'.csv')))
        self.assertIsNotNone(paper_exclusion('repoimu',Path('data/RepoIMU/Pendulum/Pendulum_Test04_Trial1_Segment_2.csv')))
        self.assertIsNone(paper_exclusion('repoimu',Path('data/RepoIMU/TStick/TStick_Test06_Trial2.csv')))
        self.assertIsNone(paper_exclusion('oxiod',Path('data/Oxford Inertial Odometry Dataset/handbag/data1/syn/imu1.csv')))
        self.assertIsNotNone(paper_exclusion('oxiod',Path('data/Oxford Inertial Odometry Dataset/multi users/user1/syn/imu1.csv')))

    def test_report_layout_csv_and_wrapped_euler_error(self):
        import csv
        from results import save_recording,finish_report
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder);time=np.arange(10)/100.
            reference=Rotation.from_euler('z',np.full(10,179.),degrees=True).as_quat()[:,[3,0,1,2]]
            prediction=Rotation.from_euler('z',np.full(10,-179.),degrees=True).as_quat()[:,[3,0,1,2]]
            vqf=reference.copy();reference[0]=np.nan
            mask=np.arange(10)>0
            rows=save_recording(out,'broad','trial',time,reference,{'Proposed':prediction,'VQF':vqf},mask,.01,{})
            self.assertAlmostEqual(rows[0]['yaw_rmse_deg'],2.,places=8)
            self.assertAlmostEqual(rows[0]['total_rmse_deg'],2.,places=8)
            self.assertEqual(rows[0]['n'],9)
            finish_report(out,rows,dict(proposed='Test',selection='test'),[],[])
            base=out/'broad'
            self.assertEqual({p.name for p in base.iterdir()},{'error','compare','result','errors.log'})
            self.assertEqual([p.name for p in (base/'compare').iterdir()],['trial.png'])
            data=np.genfromtxt(base/'result/trial.csv',delimiter=',',names=True)
            np.testing.assert_array_equal(data['evaluation_valid'],mask)
            self.assertTrue(np.isnan(data['gt_qw'][0]))
            np.testing.assert_allclose(data['proposed_qw'],prediction[:,0],atol=1e-11)
            with (base/'errors.log').open() as f:
                logs=list(csv.DictReader(line for line in f if not line.startswith('#')))
            self.assertEqual(len(logs),4)
            self.assertAlmostEqual(float(logs[0]['yaw_rmse_deg']),2.,places=8)

if __name__=='__main__':unittest.main()
