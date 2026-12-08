"""Analytic motion, timestamp faults and moving-torso reference cancellation."""
import json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from body_motion_state import BodyMotionState


def pose(x=0.,y=0.,yaw=0.):
    m=np.eye(4);m[:2,3]=[x,y];m[:3,:3]=Rotation.from_euler('z',yaw).as_matrix();return m


def main():
    checks=[]
    for velocity in ((.6,0.),(-.4,0.),(0.,.25),(.5,-.2)):
        estimator=BodyMotionState()
        for i in range(20):
            t=1+i*.1; value=estimator.update(t,100+i*.1,pose(velocity[0]*t,velocity[1]*t),np.eye(4),.002)
        assert value['valid'] and np.allclose(value['linear_body_m_s'],velocity,atol=1e-9)
        assert not value['control_ready'] and not value['foot_contact_verified']
    checks.append('signed_forward_reverse_and_lateral_velocity')
    estimator=BodyMotionState()
    for i in range(30):
        t=1+i*.1; yaw=2.9+.2*i*.1
        value=estimator.update(t,100+i*.1,pose(.4*t,-.1*t,yaw),np.eye(4),.001,joint_stamp_ns=1234+i)
    c,s=math.cos(yaw),math.sin(yaw)
    assert np.allclose(value['linear_body_m_s'],[c*.4+s*(-.1),-s*.4+c*(-.1)],atol=1e-8)
    assert abs(value['angular_z_rad_s']-.2)<1e-8
    checks.append('body_axes_and_yaw_wrap')
    # Delayed or jittery reception does not change source-time velocity.
    estimator=BodyMotionState()
    for i in range(30):
        t=1+i*.1;received=100+i*.1+.02*math.sin(i)
        value=estimator.update(t,received,pose(.5*t),np.eye(4),.001)
    assert abs(value['linear_body_m_s'][0]-.5)<1e-8
    assert not estimator.snapshot(received+.4)['valid']
    checks.append('source_time_fit_and_stale_gate')
    assert estimator.update(t,received+.1,pose(.5*t),np.eye(4),.001)['reason']=='nonmonotonic_source_or_receipt_time'
    assert not estimator.rows
    assert estimator.update(t+1,received+1,pose(2.),np.eye(4),.09)['reason']=='joint_receipt_pair_too_far'
    bad=pose();bad[0,0]=2
    assert estimator.update(t+2,received+2,bad,np.eye(4),.001)['reason']=='invalid_rigid_transform'
    estimator.update(1,1,pose(),np.eye(4),.001)
    assert estimator.update(1.1,1.1,pose(1),np.eye(4),.001)['reason']=='implausible_reference_body_step'
    estimator.update(2,2,pose(),np.eye(4),.001)
    assert estimator.update(3,3,pose(),np.eye(4),.001)['reason']=='source_gap_rewarming'
    checks.append('bad_pair_transform_jump_and_clock_reset_rejected')
    # Independent geometric chain: turning sensor mount over a stationary body.
    estimator=BodyMotionState();base=pose(3,-2,.4)
    for i in range(30):
        mount=pose(.05,-.03,.2*math.sin(i*.3));mount[2,3]=.56
        value=estimator.update(1+i*.1,100+i*.1,base@mount,mount,.002)
    assert np.linalg.norm(value['linear_body_m_s'])<1e-8 and abs(value['angular_z_rad_s'])<1e-8
    assert value['joint_source_stamp_zero'] and 'unverified' in value['joint_pairing']
    checks.append('torso_sensor_motion_cancelled_without_claiming_hardware_sync')
    # Modest high-frequency position wobble must not become a sustained velocity.
    estimator=BodyMotionState()
    for i in range(60):
        t=1+i*.05;noise=.008*math.sin(2*math.pi*i/3)
        value=estimator.update(t,100+i*.05,pose(.4*t,noise),np.eye(4),.001)
    assert abs(value['linear_body_m_s'][0]-.4)<1e-8 and abs(value['linear_body_m_s'][1])<.04
    assert value['fit_position_residual_p95_m'][1]>0
    checks.append('wobble_residual_reported_not_certified_as_accuracy')
    print(json.dumps({'success':True,'checks':checks,'motion_commands':False}))


if __name__=='__main__':main()
